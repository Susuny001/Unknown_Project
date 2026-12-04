"""Directional sweep geometry for the mixed-beacon arena."""

from __future__ import annotations

import math
from collections.abc import Iterable

import numpy as np

from flatbread_simulator import ARENA_RADIUS, MIN_RECEPTION, Point


# Each cut at α supplies two opposing one-degree sectors. Certify a whole
# sector at a time so headings between the integer angles are accounted for.
SECTOR_CENTERS = np.radians(np.arange(360) + 0.5)
HALF_SECTOR = math.radians(0.5)
CORNERS = np.array([[-1., -1.], [-1., 1.], [1., -1.], [1., 1.]])


class SweepCoverage:
    """Track one-degree facing sectors at planning points in the arena."""

    def __init__(self, points: np.ndarray | None = None, radius: float | np.ndarray = MIN_RECEPTION):
        if points is None:
            i = np.arange(512) + 0.5
            angles = math.tau * (i * 0.6180339887498949 % 1)
            radii = ARENA_RADIUS * np.sqrt(i / len(i))
            # Include the boundary separately. An outward beacon there can
            # only be heard from outside the playing field.
            angles = np.r_[angles, np.radians(np.arange(0, 360, 2))]
            radii = np.r_[radii, np.full(180, ARENA_RADIUS)]
            points = radii[:, None] * np.column_stack((np.cos(angles), np.sin(angles)))
        self.points = np.asarray(points, dtype=float)
        self.radius = radius
        self.swept = np.zeros((len(self.points), len(SECTOR_CENTERS) // 8), dtype=np.uint8)
        self._masks: dict[Point, np.ndarray] = {}

    def footprint(self, station: Point) -> np.ndarray:
        if station not in self._masks:
            dx, dy = (np.asarray(station) - self.points).T
            angle = np.arctan2(dy, dx)[:, None]
            separation = np.abs((SECTOR_CENTERS - angle + math.pi) % math.tau - math.pi)
            within_beam = separation + HALF_SECTOR <= math.pi / 2 - 1e-12
            within_beam |= ((dx == 0.) & (dy == 0.))[:, None]
            within_beam &= (np.hypot(dx, dy) <= self.radius - 1e-7)[:, None]
            self._masks[station] = np.packbits(within_beam, axis=1)
        return self._masks[station]

    def add(self, station: Point) -> None:
        self.swept |= self.footprint(station)

    def gain(self, station: Point) -> float:
        """Fraction of position and heading sectors newly covered."""
        added = self.footprint(station) & ~self.swept
        return float(np.unpackbits(added, axis=1).mean())

    def coverage_with(self, stations: Iterable[Point]) -> np.ndarray:
        result = self.swept.copy()
        for station in stations:
            result |= self.footprint(station)
        return result


def _strictly_inside_hull(points: np.ndarray, stations: np.ndarray, eligible: np.ndarray) -> np.ndarray:
    """Test convex-hull inclusion by the largest gap between receiver bearings."""
    x, y = np.moveaxis(stations - points[..., None, :], -1, 0)
    bearings = np.arctan2(y, x) % math.tau
    angles = np.sort(np.where(eligible, bearings, 2 * math.tau), axis=-1)
    count = np.broadcast_to(eligible, bearings.shape).sum(axis=-1)
    last = np.take_along_axis(angles, np.maximum(0, count - 1)[..., None], axis=-1)[..., 0]
    inner_gaps = np.where(angles[..., 1:] < math.tau, np.diff(angles, axis=-1), 0.)
    gap = np.maximum(np.max(inner_gaps, axis=-1, initial=0.), angles[..., 0] + math.tau - last)
    return ((count >= 3) & (gap < math.pi - 1e-10)
            | np.any(eligible & (x == 0.) & (y == 0.), axis=-1))


def certifies_arena(stations: Iterable[Point], *, max_depth: int = 13) -> bool:
    """Certify the disk by enclosing the cells in hulls of in-range receivers.

    Every corner of a certified square is in the convex hull of receivers
    within the minimum range of the entire square. The same holds for every
    point in the square. Any closed forward half-plane at such a point
    contains at least one of those receivers.
    """
    receivers = np.asarray(tuple(dict.fromkeys(stations)), dtype=float)
    if len(receivers) < 3:
        return False
    cells = np.zeros((1, 2))
    half = ARENA_RADIUS
    for _ in range(max_depth + 1):
        # Squares disjoint from the disk need no receivers.
        nearest = np.maximum(0., abs(cells) - half)
        cells = cells[np.linalg.norm(nearest, axis=1) <= ARENA_RADIUS + 1e-7]
        if not len(cells):
            return True

        d = np.linalg.norm(cells, axis=1)
        witnesses = cells * np.minimum(1., ARENA_RADIUS / np.maximum(d, 1.))[:, None]
        distance = np.linalg.norm(receivers - witnesses[:, None, :], axis=-1)
        if not np.all(_strictly_inside_hull(witnesses, receivers, distance <= MIN_RECEPTION - 1e-7)):
            return False

        farthest = abs(receivers - cells[:, None, :]) + half
        in_range = np.linalg.norm(farthest, axis=-1) <= MIN_RECEPTION - 1e-7
        vertices = cells[:, None, :] + half * CORNERS
        certified = _strictly_inside_hull(vertices, receivers, in_range[:, None, :]).all(axis=1)
        if np.all(certified):
            return True
        half /= 2
        cells = (cells[~certified, None, :] + half * CORNERS).reshape(-1, 2)
    return False
