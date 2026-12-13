"""Directional sweep geometry for the mixed-beacon arena."""

from __future__ import annotations

import math
from collections.abc import Iterable
from dataclasses import dataclass
from fractions import Fraction
from itertools import product

import numpy as np

from flatbread_simulator import ARENA_RADIUS, MIN_RECEPTION, Point


# Each cut at α supplies two opposing one-degree sectors. Certify a whole
# sector at a time so headings between the integer angles are accounted for.
SECTOR_CENTERS = np.radians(np.arange(360) + 0.5)
HALF_SECTOR = math.radians(0.5)
CORNERS = np.array([[-1., -1.], [-1., 1.], [1., -1.], [1., 1.]])


@dataclass(frozen=True)
class CoverageWitness:
    point: Point
    heading: Point

    def receives_at(self, station: Point) -> bool:
        dx, dy = (Fraction(a) - Fraction(b) for a, b in zip(station, self.point))
        ux, uy = map(Fraction, self.heading)
        return dx * dx + dy * dy <= Fraction(MIN_RECEPTION)**2 and dx * ux + dy * uy >= 0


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


def _split_needed(cells: np.ndarray, half: float, receivers: np.ndarray) -> np.ndarray:
    farthest = abs(receivers - cells[:, None, :]) + half
    in_range = np.linalg.norm(farthest, axis=-1) <= MIN_RECEPTION - 1e-7
    vertices = cells[:, None, :] + half * CORNERS
    return ~_strictly_inside_hull(vertices, receivers, in_range[:, None, :]).all(axis=1)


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

        pending = _split_needed(cells, half, receivers)
        if not np.any(pending):
            return True
        half /= 2
        cells = (cells[pending, None, :] + half * CORNERS).reshape(-1, 2)
    return False


def uncovered_heading(stations: Iterable[Point], *, max_depth: int = 9) -> CoverageWitness | None:
    """Return a checked uncovered position and heading, if one is located."""
    stations = tuple(dict.fromkeys(stations))
    if not stations:
        return CoverageWitness((0., 0.), (1., 0.))
    receivers = np.asarray(stations, dtype=float)
    cells = np.zeros((1, 2))
    half = ARENA_RADIUS
    for _ in range(max_depth + 1):
        closest = np.maximum(0., abs(cells) - half)
        cells = cells[np.linalg.norm(closest, axis=1) <= ARENA_RADIUS + 1e-7]
        if not len(cells):
            return None
        radii = np.linalg.norm(cells, axis=1)
        points = cells * np.minimum(1., (ARENA_RADIUS - 1e-7) / np.maximum(radii, 1.))[:, None]
        relative = receivers - points[:, None, :]
        eligible = np.linalg.norm(relative, axis=-1) <= MIN_RECEPTION + 1e-7
        uncovered = ~_strictly_inside_hull(points, receivers, eligible)
        for index in np.flatnonzero(uncovered):
            nearby = relative[index, eligible[index]]
            if not len(nearby):
                angle = 0.
            else:
                bearings = np.sort(np.arctan2(nearby[:, 1], nearby[:, 0]) % math.tau)
                bounds = np.r_[bearings, bearings[0] + math.tau]
                gaps = np.diff(bounds)
                gap = int(np.argmax(gaps))
                if gaps[gap] <= math.pi + 1e-9:
                    continue
                angle = (bounds[gap] + bounds[gap + 1]) / 2
            point = tuple(float(value) for value in points[index])
            witness = CoverageWitness(point, (math.cos(angle), math.sin(angle)))
            if not any(witness.receives_at(s) for s in stations):
                return witness
        pending = _split_needed(cells, half, receivers)
        half /= 2
        cells = (cells[pending, None, :] + half * CORNERS).reshape(-1, 2)
    return None


def _turn(origin: tuple[int, int], first: tuple[int, int], second: tuple[int, int]) -> int:
    x, y = origin
    return (first[0] - x) * (second[1] - y) - (first[1] - y) * (second[0] - x)


def _integer_hull(points: tuple[tuple[int, int], ...]) -> tuple[tuple[int, int], ...]:
    if len(points) < 3:
        return points

    def chain(sequence):
        side = []
        for point in sequence:
            while len(side) >= 2 and _turn(side[-2], side[-1], point) <= 0:
                side.pop()
            side.append(point)
        return side[:-1]

    return tuple(chain(points) + chain(reversed(points)))


def certifies_arena_exact(stations: Iterable[Point], *, max_depth: int = 13,
                         moving: tuple[tuple[Point, ...], ...] = ()) -> bool:
    """Check coverage for fixed receivers and every placement in the supplied convex regions.

    For each square, eligible movable receivers stay in range throughout
    their regions. In any direction, the smallest possible hull support
    is attained by choosing the smallest-projection vertex of each
    eligible region. Thus checking all such corner placements suffices.
    """
    coordinates = tuple(tuple(Fraction(value) for value in point) for point in set(stations))
    regions = tuple(tuple(tuple(map(Fraction, point)) for point in region) for region in moving)
    if any(not region for region in regions) or len(coordinates) + len(regions) < 3:
        return False
    movable_vertices = tuple(point for region in regions for point in region)
    scale = math.lcm(1 << max_depth, *(value.denominator for point in (*coordinates, *movable_vertices)
                                      for value in point))

    def integer_point(point):
        return tuple(int(value * scale) for value in point)

    receivers = tuple(sorted(map(integer_point, coordinates)))
    movable_receivers = tuple(tuple(map(integer_point, region)) for region in regions)
    arena = int(Fraction(ARENA_RADIUS) * scale)
    range_square = int(Fraction(MIN_RECEPTION)**2 * scale**2)
    corners = ((-1, -1), (-1, 1), (1, -1), (1, 1))
    cells = [(0, 0)]
    hulls: dict[tuple[tuple[int, int], ...], tuple[tuple[int, int], ...]] = {}
    for depth in range(max_depth + 1):
        half = arena >> depth
        unresolved = []
        for x, y in cells:
            if max(0, abs(x) - half)**2 + max(0, abs(y) - half)**2 > arena**2:
                continue
            def in_range(point):
                sx, sy = point
                return (abs(sx - x) + half)**2 + (abs(sy - y) + half)**2 <= range_square

            close = tuple(filter(in_range, receivers))
            movable = tuple(region for region in movable_receivers if all(map(in_range, region)))
            vertices = tuple((x + sx * half, y + sy * half) for sx, sy in corners)
            for placement in product(*movable):
                key = tuple(sorted(set((*close, *placement)))) if placement else close
                if key not in hulls:
                    hulls[key] = _integer_hull(key)
                hull = hulls[key]
                if len(hull) < 3 or not all(_turn(a, b, vertex) >= 0
                                            for a, b in zip(hull, (*hull[1:], hull[0]))
                                            for vertex in vertices):
                    unresolved.append((x, y))
                    break
        if not unresolved:
            return True
        if depth == max_depth or len(unresolved) > 16384:
            return False
        cells = [(x + sx * (half // 2), y + sy * (half // 2))
                 for x, y in unresolved for sx, sy in corners]
    return False


class CertifiedNetwork:
    """Cache proofs and counterexamples across successive actual sweeps."""

    def __init__(self) -> None:
        self.proved: set[frozenset[Point]] = set()
        self.rejected: set[frozenset[Point]] = set()
        self.witnesses: list[CoverageWitness] = []

    def verifies(self, stations: Iterable[Point]) -> bool:
        key = frozenset(stations)
        if key in self.proved:
            return True
        if key in self.rejected:
            return False
        if any(previous <= key for previous in self.proved):
            return True
        ordered = sorted(key)
        if certifies_arena(ordered) and certifies_arena_exact(ordered):
            self.proved.add(key)
            return True
        self.rejected.add(key)
        witness = uncovered_heading(ordered)
        if witness is not None:
            self.witnesses.append(witness)
        return False

    def substitutions(self, surveyed: set[Point], pending: tuple[Point, ...],
                      contacts: tuple[Point, ...]):
        """Try reusing real service sites, cutting proposals on missing headings.

        Each established witness must be received somewhere, even if a
        future proposal differs from the one that exposed it. Failure to
        extract a witness never serves as a positive certificate.
        """
        known = surveyed | set(pending)
        options = sorted((math.dist(old, site), old, site)
                         for site in set(contacts) - known for old in pending
                         if math.dist(old, site) < 500.)
        for _, old, site in options:
            fixed = known - {old}
            if self.verifies(fixed):
                yield tuple(point for point in pending if point != old)
                continue
            if any(not witness.receives_at(site) and not any(witness.receives_at(p) for p in fixed)
                   for witness in reversed(self.witnesses)):
                continue
            if self.verifies(fixed | {site}):
                yield tuple(site if point == old else point for point in pending)

    def contract_pair(self, fixed: set[Point], pair: tuple[Point, Point],
                      goals: tuple[Point, Point]) -> tuple[Point, Point]:
        """Move two receivers toward their route chords with lazy witness cuts.

        For a given witness and a serving station, the feasible region
        is the intersection of a disk and a closed half-plane. Its slice
        along the proposed motion is an interval. Keep the larger allowed
        displacement if both original stations can serve the same cut.
        """
        limits = [1., 1.]

        def point(i: int, fraction: float) -> Point:
            a, b = pair[i], goals[i]
            return a[0] + (b[0]-a[0])*fraction, a[1] + (b[1]-a[1])*fraction

        def restrict(witness: CoverageWitness) -> None:
            if any(witness.receives_at(p) for p in fixed):
                return
            choices = []
            for i in range(2):
                if witness.receives_at(point(i, limits[i])):
                    return
                if not witness.receives_at(pair[i]):
                    continue
                low, high = 0., limits[i]
                for _ in range(20):
                    mid = (low + high) / 2
                    if witness.receives_at(point(i, mid)):
                        low = mid
                    else:
                        high = mid
                choices.append(((limits[i] - low) * math.dist(pair[i], goals[i]), i, low))
            if choices:
                _, i, limit = min(choices)
                limits[i] = limit * .98

        for witness in self.witnesses:
            restrict(witness)
        for attempt in range(9):
            # Preserve a margin on near-tangent cells after repeated cuts.
            if attempt in (3, 5, 7):
                limits = [v * .25 for v in limits]
            candidate = (point(0, limits[0]), point(1, limits[1]))
            if max(math.dist(a, b) for a, b in zip(pair, candidate)) < 1.:
                break
            count = len(self.witnesses)
            if not fixed.intersection(candidate) and self.verifies((*fixed, *candidate)):
                return candidate
            if len(self.witnesses) > count:
                restrict(self.witnesses[-1])
            else:
                # A proof can also time out near a range or hull boundary.
                limits = [v * .5 for v in limits]
        return pair
