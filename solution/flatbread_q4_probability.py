"""Certify reception probability bounds over continuous positions, ranges and headings."""

from __future__ import annotations

from dataclasses import dataclass
from fractions import Fraction
from functools import lru_cache
from math import ceil, factorial, floor, lcm

import numpy as np

from flatbread_simulator import ARENA_RADIUS, MAX_RECEPTION, MIN_RECEPTION, Point


ANGLE_SCALE = 1 << 30


@dataclass(frozen=True)
class DetectionMassBounds:
    unheard: tuple[int, int]
    new_hits: tuple[tuple[int, int], ...]

    def conditional(self) -> tuple[tuple[Fraction, Fraction], ...] | None:
        """Condition on this channel existing and all shared earlier reads missing."""
        unseen_lower, unseen_upper = self.unheard
        if not unseen_upper:
            return None
        return tuple((Fraction(low, unseen_upper),
                      min(Fraction(1), Fraction(high, unseen_lower)) if unseen_lower else Fraction(bool(high)))
                     for low, high in self.new_hits)


def shorter_discovery_wait_after(favored_seconds: Fraction, other_seconds: Fraction,
                                 favored_hit_lower: Fraction, other_hit_upper: Fraction,
                                 remaining_counts: range) -> Fraction | None:
    """Certify a smaller expected wait to a successful sweep or the deadline.

    Use an upper bound on the favored sweep's completion time and a lower
    bound on the other's. Every deadline strictly after the returned time
    has the advantage for all the supplied positive remaining counts.
    """
    if (not remaining_counts or min(remaining_counts) <= 0 or
            favored_hit_lower <= other_hit_upper):
        return None
    deadline = max(favored_seconds, other_seconds)
    for count in remaining_counts:
        favored_any = 1 - (1 - favored_hit_lower)**count
        other_any = 1 - (1 - other_hit_upper)**count
        start = (favored_seconds * favored_any - other_seconds * other_any) / (favored_any - other_any)
        deadline = max(deadline, start)
    return deadline


@lru_cache(maxsize=1)
def _pi_interval() -> tuple[Fraction, Fraction]:
    def arctan_interval(reciprocal: int) -> tuple[Fraction, Fraction]:
        lower = sum(Fraction((-1)**i, reciprocal**(2*i + 1) * (2*i + 1)) for i in range(16))
        return lower, lower + Fraction(1, reciprocal**33 * 33)

    a, b = arctan_interval(5)
    c, d = arctan_interval(239)
    scale = 1 << 80
    return Fraction(floor((16*a - 4*d) * scale), scale), Fraction(ceil((16*b - 4*c) * scale), scale)


@lru_cache(maxsize=180)
def _first_quadrant(degree: int, cosine: bool) -> tuple[int, int]:
    if not degree:
        endpoint = ANGLE_SCALE if cosine else 0
        return endpoint, endpoint

    def bound(radians: Fraction) -> tuple[Fraction, Fraction]:
        offset = 0 if cosine else 1
        terms = (radians**(2*i + offset) / factorial(2*i + offset) for i in range(12))
        lower = sum((-1)**i * term for i, term in enumerate(terms))
        return lower, lower + radians**(24 + offset) / factorial(24 + offset)

    pi_low, pi_high = _pi_interval()
    a, b = degree * pi_low / 180, degree * pi_high / 180
    lower, upper = (bound(b)[0], bound(a)[1]) if cosine else (bound(a)[0], bound(b)[1])
    return floor(lower * ANGLE_SCALE), ceil(upper * ANGLE_SCALE)


@lru_cache(maxsize=2)
def _angle_sectors(cosine: bool) -> np.ndarray:
    # The endpoints bound the whole closed sector because sine and cosine
    # are monotone within each quadrant. Axes are included as endpoints.
    transforms = ((1, cosine), (-1, False) if cosine else (1, True),
                  (-1, cosine), (1, False) if cosine else (-1, True))
    endpoints = []
    for degree in range(361):
        quadrant, angle = divmod(degree % 360, 90)
        sign, component = transforms[quadrant]
        lo, hi = _first_quadrant(angle, component)
        endpoints.append((lo, hi) if sign == 1 else (-hi, -lo))
    return np.array([(min(a[0], b[0]), max(a[1], b[1]))
                     for a, b in zip(endpoints, endpoints[1:])], dtype=np.int64).T


def _receives(cell, station, ranges, margin):
    lo, hi = cell
    station_low, station_high = station
    lower, upper = station_low - hi, station_high - lo
    minimum = np.maximum(0, np.maximum(lower, -upper))
    maximum = np.maximum(abs(lower), abs(upper))
    sure_omni = np.sum(maximum**2, axis=-1)[:, None] <= (ranges[:-1] - 1)**2
    maybe_omni = np.sum(minimum**2, axis=-1)[:, None] <= (ranges[1:] + 1)**2
    min_dot = np.zeros((len(lo), 360), dtype=np.int64)
    max_dot = np.zeros_like(min_dot)
    for dimension, cosine in enumerate((True, False)):
        u, v = _angle_sectors(cosine)
        a, b = lower[:, dimension, None], upper[:, dimension, None]
        corners = a*u, a*v, b*u, b*v
        min_dot += np.minimum.reduce(corners)
        max_dot += np.maximum.reduce(corners)
    sure_directional = sure_omni[:, :, None] & (min_dot[:, None, :] >= margin)
    maybe_directional = maybe_omni[:, :, None] & (max_dot[:, None, :] >= -margin)
    return sure_omni, maybe_omni, sure_directional, maybe_directional


def detection_mass_bounds(surveyed: tuple[Point, ...], candidates: tuple[Point, ...], *,
                          depth: int = 6, range_slabs: int = 16) -> DetectionMassBounds:
    """Bound mass with integer cell volumes under the mixed simulator prior.

    A cell is counted in the lower bound only when it is entirely in the
    arena, every past station misses, and the candidate receives. The upper
    bound admits cells whose boundary or reception status is unresolved.
    """
    if depth < 0 or range_slabs < 1:
        raise ValueError("use a nonnegative grid depth and a positive range partition")
    grid = 1 << depth
    scale = lcm(grid, range_slabs)
    arena = int(ARENA_RADIUS) * scale
    extent = max((ceil(abs(Fraction(value)) * scale) for point in (*surveyed, *candidates) for value in point), default=0)
    max_difference = extent + arena + 1
    if max(2 * max_difference**2, 2 * max_difference * ANGLE_SCALE) >= 1 << 63:
        raise ValueError("the scaled geometry exceeds integer cell arithmetic")

    def station_bounds(point):
        coords = [Fraction(value) * scale for value in point]
        return np.array(list(map(floor, coords)), dtype=np.int64), np.array(list(map(ceil, coords)), dtype=np.int64)

    past = tuple(map(station_bounds, surveyed))
    choices = tuple(None if point in surveyed else station_bounds(point) for point in candidates)
    range_width = int(MAX_RECEPTION - MIN_RECEPTION) * scale // range_slabs
    ranges = int(MIN_RECEPTION) * scale + np.arange(range_slabs + 1, dtype=np.int64) * range_width
    width = 2 * arena // grid
    margin = (scale * ANGLE_SCALE + 10**7 - 1) // 10**7
    bounds = [[0, 0] for _ in candidates]
    unheard = [0, 0]
    for offset in range(0, grid**2, 80):
        indices = np.arange(offset, min(offset + 80, grid**2), dtype=np.int64)
        lo = np.column_stack((indices % grid, indices // grid)) * width - arena
        hi = lo + width
        intersects = (np.maximum(0, np.maximum(lo, -hi))**2).sum(axis=-1) <= arena**2
        lo, hi = lo[intersects], hi[intersects]
        inside = (np.maximum(abs(lo), abs(hi))**2).sum(axis=-1) <= arena**2
        shape = (len(lo), range_slabs)
        prior = [np.zeros(shape, dtype=bool), np.zeros(shape, dtype=bool),
                 np.zeros((*shape, 360), dtype=bool), np.zeros((*shape, 360), dtype=bool)]
        for station in past:
            for old, new in zip(prior, _receives((lo, hi), station, ranges, margin)):
                old |= new
        for dim, weight in ((0, 360), (2, 1)):
            unheard[0] += weight * int(np.sum((~prior[dim + 1])[inside]))
            unheard[1] += weight * int(np.sum(~prior[dim]))
        for output, station in zip(bounds, choices):
            if station is None:
                continue
            received = _receives((lo, hi), station, ranges, margin)
            for dim, weight in ((0, 360), (2, 1)):
                output[0] += weight * int(np.sum((received[dim] & ~prior[dim + 1])[inside]))
                output[1] += weight * int(np.sum(received[dim + 1] & ~prior[dim]))
    return DetectionMassBounds(tuple(unheard), tuple(map(tuple, bounds)))
