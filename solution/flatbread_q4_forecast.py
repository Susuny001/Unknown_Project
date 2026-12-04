"""Expected remaining signal mass for a proposed sequence of Q4 sweeps."""

from __future__ import annotations

import math
from typing import NamedTuple

import numpy as np

from flatbread_q4_coverage import SweepCoverage, certifies_arena
from flatbread_simulator import ARENA_RADIUS, MAX_FLATBREADS, MAX_RECEPTION, MIN_RECEPTION, Point


class Footprint(NamedTuple):
    omni: int
    facing: int
    guaranteed: int

    def combined(self, other: Footprint) -> Footprint:
        return Footprint(self.omni | other.omni, self.facing | other.facing, self.guaranteed | other.guaranteed)


class SweepForecast:
    """Reuse sweep unions across alternative orders of the same stops."""

    def __init__(self) -> None:
        index = np.arange(512) + 0.5
        angle = math.tau * (index * 0.6180339887498949 % 1)
        radius = ARENA_RADIUS * np.sqrt(index / len(index))
        points = radius[:, None] * np.column_stack((np.cos(angle), np.sin(angle)))
        receive = MIN_RECEPTION + (MAX_RECEPTION - MIN_RECEPTION) * (index * 0.4142135623730951 % 1)
        self.probability = SweepCoverage(points, receive)
        self.geometry = SweepCoverage()
        self._footprints: dict[Point, Footprint] = {}
        self._certificates: dict[frozenset[Point], bool] = {}
        self.actual = Footprint(0, 0, 0)

    def footprint(self, point: Point) -> Footprint:
        if point not in self._footprints:
            omni = np.linalg.norm(self.probability.points - point, axis=1) <= self.probability.radius - 1e-7
            self._footprints[point] = Footprint(
                int.from_bytes(np.packbits(omni).tobytes(), "little"),
                int.from_bytes(self.probability.footprint(point).tobytes(), "little"),
                int.from_bytes(self.geometry.footprint(point).tobytes(), "little"),
            )
        return self._footprints[point]

    def add(self, point: Point) -> None:
        self.actual = self.actual.combined(self.footprint(point))

    def remaining(self, footprint: Footprint) -> float:
        return max(0., 1 - (footprint.omni.bit_count() + footprint.facing.bit_count() / 360)
                   / (2 * len(self.probability.points)))

    def new_guaranteed(self, footprint: Footprint, point: Point) -> int:
        return (self.footprint(point).guaranteed & ~footprint.guaranteed).bit_count()

    def new_center(self, point: Point) -> Point:
        """Mean position of newly audible beacons at a hypothetical sweep."""
        count = len(self.probability.points)
        station = self.footprint(point)
        omni = (station.omni & ~self.actual.omni).to_bytes(count // 8, "little")
        facing = (station.facing & ~self.actual.facing).to_bytes(count * 45, "little")
        weight = np.unpackbits(np.frombuffer(omni, dtype=np.uint8)).astype(float)
        weight += np.unpackbits(np.frombuffer(facing, dtype=np.uint8).reshape(count, 45), axis=1).mean(axis=1)
        if not weight.any():
            return point
        x, y = np.average(self.probability.points, axis=0, weights=weight)
        return float(x), float(y)

    def completes(self, stations: set[Point], footprint: Footprint) -> bool:
        key = frozenset(stations)
        if key not in self._certificates:
            # Most incomplete networks can be ruled out by their angular
            # holes before verifying the continuous field.
            sampled = footprint.guaranteed.bit_count() / (360 * len(self.geometry.points))
            self._certificates[key] = sampled >= 0.999 and certifies_arena(stations)
        return self._certificates[key]

    def required(self, surveyed: set[Point], anchors: tuple[Point, ...], start: Point) -> tuple[Point, ...]:
        pending = set(anchors) - surveyed
        if not pending or self.completes(surveyed, self.actual):
            return ()
        if len(surveyed) >= 3:
            # Discard a redundant stop only after proving the replacement
            # network covers the full continuous disk.
            for point in sorted(pending, key=lambda point: (-math.dist(start, point), point)):
                other = pending - {point}
                footprint = self.actual
                for station in other:
                    footprint = footprint.combined(self.footprint(station))
                if self.completes(surveyed | other, footprint):
                    pending = other
        return tuple(point for point in anchors if point in pending)

    def replacement(self, surveyed: set[Point], required: tuple[Point, ...],
                    candidates: tuple[Point, ...], start: Point, contacts: list[Point]) -> tuple[Point, ...] | None:
        """Find a second certified network using a stop that fits the route."""
        if len(surveyed) < 2 or not required or not candidates:
            return None
        known = surveyed | set(required)

        def access(point: Point) -> float:
            return min(math.dist(point, other) for other in [start, *contacts])

        proposed = sorted(
            (access(old) - access(new), old, new)
            for old in required
            for new in candidates
            if new not in known and math.dist(old, new) <= 600 and access(new) + 15. < access(old)
        )
        planned: dict[Point, Footprint] = {}
        for _, old, new in reversed(proposed):
            if old not in planned:
                base = self.actual
                for point in required:
                    if point != old:
                        base = base.combined(self.footprint(point))
                planned[old] = base
            updated = planned[old].combined(self.footprint(new))
            stations = (known - {old}) | {new}
            if self.completes(stations, updated):
                return tuple(new if point == old else point for point in required)
        return None


class UnknownCount:
    """Posterior over totals from the count prior and the unobserved mass."""

    def __init__(self, found: int, remaining: float) -> None:
        self.found = found
        self.remaining = max(1e-12, remaining)
        counts = range(max(10, found), MAX_FLATBREADS + 1)
        weights = [math.comb(n, found) * self.remaining**(n - found) for n in counts]
        total = sum(weights)
        self.weights = tuple((n - found, weight / total) for n, weight in zip(counts, weights))
        self.expected = sum(n * p for n, p in self.weights)

    def expected_between(self, before: float, after: float) -> float:
        return self.expected * max(0., before - after) / self.remaining

    def survival(self, remaining: float) -> float:
        cleared = max(0., 1 - remaining / self.remaining)
        return sum(probability * (1 - cleared**count) for count, probability in self.weights)
