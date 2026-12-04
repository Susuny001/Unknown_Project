"""Certified local collection from observation-derived position bounds."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from itertools import combinations

from flatbread_simulator import IDENTIFY_RADIUS, SPEED, Point


@dataclass(frozen=True)
class OpticalFinish:
    point: Point
    max_target_distance_m: float
    worst_seconds: float


def optical_finish(start: Point, polygon: Sequence[Point], *, clearance_m: float = IDENTIFY_RADIUS - 1e-6
                   ) -> OpticalFinish | None:
    """Minimize worst-case move, one guaranteed identification, and pickup time."""
    if not 0 < clearance_m < IDENTIFY_RADIUS:
        raise ValueError("clearance must be strictly inside the identification radius")
    vertices = tuple(dict.fromkeys(polygon))
    if not vertices:
        return None

    def maximum_distance(point: Point) -> float:
        return max(math.dist(point, vertex) for vertex in vertices)

    def result(point: Point, radius: float) -> OpticalFinish:
        return OpticalFinish(point, radius, (math.dist(start, point) + radius) / SPEED + 5.)

    at_start = maximum_distance(start)
    if at_start <= clearance_m:
        return result(start, at_start)

    # The projection onto an intersection of disks is on one circular arc
    # or at a meeting point of two arcs. Enumerate both possibilities.
    projections = []
    for x, y in vertices:
        dx, dy = start[0] - x, start[1] - y
        distance = math.hypot(dx, dy)
        if distance:
            scale = clearance_m / distance
            projections.append((x + scale * dx, y + scale * dy))
    for first, second in combinations(vertices, 2):
        dx, dy = second[0] - first[0], second[1] - first[1]
        distance = math.hypot(dx, dy)
        if distance > 2 * clearance_m:
            return None
        reach = math.sqrt(max(0., (clearance_m - distance / 2) * (clearance_m + distance / 2))) / distance
        midpoint = ((first[0] + second[0]) / 2, (first[1] + second[1]) / 2)
        projections.extend((midpoint[0] - sign * dy * reach, midpoint[1] + sign * dx * reach)
                           for sign in (-1, 1))

    for point in sorted(projections, key=lambda point: math.dist(start, point)):
        radius = maximum_distance(point)
        if radius <= clearance_m + 1e-9 and radius <= IDENTIFY_RADIUS:
            return result(point, radius)
    return None
