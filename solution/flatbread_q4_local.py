"""Certified local collection from observation-derived position bounds."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from itertools import combinations

from flatbread_simulator import IDENTIFY_RADIUS, MIN_RECEPTION, SPEED, STRONG_RADIUS, Point


@dataclass(frozen=True)
class OpticalFinish:
    point: Point
    max_target_distance_m: float
    worst_seconds: float


@dataclass(frozen=True)
class BearingFinish:
    sites: tuple[Point, ...]
    worst_seconds: float
    radius_m: float
    negative_cut: tuple[Point, float] | None = None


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


def bearing_gap_interval(width: float, depth: float, allowed_height: float,
                         bearing_error: float) -> tuple[float, float] | None:
    """Exact offsets that bound the depth left by any positive reading of a rectangle."""
    if allowed_height >= 2 * depth:
        return 0., math.inf
    tangent = math.tan(2 * bearing_error)
    if allowed_height < depth:
        linear = allowed_height - tangent * width
        constant = (depth - allowed_height) * (width + depth * tangent)
        discriminant = linear**2 - 4 * tangent * constant
        if linear <= 0. or discriminant < 0.:
            return None
        root_sum = linear + math.sqrt(discriminant)
        return 2 * constant / root_sum, root_sum / (2 * tangent)
    discriminant = allowed_height**2 + 4 * tangent**2 * depth * (allowed_height - depth)
    upper = (allowed_height + math.sqrt(discriminant)) / (2 * tangent) - width
    return (0., upper) if upper >= 0. else None


def horizontal_slice(points: Sequence[Point], height: float) -> tuple[float, float] | None:
    """Intersect the convex hull of the points with a horizontal line."""
    crosses = [x for x, y in points if y == height]
    for (x1, y1), (x2, y2) in combinations(points, 2):
        if min(y1, y2) < height < max(y1, y2):
            crosses.append(x1 + (x2 - x1) * ((height - y1) / (y2 - y1)))
    return (min(crosses), max(crosses)) if crosses else None


def plan_bearing_finish(start: Point, polygon: Sequence[Point], positives: Sequence[Point], axis: Point,
                        radius_m: float, *, bearing_error: float = math.radians(1),
                        switch_needed: bool = False) -> BearingFinish | None:
    """Find the cheapest certified one- or two-probe plan on a fixed central transect."""
    if not polygon or not positives:
        return None
    if radius_m <= STRONG_RADIUS or not 0. < bearing_error < math.pi / 4:
        raise ValueError("the requested disk must fit a strong reading and use a valid bearing error")
    length = math.hypot(*axis)
    if length == 0.:
        raise ValueError("the transect must have a direction")
    dx, dy = axis[0] / length, axis[1] / length

    def frame(point: Point) -> Point:
        x, y = point
        return dy * x - dx * y, dx * x + dy * y

    def world(x: float, y: float) -> Point:
        return dy * x + dx * y, -dx * x + dy * y

    vertices = tuple(map(frame, polygon))
    known = tuple(map(frame, positives))
    x_start, _ = frame(start)
    left, right = min(p[0] for p in vertices), max(p[0] for p in vertices)
    near, far = min(p[1] for p in vertices), max(p[1] for p in vertices)
    width, depth = right - left, (far - near) / 2
    height = near + depth
    # Leave room for both the beacon geometry and clipping roundoff. The
    # returned radius is the unrounded radius requested by the caller.
    margin = 1e-5
    diameter = 2 * (radius_m - margin)
    if width >= diameter:
        return None
    allowed_height = math.sqrt((diameter - width) * (diameter + width))
    gaps = bearing_gap_interval(width, depth, allowed_height, bearing_error + 1e-10)
    if gaps is None:
        return None
    low_gap, high_gap = max(gaps[0] + margin, margin), gaps[1] - margin
    if low_gap > high_gap:
        return None

    reception = MIN_RECEPTION - margin
    if depth >= reception:
        return None
    reaches = [(x, math.sqrt((reception - abs(y - height)) * (reception + abs(y - height))))
               for x, y in vertices]
    # Both sides of the transect must be within guaranteed reception range
    # of every candidate, independently of that candidate's direction.
    range_left = max(x - reach for x, reach in reaches)
    range_right = min(x + reach for x, reach in reaches)
    left_limits = max(range_left, left - high_gap), min(range_right, left - low_gap)
    right_limits = max(range_left, right + low_gap), min(range_right, right + high_gap)

    def plan(points: tuple[Point, ...], cut: tuple[Point, float] | None = None) -> BearingFinish:
        route = (start, *points)
        travel = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
        return BearingFinish(points, travel / SPEED + 5. * len(points) + switch_needed, radius_m, cut)

    plans = []
    # A position in every conv(known + {vertex}) is in the positive cone
    # from every target in the whole polygon, as proved in the design note.
    slices = [horizontal_slice((*known, vertex), height) for vertex in vertices]
    if all(section is not None for section in slices):
        guaranteed_left = max(section[0] for section in slices)
        guaranteed_right = min(section[1] for section in slices)
        for low, high in (left_limits, right_limits):
            a, b = max(low, guaranteed_left), min(high, guaranteed_right)
            if a <= b:
                plans.append(plan((world(min(max(x_start, a), b), height),)))

    section = horizontal_slice(vertices, height)
    if section is not None and depth + margin <= allowed_height:
        for x, y in known:
            if abs(y - height) <= margin:
                continue
            sign = 1. if y < height else -1.
            crossings = [*section, *(x + (u - x) * ((height - y) / (v - y))
                                     for u, v in vertices if sign * (v - height) > 0.)]
            a = min(left_limits[1], min(crossings) - margin)
            b = max(right_limits[0], max(crossings) + margin)
            if a < left_limits[0] or b > right_limits[1]:
                continue
            points = tuple(sorted((world(a, height), world(b, height)), key=lambda p: math.dist(start, p)))
            plans.append(plan(points, ((sign * dx, sign * dy), sign * height)))
    return min(plans, key=lambda option: option.worst_seconds, default=None)


def smallest_bearing_disk(start: Point, polygon: Sequence[Point], positives: Sequence[Point], axis: Point,
                          radius_limit_m: float, budget_seconds: float, *,
                          switch_needed: bool = False) -> BearingFinish | None:
    """Find the smallest certified disk under a time budget to within a centimetre."""
    lower = IDENTIFY_RADIUS - 1e-4
    if radius_limit_m < lower:
        return None

    def affordable(radius: float) -> BearingFinish | None:
        option = plan_bearing_finish(start, polygon, positives, axis, radius, switch_needed=switch_needed)
        if option is not None and option.worst_seconds <= budget_seconds:
            return option
        return None

    terminal = affordable(lower)
    if terminal is not None:
        return terminal
    best = affordable(radius_limit_m)
    if best is None:
        return None
    while best.radius_m - lower > .01:
        middle = (lower + best.radius_m) / 2
        option = affordable(middle)
        if option is None:
            lower = middle
        else:
            best = option
    return best
