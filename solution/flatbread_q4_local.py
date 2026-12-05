"""Certified local collection from observation-derived position bounds."""

from __future__ import annotations

import heapq
import math
from collections.abc import Sequence
from dataclasses import dataclass
from functools import lru_cache
from itertools import combinations

from flatbread_simulator import IDENTIFY_RADIUS, MAX_RECEPTION, MIN_RECEPTION, SPEED, STRONG_RADIUS, Point
from question2_certify import clip


@dataclass(frozen=True)
class OpticalFinish:
    point: Point
    max_target_distance_m: float
    worst_seconds: float
    polygon: tuple[Point, ...]


@dataclass(frozen=True)
class BearingFinish:
    sites: tuple[Point, ...]
    worst_seconds: float
    radius_m: float
    negative_cut: tuple[Point, float] | None = None


@dataclass(frozen=True)
class TransectBound:
    plan: BearingFinish
    lower_seconds: float


@dataclass(frozen=True)
class OpticalTour:
    sites: tuple[Point, ...]
    worst_seconds: float
    expected_seconds: float | None = None


def convex_hull(points: set[Point]) -> list[Point]:
    """Return the counterclockwise vertices of a convex enclosure."""
    ordered = sorted(points)
    if len(ordered) <= 2:
        return ordered

    def chain(points: Sequence[Point]) -> list[Point]:
        hull: list[Point] = []
        for x, y in points:
            while len(hull) >= 2:
                a, b = hull[-2:]
                if (b[0] - a[0]) * (y - a[1]) > (b[1] - a[1]) * (x - a[0]):
                    break
                hull.pop()
            hull.append((x, y))
        return hull

    return chain(ordered)[:-1] + chain(ordered[::-1])[:-1]


def narrow_after_miss(polygon: list[Point], site: Point, positive_sites: Sequence[Point]) -> list[Point]:
    """Exclude candidates where two earlier hits imply reception at this missed stop."""
    margin = 1e-5
    for first, second in combinations(dict.fromkeys(positive_sites), 2):
        a = (site[0] - first[0], site[1] - first[1])
        b = (site[0] - second[0], site[1] - second[1])
        signed_area = a[0] * b[1] - a[1] * b[0]
        if abs(signed_area) <= MAX_RECEPTION**2 * 1e-10:
            continue
        if signed_area < 0.:
            a, b = b, a
        a_length, b_length = math.hypot(*a), math.hypot(*b)
        normals = ((a[1] / a_length, -a[0] / a_length), (-b[1] / b_length, b[0] / b_length))
        cuts = [(nx, ny, site[0] * nx + site[1] * ny - margin) for nx, ny in normals]
        if not any(all(nx * x + ny * y < cutoff for nx, ny, cutoff in cuts) for x, y in polygon):
            continue
        kept = {point for nx, ny, cutoff in cuts for point in clip(polygon, nx, ny, cutoff)}
        enclosed = convex_hull(kept)
        if len(enclosed) >= 3:
            polygon = enclosed
    return polygon


def narrow_after_miss_pair(polygon: list[Point], positive_sites: Sequence[Point],
                           negative_sites: Sequence[Point]) -> list[Point]:
    """Remove the shadow of two in-range misses as seen from an earlier hit."""
    if not polygon or not positive_sites or len(negative_sites) < 2:
        return polygon
    margin = 1e-5
    hits = tuple(dict.fromkeys(positive_sites))

    def in_range(site: Point) -> bool:
        if all(math.dist(site, vertex) < MIN_RECEPTION - margin for vertex in polygon):
            return True
        # An observed hit also proves the radius extends at least that far.
        # The half-plane nearer to the missed point is convex, so it suffices
        # to compare distances at the vertices of the candidate polygon.
        return any(all(math.dist(site, vertex) + margin < math.dist(hit, vertex) for vertex in polygon)
                   for hit in hits)

    misses = tuple(site for site in dict.fromkeys(negative_sites) if in_range(site))
    for hit in hits:
        for first, second in combinations(misses, 2):
            a = (first[0] - hit[0], first[1] - hit[1])
            b = (second[0] - hit[0], second[1] - hit[1])
            side = a[0] * b[1] - a[1] * b[0]
            if abs(side) < margin:
                continue
            if side < 0.:
                a, b = b, a
                first, second = second, first
            edge = (first[0] - second[0], first[1] - second[1])
            # Keep the union of the three shadow exteriors. Strictly inside
            # the shadow, the segment from the hit to the bread crosses the
            # segment between the misses. Their half-plane signs forbid it.
            cuts = []
            for (dx, dy), (x, y) in ((a, hit), ((-b[0], -b[1]), hit), (edge, first)):
                norm = math.hypot(dx, dy)
                nx, ny = dy / norm, -dx / norm
                cuts.append((nx, ny, nx * x + ny * y - margin))
            if not any(all(nx * x + ny * y < cutoff for nx, ny, cutoff in cuts) for x, y in polygon):
                continue
            kept = {point for nx, ny, cutoff in cuts for point in clip(polygon, nx, ny, cutoff)}
            enclosed = convex_hull(kept)
            if len(enclosed) >= 3:
                polygon = enclosed
    return polygon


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
        return OpticalFinish(point, radius, (math.dist(start, point) + radius) / SPEED + 5., vertices)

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


def optical_cover_witnesses(polygon: Sequence[Point], stations: tuple[Point, ...]) -> set[Point]:
    """Include the farthest-nearest witness for every subset of these stations."""
    witnesses = set(polygon)
    edges = list(zip(polygon, (*polygon[1:], polygon[0])))
    left, right = min(point[0] for point in polygon), max(point[0] for point in polygon)
    bottom, top = min(point[1] for point in polygon), max(point[1] for point in polygon)
    for a, b in combinations(stations, 2):
        nx, ny = b[0] - a[0], b[1] - a[1]
        middle = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
        for first, last in edges:
            vx, vy = last[0] - first[0], last[1] - first[1]
            denominator = nx * vx + ny * vy
            if denominator:
                t = ((middle[0] - first[0]) * nx + (middle[1] - first[1]) * ny) / denominator
                if 0. <= t <= 1.:
                    witnesses.add((first[0] + t * vx, first[1] + t * vy))

    for a, b, c in combinations(stations, 3):
        ux, uy = b[0] - a[0], b[1] - a[1]
        vx, vy = c[0] - a[0], c[1] - a[1]
        determinant = 2 * (ux * vy - uy * vx)
        if not determinant:
            continue
        u2, v2 = ux**2 + uy**2, vx**2 + vy**2
        x, y = a[0] + (u2 * vy - v2 * uy) / determinant, a[1] + (ux * v2 - vx * u2) / determinant
        if not (left - 1e-8 <= x <= right + 1e-8 and bottom - 1e-8 <= y <= top + 1e-8):
            continue
        sides = [(last[0] - first[0]) * (y - first[1]) - (last[1] - first[1]) * (x - first[0])
                 for first, last in edges]
        if all(side >= -1e-8 for side in sides) or all(side <= 1e-8 for side in sides):
            witnesses.add((x, y))
    return witnesses


def shortest_optical_tour(start: Point, polygon: Sequence[Point], sites: Sequence[Point],
                          already_checked: Sequence[Point] = (), *,
                          posterior: Sequence[tuple[Point, float]] = (),
                          budget_seconds: float = math.inf, visit_limit: int | None = None) -> OpticalTour | None:
    """Optimize an optical tour on fixed sites, optionally trading time bound for expected time."""
    if not polygon or not 1 <= len(sites) <= 9:
        return None
    pending = tuple(dict.fromkeys(point for point in sites if point not in already_checked))
    all_stations = (*pending, *dict.fromkeys(already_checked))
    # Give rounding room when deciding whether a witness is covered. The
    # track's original grid already has a larger safety margin than this.
    clearance = IDENTIFY_RADIUS - 1e-6
    masks = set()
    for point in optical_cover_witnesses(polygon, all_stations):
        if any(math.dist(point, observed) <= clearance for observed in already_checked):
            continue
        mask = sum(1 << index for index, site in enumerate(pending) if math.dist(point, site) <= clearance)
        if not mask:
            return None
        masks.add(mask)
    if not masks:
        return None
    requirements: list[int] = []
    for mask in sorted(masks, key=int.bit_count):
        if not any(existing & mask == existing for existing in requirements):
            requirements.append(mask)

    distances = [[math.dist(a, b) / SPEED for b in pending] for a in (*pending, start)]
    total_weight = sum(weight for _, weight in posterior)
    mass = {}
    after_hit = {}
    if total_weight:
        for point, weight in posterior:
            if weight <= 0.:
                continue
            distances_from_site = [math.dist(point, site) for site in pending]
            mask = sum(1 << index for index, distance in enumerate(distances_from_site) if distance <= IDENTIFY_RADIUS)
            if not mask:
                return None
            normalized = weight / total_weight
            mass[mask] = mass.get(mask, 0.) + normalized
            onward = after_hit.setdefault(mask, [0.] * len(pending))
            for index, distance in enumerate(distances_from_site):
                if mask & (1 << index):
                    onward[index] += normalized * (distance / SPEED + 2.)
    finish_bound = IDENTIFY_RADIUS / SPEED + 2.

    @lru_cache(maxsize=None)
    def visit(visited: int, previous: int) -> tuple[tuple[float, float, tuple[int, ...]], ...]:
        remaining = [mask for mask in requirements if not mask & visited]
        if not remaining:
            return ((0., 0., ()),)
        if visit_limit is not None and visited.bit_count() >= visit_limit:
            return ()
        probability_masks = [mask for mask in mass if not mask & visited]
        left_weight = sum(mass[mask] for mask in probability_masks)
        useful = 0
        for mask in (*remaining, *probability_masks):
            useful |= mask
        frontier = []
        for index in range(len(pending)):
            bit = 1 << index
            if not useful & bit:
                continue
            duration = distances[previous][index] + 3.
            found_cost = sum(after_hit[mask][index] for mask in probability_masks if mask & bit)
            expected = left_weight * duration + found_cost
            for rest_bound, rest_expected, order in visit(visited | bit, index):
                bound = duration + rest_bound
                if bound + finish_bound <= budget_seconds:
                    frontier.append((bound, expected + rest_expected, (index, *order)))
        # A route dominated in both criteria remains dominated after any
        # common prefix. Keeping only the frontier preserves the optimum.
        result = []
        best_expected = math.inf
        for label in sorted(frontier):
            if label[1] < best_expected:
                result.append(label)
                best_expected = label[1]
        return tuple(result)

    solutions = visit(0, len(pending))
    if not solutions:
        return None
    seconds, expected, order = min(solutions, key=lambda value: (value[1], value[0]))
    return OpticalTour(tuple(pending[index] for index in order), seconds + finish_bound,
                       expected if total_weight else None)


def strip_optical_tour(start: Point, polygon: Sequence[Point], axis: Point,
                       already_checked: Sequence[Point] = ()) -> OpticalTour | None:
    """Optimize continuous optical placements along the centerline of a narrow strip."""
    if not polygon:
        return None
    length = math.hypot(*axis)
    if not length:
        return None
    dx, dy = axis[0] / length, axis[1] / length

    def frame(point: Point) -> Point:
        x, y = point
        return dy * x - dx * y, dx * x + dy * y

    points = tuple(map(frame, polygon))
    left, right = min(p[0] for p in points), max(p[0] for p in points)
    low, high = min(p[1] for p in points), max(p[1] for p in points)
    midpoint, width = (left + right) / 2, right - left
    clearance = IDENTIFY_RADIUS - 1e-4
    if width >= 2 * clearance:
        return None
    reach = math.sqrt((clearance - width / 2) * (clearance + width / 2))
    if reach <= 1e-6:
        return None

    scanned = []
    for x, y in map(frame, already_checked):
        offset = max(abs(x - left), abs(x - right))
        if offset < clearance:
            span = math.sqrt((clearance - offset) * (clearance + offset))
            scanned.append((y - span, y + span))
    remaining = []
    edge = low
    for a, b in sorted((*scanned, (high, high))):
        if a > edge and high > edge:
            remaining.append((edge, min(a, high)))
        edge = max(edge, b)
    if not remaining:
        return None

    front = remaining[0][0] + reach
    back = remaining[-1][1] - reach
    _, start_y = frame(start)
    if front >= back:
        centers = (min(max(start_y, back), front),)
    else:
        centers = [front]
        covered_to = front + reach
        for a, b in remaining:
            while max(a, covered_to) < min(b, back - reach) - 1e-9:
                center = min(back, max(a, covered_to) + reach)
                centers.append(center)
                covered_to = center + reach
                if len(centers) >= 9:
                    return None
        centers.append(back)
    if abs(start_y - centers[-1]) < abs(start_y - centers[0]):
        centers = centers[::-1]
    stations = tuple((dy * midpoint + dx * y, -dx * midpoint + dy * y) for y in centers)
    distance = math.dist(start, stations[0]) + abs(centers[-1] - centers[0])
    return OpticalTour(stations, distance / SPEED + 3. * len(stations) + IDENTIFY_RADIUS / SPEED + 2.)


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
                        switch_needed: bool = False, transect_m: float | None = None) -> BearingFinish | None:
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
    height = (near + far) / 2 if transect_m is None else transect_m
    if not near <= height <= far:
        return None
    width, depth = right - left, max(height - near, far - height)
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
    if section is not None:
        for x, y in known:
            if abs(y - height) <= margin:
                continue
            sign = 1. if y < height else -1.
            retained_depth = height - near if sign > 0. else far - height
            if retained_depth + margin > allowed_height:
                continue
            crossings = [*section, *(x + (u - x) * ((height - y) / (v - y))
                                     for u, v in vertices if sign * (v - height) > 0.)]
            a = min(left_limits[1], min(crossings) - margin)
            b = max(right_limits[0], max(crossings) + margin)
            if a < left_limits[0] or b > right_limits[1]:
                continue
            points = tuple(sorted((world(a, height), world(b, height)), key=lambda p: math.dist(start, p)))
            plans.append(plan(points, ((sign * dx, sign * dy), sign * height)))
    return min(plans, key=lambda option: option.worst_seconds, default=None)


def optimize_bearing_transect(start: Point, polygon: Sequence[Point], positives: Sequence[Point], axis: Point,
                              radius_m: float, *, bearing_error: float = math.radians(1),
                              switch_needed: bool = False, tolerance_s: float = .05,
                              node_limit: int = 300) -> TransectBound | None:
    """Bound the fastest certified plan over all cuts perpendicular to the given axis."""
    if not polygon or not positives:
        return None
    axis_length = math.hypot(*axis)
    if axis_length == 0. or radius_m <= STRONG_RADIUS or tolerance_s <= 0.:
        raise ValueError("provide a direction, a radius above the strong range, and a positive tolerance")
    dx, dy = axis[0] / axis_length, axis[1] / axis_length

    def rotated(point: Point) -> Point:
        x, y = point
        return dy * x - dx * y, dx * x + dy * y

    vertices, known = tuple(map(rotated, polygon)), tuple(map(rotated, positives))
    start_x, start_y = rotated(start)
    left, right = min(p[0] for p in vertices), max(p[0] for p in vertices)
    near, far = min(p[1] for p in vertices), max(p[1] for p in vertices)
    midpoint = (near + far) / 2
    width = right - left
    if width >= 2 * radius_m:
        return None
    allowed_height = math.sqrt((2 * radius_m - width) * (2 * radius_m + width))

    def lateral_bands(lo: float, hi: float) -> tuple[tuple[float, float], ...]:
        depth = max(far - hi, lo - near, (far - near) / 2)
        gaps = bearing_gap_interval(width, depth, allowed_height, bearing_error)
        if gaps is None:
            return ()
        low_gap, high_gap = gaps
        reception = MIN_RECEPTION
        reaches = []
        for x, y in vertices:
            distance = max(lo - y, y - hi, 0.)
            if distance > reception:
                return ()
            reaches.append((x, math.sqrt((reception - distance) * (reception + distance))))
        lo_x = max(x - reach for x, reach in reaches)
        hi_x = min(x + reach for x, reach in reaches)
        return ((max(lo_x, left - high_gap), min(hi_x, left - low_gap)),
                (max(lo_x, right + low_gap), min(hi_x, right + high_gap)))

    def distance_to_band(a: float, b: float, lo: float, hi: float) -> float:
        return math.hypot(max(a - start_x, start_x - b, 0.), max(lo - start_y, start_y - hi, 0.))

    def lower_cost(lo: float, hi: float) -> float:
        nearby = lateral_bands(lo, hi)
        if not nearby:
            return math.inf
        lower = math.inf
        # Bound the common slice of all observation cones over this height band.
        cone_slices = []
        for vertex in vertices:
            hull_points = (*known, vertex)
            bounds = [x for x, y in hull_points if lo <= y <= hi]
            for y in (lo, hi):
                section = horizontal_slice(hull_points, y)
                if section is not None:
                    bounds.extend(section)
            if not bounds:
                break
            cone_slices.append((min(bounds), max(bounds)))
        else:
            for a, b in nearby:
                a = max(a, max(section[0] for section in cone_slices))
                b = min(b, min(section[1] for section in cone_slices))
                if a <= b:
                    lower = min(lower, 5. + distance_to_band(a, b, lo, hi) / SPEED)

        for q_x, q_y in known:
            for sign in (-1, 1):
                a, b = ((max(lo, q_y), min(hi, near + allowed_height)) if sign > 0 else
                        (max(lo, far - allowed_height), min(hi, q_y)))
                if a > b:
                    continue
                bands = lateral_bands(a, b)
                if not bands:
                    continue
                (left_a, left_b), (right_a, right_b) = bands
                crossing_bands = []
                for x, y in vertices:
                    if sign * (y - (b if sign > 0 else a)) < 0. or q_y == y:
                        continue
                    endpoints = [q_x + (x - q_x) * ((h - q_y) / (y - q_y)) for h in (a, b)]
                    crossing_bands.append((min(endpoints), max(endpoints)))
                for (x1, y1), (x2, y2) in combinations(vertices, 2):
                    if y1 == y2 or not min(y1, y2) <= a <= b <= max(y1, y2):
                        continue
                    endpoints = [x1 + (x2 - x1) * ((h - y1) / (y2 - y1)) for h in (a, b)]
                    crossing_bands.append((min(endpoints), max(endpoints)))
                if crossing_bands:
                    left_b = min(left_b, min(interval[1] for interval in crossing_bands))
                    right_a = max(right_a, max(interval[0] for interval in crossing_bands))
                if left_a > left_b or right_a > right_b:
                    continue
                # For either visit order, moving the endpoints inward
                # cannot raise approach-plus-crossing distance. This sums
                # both terms at the same relaxed endpoints.
                approach = min(distance_to_band(left_b, left_b, a, b), distance_to_band(right_a, right_a, a, b))
                lower = min(lower, 10. + (approach + right_a - left_b) / SPEED)
        return lower + switch_needed - 1e-7

    best = None

    def try_height(height: float) -> None:
        nonlocal best
        option = plan_bearing_finish(start, polygon, positives, axis, radius_m, bearing_error=bearing_error,
                                     switch_needed=switch_needed, transect_m=height)
        if option is not None and (best is None or option.worst_seconds < best.worst_seconds):
            best = option

    for height in (near, midpoint, far):
        try_height(height)
    queue = [(lower_cost(near, far), near, far)]
    unresolved = math.inf
    for _ in range(node_limit):
        if not queue or (best is not None and queue[0][0] >= best.worst_seconds - tolerance_s):
            break
        cost, lo, hi = heapq.heappop(queue)
        if math.isinf(cost):
            break
        middle = (lo + hi) / 2
        if middle == lo or middle == hi:
            unresolved = min(unresolved, cost)
            continue
        try_height(middle)
        for a, b in ((lo, middle), (middle, hi)):
            estimate = lower_cost(a, b)
            if math.isfinite(estimate):
                heapq.heappush(queue, (estimate, a, b))
    if best is None:
        return None
    frontier = queue[0][0] if queue else math.inf
    return TransectBound(best, min(best.worst_seconds, frontier, unresolved))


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
