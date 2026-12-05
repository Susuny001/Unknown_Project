"""Certified worst-time optical policies over a continuous candidate polygon."""

from __future__ import annotations

import heapq
import math
from collections.abc import Sequence
from dataclasses import dataclass
from functools import lru_cache
from itertools import combinations

from flatbread_q3_global import Box
from flatbread_q4_local import optical_cover_witnesses, optical_finish
from flatbread_route import distance_floor_units
from flatbread_simulator import IDENTIFY_RADIUS, SPEED, Point

MARGIN_M = 1e-6
DISTANCE_UNITS = 1_000_000_000
UNITS_PER_SECOND = round(DISTANCE_UNITS * SPEED)


@dataclass(frozen=True)
class ContactPolicy:
    sites: tuple[Point, ...]
    lower_seconds: float
    upper_seconds: float
    optimal_order_proved: bool


@dataclass(frozen=True)
class ContactThrough:
    point: Point
    lower_seconds: float
    upper_seconds: float


@dataclass(frozen=True)
class _ContactBounds:
    point: Point
    lower: int
    upper: int

    def seconds(self) -> ContactThrough:
        return ContactThrough(self.point, math.nextafter(self.lower / UNITS_PER_SECOND, -math.inf),
                              math.nextafter(self.upper / UNITS_PER_SECOND, math.inf))


def contact_through(start: Point, onward: Point, polygon: Sequence[Point], *,
                    tolerance_seconds: float = .01, node_limit: int = 1600) -> ContactThrough | None:
    """Jointly bound a guaranteed identification, pickup, and trip to the next point."""
    vertices = tuple(dict.fromkeys(polygon))
    floors = tuple(distance_floor_units(vertex, onward, DISTANCE_UNITS) for vertex in vertices)
    tails = tuple((low, low + (vertex != onward)) for vertex, low in zip(vertices, floors))
    result = _contact_with_tail(start, vertices, tails, tolerance_seconds, node_limit)
    return None if result is None else result.seconds()


def contact_pair_orders(start: Point, first: Sequence[Point], second: Sequence[Point], *,
                        tolerance_seconds: float = .01, node_limit: int = 1600
                        ) -> tuple[ContactThrough | None, ContactThrough | None]:
    """Bound both visit orders for two independent polygons, each with one guaranteed identification."""
    a, b = tuple(dict.fromkeys(first)), tuple(dict.fromkeys(second))

    def collect_in_order(current: tuple[Point, ...], after: tuple[Point, ...]) -> ContactThrough | None:
        tails = []
        for vertex in current:
            second_pickup = _contact_with_tail(vertex, after, ((0, 0),) * len(after),
                                               tolerance_seconds / 2, node_limit)
            if second_pickup is None:
                return None
            tails.append((second_pickup.lower, second_pickup.upper))
        result = _contact_with_tail(start, current, tails, tolerance_seconds / 2, node_limit)
        return None if result is None else result.seconds()

    return collect_in_order(a, b), collect_in_order(b, a)


def _contact_with_tail(start: Point, vertices: tuple[Point, ...], tails: Sequence[tuple[int, int]],
                       tolerance_seconds: float, node_limit: int) -> _ContactBounds | None:
    """Bound one guaranteed pickup and a convex continuation sampled at its vertices."""
    if tolerance_seconds <= 0. or node_limit < 0:
        raise ValueError("use a positive tolerance and a nonnegative search budget")
    entry = optical_finish(start, vertices)
    if entry is None:
        return None
    clearance = IDENTIFY_RADIUS - MARGIN_M
    radius_units = round(IDENTIFY_RADIUS * DISTANCE_UNITS)
    lower_tails, upper_tails = zip(*tails)

    def distance(a: Point, b: Point) -> int:
        return distance_floor_units(a, b, DISTANCE_UNITS)

    direct_lower = max(distance(start, vertex) + remaining for vertex, remaining in zip(vertices, lower_tails))

    def cost(point: Point) -> float:
        return math.dist(start, point) + max(math.dist(point, vertex) + remaining / DISTANCE_UNITS
                                             for vertex, remaining in zip(vertices, upper_tails))

    def distance_to_box(point: Point, box: Box) -> int:
        left, right, low, high = box
        x, y = point
        return distance(point, (min(right, max(left, x)), min(high, max(low, y))))

    def add_box(queue: list[tuple[int, Box]], box: Box, parent_bound: int) -> None:
        vertex_bounds = [distance_to_box(vertex, box) for vertex in vertices]
        if max(vertex_bounds) <= radius_units:
            via = max(length + remaining for length, remaining in zip(vertex_bounds, lower_tails))
            heapq.heappush(queue, (max(parent_bound, distance_to_box(start, box) + via), box))

    def fits(point: Point) -> bool:
        return all(math.dist(point, vertex) <= clearance for vertex in vertices)

    best = entry.point
    upper = cost(best)
    initial = (math.nextafter(max(x - IDENTIFY_RADIUS for x, _ in vertices), -math.inf),
               math.nextafter(min(x + IDENTIFY_RADIUS for x, _ in vertices), math.inf),
               math.nextafter(max(y - IDENTIFY_RADIUS for _, y in vertices), -math.inf),
               math.nextafter(min(y + IDENTIFY_RADIUS for _, y in vertices), math.inf))
    queue: list[tuple[int, Box]] = []
    add_box(queue, initial, direct_lower)
    unresolved = math.inf
    tolerance_units = tolerance_seconds * UNITS_PER_SECOND
    for _ in range(node_limit):
        if not queue or queue[0][0] >= upper * DISTANCE_UNITS - tolerance_units:
            break
        bound, box = heapq.heappop(queue)
        left, right, low, high = box
        mid = ((left + right) / 2, (low + high) / 2)
        if cost(mid) < upper:
            candidate = mid
            if not fits(candidate):
                # The allowable optical locations form a convex intersection
                # of disks. Step toward this box without leaving that set.
                a, b = 0., 1.
                for _ in range(24):
                    step = (a + b) / 2
                    candidate = (best[0] + step * (mid[0] - best[0]), best[1] + step * (mid[1] - best[1]))
                    if fits(candidate):
                        a = step
                    else:
                        b = step
                candidate = (best[0] + a * (mid[0] - best[0]), best[1] + a * (mid[1] - best[1]))
            length = cost(candidate)
            if fits(candidate) and length < upper:
                best, upper = candidate, length

        if right - left >= high - low:
            children = ((left, mid[0], low, high), (mid[0], right, low, high))
        else:
            children = ((left, right, low, mid[1]), (left, right, mid[1], high))
        for child in children:
            if child == box:
                unresolved = min(unresolved, bound)
            else:
                add_box(queue, child, bound)

    frontier = queue[0][0] if queue else math.inf
    legs = [distance(best, vertex) for vertex in vertices]
    if max(legs) >= radius_units:
        return None
    upper_units = distance(start, best) + max(length + remaining for length, remaining in zip(legs, upper_tails)) + 2
    lower_units = min(upper_units, frontier, unresolved)
    return _ContactBounds(best, lower_units + 5 * UNITS_PER_SECOND, upper_units + 5 * UNITS_PER_SECOND)


def circle_crossings(a: Point, r: float, b: Point, s: float) -> tuple[Point, ...]:
    dx, dy = b[0] - a[0], b[1] - a[1]
    distance = math.hypot(dx, dy)
    if not distance or not abs(r - s) <= distance <= r + s:
        return ()
    along = (distance**2 + r*r - s*s) / (2 * distance)
    across = math.sqrt(max(0., (r - along) * (r + along)))
    return tuple((a[0] + (along * dx - sign * across * dy) / distance,
                  a[1] + (along * dy + sign * across * dx) / distance) for sign in (-1, 1))


def edge_crossings(a: Point, b: Point, center: Point, radius: float) -> tuple[Point, ...]:
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy)
    if not length:
        return ()
    ux, uy = dx / length, dy / length
    sx, sy = center[0] - a[0], center[1] - a[1]
    along, offset = sx * ux + sy * uy, sx * uy - sy * ux
    if abs(offset) > radius:
        return ()
    half = math.sqrt(max(0., (radius - offset) * (radius + offset)))
    return tuple((a[0] + t * ux, a[1] + t * uy) for t in (along - half, along + half) if 0. <= t <= length)


def arrangement_vertices(polygon: Sequence[Point], edges: Sequence[tuple[Point, Point]],
                         circles: Sequence[tuple[Point, float]]) -> set[Point]:
    events = set(polygon)
    for center, radius in circles:
        for a, b in edges:
            events.update(edge_crossings(a, b, center, radius))
    for (a, r), (b, s) in combinations(circles, 2):
        events.update(circle_crossings(a, r, b, s))
    return events


def inside_convex(point: Point, edges: Sequence[tuple[Point, Point]], orientation: float, tolerance: float) -> bool:
    x, y = point
    return all(orientation * ((b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0])) >= -tolerance
               for a, b in edges)


def certified_contact_policy(start: Point, polygon: Sequence[Point], offered: Sequence[Point],
                             checked: Sequence[Point] = (), *, fixed_order: bool = False) -> ContactPolicy | None:
    """Minimize the maximum time through the bite over a convex polygon and supplied sites.

    Each miss removes its full disk and continues. On a hit, the dog walks
    the actual distance from the identification site to the returned position.
    The upper and lower problems reserve opposite numerical margins at disks.
    """
    sites = tuple(dict.fromkeys(point for point in offered if point not in checked))
    if len(polygon) < 3 or not 1 <= len(sites) <= 9:
        return None
    actual_radius = IDENTIFY_RADIUS
    inner, outer = actual_radius - MARGIN_M, actual_radius + MARGIN_M
    stations = (*sites, *dict.fromkeys(checked))
    edges = tuple(zip(polygon, (*polygon[1:], polygon[0])))
    area2 = sum(a[0] * b[1] - a[1] * b[0] for a, b in edges)
    if not area2:
        return None
    orientation = math.copysign(1., area2)
    vertices = set(polygon)

    def in_polygon(point: Point, *, relaxed: bool) -> bool:
        if point in vertices:
            return True
        return inside_convex(point, edges, orientation, 1e-8 if relaxed else 0.)

    circles = [(site, radius) for site in stations for radius in (inner, outer)]
    events = arrangement_vertices(polygon, edges, circles)

    hits: list[tuple[dict[int, float], dict[int, float]]] = []
    for site in sites:
        # On a circle arc, a distance extremum is the antipodal point
        # from the focus or an endpoint of the arc. On an edge, use endpoints.
        critical = set(events)
        for center, radius in circles:
            dx, dy = center[0] - site[0], center[1] - site[1]
            distance = math.hypot(dx, dy)
            if distance:
                critical.add((center[0] + dx * radius / distance, center[1] + dy * radius / distance))
            else:
                critical.update((center[0] + sign * radius, center[1]) for sign in (-1, 1))
        bounds: tuple[dict[int, float], dict[int, float]] = ({}, {})
        for index, (hit_radius, miss_radius) in enumerate(((inner, outer), (outer, inner))):
            for point in critical:
                distance = math.dist(point, site)
                if distance > hit_radius + 1e-9 or not in_polygon(point, relaxed=bool(index)):
                    continue
                if any(math.dist(point, old) < miss_radius - 1e-9 for old in checked):
                    continue
                blocked = sum(1 << which for which, previous in enumerate(sites)
                              if math.dist(point, previous) < miss_radius - 1e-9)
                bounds[index][blocked] = max(bounds[index].get(blocked, 0.), distance)
        hits.append(bounds)

    witnesses = optical_cover_witnesses(polygon, stations)
    coverage = []
    for radius in (outer, inner):
        coverage.append(tuple(sum(1 << index for index, site in enumerate(sites)
                                  if math.dist(point, site) <= radius)
                              for point in witnesses if all(math.dist(point, old) > radius for old in checked)))
    scale = 1_000_000_000
    legs = [[distance_floor_units(a, b, scale) for b in sites] for a in (*sites, start)]

    @lru_cache(maxsize=None)
    def solve(mask: int, previous: int, upper: int) -> tuple[tuple[float, tuple[int, ...]], ...]:
        if all(requirement & mask for requirement in coverage[upper]):
            return ((0., ()),)
        choices = []
        for i, outcomes in enumerate(hits):
            bit = 1 << i
            if mask & bit or (fixed_order and i != mask.bit_count()):
                continue
            success = max((distance / SPEED + 2. for blocked, distance in outcomes[upper].items()
                           if not blocked & mask), default=0.)
            # A negative continues from the identification station. Two best
            # suffixes suffice to also bound the best different full ordering.
            for remaining, order in solve(mask | bit, i, upper):
                move_units = legs[previous][i] + (upper if previous != i else 0)
                duration = move_units / (scale * SPEED) + 3. + max(success, remaining)
                choices.append((duration, (i, *order)))
        return tuple(sorted(choices)[:2])

    lower, upper = (solve(0, len(sites), mode) for mode in (0, 1))
    if not lower or not upper:
        return None
    lower_seconds = lower[0][0] - 1e-7
    upper_seconds, order = upper[0]
    upper_seconds += 1e-7
    other = next((duration for duration, route in lower if route != order), math.inf)
    proved = other - 1e-7 >= upper_seconds
    return ContactPolicy(tuple(sites[index] for index in order), lower_seconds, upper_seconds, proved)


def contact_dominates(start: Point, polygon: Sequence[Point], candidate: Sequence[Point],
                      reference: Sequence[Point], checked: Sequence[Point] = ()) -> bool:
    """Prove that the candidate finishes no later for every still possible position."""
    if not candidate or not reference or len(polygon) < 3:
        return False
    edges = tuple(zip(polygon, (*polygon[1:], polygon[0])))
    area2 = sum(a[0] * b[1] - a[1] * b[0] for a, b in edges)
    if not area2:
        return False
    orientation = math.copysign(1., area2)
    inner, outer = IDENTIFY_RADIUS - MARGIN_M, IDENTIFY_RADIUS + MARGIN_M
    for route in (candidate, reference):
        tested = tuple(dict.fromkeys((*route, *checked)))
        witnesses = optical_cover_witnesses(polygon, tested)
        if any(all(math.dist(point, test) > inner for test in tested) for point in witnesses):
            return False
    centers = tuple(dict.fromkeys((*candidate, *reference, *checked)))
    circles = [(center, radius) for center in centers for radius in (inner, outer)]
    events = arrangement_vertices(polygon, edges, circles)
    for (x, y), radius in circles:
        events.update(((x - radius, y), (x + radius, y)))
    valid = [point for point in events if inside_convex(point, edges, orientation, 1e-8)
             and all(math.dist(point, old) >= inner - 1e-9 for old in checked)]

    def prefixes(route: Sequence[Point]) -> list[float]:
        costs = []
        time, previous = 0., start
        for site in route:
            time += math.dist(previous, site) / SPEED + 3.
            costs.append(time)
            previous = site
        return costs

    candidate_times, reference_times = prefixes(candidate), prefixes(reference)
    for i, a in enumerate(candidate):
        for j, b in enumerate(reference):
            upper_difference = candidate_times[i] - reference_times[j] + math.dist(a, b) / SPEED
            if upper_difference <= 1e-7 or math.dist(a, b) > 2 * outer:
                continue
            previous = (*candidate[:i], *reference[:j])
            if a in previous or b in previous:
                continue
            if any(math.dist(point, a) <= outer + 1e-9 and math.dist(point, b) <= outer + 1e-9
                   and all(math.dist(point, old) >= inner - 1e-9 for old in previous) for point in valid):
                return False
    return True
