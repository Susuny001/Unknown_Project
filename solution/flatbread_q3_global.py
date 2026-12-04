"""Global bounds for an open route with one continuously placed survey stop."""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from itertools import combinations, count, permutations

from flatbread_simulator import ARENA_RADIUS, MIN_RECEPTION, Point

EPS = 1e-7
Box = tuple[float, float, float, float]
RouteGaps = dict[tuple[Point, Point | None], tuple[float, tuple[int, ...]]]


@dataclass(frozen=True)
class SurveyRoute:
    station: Point
    order: tuple[int, ...]
    lower_m: float
    upper_m: float
    fixed_only_m: float


def uncovered_arcs(stations: set[Point], radius: float) -> list[tuple[float, float]]:
    """Return the uncovered angular intervals of the arena circumference."""
    arcs = []
    for x, y in stations:
        distance = math.hypot(x, y)
        if abs(ARENA_RADIUS - distance) >= radius:
            continue
        bearing = math.atan2(y, x) % math.tau
        cosine = (ARENA_RADIUS**2 + distance**2 - radius**2) / (2 * ARENA_RADIUS * distance)
        half_width = math.acos(min(1., max(-1., cosine)))
        left, right = bearing - half_width, bearing + half_width
        arcs.append((max(0., left), min(math.tau, right)))
        if left < 0.:
            arcs.append((left + math.tau, math.tau))
        if right > math.tau:
            arcs.append((0., right - math.tau))

    gaps = []
    edge = 0.
    for left, right in [*sorted(arcs), (math.tau, math.tau)]:
        if left > edge:
            gaps.append((edge, left))
        edge = max(edge, right)
    return gaps


def boundary_point(angle: float) -> Point:
    return (ARENA_RADIUS - EPS) * math.cos(angle), (ARENA_RADIUS - EPS) * math.sin(angle)


def uncovered_point(stations: set[Point], radius: float) -> Point | None:
    """Find an uncovered arena point using boundary arcs and Voronoi vertices."""
    if not stations:
        return 0., 0.
    gaps = uncovered_arcs(stations, radius)
    if gaps:
        left, right = gaps[0]
        return boundary_point((left + right) / 2)

    # At an interior maximum of distance to the nearest stop, at least
    # three noncollinear sites tie. Their circumcenter is a candidate.
    for a, b, c in combinations(sorted(stations), 3):
        ux, uy = b[0] - a[0], b[1] - a[1]
        vx, vy = c[0] - a[0], c[1] - a[1]
        determinant = ux * vy - uy * vx
        if determinant == 0.:
            continue
        uu, vv = ux * ux + uy * uy, vx * vx + vy * vy
        point = (a[0] + (uu * vy - vv * uy) / (2 * determinant),
                 a[1] + (ux * vv - vx * uu) / (2 * determinant))
        if math.hypot(*point) <= ARENA_RADIUS and all(math.dist(point, site) > radius for site in stations):
            return point
    return None


def distance_to_box(point: Point, box: Box) -> float:
    left, right, bottom, top = box
    x, y = point
    return math.hypot(max(left - x, 0., x - right), max(bottom - y, 0., y - top))


def route_gaps(start: Point, stops: list[Point], prerequisites: list[int]) -> tuple[RouteGaps, float]:
    """Collapse feasible orders with the same open-route neighbors of the survey."""
    survey = len(stops)
    gaps: RouteGaps = {}
    fixed_only = math.inf
    for order in permutations(range(survey + 1)):
        visited = 0
        for index in order:
            if prerequisites[index] & ~visited:
                break
            visited |= 1 << index
        else:
            gap_index = order.index(survey)
            previous = start if gap_index == 0 else stops[order[gap_index - 1]]
            following = None if gap_index == survey else stops[order[gap_index + 1]]
            chain = [start, *(stops[index] if index != survey else None for index in order)]
            length = sum(math.dist(a, b) for a, b in zip(chain, chain[1:]) if a is not None and b is not None)
            gap = previous, following
            if gap not in gaps or length < gaps[gap][0]:
                gaps[gap] = length, order
            direct = 0. if following is None else math.dist(previous, following)
            fixed_only = min(fixed_only, length + direct)
    return gaps, fixed_only


def plan_one_survey(start: Point, stops: list[Point], prerequisites: list[int], scanned: set[Point],
                    feasible_station: Point, *, tolerance_m: float = 1.,
                    node_limit: int = 3000) -> SurveyRoute | None:
    """Bound the best feasible order and continuous location for one new survey.

    Stop index len(stops) denotes the movable survey. The other stops and
    the action charges are fixed by the planning state.
    """
    if (len(stops) > 6 or len(prerequisites) != len(stops) + 1 or tolerance_m <= 0.
            or prerequisites[-1] or any(mask < 0 or mask >> len(stops) for mask in prerequisites)):
        raise ValueError("provide at most six fixed stops and one prerequisite mask per stop")
    witness = uncovered_point(scanned, MIN_RECEPTION + EPS)
    if witness is None or not all(math.dist(witness, site) > MIN_RECEPTION for site in scanned):
        return None
    # The upper certificate uses slightly smaller reception circles to keep
    # numerical uncertainty away from a coverage decision.
    if uncovered_point(scanned | {feasible_station}, MIN_RECEPTION - 1e-6) is not None:
        return None
    gaps, fixed_only = route_gaps(start, stops, prerequisites)
    if not gaps:
        return None

    def exact_cost(point: Point) -> tuple[float, tuple[int, ...]]:
        return min((base + math.dist(previous, point)
                    + (0. if following is None else math.dist(point, following)), order)
                   for (previous, following), (base, order) in gaps.items())

    def box_cost(box: Box) -> float:
        return min(base + (distance_to_box(previous, box) if following is None else
                           max(math.dist(previous, following),
                               distance_to_box(previous, box) + distance_to_box(following, box)))
                   for (previous, following), (base, _) in gaps.items()) - EPS

    best = feasible_station
    upper, order = exact_cost(best)
    witnesses = [witness]
    for left, right in uncovered_arcs(scanned, MIN_RECEPTION + 2 * EPS):
        for fraction in (1e-6, .25, .75, 1 - 1e-6):
            point = boundary_point(left + (right - left) * fraction)
            if all(math.dist(point, site) > MIN_RECEPTION + EPS for site in scanned):
                witnesses.append(point)
    radius = MIN_RECEPTION + EPS
    region = (max(x - radius for x, _ in witnesses), min(x + radius for x, _ in witnesses),
              max(y - radius for _, y in witnesses), min(y + radius for _, y in witnesses))
    serial = count()
    queue = [(box_cost(region), next(serial), region)]
    removed_lower = math.inf

    def projected_station(outside: Point) -> Point:
        """Improve the incumbent along a segment in the convex feasible set."""
        inside = best
        low, high = 0., 1.
        for _ in range(18):
            ratio = (low + high) / 2
            point = (inside[0] + ratio * (outside[0] - inside[0]),
                     inside[1] + ratio * (outside[1] - inside[1]))
            if uncovered_point(scanned | {point}, MIN_RECEPTION - 1e-6) is None:
                low = ratio
            else:
                high = ratio
        return (inside[0] + low * (outside[0] - inside[0]),
                inside[1] + low * (outside[1] - inside[1]))

    for _ in range(node_limit):
        if not queue or queue[0][0] >= upper - tolerance_m:
            break
        lower, _, box = heapq.heappop(queue)
        if any(distance_to_box(point, box) > radius for point in witnesses):
            continue
        left, right, bottom, top = box
        middle = (left + right) / 2, (bottom + top) / 2
        if exact_cost(middle)[0] < upper:
            hole = uncovered_point(scanned | {middle}, MIN_RECEPTION - 1e-6)
            proposed = middle
            if hole is not None:
                if all(math.dist(hole, site) > radius for site in scanned):
                    witnesses.append(hole)
                proposed = projected_station(middle)
            value, proposed_order = exact_cost(proposed)
            if value < upper:
                best, upper, order = proposed, value, proposed_order

        x, y = middle
        if right - left >= top - bottom:
            children = (left, x, bottom, top), (x, right, bottom, top)
        else:
            children = (left, right, bottom, y), (left, right, y, top)
        for child in children:
            if any(distance_to_box(point, child) > radius for point in witnesses):
                continue
            estimate = max(lower, box_cost(child))
            if estimate < upper - tolerance_m:
                heapq.heappush(queue, (estimate, next(serial), child))
            else:
                removed_lower = min(removed_lower, estimate)

    frontier = queue[0][0] if queue else math.inf
    return SurveyRoute(best, order, min(upper, removed_lower, frontier), upper, fixed_only)
