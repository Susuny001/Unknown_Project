"""Global bounds for an open route with movable survey stops."""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from functools import lru_cache
from itertools import combinations, count, permutations

from flatbread_route import precedence_route
from flatbread_simulator import ARENA_RADIUS, MIN_RECEPTION, SPEED, Point

EPS = 1e-7
Box = tuple[float, float, float, float]
PickedSites = tuple[tuple[int, int], ...]
RouteGaps = dict[tuple[Point, Point | None], tuple[float, PickedSites]]


@dataclass(frozen=True)
class SurveyRoute:
    station: Point
    order: tuple[int, ...]
    lower_m: float
    upper_m: float
    fixed_only_m: float
    choices: tuple[int, ...]


@dataclass(frozen=True)
class StopSite:
    point: Point
    seconds: float = 0.


@dataclass(frozen=True)
class TwoSurveyRoute:
    stations: tuple[Point, Point]
    order: tuple[int, ...]
    lower_m: float
    upper_m: float
    fixed_only_m: float


def plan_fixed_sites(start: Point, tasks: list[list[StopSite]],
                     prerequisites: list[int]) -> tuple[float, tuple[tuple[int, int], ...]] | None:
    """Jointly choose one site per task and the globally cheapest legal order."""
    size = len(tasks)
    if not tasks:
        return 0., ()
    if len(prerequisites) != size or any(mask < 0 or mask >> size for mask in prerequisites):
        raise ValueError("each prerequisite mask must refer to the supplied tasks")
    if any(not sites for sites in tasks):
        return None
    if all(len(sites) == 1 for sites in tasks):
        order = precedence_route(start, [sites[0].point for sites in tasks], prerequisites)
        if order is None:
            return None
        route = [tasks[index][0] for index in order]
        points = [start, *(site.point for site in route)]
        length = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
        return length / SPEED + sum(site.seconds for site in route), tuple((index, 0) for index in order)

    full = (1 << size) - 1
    sites = [site for task in tasks for site in task]
    options = []
    first = 0
    for task in tasks:
        options.append(range(first, first + len(task)))
        first += len(task)
    travel = [[math.dist(point, site.point) / SPEED for site in sites]
              for point in [*(site.point for site in sites), start]]

    @lru_cache(maxsize=None)
    def remaining(visited: int, previous: int) -> tuple[float, tuple[tuple[int, int], ...]]:
        if visited == full:
            return 0., ()
        best = math.inf, ()
        for task, candidates in enumerate(options):
            bit = 1 << task
            if visited & bit or prerequisites[task] & ~visited:
                continue
            for index, site in enumerate(candidates):
                tail, order = remaining(visited | bit, site)
                value = travel[previous][site] + sites[site].seconds + tail
                if value < best[0]:
                    best = value, ((task, index), *order)
        return best

    result = remaining(0, len(sites))
    return result if math.isfinite(result[0]) else None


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


def boundary_witnesses(stations: set[Point]) -> list[Point]:
    witnesses = []
    for left, right in uncovered_arcs(stations, MIN_RECEPTION + 2 * EPS):
        for fraction in (1e-6, .25, .5, .75, 1 - 1e-6):
            point = boundary_point(left + (right - left) * fraction)
            if all(math.dist(point, site) > MIN_RECEPTION + EPS for site in stations):
                witnesses.append(point)
    return witnesses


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


def witness_box(points: list[Point], radius: float) -> Box:
    """An outer box for the common part of equal-radius witness disks."""
    r = radius + 2 * EPS
    cardinal = [(x + dx * r, y + dy * r) for x, y in points for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1))]
    boundary = cardinal
    for a, b in combinations(points, 2):
        distance = math.dist(a, b)
        if not 0. < distance < 2 * r:
            continue
        x, y = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
        reach = math.sqrt(max(0., r*r - distance*distance / 4)) / distance
        dx, dy = (b[1] - a[1]) * reach, (a[0] - b[0]) * reach
        boundary.extend(((x + dx, y + dy), (x - dx, y - dy)))
    feasible = [(x, y) for x, y in boundary if all(math.dist((x, y), point) <= r + EPS for point in points)]
    if feasible:
        return (min(x for x, _ in feasible) - EPS, max(x for x, _ in feasible) + EPS,
                min(y for _, y in feasible) - EPS, max(y for _, y in feasible) + EPS)
    return (max(x - r for x, _ in points), min(x + r for x, _ in points),
            max(y - r for _, y in points), min(y + r for _, y in points))


def route_gaps(start: Point, stops: list[list[Point]], prerequisites: list[int]) -> tuple[RouteGaps, float]:
    """Collapse feasible orders with the same open-route neighbors of the survey."""
    survey = len(stops)
    gaps: RouteGaps = {}
    fixed_only = math.inf

    @lru_cache(maxsize=None)
    def prefix(tasks: tuple[int, ...]) -> tuple[tuple[Point, float, PickedSites], ...]:
        if not tasks:
            return ((start, 0., ()),)
        last = tasks[-1]
        preceding = prefix(tasks[:-1])
        result = []
        for index, point in enumerate(stops[last]):
            distance, order = min((cost + math.dist(previous, point), path) for previous, cost, path in preceding)
            result.append((point, distance, (*order, (last, index))))
        return tuple(result)

    @lru_cache(maxsize=None)
    def suffix(tasks: tuple[int, ...]) -> tuple[tuple[Point | None, float, PickedSites], ...]:
        if not tasks:
            return ((None, 0., ()),)
        first = tasks[0]
        following = suffix(tasks[1:])
        result = []
        for index, point in enumerate(stops[first]):
            distance, order = min(
                (cost + (0. if successor is None else math.dist(point, successor)), path)
                for successor, cost, path in following
            )
            result.append((point, distance, ((first, index), *order)))
        return tuple(result)

    for order in permutations(range(survey + 1)):
        visited = 0
        for index in order:
            if prerequisites[index] & ~visited:
                break
            visited |= 1 << index
        else:
            gap_index = order.index(survey)
            for previous, left_length, left_order in prefix(order[:gap_index]):
                for following, right_length, right_order in suffix(order[gap_index + 1:]):
                    length = left_length + right_length
                    gap = previous, following
                    if gap not in gaps or length < gaps[gap][0]:
                        gaps[gap] = length, (*left_order, (survey, 0), *right_order)
                    direct = 0. if following is None else math.dist(previous, following)
                    fixed_only = min(fixed_only, length + direct)
    return gaps, fixed_only


def plan_one_survey(start: Point, stops: list[Point], prerequisites: list[int], scanned: set[Point],
                    feasible_station: Point, *, tolerance_m: float = 1.,
                    node_limit: int = 3000) -> SurveyRoute | None:
    return plan_one_survey_sites(start, [[point] for point in stops], prerequisites, scanned, feasible_station,
                                 tolerance_m=tolerance_m, node_limit=node_limit)


def plan_one_survey_sites(start: Point, stops: list[list[Point]], prerequisites: list[int], scanned: set[Point],
                          feasible_station: Point, *, tolerance_m: float = 1.,
                          node_limit: int = 3000) -> SurveyRoute | None:
    """Bound the best feasible order and continuous location for one new survey.

    Stop index len(stops) denotes the movable survey. The other stops and
    the action charges are fixed by the planning state.
    """
    if (len(stops) > 6 or len(prerequisites) != len(stops) + 1 or tolerance_m <= 0.
            or prerequisites[-1] or any(mask < 0 or mask >> len(stops) for mask in prerequisites)):
        raise ValueError("provide at most six fixed stops and one prerequisite mask per stop")
    if any(not sites for sites in stops):
        return None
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

    def exact_cost(point: Point) -> tuple[float, PickedSites]:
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
    witnesses = [witness, *boundary_witnesses(scanned)]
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
    indexes, choices = zip(*order)
    return SurveyRoute(best, indexes, min(upper, removed_lower, frontier), upper, fixed_only, choices)


def plan_two_surveys(start: Point, stops: list[Point], prerequisites: list[int], scanned: set[Point],
                     feasible_stations: tuple[Point, Point], *, tolerance_m: float = 1.,
                     node_limit: int = 2500) -> TwoSurveyRoute | None:
    """Bound two movable sweeps when two uncovered points are over 2 km apart."""
    first = len(stops)
    second = first + 1
    if (first > 4 or len(prerequisites) != first or tolerance_m <= 0.
            or any(mask < 0 or mask >> first for mask in prerequisites)):
        raise ValueError("provide at most four fixed stops and their prerequisite masks")
    witnesses = boundary_witnesses(scanned)
    pairs = combinations(witnesses, 2)
    anchors = max(pairs, key=lambda pair: math.dist(*pair), default=None)
    radius = MIN_RECEPTION + EPS
    if anchors is None or math.dist(*anchors) <= 2 * radius:
        return None
    def covers(points: tuple[Point, Point]) -> bool:
        return (all(math.hypot(*point) <= ARENA_RADIUS for point in points)
                and uncovered_point(scanned | set(points), MIN_RECEPTION - 1e-6) is None)

    if not covers(feasible_stations):
        return None
    if math.dist(feasible_stations[0], anchors[0]) > radius:
        feasible_stations = feasible_stations[::-1]

    fixed = [*stops, start]

    def fixed_point(index: int) -> Point:
        return fixed[index]

    portions = {}
    fixed_only = math.inf
    for order in permutations(range(first + 2)):
        visited = 0
        for index in order:
            if index < first and prerequisites[index] & ~visited:
                break
            visited |= 1 << index
        else:
            previous = -1
            movable = []
            segments = []
            base = 0.
            for index in order:
                if index >= first:
                    movable.append(index)
                else:
                    if movable:
                        segments.append((previous, *movable, index))
                        movable.clear()
                    else:
                        base += math.dist(fixed_point(previous), fixed_point(index))
                    previous = index
            if movable:
                segments.append((previous, *movable))
            key = tuple(segments)
            if key not in portions or base < portions[key][0]:
                portions[key] = base, order
            fixed_only = min(fixed_only, base + sum(
                math.dist(fixed_point(segment[0]), fixed_point(segment[-1]))
                for segment in segments if segment[-1] < first
            ))
    if not portions:
        return None

    def route_cost(edge_length) -> tuple[float, tuple[int, ...]]:
        best = math.inf, ()
        for segments, (base, order) in portions.items():
            length = base
            for segment in segments:
                bound = sum(edge_length(a, b) for a, b in zip(segment, segment[1:]))
                if segment[-1] < first:
                    bound = max(bound, math.dist(fixed_point(segment[0]), fixed_point(segment[-1])))
                length += bound
            if length < best[0]:
                best = length, order
        return best

    def exact_cost(points: tuple[Point, Point]) -> tuple[float, tuple[int, ...]]:
        def point(index):
            return fixed_point(index) if index < first else points[index - first]

        return route_cost(lambda a, b: math.dist(point(a), point(b)))

    def box_cost(boxes: tuple[Box, Box]) -> float:
        a, b = boxes
        between = math.hypot(max(a[0] - b[1], b[0] - a[1], 0.), max(a[2] - b[3], b[2] - a[3], 0.))
        distances = {index: [distance_to_box(fixed_point(index), box) for box in boxes]
                     for index in range(-1, first)}

        def edge(u, v):
            if u >= first and v >= first:
                return between
            if u < first:
                return distances[u][v - first]
            return distances[v][u - first]

        return route_cost(edge)[0] - EPS

    def tighten(boxes: tuple[Box, Box]) -> tuple[Box, Box] | None:
        limits = list(boxes)
        for x, y in witnesses:
            allowed = [index for index, box in enumerate(limits) if distance_to_box((x, y), box) <= radius]
            if not allowed:
                return None
            if len(allowed) == 1:
                index = allowed[0]
                left, right, bottom, top = limits[index]
                limits[index] = (max(left, x - radius), min(right, x + radius),
                                 max(bottom, y - radius), min(top, y + radius))
        return limits[0], limits[1]

    first_anchor, second_anchor = anchors
    initial = tighten(tuple(witness_box([anchor, *(point for point in witnesses if math.dist(point, other) > 2 * radius)],
                                        radius)
                            for anchor, other in ((first_anchor, second_anchor), (second_anchor, first_anchor))))
    if initial is None:
        return None
    best = feasible_stations
    upper, order = exact_cost(best)
    # A one-stop search with the other sensor fixed can supply a tighter
    # feasible incumbent for the joint search.
    for index in (0, 1):
        other = best[1 - index]
        single = plan_one_survey(start, [*stops, other], [*prerequisites, 0, 0],
                                 scanned | {other}, best[index], tolerance_m=tolerance_m, node_limit=80)
        if single is not None:
            option = (single.station, other) if index == 0 else (other, single.station)
            length, proposed_order = exact_cost(option)
            if length < upper and covers(option):
                best, upper, order = option, length, proposed_order
    serial = count()
    pending = [(box_cost(initial), next(serial), initial)]
    removed_lower = math.inf
    for _ in range(node_limit):
        if not pending or pending[0][0] >= upper - tolerance_m:
            break
        lower, _, boxes = heapq.heappop(pending)
        boxes = tighten(boxes)
        if boxes is None:
            continue
        a, b = boxes
        midpoint = ((a[0] + a[1]) / 2, (a[2] + a[3]) / 2), ((b[0] + b[1]) / 2, (b[2] + b[3]) / 2)
        trial_cost, trial_order = exact_cost(midpoint)
        if trial_cost < upper:
            hole = uncovered_point(scanned | set(midpoint), MIN_RECEPTION - 1e-6)
            if hole is None and all(math.hypot(*point) <= ARENA_RADIUS for point in midpoint):
                best, upper, order = midpoint, trial_cost, trial_order
            else:
                if (hole is not None and all(math.dist(hole, site) > radius for site in scanned)
                        and all(math.dist(hole, point) > EPS for point in witnesses)):
                    witnesses.append(hole)
                if trial_cost < upper - tolerance_m:
                    # Try improving the incumbent toward this box. Each trial
                    # is checked because the two-sweep feasible set is nonconvex.
                    low, high = 0., 1.
                    initial_best = best
                    for _ in range(12):
                        t = (low + high) / 2
                        candidate = tuple((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
                                          for a, b in zip(initial_best, midpoint))
                        if covers(candidate):
                            low = t
                            value, path = exact_cost(candidate)
                            if value < upper:
                                best, upper, order = candidate, value, path
                        else:
                            high = t

        index, axis = max(((index, axis) for index in range(2) for axis in (0, 2)),
                          key=lambda item: boxes[item[0]][item[1] + 1] - boxes[item[0]][item[1]])
        for upper_side in (False, True):
            divided = [list(box) for box in boxes]
            divided[index][axis + (0 if upper_side else 1)] = midpoint[index][axis // 2]
            child = tighten((tuple(divided[0]), tuple(divided[1])))
            if child is None:
                continue
            value = max(lower, box_cost(child))
            if value < upper - tolerance_m:
                heapq.heappush(pending, (value, next(serial), child))
            else:
                removed_lower = min(removed_lower, value)
    frontier = pending[0][0] if pending else math.inf
    return TwoSurveyRoute(best, order, min(upper, removed_lower, frontier), upper, fixed_only)


def plan_open_sites(start: Point, tasks: list[list[StopSite]], prerequisites: list[int],
                    backbone: tuple[int, ...] = ()) -> PickedSites:
    """Construct a complete open route, then change both sites and order.

    Tasks are supplied in topological order. The independent backbone can
    already have a good geographic order (e.g. two survey rings). Service
    times are in seconds, so a more distant but cheaper site can win.
    """
    if len(tasks) != len(prerequisites) or any(not sites for sites in tasks):
        raise ValueError("one nonempty site list and prerequisite mask per task")
    if any(mask < 0 or mask >> i for i, mask in enumerate(prerequisites)):
        raise ValueError("supply tasks in prerequisite order")
    if len(set(backbone)) != len(backbone) or any(prerequisites[i] for i in backbone):
        raise ValueError("the backbone must contain distinct independent tasks")
    dependents = [sum(1 << j for j, mask in enumerate(prerequisites) if mask & (1 << i))
                  for i in range(len(tasks))]

    def insert(order: list[tuple[int, int]], task: int) -> list[tuple[int, int]]:
        lo, hi = 0, len(order)
        for index, (other, _) in enumerate(order):
            if prerequisites[task] & (1 << other):
                lo = index + 1
            if dependents[task] & (1 << other):
                hi = min(hi, index)
        points = [start, *(tasks[i][j].point for i, j in order)]
        best = math.inf
        for index in range(lo, hi + 1):
            left = points[index]
            right = points[index + 1] if index < len(order) else None
            direct = math.dist(left, right) if right is not None else 0.
            for option, site in enumerate(tasks[task]):
                detour = math.dist(left, site.point)
                if right is not None:
                    detour += math.dist(site.point, right) - direct
                cost = detour / SPEED + site.seconds
                if cost < best:
                    best, at, choice = cost, index, option
        return order[:at] + [(task, choice)] + order[at:]

    order = [(task, 0) for task in backbone]
    for task in range(len(tasks)):
        if task not in backbone:
            order = insert(order, task)

    # An inversion violates precedence iff it contains both ends of an edge.
    for _ in range(4):
        previous = order
        for task, _ in previous:
            order = insert([pair for pair in order if pair[0] != task], task)
        points = [start, *(tasks[i][j].point for i, j in order)]
        best_gain = 1e-7
        cut = None
        for first in range(len(order) - 1):
            inside = 1 << order[first][0]
            for last in range(first + 1, len(order)):
                task = order[last][0]
                if prerequisites[task] & inside:
                    break
                inside |= 1 << task
                gain = math.dist(points[first], points[first + 1]) - math.dist(points[first], points[last + 1])
                if last + 1 < len(order):
                    gain += (math.dist(points[last + 1], points[last + 2])
                             - math.dist(points[first + 1], points[last + 2]))
                if gain > best_gain:
                    best_gain, cut = gain, (first, last + 1)
        if cut is not None:
            first, end = cut
            order[first:end] = reversed(order[first:end])
        if order == previous:
            break
    return tuple(order)
