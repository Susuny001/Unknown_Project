"""Blind survey and collection strategy for the omnidirectional arena."""

from __future__ import annotations

import math
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from functools import lru_cache
from itertools import combinations, permutations

import numpy as np

from flatbread_q3_global import (
    StopSite, SurveyRoute, TwoSurveyRoute, plan_fixed_sites, plan_one_survey_sites, plan_open_sites, plan_two_surveys,
)
from flatbread_route import precedence_route
from flatbread_search import (
    ERROR, OPTICAL_CLEARANCE, Search, Track, UnknownCover, covered_omni, dot, offset, ring, route_order,
)
from flatbread_simulator import (
    ARENA_RADIUS, IDENTIFY_RADIUS, MAX_FLATBREADS, MAX_RECEPTION, MIN_RECEPTION,
    SPEED, STRONG_RADIUS, Point, Robot,
)

SWEEP_GAP_RADIUS = MIN_RECEPTION - 0.01
MAX_SWEEP_ANGLE = 2 * math.asin(SWEEP_GAP_RADIUS / ARENA_RADIUS)


def field_covered(stations: set[Point]) -> bool:
    """Certify the union of actual minimum-radius surveys on the entire arena."""
    if covered_omni(stations):
        return True
    reception = MIN_RECEPTION - 1e-6
    radius2 = reception**2
    boundary = []
    for x, y in stations:
        distance = math.hypot(x, y)
        if abs(ARENA_RADIUS - distance) >= reception:
            continue
        angle = math.atan2(y, x) % math.tau
        cosine = (ARENA_RADIUS**2 + distance**2 - radius2) / (2 * ARENA_RADIUS * distance)
        spread = math.acos(min(1., cosine))
        start, stop = angle - spread, angle + spread
        boundary.append((max(0., start), min(math.tau, stop)))
        if start < 0.:
            boundary.append((start + math.tau, math.tau))
        if stop > math.tau:
            boundary.append((0., stop - math.tau))
    edge = 0.
    for start, stop in sorted(boundary):
        if start > edge:
            return False
        edge = max(edge, stop)
    if edge < math.tau:
        return False

    # An interior maximum of distance to the closest station is a Voronoi
    # vertex. With one or two closest stations a small move increases distance.
    for a, b, c in combinations(sorted(stations), 3):
        ux, uy = b[0] - a[0], b[1] - a[1]
        vx, vy = c[0] - a[0], c[1] - a[1]
        cross = ux * vy - uy * vx
        if not cross:
            continue
        uu, vv = ux * ux + uy * uy, vx * vx + vy * vy
        x = a[0] + (uu * vy - vv * uy) / (2 * cross)
        y = a[1] + (ux * vv - vx * uu) / (2 * cross)
        if math.hypot(x, y) <= ARENA_RADIUS + 1e-6:
            if all(math.hypot(x - sx, y - sy) >= reception for sx, sy in stations):
                return False
    return True


class SurveyArcs:
    """Coordinate compression of continuous radial coverage intervals."""

    def __init__(self, surveyed: set[Point], candidates: Iterable[Point]) -> None:
        intervals = {point: self.intervals(point) for point in set(candidates) | surveyed}
        endpoints = sorted({0., math.tau, *(endpoint for ranges in intervals.values()
                                            for interval in ranges for endpoint in interval)})
        indices = {endpoint: index for index, endpoint in enumerate(endpoints)}
        self.full = (1 << (len(endpoints) - 1)) - 1
        self.bits = {}
        for station, ranges in intervals.items():
            bits = 0
            for left, right in ranges:
                start, stop = indices[left], indices[right]
                bits |= ((1 << (stop - start)) - 1) << start
            self.bits[station] = bits
        self.scanned = self.union(surveyed)
        self.origin_surveyed = (0., 0.) in surveyed

    @staticmethod
    def intervals(point: Point, rotation: float = 0.) -> list[tuple[float, float]]:
        x, y = point
        distance = math.hypot(x, y)
        if not distance:
            return []
        cosine = max((distance**2 + radius**2 - MIN_RECEPTION**2) / (2 * distance * radius)
                     for radius in (MIN_RECEPTION, ARENA_RADIUS))
        if cosine >= 1:
            return []
        angle, spread = (math.atan2(y, x) - rotation) % math.tau, math.acos(cosine)
        left, right = angle - spread, angle + spread
        result = [(max(0., left), min(math.tau, right))]
        if left < 0.:
            result.append((left + math.tau, math.tau))
        if right > math.tau:
            result.append((0., right - math.tau))
        return result

    def union(self, stations: Iterable[Point]) -> int:
        result = 0
        for station in stations:
            result |= self.bits[station]
        return result

    def missing_stations(self, position: Point, ring_stops: tuple[Point, ...]) -> list[Point]:
        if not self.origin_surveyed:
            return list(ring_stops)
        needed = set(ring_stops)
        for point in sorted(ring_stops, key=lambda p: math.dist(position, p), reverse=True):
            remaining = needed - {point}
            if self.scanned | self.union(remaining) == self.full:
                needed = remaining
        return [point for point in ring_stops if point in needed]


def survey_gaps(stations: set[Point], rotation: float) -> list[tuple[float, float]]:
    covered = sorted(interval for point in stations for interval in SurveyArcs.intervals(point, rotation))
    gaps = []
    end = 0.
    for left, right in covered:
        if left > end:
            gaps.append((end, left))
        end = max(end, right)
    if end < math.tau:
        gaps.append((end, math.tau))
    return gaps


class SweepGap:
    """A convex set of station positions that cover a radial angular interval."""

    def __init__(self, left: float, right: float) -> None:
        self.disks = [((radius * math.cos(angle), radius * math.sin(angle)), SWEEP_GAP_RADIUS)
                      for radius in (MIN_RECEPTION, ARENA_RADIUS) for angle in (left, right)]
        self.disks.append(((0., 0.), ARENA_RADIUS - 0.01))
        extrema = [(center[0] + sign * radius, center[1]) for center, radius in self.disks for sign in (-1, 1)]
        for (a, r), (b, s) in combinations(self.disks, 2):
            distance = math.dist(a, b)
            if not distance or not abs(r - s) <= distance <= r + s:
                continue
            direction = ((b[0] - a[0]) / distance, (b[1] - a[1]) / distance)
            along = (r*r - s*s + distance*distance) / (2 * distance)
            middle = offset(a, direction, along)
            reach = math.sqrt(max(0., r*r - along*along))
            cross = (-direction[1], direction[0])
            extrema.extend(offset(middle, cross, sign * reach) for sign in (-1, 1))
        xs = [point[0] for point in extrema
              if all(math.dist(point, center) <= radius + 1e-8 for center, radius in self.disks)]
        self.x_bounds = (min(xs), max(xs)) if xs else None

    def closest_on_route(self, start: Point, finish: Point | None = None) -> Point | None:
        if self.x_bounds is None:
            return None
        finish = start if finish is None else finish

        def at_x(x: float) -> tuple[float, Point]:
            lower, upper = -math.inf, math.inf
            for (cx, cy), radius in self.disks:
                reach = math.sqrt(max(0., radius*radius - (x - cx)**2))
                lower = max(lower, cy - reach)
                upper = min(upper, cy + reach)
            before, after = abs(x - start[0]), abs(x - finish[0])
            # Reflect one endpoint about the vertical slice if both lie on
            # the same side. Clamp its straight-line crossing to the segment.
            y = ((after * start[1] + before * finish[1]) / (before + after)
                 if before + after else (start[1] + finish[1]) / 2)
            point = (x, min(max(lower, y), upper))
            return math.dist(start, point) + math.dist(point, finish), point

        # The sum of the leg lengths, minimized over feasible y, is convex in x.
        left, right = self.x_bounds
        for _ in range(48):
            x1, x2 = (2 * left + right) / 3, (left + 2 * right) / 3
            if at_x(x1)[0] <= at_x(x2)[0]:
                right = x2
            else:
                left = x1
        return at_x((left + right) / 2)[1]


def sweep_gap_bounds(surveyed: set[Point]) -> tuple[float, float] | None:
    for station in sorted(surveyed, key=lambda point: (-math.hypot(*point), point)):
        if not SurveyArcs.intervals(station):
            continue
        rotation = math.atan2(station[1], station[0])
        gaps = survey_gaps(surveyed, rotation)
        if gaps:
            return rotation + gaps[0][0], rotation + gaps[-1][1]
        break
    return None


def short_confirmation(position: Point, surveyed: set[Point]) -> list[Point]:
    gap = sweep_gap_bounds(surveyed)
    if gap is None:
        return []
    left, right = gap
    if right - left <= MAX_SWEEP_ANGLE:
        point = SweepGap(left, right).closest_on_route(position)
        return [point] if point is not None and field_covered(surveyed | {point}) else []
    low, high = right - MAX_SWEEP_ANGLE, left + MAX_SWEEP_ANGLE
    if low >= high:
        return []
    candidates = []
    for fraction in (.1, .3, .5, .7, .9):
        split = low + fraction * (high - low)
        a, b = SweepGap(left, split), SweepGap(split, right)
        if a.x_bounds is None or b.x_bounds is None:
            continue
        for first, last in ((a, b), (b, a)):
            point = first.closest_on_route(position)
            assert point is not None
            finish = last.closest_on_route(point)
            for _ in range(8):
                point = first.closest_on_route(position, finish)
                assert point is not None
                finish = last.closest_on_route(point)
            assert finish is not None
            if field_covered(surveyed | {point, finish}):
                candidates.append([point, finish])
    return min(candidates, key=lambda route: math.dist(position, route[0]) + math.dist(route[0], route[1]), default=[])


def guaranteed_bearing_radius(track: Track, station: Point) -> float | None:
    """Bound the remaining bounding-box radius for any reading at a Q3 site."""
    first = track.first_station
    if first is None or not track.omnidirectional or station in track.observed:
        return None
    distance = max(math.dist(station, vertex) for vertex in track.polygon)
    if distance > MIN_RECEPTION - 1e-5:
        # The squared-distance difference is affine in the target position.
        # Checking the vertices proves reception whenever the first site heard it.
        if any(math.dist(station, point)**2 >= math.dist(first, point)**2 - 1e-4
               for point in track.polygon):
            return None
    x0, x1, y0, y1 = track.bounds()
    sx, sy = dot(station, track.cross_axis), dot(station, track.axis)
    width, length = x1 - x0, y1 - y0
    gap_x, gap_y = max(x0 - sx, sx - x1), max(y0 - sy, sy - y1)
    reach_x, reach_y = max(abs(x0 - sx), abs(x1 - sx)), max(abs(y0 - sy), abs(y1 - sy))
    cross_bound = distance**2 * math.sin(2 * ERROR + 1e-8)
    # Two feasible directions for the same reported bearing differ by at most
    # two degrees. Bound their displacement using the cross product at the site.
    for _ in range(2):
        if gap_x > 1e-5:
            length = min(length, (cross_bound + reach_y * width) / (gap_x - 1e-6) + 1e-5)
        if gap_y > 1e-5:
            width = min(width, (cross_bound + reach_x * length) / (gap_y - 1e-6) + 1e-5)
    # A strong reading uses a small polygon circumscribing the five-metre disk.
    strong_bound = math.sqrt(2) * (STRONG_RADIUS + 1e-6) / math.cos(math.pi / 16)
    return min(track.location()[1], max(math.hypot(width, length) / 2, strong_bound))


def second_bearing_sites(track: Track, position: Point) -> Iterable[Point]:
    """Offer approach-side baselines to the joint route planner."""
    center, radius = track.location()
    estimate = track.route_estimate(center, radius)
    approach = (estimate[0] - position[0], estimate[1] - position[1])
    yield position
    for fraction in (.4, .7, 1.):
        point = offset(position, approach, fraction)
        for displacement in (-360., -180., -80., 80., 180., 360.):
            yield offset(point, track.cross_axis, displacement)
    if track.first_station is not None:
        midpoint = offset(track.first_station, track.axis, 675.)
        yield offset(midpoint, track.cross_axis, 375.)
        yield offset(midpoint, track.cross_axis, -375.)


def shared_second_bearings(tracks: dict[int, Track], stations: Iterable[Point],
                           limit: float = 160.) -> dict[Point, dict[int, float]]:
    """Keep the qualifying channels at every station, including existing route stops."""
    unresolved = {channel: track for channel, track in tracks.items()
                  if len(track.positive) == 1 and track.location()[1] > limit}
    offers = {}
    for station in dict.fromkeys(stations):
        radii = {}
        for channel, track in unresolved.items():
            bound = guaranteed_bearing_radius(track, station)
            if bound is not None and bound < limit:
                radii[channel] = bound
        if radii:
            offers[station] = radii
    return offers


class OmniSearch(Search):
    def __init__(self, robot: Robot, question: int) -> None:
        super().__init__(robot, question)
        self._coverage_plan: SurveyArcs | None = None
        self._coverage_plan_key: tuple[frozenset[Point], tuple[tuple[Point, ...], ...]] | None = None

    def measure_shared_station(self, station: Point, channels: Iterable[int]) -> tuple[int, ...]:
        """Measure only still-pending channels that were not observed at this spot."""
        current = self.robot.channel()
        pending = tuple(sorted(
            {channel for channel in channels if channel in self.tracks and station not in self.tracks[channel].observed},
            key=lambda channel: (channel != current, channel),
        ))
        if pending:
            self.robot.move(station)
            for channel in pending:
                self.observe(channel)
        return pending

    def near_origin_station(self) -> Point:
        estimates = [(track, *track.location()) for track in self.tracks.values()]
        stations = [point for radius in (220, 420, 620) for point in ring(12, radius)]

        def value(point: Point) -> float:
            improvement = 0.
            for track, center, _ in estimates:
                span = track.angular_span(point, center)
                if math.dist(point, center) < 1000 and span >= 4 * ERROR:
                    improvement += 1 - 2 * ERROR / span
            new_signals = 1.2 * self.cover.gain(point) * len(self.unknown)
            return (improvement + new_signals) / (1 + math.hypot(*point) / 420)

        return max(stations, key=value)

    def survey_near_origin(self) -> None:
        """Take one nearby bearing baseline for several tracks before the outer tour."""
        station = self.near_origin_station()
        remaining_area = max(1e-8, float(self.cover.remaining.mean()))
        expected = self.cover.gain(station) / remaining_area * self.cover.remaining_count(len(self.tracks))
        if expected >= 1.5:
            self.scout(station)
            return

        # A bearing baseline can pay for itself without a complete channel
        # sweep. Do not count this station as surveyed for coverage.
        self.robot.move(station)
        for channel, track in self.tracks.items():
            center, radius = track.location()
            if (radius > 14 and math.dist(station, center) < 1100
                    and track.angular_span(station, center) >= 4 * ERROR):
                self.observe(channel)

    def should_scout_on_approach(self, station: Point) -> bool:
        found = len(self.tracks) + len(self.eaten)
        if found >= MAX_FLATBREADS or station in self.scouted:
            return False
        unexplored = max(1e-8, float(self.cover.remaining.mean()))
        expected = self.cover.gain(station) / unexplored * self.cover.remaining_count(found)
        return expected >= 3.0

    def opportunistic_scout(self, station: Point) -> None:
        # A sweep of all unknown channels is expensive. Mandatory sweeps in
        # run() still close any coverage gaps when its expected yield is low.
        if self.should_scout_on_approach(station):
            self.scout(station)

    def local_station(self, track: Track, center: Point, radius: float) -> Point | None:
        position = self.robot.position()
        default = super().local_station(track, center, radius)
        candidates = [] if default is None else [default]
        # Look for a short sideways move from the direct approach, as in question 2.
        for fraction in (0.45, 0.72, 0.9):
            approach = offset(position, (center[0] - position[0], center[1] - position[1]), fraction)
            for distance in (-90, -40, 40, 90):
                candidates.append(offset(approach, track.cross_axis, distance))

        def cost(station: Point) -> float:
            span = track.angular_span(station, center)
            detour = math.dist(position, station) + math.dist(station, center) - math.dist(position, center)
            return detour / SPEED + 45 * (2 * ERROR / span)

        valid = [station for station in candidates if station not in track.observed
                 and math.dist(station, center) < MAX_RECEPTION - radius
                 and track.angular_span(station, center) > 3 * ERROR]
        return min(valid, key=cost) if valid else default

    def run(self) -> None:
        self.scout(self.robot.position())
        if len(self.tracks) >= 4:
            self.survey_near_origin()
        # Each radius gives a complete cover with the origin. The smaller
        # ring reduces travel, while the wider ring can align with outer targets.
        rings = [
            ring(6, radius, math.tau * step / 48)
            for radius in (1130., 1280.)
            for step in range(8)
        ]

        while len(self.eaten) < MAX_FLATBREADS:
            position = self.robot.position()
            channels = list(self.tracks)
            estimates = [track.route_estimate(*track.location()) for track in self.tracks.values()]
            found = len(channels) + len(self.eaten)
            survey_needed = found < MAX_FLATBREADS and not field_covered(self.scouted)
            if not survey_needed and not channels:
                return

            if survey_needed:
                next_index, destination = self.plan_survey(position, estimates, rings)
            else:
                next_index = route_order(position, estimates)[0]
                destination = estimates[next_index]
            if next_index < len(channels):
                self.collect(channels[next_index])
                self.refine_at_contact(self.robot.position())
            else:
                self.scout(destination)

    def plan_survey(self, position: Point, estimates: list[Point],
                    rings: list[tuple[Point, ...]]) -> tuple[int, Point]:
        plans = []
        for anchors in self.coverage_options(position, rings):
            stops = estimates + anchors
            visit_order = route_order(position, stops)
            path = [position, *(stops[index] for index in visit_order)]
            distance = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
            cost = distance / SPEED + len(anchors) * len(self.unknown) * 6
            first = visit_order[0]
            plans.append((cost, first, stops[first]))
        _, index, destination = min(plans, key=lambda plan: plan[0])
        return index, destination

    def coverage_options(self, position: Point, rings: list[tuple[Point, ...]]) -> Iterable[list[Point]]:
        key = frozenset(self.scouted), tuple(rings)
        if self._coverage_plan is None or self._coverage_plan_key != key:
            self._coverage_plan = SurveyArcs(self.scouted, (station for stops in rings for station in stops))
            self._coverage_plan_key = key
        for ring_stops in rings:
            # Collection destinations need not receive a full channel sweep.
            # Only an actual survey can replace a planned coverage stop.
            yield self._coverage_plan.missing_stations(position, ring_stops)


@dataclass(frozen=True)
class Visit:
    point: Point
    pickup: int | None = None
    survey: bool = False
    bearings: tuple[int, ...] = ()


class RangeIntegratedCover(UnknownCover):
    """Integrate the remaining reception-radius interval at each arena point."""

    def __init__(self) -> None:
        super().__init__()
        self.remaining = self.remaining.astype(float)
        self.absent_mass: dict[Point, np.ndarray] = {}

    def after(self, point: Point, remaining: np.ndarray) -> np.ndarray:
        if point not in self.absent_mass:
            distance = np.hypot(self.x - point[0], self.y - point[1])
            self.absent_mass[point] = np.clip((distance - MIN_RECEPTION) / (MAX_RECEPTION - MIN_RECEPTION), 0., 1.)
        return np.minimum(remaining, self.absent_mass[point])

    def gain(self, point: Point) -> float:
        return float((self.remaining - self.after(point, self.remaining)).mean())

    def add(self, point: Point) -> None:
        self.remaining = self.after(point, self.remaining)


class JointOmniSearch(OmniSearch):
    """Replan collection, candidate bearings, and certified coverage together."""

    def __init__(self, robot: Robot) -> None:
        super().__init__(robot, 3)
        self.range_cover = RangeIntegratedCover()
        self.planned_surveys: tuple[Point, ...] = ()
        self.planned_route: list[Visit] = []

    def scout(self, station: Point) -> None:
        super().scout(station)
        self.range_cover.add(station)

    def worth_refining_after_survey(self, track: Track, center: Point, radius: float) -> bool:
        if len(self.tracks) != 1 or radius > OPTICAL_CLEARANCE:
            return True

        x, y, weights = track.omnidirectional_samples(11, 48)
        if not weights.any():
            return True
        # Going through the optical center adds at most twice its distance
        # to the target. A reading cannot save more than this expected detour.
        mean_gap = float(np.average(np.hypot(x - center[0], y - center[1]), weights=weights))
        return 2 * mean_gap / SPEED >= 5.

    def contact_before_bearing(self, channel: int, track: Track, station: Point) -> list[Point] | None:
        """Prefer a short, complete optical route when a bearing would cost more."""
        current = self.robot.position()
        sites = track.identify_sites(current)
        if not 1 <= len(sites) <= 4 or self.should_scout_on_approach(station):
            return None

        x, y, weights = track.omnidirectional_samples(11, 48)
        if not weights.any():
            return None
        positions = np.column_stack((x, y))
        distances = np.linalg.norm(np.asarray(sites)[:, None, :] - positions[None, :, :], axis=2)
        visible = distances <= IDENTIFY_RADIUS
        if not visible.any(axis=0)[weights > 0].all():
            return None

        # This estimate gives the bearing route the exact target position as
        # soon as it listens, favoring it when comparing close alternatives.
        onward = float(np.average(np.linalg.norm(positions - station, axis=1), weights=weights))
        bearing_time = ((math.dist(current, station) + onward) / SPEED
                        + 5 + 3 + 2 + (channel != self.robot.channel()))
        total_weight = weights.sum()

        def optical_time(order: tuple[int, ...]) -> float:
            pending = weights > 0
            previous = current
            elapsed = expected = 0.
            for index in order:
                site = sites[index]
                elapsed += math.dist(previous, site) / SPEED + 3
                detected = pending & visible[index]
                expected += weights[detected] @ (elapsed + distances[index, detected] / SPEED + 2)
                pending &= ~detected
                previous = site
            return float(expected / total_weight)

        order = min(permutations(range(len(sites))), key=optical_time)
        if optical_time(order) + 0.5 < bearing_time:
            return [sites[index] for index in order]
        return None

    @staticmethod
    def service(radius: float) -> float:
        """Nominal local approach/identification time used only for planning."""
        if radius <= 20.:
            return 5.
        if radius <= 29.:
            return 9.
        return 17. + min(42., radius / 14.)

    @staticmethod
    def ordered(position: Point, visits: list[Visit]) -> list[Visit]:
        return [visits[index] for index in route_order(position, [visit.point for visit in visits])]

    @staticmethod
    def travel(position: Point, visits: list[Visit]) -> float:
        points = [position, *(visit.point for visit in visits)]
        return sum(math.dist(a, b) for a, b in zip(points, points[1:])) / SPEED

    def continuing_route(self, position: Point, pickups: list[Visit], needs_survey: bool) -> list[Visit]:
        if not self.planned_route:
            return []
        by_channel = {visit.pickup: visit for visit in pickups}
        tail = []
        for visit in self.planned_route:
            if visit.pickup in by_channel:
                tail.append(by_channel.pop(visit.pickup))
            elif visit.survey and needs_survey and visit.point not in self.scouted:
                tail.append(visit)
        if needs_survey and not field_covered(self.scouted | {visit.point for visit in tail if visit.survey}):
            return []
        for pickup in by_channel.values():
            points = [position, *(visit.point for visit in tail)]
            costs = [math.dist(left, pickup.point) + math.dist(pickup.point, right) - math.dist(left, right)
                     for left, right in zip(points, points[1:])]
            costs.append(math.dist(points[-1], pickup.point))
            tail.insert(min(range(len(costs)), key=costs.__getitem__), pickup)
        return tail

    def survey_here(self, position: Point, surveys: list[Visit]) -> Iterable[list[Visit]]:
        """Reuse the current stop if it can replace a proposed survey."""
        remaining = {visit.point for visit in surveys}
        if position in self.scouted or position in remaining or not SurveyArcs.intervals(position):
            return
        actual = self.scouted | {position}
        for site in sorted(remaining, key=lambda point: (-math.dist(position, point), point)):
            if field_covered(actual | (remaining - {site})):
                remaining.remove(site)
        here = Visit(position, survey=True)
        if len(remaining) < len(surveys):
            yield [here, *(visit for visit in surveys if visit.point in remaining)]
            return
        if len(remaining) < 2 or (0., 0.) not in actual:
            return

        # The real stop can replace a nearby proposed station if its neighbor
        # moves to cover the remaining angular gap. Retain all other stations.
        replaced = min(remaining, key=lambda point: (math.dist(position, point), point))
        neighbors = sorted(remaining - {replaced}, key=lambda point: (math.dist(replaced, point), point))
        rotation = math.atan2(position[1], position[0])
        radius = 1280.
        cosine = (radius**2 + ARENA_RADIUS**2 - MIN_RECEPTION**2) / (2 * radius * ARENA_RADIUS)
        spread = math.acos(cosine) - 1e-5
        for neighbor in neighbors[:2]:
            fixed = actual | (remaining - {replaced, neighbor})
            gaps = survey_gaps(fixed, rotation)
            if not gaps:
                continue
            left, right = gaps[-1][1] - spread, gaps[0][0] + spread
            if left <= right:
                old_angle = (math.atan2(neighbor[1], neighbor[0]) - rotation) % math.tau
                angle = rotation + min(max(left, old_angle), right)
                moved = (radius * math.cos(angle), radius * math.sin(angle))
                if field_covered(fixed | {moved}):
                    yield [here, Visit(moved, survey=True),
                           *(visit for visit in surveys if visit.point not in (replaced, neighbor))]

    def place_on_route(self, position: Point, route: list[Visit], surveys: list[Visit]) -> list[Visit]:
        """Move one proposed sweep toward the pickup route while preserving coverage."""
        for index, visit in enumerate(route):
            if not visit.survey:
                continue
            start = route[index - 1].point if index else position
            finish = route[index + 1].point if index + 1 < len(route) else start
            leg = (finish[0] - start[0], finish[1] - start[1])
            length2 = dot(leg, leg)
            along = (visit.point[0] - start[0], visit.point[1] - start[1])
            fraction = min(1., max(0., dot(along, leg) / length2)) if length2 else 0.
            destination = offset(start, leg, fraction)
            axis = (destination[0] - visit.point[0], destination[1] - visit.point[1])
            if math.hypot(*axis) < 60.:
                continue
            other = self.scouted | {stop.point for stop in surveys if stop != visit}
            low, high = 0., 1.
            for _ in range(9):
                middle = (low + high) / 2
                point = offset(visit.point, axis, middle)
                if field_covered(other | {point}):
                    low = middle
                else:
                    high = middle
            point = offset(visit.point, axis, low)
            if point not in other and math.dist(visit.point, point) >= 45.:
                return [Visit(point, survey=True) if stop == visit else stop for stop in surveys]
        return surveys

    def fit_survey_on_route(self, position: Point, route: list[Visit], surveys: list[Visit]) -> list[Visit]:
        best_saving = SPEED
        fitted = surveys
        for index, visit in enumerate(route):
            if not visit.survey:
                continue
            other = self.scouted | {stop.point for stop in surveys if stop != visit}
            gap = sweep_gap_bounds(other)
            if gap is None or gap[1] - gap[0] > MAX_SWEEP_ANGLE:
                continue
            previous = route[index - 1].point if index else position
            next_site = route[index + 1].point if index + 1 < len(route) else None
            point = SweepGap(*gap).closest_on_route(previous, next_site)
            if point is None or not field_covered(other | {point}):
                continue
            saving = math.dist(previous, visit.point) - math.dist(previous, point)
            if next_site is not None:
                saving += math.dist(visit.point, next_site) - math.dist(point, next_site)
            if saving > best_saving:
                best_saving = saving
                fitted = [Visit(point, survey=True) if stop == visit else stop for stop in surveys]
        return fitted

    def adjust_arcs(self, position: Point, visits: list[Visit]) -> list[Visit]:
        """Move consecutive angular sectors together, even for disjoint route legs."""
        route = visits.copy()
        indices = [i for i, v in enumerate(visits) if v.survey]
        if len(indices) < 2:
            return route
        indices.sort(key=lambda i: math.atan2(route[i].point[1], route[i].point[0]))
        best = self.travel(position, route)
        for left, right in zip(indices, indices[1:] + indices[:1]):
            fixed = self.scouted | {route[i].point for i in indices if i not in (left, right)}
            bounds = sweep_gap_bounds(fixed)
            if bounds is None:
                continue
            a, b = bounds
            if not MAX_SWEEP_ANGLE < b - a < 2 * MAX_SWEEP_ANGLE:
                continue
            lo, hi = b - MAX_SWEEP_ANGLE, a + MAX_SWEEP_ANGLE
            # The azimuth ordering may straddle zero. Use the direction
            # nearest the left boundary to initialize the first sector.
            ref = (math.cos(a), math.sin(a))
            i, j = sorted((left, right), key=lambda k: -dot(ref, route[k].point))
            for fraction in (.5, .2, .8):
                split = lo + (hi - lo) * fraction
                domains = ((i, SweepGap(a, split)), (j, SweepGap(split, b)))
                candidate = route.copy()
                for k, domain in (*domains, *reversed(domains)):
                    start = candidate[k - 1].point if k else position
                    end = candidate[k + 1].point if k + 1 < len(route) else None
                    point = domain.closest_on_route(start, end)
                    if point is None or point in fixed:
                        break
                    candidate[k] = Visit(point, survey=True)
                else:
                    cost = self.travel(position, candidate)
                    if cost < best - 1e-6 and field_covered(fixed | {candidate[i].point, candidate[j].point}):
                        route, best = candidate, cost
        return route

    def count_weights(self, mass: float) -> tuple[list[tuple[int, float]], float]:
        found = len(self.eaten) + len(self.tracks)
        counts = range(max(10, found), MAX_FLATBREADS + 1)
        weights = [(count - found, math.comb(count, found) * mass**(count - found)) for count in counts]
        return weights, sum(weight for _, weight in weights)

    def forecast_leg(self, position: Point, visit: Visit, pending: dict[int, float],
                     effects: dict[Point, dict[int, float]]) -> float:
        step = math.dist(position, visit.point) / SPEED
        if visit.survey:
            step += 6 * len(self.unknown)
        for channel, bound in effects.get(visit.point, {}).items():
            if channel in pending and (visit.survey or channel in visit.bearings):
                if self.service(pending[channel]) - self.service(bound) > 6 or channel in visit.bearings:
                    pending[channel] = min(pending[channel], bound)
                    step += 6.
        if visit.pickup is not None:
            step += self.service(pending.pop(visit.pickup))
        return step

    def forecast(self, position: Point, visits: list[Visit], radii: dict[int, float],
                 effects: dict[Point, dict[int, float]], *, integrate_range: bool = False) -> float:
        """Forecast all survey and service costs to stop, independent of unseen mass."""
        pending = dict(radii)
        total = 0.
        for visit in visits:
            total += self.forecast_leg(position, visit, pending, effects)
            position = visit.point
        return total

    def exact_forecast_route(self, position: Point, visits: list[Visit], radii: dict[int, float],
                             effects: dict[Point, dict[int, float]], opening_penalty: Callable[[Visit], float],
                             *, integrate_range: bool = False) -> tuple[float, list[Visit]]:
        """Minimize the forecast over all orders of these fixed visits."""
        full = (1 << len(visits)) - 1
        prerequisites = [sum(1 << index for index, other in enumerate(visits) if visit.pickup in other.bearings)
                         for visit in visits]

        @lru_cache(maxsize=None)
        def best(visited: int, last: int, pending: tuple[tuple[int, float], ...]) -> tuple[float, tuple[int, ...]]:
            if visited == full:
                return 0., ()
            start = position if last == -1 else visits[last].point
            result = math.inf, ()
            # Two orders with the same visited stops can retain different
            # known-channel radii because weak extra readings are skipped.
            for index, visit in enumerate(visits):
                bit = 1 << index
                if visited & bit or prerequisites[index] & ~visited:
                    continue
                updated = dict(pending)
                step = self.forecast_leg(start, visit, updated, effects)
                rest, order = best(visited | bit, index, tuple(updated.items()))
                score = step + rest
                if not visited:
                    score += opening_penalty(visit)
                if score < result[0]:
                    result = score, (index, *order)
            return result

        score, order = best(0, -1, tuple(radii.items()))
        return score, [visits[index] for index in order]

    @staticmethod
    def needs_certified_bearing(track: Track, radius: float) -> bool:
        return (track.first_station is not None and radius > OPTICAL_CLEARANCE
                and (len(track.positive) == 1 or radius > 160.))

    @staticmethod
    def certified_bearing_sites(track: Track, position: Point) -> dict[Point, float]:
        offers = {}
        for station in dict.fromkeys(second_bearing_sites(track, position)):
            bound = guaranteed_bearing_radius(track, station)
            if bound is not None and bound < 160.:
                offers[station] = bound
        return offers

    def global_collection_route(self, position: Point) -> list[Visit] | None:
        """Optimize all remaining visits after full coverage or 16 discoveries."""
        if len(self.tracks) > 14:
            return None
        visits = []
        tasks = []
        requirements = []
        for channel, track in self.tracks.items():
            center, radius = track.location()
            pickup = track.route_estimate(center, radius)
            predecessor = 0
            pickup_seconds = self.service(radius)
            if self.needs_certified_bearing(track, radius):
                offers = self.certified_bearing_sites(track, position)
                if not offers:
                    return None
                predecessor = 1 << len(tasks)
                pickup_seconds = 5.
                tasks.append([StopSite(station, 6. + self.service(bound) - pickup_seconds)
                              for station, bound in offers.items()])
                visits.append([Visit(station, bearings=(channel,)) for station in offers])
                requirements.append(0)
            tasks.append([StopSite(pickup, pickup_seconds)])
            visits.append([Visit(pickup, pickup=channel)])
            requirements.append(predecessor)
        if len(tasks) > 10 and any(len(sites) > 1 for sites in tasks):
            return None
        plan = plan_fixed_sites(position, tasks, requirements)
        if plan is None:
            return None
        _, order = plan
        return [visits[task][site] for task, site in order]

    def globally_bounded_two_route(self, position: Point) -> tuple[list[Visit], TwoSurveyRoute] | None:
        visits = []
        for channel, track in self.tracks.items():
            center, radius = track.location()
            if self.needs_certified_bearing(track, radius):
                return None
            visits.append(Visit(track.route_estimate(center, radius), pickup=channel))
        remaining = tuple(point for point in self.planned_surveys if point not in self.scouted)
        if len(remaining) != 2 or not field_covered(self.scouted | set(remaining)):
            remaining = tuple(short_confirmation(position, self.scouted))
            if len(remaining) != 2:
                return None
        tolerance_m = 1.
        plan = plan_two_surveys(position, [visit.point for visit in visits], [0] * len(visits), self.scouted,
                                remaining, tolerance_m=tolerance_m, node_limit=650)
        if (plan is None or plan.upper_m - plan.lower_m > tolerance_m
                or not field_covered(self.scouted | set(plan.stations))):
            return None
        if plan.upper_m > plan.fixed_only_m + SPEED * (6 * len(self.unknown) - 3.):
            return None
        visits.extend(Visit(point, survey=True) for point in plan.stations)
        return [visits[index] for index in plan.order], plan

    def globally_bounded_route(self, position: Point) -> tuple[list[Visit], SurveyRoute | TwoSurveyRoute] | None:
        """Use a global location-and-order bound for the last surveys."""
        if len(self.tracks) > 4 or len(self.scouted) < 4:
            return None
        gap = sweep_gap_bounds(self.scouted)
        if gap is None:
            return None
        if gap[1] - gap[0] > MAX_SWEEP_ANGLE:
            return self.globally_bounded_two_route(position)
        station = SweepGap(*gap).closest_on_route(position)
        if station is None:
            return None

        visits = []
        requirements = []
        for channel, track in self.tracks.items():
            center, radius = track.location()
            pickup = track.route_estimate(center, radius)
            predecessor = 0
            if self.needs_certified_bearing(track, radius):
                offers = self.certified_bearing_sites(track, position)
                if not offers:
                    return None
                predecessor = 1 << len(visits)
                visits.append([Visit(bearing_station, bearings=(channel,)) for bearing_station in offers])
                requirements.append(0)
            visits.append([Visit(pickup, pickup=channel)])
            requirements.append(predecessor)
        if len(visits) > 6:
            return None

        tolerance_m = 0.5
        plan = plan_one_survey_sites(position, [[visit.point for visit in sites] for sites in visits],
                                     [*requirements, 0], self.scouted, station, tolerance_m=tolerance_m)
        if (plan is None or plan.upper_m - plan.lower_m > tolerance_m
                or not field_covered(self.scouted | {plan.station})):
            return None
        # In the fixed-task model, each sweep checks all still-unknown
        # channels. Only its first channel can avoid a switch.
        sweep_seconds = 6 * len(self.unknown)
        additional_sweep_m = SPEED * (sweep_seconds - 2.)
        if plan.upper_m > plan.fixed_only_m + additional_sweep_m:
            return None
        visits.append([Visit(plan.station, survey=True)])
        return [visits[index][site] for index, site in zip(plan.order, plan.choices)], plan

    def choose_visit(self, position: Point, rings: list[tuple[Point, ...]], needs_survey: bool) -> Visit:
        if needs_survey:
            bounded = self.globally_bounded_route(position)
            if bounded is not None:
                self.planned_route, _ = bounded
                self.planned_surveys = tuple(visit.point for visit in self.planned_route if visit.survey)
                return self.planned_route[0]
        else:
            route = self.global_collection_route(position)
            if route:
                self.planned_route = route
                self.planned_surveys = ()
                return route[0]
        locations = {channel: track.location() for channel, track in self.tracks.items()}
        radii = {channel: radius for channel, (_, radius) in locations.items()}
        pickups = [Visit(self.tracks[channel].route_estimate(*location), pickup=channel)
                   for channel, location in locations.items()]
        choices = list(self.coverage_options(position, rings)) if needs_survey else [()]
        if needs_survey and self.planned_surveys:
            provisional = set(self.planned_surveys) - self.scouted
            if field_covered(self.scouted | provisional):
                choices.append(sorted(provisional))
        if needs_survey and not pickups and len(self.scouted) >= 4:
            confirmation = short_confirmation(position, self.scouted)
            if confirmation:
                choices.append(confirmation)
        ranked = []
        for stops in dict.fromkeys(tuple(stops) for stops in choices):
            surveys = [Visit(point, survey=True) for point in stops]
            visits = self.ordered(position, pickups + surveys)
            cost = self.travel(position, visits) + 6 * len(self.unknown) * len(surveys)
            ranked.append((cost, visits, surveys))
        following = self.continuing_route(position, pickups, needs_survey)
        if following:
            surveys = [visit for visit in following if visit.survey]
            cost = self.travel(position, following) + 6 * len(self.unknown) * len(surveys)
            ranked.append((cost, following, surveys))
        shortlisted = sorted(ranked, key=lambda row: row[0])[:3]
        if needs_survey:
            reused_routes = []
            for _, _, surveys in ranked:
                for reused in self.survey_here(position, surveys):
                    route = self.ordered(position, pickups + reused)
                    cost = self.travel(position, route) + 6 * len(self.unknown) * len(reused)
                    reused_routes.append((cost, route, reused))
            shortlisted.extend(sorted(reused_routes, key=lambda row: row[0])[:3])
        # Limit continuous relocations while keeping the finite coverage fallback.
        if pickups and needs_survey and len(self.scouted) < 7:
            _, route, surveys = shortlisted[0]
            for adjusted in (self.place_on_route(position, route, surveys),
                             self.fit_survey_on_route(position, route, surveys)):
                if adjusted != surveys:
                    sequence = self.ordered(position, pickups + adjusted)
                    shortlisted.append((self.travel(position, sequence), sequence, adjusted))
        sites = [visit.point for _, _, surveys in shortlisted for visit in surveys]
        shared = shared_second_bearings(self.tracks, [position, *sites])
        candidates = []
        exact_sets = set()
        for _, visits, surveys in shortlisted:
            alternatives = [(self.forecast(position, visits, radii, shared), visits, surveys)]
            if len(visits) > 8:
                # Use the same full-route relocation and reversal search as
                # Q4, seeded with a complete order of the current sweeps.
                tasks = [[StopSite(v.point)] for v in visits]
                backbone = tuple(i for i, visit in enumerate(visits) if visit.survey)
                order = plan_open_sites(position, tasks, [0] * len(tasks), backbone)
                sequence = [visits[i] for i, _ in order]
                alternatives.append((self.forecast(position, sequence, radii, shared), sequence, surveys))
            if pickups and surveys:
                take_first = self.ordered(position, pickups)
                finish_surveys = self.ordered(take_first[-1].point, surveys)
                sequence = take_first + finish_surveys
                alternatives.append((self.forecast(position, sequence, radii, shared), sequence, surveys))
            candidates.extend(alternatives)
            key = frozenset(visits)
            if 1 < len(visits) <= 8 and key not in exact_sets:
                exact_sets.add(key)
                score, sequence = self.exact_forecast_route(position, visits, radii, shared, lambda _: 0.)
                if score + 1e-8 < min(row[0] for row in alternatives):
                    candidates.append((self.forecast(position, sequence, radii, shared), sequence, surveys))
        _, visits, surveys = shortlisted[0]
        if 1 < len(visits) <= 9:
            order = precedence_route(position, [visit.point for visit in visits], [0] * len(visits))
            if order is None:
                raise ArithmeticError("an unconstrained route always exists")
            sequence = [visits[index] for index in order]
            candidates.append((self.forecast(position, sequence, radii, shared), sequence, surveys))
        for site, bound in shared.items():
            if site != position and len(bound) < 2:
                continue
            channels = tuple(sorted(channel for channel, radius in bound.items()
                                    if self.service(radii[channel]) - self.service(radius) > 6.))
            if not channels:
                continue
            bearing = Visit(site, bearings=channels)
            # A cheap second-bearing stop cannot discharge an unseen-channel
            # coverage task. Compare against a complete plan that still covers it.
            eligible = (row for row in ranked if all(stop.point != site for stop in row[2]))
            for _, base, surveys in sorted(eligible, key=lambda row: row[0])[:2]:
                if len(base) < 10:
                    stops = [bearing, *base]
                    prerequisites = [0, *(1 if stop.pickup in channels else 0 for stop in base)]
                    order = precedence_route(position, [stop.point for stop in stops], prerequisites)
                    if order is None:
                        raise ArithmeticError("shared bearings precede their collection stops")
                    sequence = [stops[index] for index in order]
                else:
                    sequence = [bearing, *self.ordered(site, base)]
                if sequence[0] == bearing:
                    candidates.append((self.forecast(position, sequence, radii, shared), sequence, surveys))
        # Coverage is a constraint even for a tiny residual arc or a hole.
        # Retain a certified fallback while jointly moving the survey sites.
        for score, selected, surveys in sorted(candidates, key=lambda row: row[0]):
            if not needs_survey or field_covered(self.scouted | {v.point for v in selected if v.survey}):
                break
        else:
            raise ArithmeticError("no complete omnidirectional route")
        if surveys and pickups:
            for _ in range(3):
                revised = self.place_on_route(position, selected, surveys)
                if revised == surveys:
                    break
                moves = dict(zip(surveys, revised))
                sequence = [moves.get(v, v) for v in selected]
                if not field_covered(self.scouted | {v.point for v in sequence if v.survey}):
                    break
                effects = shared_second_bearings(self.tracks, [position, *(v.point for v in sequence)])
                new_cost = self.forecast(position, sequence, radii, effects)
                if new_cost >= score:
                    break
                score, selected, surveys = new_cost, sequence, revised
        if len(surveys) >= 2:
            sequence = self.adjust_arcs(position, selected)
            if sequence != selected:
                proposals = [sequence]
                if not any(v.bearings for v in sequence):
                    proposals.append(self.ordered(position, sequence))
                effects = shared_second_bearings(self.tracks, (v.point for v in sequence))
                for proposal in proposals:
                    new_cost = self.forecast(position, proposal, radii, effects)
                    if new_cost < score:
                        score, selected = new_cost, proposal
                surveys = [v for v in selected if v.survey]
        self.planned_route = selected
        self.planned_surveys = tuple(survey.point for survey in surveys)
        return selected[0]

    def run(self) -> None:
        self.scout(self.robot.position())
        if len(self.tracks) >= 4:
            self.survey_near_origin()
        rings = [ring(6, radius, math.tau * step / 48) for radius in (1130., 1280.) for step in range(8)]
        while len(self.eaten) < MAX_FLATBREADS:
            position = self.robot.position()
            found = len(self.eaten) + len(self.tracks)
            needs_survey = found < MAX_FLATBREADS and not field_covered(self.scouted)
            if not needs_survey and not self.tracks:
                return
            visit = self.choose_visit(position, rings, needs_survey)
            if visit.survey:
                self.scout(visit.point)
                shared = shared_second_bearings(self.tracks, [visit.point])
                self.measure_shared_station(visit.point, shared.get(visit.point, ()))
            elif visit.bearings:
                self.measure_shared_station(visit.point, visit.bearings)
            elif visit.pickup is not None:
                self.collect(visit.pickup)
                self.refine_at_contact(self.robot.position())


def solve_q3(robot: Robot) -> None:
    """Run question 3 using only the robot's observations and actions."""
    JointOmniSearch(robot).run()
