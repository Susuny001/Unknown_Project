"""Blind survey and collection strategy for the omnidirectional arena."""

from __future__ import annotations

import math
from collections.abc import Iterable
from itertools import combinations

from flatbread_search import ERROR, Search, Track, covered_omni, dot, offset, ring, route_order
from flatbread_simulator import (
    ARENA_RADIUS, MAX_FLATBREADS, MAX_RECEPTION, MIN_RECEPTION, SPEED, STRONG_RADIUS, Point, Robot,
)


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
    def intervals(point: Point) -> list[tuple[float, float]]:
        x, y = point
        distance = math.hypot(x, y)
        if not distance:
            return []
        cosine = max((distance**2 + radius**2 - MIN_RECEPTION**2) / (2 * distance * radius)
                     for radius in (MIN_RECEPTION, ARENA_RADIUS))
        if cosine >= 1:
            return []
        angle, spread = math.atan2(y, x) % math.tau, math.acos(cosine)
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

    def survey_near_origin(self) -> None:
        """Take one nearby bearing baseline for several tracks before the outer tour."""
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

        station = max(stations, key=value)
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

    def opportunistic_scout(self, station: Point) -> None:
        found = len(self.tracks) + len(self.eaten)
        if found >= MAX_FLATBREADS or station in self.scouted:
            return
        unexplored = max(1e-8, float(self.cover.remaining.mean()))
        expected = self.cover.gain(station) / unexplored * self.cover.remaining_count(found)
        # A sweep of all unknown channels is expensive. Mandatory sweeps in
        # run() still close any coverage gaps when its expected yield is low.
        if expected >= 3.0:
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
        key = frozenset(self.scouted), tuple(rings)
        if self._coverage_plan is None or self._coverage_plan_key != key:
            self._coverage_plan = SurveyArcs(self.scouted, (station for stops in rings for station in stops))
            self._coverage_plan_key = key
        plans = []
        for ring_stops in rings:
            # Collection destinations need not receive a full channel sweep.
            # Only an actual survey can replace a planned coverage stop.
            anchors = self._coverage_plan.missing_stations(position, ring_stops)
            stops = estimates + anchors
            visit_order = route_order(position, stops)
            path = [position, *(stops[index] for index in visit_order)]
            distance = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
            cost = distance / SPEED + len(anchors) * len(self.unknown) * 6
            first = visit_order[0]
            plans.append((cost, first, stops[first]))
        _, index, destination = min(plans, key=lambda plan: plan[0])
        return index, destination


def solve_q3(robot: Robot) -> None:
    """Run question 3 using only the robot's observations and actions."""
    OmniSearch(robot, 3).run()
