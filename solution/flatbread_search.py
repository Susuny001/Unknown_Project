"""Observation-driven search and contact collection for questions 3 and 4."""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

import numpy as np

from flatbread_q4_contact import certified_contact_policy, contact_dominates
from flatbread_q4_local import (
    BearingFinish, OpticalFinish, OpticalTour, narrow_after_miss, narrow_after_miss_pair, optical_finish,
    optimize_bearing_transect, shortest_optical_tour, smallest_bearing_disk, strip_optical_tour,
)
from flatbread_route import plan_confirmation_route, route_order
from flatbread_simulator import (
    ARENA_RADIUS, CHANNELS, IDENTIFY_RADIUS, MAX_FLATBREADS, MAX_RECEPTION,
    MIN_RECEPTION, SPEED, STRONG_RADIUS, TIME_LIMITS, Point, Reading, Robot,
)
from question2_certify import clip

ERROR = math.radians(1)
OPTICAL_CLEARANCE = IDENTIFY_RADIUS - 0.001
TRACK_RADIUS_SAMPLES = (MIN_RECEPTION + (np.arange(10) + 0.5) * ((MAX_RECEPTION - MIN_RECEPTION) / 10))**2
THREE_LOCAL_READS_RADIUS = IDENTIFY_RADIUS * (2 * math.cos(ERROR))**3


def offset(point: Point, axis: Point, distance: float) -> Point:
    return point[0] + distance * axis[0], point[1] + distance * axis[1]


def dot(first: Point, second: Point) -> float:
    return first[0] * second[0] + first[1] * second[1]


def ring(count: int, radius: float, angle: float = 0) -> tuple[Point, ...]:
    return tuple((radius * math.cos(angle + index * math.tau / count),
                  radius * math.sin(angle + index * math.tau / count))
                 for index in range(count))


def nearest_optical_order(position: Point, sites: list[Point]) -> list[Point]:
    remaining, order = sites.copy(), []
    while remaining:
        position = min(remaining, key=lambda point: math.dist(position, point))
        order.append(position)
        remaining.remove(position)
    return order


def optical_sample_times(position: Point, sites: list[Point], x: np.ndarray, y: np.ndarray) -> np.ndarray:
    times = np.full(len(x), np.inf)
    elapsed = 0.
    for station in sites:
        elapsed += math.dist(position, station) / SPEED + 3.
        distance = np.hypot(x - station[0], y - station[1])
        found = np.isinf(times) & (distance <= IDENTIFY_RADIUS)
        times[found] = elapsed + distance[found] / SPEED + 2.
        position = station
    return times


def intersect_half_circle(low, high, unconstrained, angle):
    """Keep the portion of an orientation arc inside a half-circle."""
    midpoint = (low + high) / 2
    centered = midpoint + (angle - midpoint + np.pi) % math.tau - np.pi
    new_low = np.where(unconstrained, angle - np.pi / 2, np.maximum(low, centered - np.pi / 2))
    new_high = np.where(unconstrained, angle + np.pi / 2, np.minimum(high, centered + np.pi / 2))
    return new_low, new_high


ARENA_POLYGON = list(ring(32, ARENA_RADIUS / math.cos(math.pi / 32)))
RANGE_NORMALS = ring(16, 1)


def survey_anchors(question: int, angle: float) -> tuple[Point, ...]:
    """A complete cover, including directional half-planes in question 4."""
    if question == 3:
        return ring(7, MIN_RECEPTION, angle)
    # Twelve boundary stations put the whole arena inside their convex hull
    # (twelve is the smallest regular ring whose inradius reaches 1800 m) and
    # one central station covers every interior point within the guaranteed
    # 1000 m reception radius.  The old double ring of twenty-four stations
    # swept the same disk twice.
    return ((0., 0.),) + ring(12, 1865, angle)


@dataclass
class Track:
    omnidirectional: bool = False
    polygon: list[Point] = field(default_factory=lambda: ARENA_POLYGON.copy())
    axis: Point = (0.0, 1.0)
    first_station: Point | None = None
    observed: set[Point] = field(default_factory=set)
    positive: list[Point] = field(default_factory=list)
    negative: list[Point] = field(default_factory=list)
    _expected_position: Point | None = field(default=None, init=False, repr=False)

    @property
    def cross_axis(self) -> Point:
        return self.axis[1], -self.axis[0]

    def add(self, position: Point, reading: Reading) -> None:
        self.observed.add(position)
        self._expected_position = None
        if reading.kind == "absent":
            self.negative.append(position)
            if self.omnidirectional:
                for previous in self.positive:
                    self._closer_to(previous, position)
                self._outside_minimum_range(position)
            return
        self.positive.append(position)
        if reading.kind == "strong":
            for normal in RANGE_NORMALS:
                self.polygon = clip(self.polygon, *normal, dot(position, normal) - STRONG_RADIUS - 1e-7)
        else:
            bearing = math.radians(reading.bearing_deg)
            if self.first_station is None:
                self.first_station = position
                self.axis = (math.cos(bearing), math.sin(bearing))
            low, high = bearing - ERROR - 1e-10, bearing + ERROR + 1e-10
            normals = ((-math.sin(low), math.cos(low)), (math.sin(high), -math.cos(high)))
            for normal in normals:
                self.polygon = clip(self.polygon, *normal, dot(position, normal) - 1e-7)
            for normal in RANGE_NORMALS:
                self.polygon = clip(self.polygon, *normal, dot(position, normal) - MAX_RECEPTION - 1e-7)
        if self.omnidirectional:
            for previous in self.negative:
                self._closer_to(position, previous)
                self._outside_minimum_range(previous)
        if not self.polygon:
            raise ArithmeticError("consistent bearings must retain the flatbread position")

    def _closer_to(self, detected: Point, missed: Point) -> None:
        nx, ny = detected[0] - missed[0], detected[1] - missed[1]
        cutoff = (dot(detected, detected) - dot(missed, missed)) / 2
        self.polygon = clip(self.polygon, nx, ny, cutoff - 1e-4)

    def _outside_minimum_range(self, station: Point) -> None:
        x0, x1, y0, y1 = self.bounds()
        px, py = dot(station, self.cross_axis), dot(station, self.axis)
        dx = max(abs(x0 - px), abs(x1 - px))
        if dx >= MIN_RECEPTION:
            return
        chord = math.sqrt(MIN_RECEPTION**2 - dx**2) - 1e-7
        low, high = py - chord, py + chord
        if y0 >= low:
            self.polygon = clip(self.polygon, *self.axis, high)
        elif y1 <= high:
            self.polygon = clip(self.polygon, -self.axis[0], -self.axis[1], -low)

    def bounds(self) -> tuple[float, float, float, float]:
        cross = self.cross_axis
        xs = [dot(point, cross) for point in self.polygon]
        ys = [dot(point, self.axis) for point in self.polygon]
        return min(xs), max(xs), min(ys), max(ys)

    def location(self) -> tuple[Point, float]:
        x0, x1, y0, y1 = self.bounds()
        center = offset(offset((0., 0.), self.cross_axis, (x0 + x1) / 2), self.axis, (y0 + y1) / 2)
        return center, math.hypot(x1 - x0, y1 - y0) / 2

    def route_estimate(self, center: Point, radius: float) -> Point:
        if radius < 40:
            return center
        if self._expected_position is not None:
            return self._expected_position
        x_sum = y_sum = area = 0.
        for first, second in zip(self.polygon, self.polygon[1:] + self.polygon[:1]):
            cross = first[0] * second[1] - first[1] * second[0]
            area += cross
            x_sum += (first[0] + second[0]) * cross
            y_sum += (first[1] + second[1]) * cross
        if abs(area) < 1e-7:
            return center
        estimate = ((center[0] + x_sum / (3 * area)) / 2, (center[1] + y_sum / (3 * area)) / 2)
        if self.omnidirectional:
            self._expected_position = self.omnidirectional_estimate(estimate)
        else:
            self._expected_position = self.directional_estimate(estimate)
        return self._expected_position

    def position_grid(self, columns: int, rows: int) -> tuple[np.ndarray, np.ndarray]:
        x0, x1, y0, y1 = self.bounds()
        xs = x0 + (np.arange(columns) + 0.5) * ((x1 - x0) / columns)
        ys = y0 + (np.arange(rows) + 0.5) * ((y1 - y0) / rows)
        xx, yy = np.meshgrid(xs, ys)
        ux, uy = self.cross_axis
        vx, vy = self.axis
        px, py = (xx * ux + yy * vx).ravel(), (xx * uy + yy * vy).ravel()
        vertices = np.asarray(self.polygon)
        edges = np.roll(vertices, -1, axis=0) - vertices
        signed = edges[:, 0, None] * (py - vertices[:, 1, None]) - edges[:, 1, None] * (px - vertices[:, 0, None])
        allowed = np.all(signed >= -1e-5, axis=0) & (px**2 + py**2 <= ARENA_RADIUS**2)
        return px[allowed], py[allowed]

    def omnidirectional_estimate(self, fallback: Point) -> Point:
        """Weight positions by the length of the compatible reception-radius interval."""
        px, py, weight = self.omnidirectional_samples(7, 28)
        if not weight.any():
            return fallback
        return float(np.average(px, weights=weight)), float(np.average(py, weights=weight))

    def omnidirectional_samples(self, columns: int, rows: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        px, py = self.position_grid(columns, rows)
        low = np.full_like(px, MIN_RECEPTION)
        high = np.full_like(px, MAX_RECEPTION)
        for x, y in self.positive:
            low = np.maximum(low, np.hypot(px - x, py - y))
        for x, y in self.negative:
            high = np.minimum(high, np.hypot(px - x, py - y))
        return px, py, np.maximum(0, high - low)

    def directional_estimate(self, fallback: Point) -> Point:
        """Weight candidate positions using the same reception radius and heading at every stop."""
        px, py = self.position_grid(5, 21)
        if not len(px):
            return fallback
        shape = (len(px), len(TRACK_RADIUS_SAMPLES))
        omni = np.ones(shape, dtype=bool)
        possible = omni.copy()
        unconstrained = np.ones(shape, dtype=bool)
        low, high = np.zeros(shape), np.zeros(shape)
        for hit, stations in ((True, self.positive), (False, self.negative)):
            for x, y in stations:
                dx, dy = x - px, y - py
                in_range = (dx**2 + dy**2)[:, None] <= TRACK_RADIUS_SAMPLES
                if hit:
                    omni &= in_range
                    possible &= in_range
                else:
                    omni &= ~in_range
                angle = (np.arctan2(dy, dx) + (0 if hit else np.pi))[:, None]
                new_low, new_high = intersect_half_circle(low, high, unconstrained, angle)
                low = np.where(in_range, new_low, low)
                high = np.where(in_range, new_high, high)
                unconstrained &= ~in_range
        weight = (omni + possible * np.maximum(0, high - low) / math.tau).sum(axis=1)
        if not weight.any():
            return fallback
        return float(np.average(px, weights=weight)), float(np.average(py, weights=weight))

    def angular_span(self, station: Point, center: Point) -> float:
        if math.dist(station, center) < 0.01:
            return math.tau
        base = math.atan2(center[1] - station[1], center[0] - station[0])
        angles = [math.remainder(math.atan2(py - station[1], px - station[0]) - base, math.tau)
                  for px, py in self.polygon]
        return max(angles) - min(angles)

    def identify_sites(self, current: Point) -> list[Point]:
        center, radius = self.location()
        if radius <= OPTICAL_CLEARANCE:
            if all(math.dist(current, point) <= OPTICAL_CLEARANCE for point in self.polygon):
                return [current]
            if math.dist(current, center) <= 1e-9:
                return [center]
            bottom, top = 0., 1.
            for _ in range(14):
                ratio = (bottom + top) / 2
                position = (center[0] + ratio * (current[0] - center[0]),
                            center[1] + ratio * (current[1] - center[1]))
                if all(math.dist(position, point) <= OPTICAL_CLEARANCE for point in self.polygon):
                    bottom = ratio
                else:
                    top = ratio
            return [(center[0] + bottom * (current[0] - center[0]),
                     center[1] + bottom * (current[1] - center[1]))]

        x0, x1, y0, y1 = self.bounds()
        nx = max(1, math.ceil((x1 - x0) / (math.sqrt(2) * OPTICAL_CLEARANCE)))
        dx = (x1 - x0) / nx
        max_height = 2 * math.sqrt(OPTICAL_CLEARANCE**2 - (dx / 2)**2)
        ny = max(1, math.ceil((y1 - y0) / max_height))
        dy = (y1 - y0) / ny
        cross = self.cross_axis
        sites = []
        for j in range(ny):
            bottom, top = y0 + j * dy, y0 + (j + 1) * dy
            row = clip(clip(self.polygon, *self.axis, bottom - 1e-7),
                       -self.axis[0], -self.axis[1], -top - 1e-7)
            for i in range(nx):
                left, right = x0 + i * dx, x0 + (i + 1) * dx
                cell = clip(clip(row, *cross, left - 1e-7), -cross[0], -cross[1], -right - 1e-7)
                if cell:
                    sites.append(offset(offset((0., 0.), cross, (left + right) / 2), self.axis, (bottom + top) / 2))
        return sites


class UnknownCover:
    """Area and half-plane samples rank survey stops. Anchors certify coverage."""

    def __init__(self, size: int = 1024) -> None:
        index = np.arange(size) + 0.5
        angle = 2 * np.pi * (index * 0.6180339887498949 % 1)
        radius = ARENA_RADIUS * np.sqrt(index / size)
        self.x = radius * np.cos(angle)
        self.y = radius * np.sin(angle)
        receive = MIN_RECEPTION + (MAX_RECEPTION - MIN_RECEPTION) * (index * 0.4142135623730951 % 1)
        self.radius_squared = receive**2
        self.remaining = np.ones(size, dtype=bool)

    def visible(self, station: Point) -> np.ndarray:
        dx, dy = station[0] - self.x, station[1] - self.y
        return dx**2 + dy**2 <= self.radius_squared

    def gain(self, station: Point) -> float:
        return float(np.mean(self.remaining & self.visible(station)))

    def add(self, station: Point) -> None:
        self.remaining &= ~self.visible(station)

    def remaining_count(self, found: int) -> float:
        if found >= MAX_FLATBREADS:
            return 0.
        unexplored = max(1e-8, float(self.remaining.mean()))
        counts = range(max(10, found), MAX_FLATBREADS + 1)
        weights = [math.comb(count, found) * unexplored**(count - found) for count in counts]
        return sum((count - found) * weight for count, weight in zip(counts, weights)) / sum(weights)


class DirectionalCover(UnknownCover):
    """Integrate the remaining orientation arc exactly at each position and range sample."""

    def __init__(self, size: int = 1536) -> None:
        super().__init__(size)
        self.never_in_range = np.ones(size, dtype=bool)
        self.low = np.zeros(size)
        self.high = np.zeros(size)
        self.remaining = np.ones(size)
        self.geometry: dict[Point, tuple[np.ndarray, np.ndarray, np.ndarray]] = {}
        self.gains: dict[Point, float] = {}
        sectors = np.floor((np.arctan2(self.y, self.x) % math.tau) * (12 / math.tau)).astype(int)
        self.groups = sectors + 12 * (self.x**2 + self.y**2 > 1250**2)

    def after(self, station: Point) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        if station not in self.geometry:
            dx, dy = station[0] - self.x, station[1] - self.y
            self.geometry[station] = (super().visible(station), np.arctan2(dy, dx) + np.pi, (dx == 0) & (dy == 0))
        visible, back, coincident = self.geometry[station]
        new_low, new_high = intersect_half_circle(self.low, self.high, self.never_in_range, back)
        low = np.where(visible, new_low, self.low)
        high = np.where(visible, new_high, self.high)
        high = np.where(coincident, low, high)
        unseen = self.never_in_range & ~visible
        mass = np.where(unseen, 1., np.maximum(0., high - low) / (2 * math.tau))
        return unseen, low, high, mass

    def gain(self, station: Point) -> float:
        if station not in self.gains:
            self.gains[station] = float(np.mean(self.remaining - self.after(station)[-1]))
        return self.gains[station]

    def add(self, station: Point) -> None:
        self.never_in_range, self.low, self.high, self.remaining = self.after(station)
        self.gains.clear()

    def likely_receivers(self) -> tuple[Point, ...]:
        """Propose receivers close to the largest remaining position/heading groups."""
        weights = np.bincount(self.groups, weights=self.remaining, minlength=24)
        stations = []
        for group in np.argsort(weights)[-5:]:
            if weights[group] <= 0.001:
                continue
            members = self.groups == group
            mass = self.remaining[members]
            center = (float(np.average(self.x[members], weights=mass)),
                      float(np.average(self.y[members], weights=mass)))
            stations.append(center)
            headings = (self.low[members] + self.high[members]) / 2
            angle_mass = mass * ~self.never_in_range[members]
            vx = float(np.sum(angle_mass * np.cos(headings)))
            vy = float(np.sum(angle_mass * np.sin(headings)))
            if math.hypot(vx, vy) > 0.1 * weights[group]:
                norm = math.hypot(vx, vy)
                axis = (vx / norm, vy / norm)
                stations.extend(offset(center, axis, distance) for distance in (250., 580.))
        # Round proposed receivers to a finite grid so fallback progress
        # remains finite even if positions are repeatedly reweighted.
        return tuple(dict.fromkeys((round(x / 50) * 50., round(y / 50) * 50.) for x, y in stations))

    def choose_late_survey(self, position: Point, options: tuple[Point, ...], sweep_seconds: float) -> Point | None:
        """Compare a sweep with two sequential sweeps when finding a final signal."""
        residual = float(self.remaining.mean())
        if not 0 < residual <= 0.12:
            return None
        stations = [point for point in options if self.gain(point) > 1e-8 * residual]
        if not stations:
            return None

        gain = np.array([self.gain(point) / residual for point in stations])
        durations = np.array([math.dist(position, point) / SPEED + sweep_seconds for point in stations])
        single_rates = gain / durations
        # Positions already eliminated by earlier sweeps cannot contribute to either sweep.
        possible = self.remaining > 0
        feasible_mass = residual * len(self.remaining)
        visible, back, coincident = (np.stack(arrays)[:, possible]
                                     for arrays in zip(*(self.geometry[point] for point in stations)))
        best_rate = -1.
        best_point = None

        for first in np.argsort(single_rates)[-8:]:
            point = stations[first]
            unseen, low, high, remaining = (part[possible] for part in self.after(point))
            second_low, second_high = intersect_half_circle(low, high, unseen, back)
            after_two = np.where(visible, np.maximum(0., second_high - second_low) / (2 * math.tau), remaining)
            after_two = np.where(coincident, 0., after_two)
            discovered = np.clip(1 - after_two.sum(axis=1) / feasible_mass, 0., 1.)
            next_durations = np.array([math.dist(point, other) / SPEED + sweep_seconds for other in stations])
            # Pay for the second sweep only if the first has no new signal.
            pair_rates = discovered / (durations[first] + (1 - gain[first]) * next_durations)
            pair_rates[first] = -1
            value = max(single_rates[first], float(pair_rates.max()))
            if value > best_rate:
                best_rate, best_point = value, point
        return best_point


def covered_omni(surveys: set[Point]) -> bool:
    """Check coverage from the origin to the perimeter by radial intervals."""
    if (0., 0.) not in surveys:
        return False
    intervals = []
    for x, y in surveys:
        distance = math.hypot(x, y)
        if not distance:
            continue
        cosine = max((distance**2 + radius**2 - MIN_RECEPTION**2) / (2 * distance * radius)
                     for radius in (MIN_RECEPTION, ARENA_RADIUS))
        if cosine >= 1:
            continue
        spread = math.acos(cosine)
        angle = math.atan2(y, x) % math.tau
        left, right = angle - spread, angle + spread
        intervals.append((max(0., left), min(math.tau, right)))
        if left < 0:
            intervals.append((left + math.tau, math.tau))
        if right > math.tau:
            intervals.append((0., right - math.tau))
    edge = 0.
    for left, right in sorted(intervals):
        if left > edge:
            return False
        edge = max(edge, right)
    return edge >= math.tau


class Search:
    def __init__(self, robot: Robot, question: int) -> None:
        self.robot = robot
        self.question = question
        self.tracks: dict[int, Track] = {}
        self.eaten: set[int] = set()
        self.unknown = set(CHANNELS)
        self.scouted: set[Point] = set()
        self.confirmation_route: list[Point] = []
        self.cover = UnknownCover() if question == 3 else DirectionalCover()

    def observe(self, channel: int) -> None:
        position = self.robot.position()
        reading = self.robot.listen(channel)
        if channel in self.tracks:
            self.tracks[channel].add(position, reading)
        elif reading.kind != "absent":
            self.unknown.remove(channel)
            track = Track(omnidirectional=self.question == 3, observed=set(self.scouted), negative=list(self.scouted))
            track.add(position, reading)
            self.tracks[channel] = track

    def scout(self, station: Point) -> None:
        self.robot.move(station)
        previous = tuple(self.tracks)
        for channel in sorted(self.unknown, key=lambda ch: (ch != self.robot.channel(), ch)):
            if len(self.eaten) + len(self.tracks) == MAX_FLATBREADS:
                break
            self.observe(channel)
        self.scouted.add(station)
        self.cover.add(station)
        for channel in previous:
            track = self.tracks[channel]
            center, radius = track.location()
            if (station not in track.observed and radius > 14 and math.dist(station, center) <= 1200
                    and track.angular_span(station, center) > 3.0 * ERROR
                    and self.worth_refining_after_survey(track, center, radius)):
                self.observe(channel)

    def worth_refining_after_survey(self, track: Track, center: Point, radius: float) -> bool:
        return True

    def opportunistic_scout(self, station: Point) -> None:
        found = len(self.tracks) + len(self.eaten)
        if found >= MAX_FLATBREADS or station in self.scouted:
            return
        unexplored = max(1e-8, float(self.cover.remaining.mean()))
        expectation = self.cover.gain(station) / unexplored * self.cover.remaining_count(found)
        if expectation >= 0.60:
            self.scout(station)

    def local_station(self, track: Track, center: Point, radius: float) -> Point | None:
        position = self.robot.position()
        if self.question == 4:
            center = track.route_estimate(center, radius)
        cross = track.cross_axis
        first = track.first_station
        candidates = [position]
        for sign in (-1, 1):
            side = sign * min(150, max(31, radius * 0.30))
            candidates.append(offset(offset(center, track.axis, -min(120, radius * 0.25)), cross, side))
            if first is not None and len(track.positive) == 1:
                candidates.append(offset(offset(first, track.axis, 425), cross, sign * 150))

        def score(station: Point) -> float:
            span = track.angular_span(station, center)
            separation = math.dist(station, center)
            extra_distance = math.dist(position, station) + separation - math.dist(position, center)
            no_reception_penalty = 0.
            if self.question == 4 and first is not None:
                approach = (station[0] - center[0], station[1] - center[1])
                previous = (first[0] - center[0], first[1] - center[1])
                if dot(approach, previous) < 0:
                    no_reception_penalty = 10.
            return extra_distance / SPEED + 45 * min(1., 2 * ERROR / span) + no_reception_penalty

        valid = [station for station in candidates if station not in track.observed
                 and math.dist(station, center) < MIN_RECEPTION and track.angular_span(station, center) > 2.1 * ERROR]
        return min(valid, key=score) if valid else None

    def collect(self, channel: int) -> None:
        track = self.tracks[channel]
        if self.question == 4 and self.collect_directional_local(channel, track):
            return
        if self.question == 4 and len(track.positive) == 1 and track.location()[1] > 90:
            for _ in range(3):
                self.directional_pair(channel, track)
                if len(track.positive) > 1 or track.location()[1] <= 65:
                    break
        probed_on_way = False
        checked_optical: list[Point] = []
        contact_sites = None
        for _ in range(2):
            center, radius = track.location()
            if radius <= 29:
                break
            station = self.local_station(track, center, radius)
            if station is None:
                break
            contact_sites = self.contact_before_bearing(channel, track, station)
            if contact_sites is not None:
                break
            if self.question == 4 and not probed_on_way and radius <= 60 and len(track.positive) >= 2:
                probe = self.contact_on_segment(track.route_estimate(center, radius), station)
                if probe is not None:
                    probed_on_way = True
                    if self.identify_and_eat(channel, probe):
                        return
                    checked_optical.append(probe)
            self.robot.move(station)
            self.opportunistic_scout(station)
            if station not in track.observed:
                self.observe(channel)

        if self.question == 4:
            contact = self.guaranteed_contact(track, self.robot.position())
            if contact is not None and self.identify_and_eat(channel, contact.point):
                return
        sites = track.identify_sites(self.robot.position()) if contact_sites is None else contact_sites
        if self.question == 4 and len(sites) > 14 and self.has_weak_bearing_baseline(track):
            if len(sites) <= 40:
                # A moderate search region can yield quickly at the closest optical sites.
                for _ in range(2):
                    site = min(sites, key=lambda point: math.dist(self.robot.position(), point))
                    sites.remove(site)
                    if self.identify_and_eat(channel, site):
                        return
                    checked_optical.append(site)
            for _ in range(3):
                _, radius = track.location()
                if radius <= 90:
                    break
                self.directional_pair(channel, track, sweep_unknown=False)
                if track.location()[1] >= radius - 1e-5:
                    break
            sites = [site for site in track.identify_sites(self.robot.position()) if site not in checked_optical]
        if self.question == 4:
            tour = self.choose_optical_tour(track, sites, checked_optical)
            if tour is not None:
                for site in tour.sites:
                    if self.identify_and_eat(channel, site):
                        return
                sites = [site for site in sites if site not in tour.sites and site not in checked_optical]
        while sites:
            position = self.robot.position()
            site = min(sites, key=lambda point: math.dist(position, point)) if contact_sites is None else sites[0]
            sites.remove(site)
            if self.identify_and_eat(channel, site):
                return
        raise ArithmeticError("optical sites must cover the tracked flatbread")

    @staticmethod
    def guaranteed_contact(track: Track, position: Point) -> OpticalFinish | None:
        """Only change optical plans when beacon shadows enable a one-stop finish."""
        direct = optical_finish(position, track.polygon)
        if direct is not None or not track.positive or track.location()[1] > THREE_LOCAL_READS_RADIUS:
            return direct
        polygon = track.polygon
        if len(track.positive) >= 2:
            for previous_miss in track.negative:
                polygon = narrow_after_miss(polygon, previous_miss, track.positive)
        polygon = narrow_after_miss_pair(polygon, track.positive, track.negative)
        if polygon is track.polygon:
            return None
        return optical_finish(position, polygon)

    def choose_optical_tour(self, track: Track, sites: list[Point], checked: list[Point]) -> OpticalTour | None:
        from flatbread_q4_belief import BearingBelief

        if len(sites) <= 1:
            return None
        position = self.robot.position()
        strip = strip_optical_tour(position, track.polygon, track.axis, checked)
        if strip is None and len(sites) > 9:
            return None
        belief = BearingBelief(track, position_grid=(9, 32))
        x, y = belief.points.T
        weights = belief.weights.copy()
        for a, b in checked:
            weights[np.hypot(x - a, y - b) <= IDENTIFY_RADIUS] = 0.
        active = weights > 0
        if not active.any():
            return None
        ordinary = nearest_optical_order(position, [point for point in sites if point not in checked])
        path = [position, *ordinary]
        budget = (sum(math.dist(a, b) for a, b in zip(path, path[1:])) / SPEED
                  + 3. * len(ordinary) + IDENTIFY_RADIUS / SPEED + 2. + 1e-8)
        baseline = float(weights[active] @ optical_sample_times(position, ordinary, x[active], y[active])
                         / weights[active].sum())
        posterior = [((float(a), float(b)), float(weight))
                     for a, b, weight in zip(x[active], y[active], weights[active])]
        catalogs = [tuple(sites)]
        if strip is not None:
            catalogs.extend((strip.sites, tuple(dict.fromkeys((*sites, *strip.sites)))))
        improved = []
        for catalog in dict.fromkeys(catalogs):
            tour = shortest_optical_tour(position, track.polygon, catalog, checked, posterior=posterior,
                                         budget_seconds=budget, visit_limit=len(ordinary) - 1)
            if tour is not None and tour.expected_seconds is not None and tour.expected_seconds < baseline - .05:
                improved.append(tour)
        selected = min(improved, key=lambda tour: (tour.expected_seconds, tour.worst_seconds), default=None)
        reference = selected.sites if selected is not None else tuple(ordinary)
        complete_catalog = catalogs[-1]
        proof = certified_contact_policy(position, track.polygon, complete_catalog, checked)
        if proof is None or not proof.optimal_order_proved:
            return selected
        if proof.sites == reference:
            return OpticalTour(proof.sites, proof.upper_seconds,
                               selected.expected_seconds if selected is not None else baseline)
        reference_time = certified_contact_policy(position, track.polygon, reference, checked, fixed_order=True)
        if reference_time is None or proof.upper_seconds >= reference_time.lower_seconds:
            return selected
        if not contact_dominates(position, track.polygon, proof.sites, reference, checked):
            return selected
        expected = float(weights[active] @ optical_sample_times(position, list(proof.sites), x[active], y[active])
                         / weights[active].sum())
        reference_expected = selected.expected_seconds if selected is not None else baseline
        if expected > reference_expected + 1e-8:
            return selected
        return OpticalTour(proof.sites, proof.upper_seconds, expected)

    def collect_directional_local(self, channel: int, track: Track) -> bool:
        """Use certified probes when a likely miss makes a speculative bearing costly."""
        position = self.robot.position()
        contact = self.guaranteed_contact(track, position)
        if contact is not None:
            return self.identify_and_eat(channel, contact.point)
        center, radius = track.location()
        if len(track.positive) < 2 or radius > THREE_LOCAL_READS_RADIUS:
            return False
        ordinary = self.local_station(track, center, radius)
        if ordinary is None:
            return False
        budget = (math.dist(position, ordinary) / SPEED + 5. + (channel != self.robot.channel())
                  + self.directional_miss_cost(track, ordinary))

        for _ in range(3):
            plan = smallest_bearing_disk(position, track.polygon, track.positive, track.axis, radius - .01,
                                         budget, switch_needed=channel != self.robot.channel())
            if plan is None:
                return False
            transect = optimize_bearing_transect(position, track.polygon, track.positive, track.axis, plan.radius_m,
                                                switch_needed=channel != self.robot.channel())
            if (transect is not None and transect.plan.worst_seconds - transect.lower_seconds <= .05
                    and transect.plan.worst_seconds < plan.worst_seconds - .05
                    and all(station not in track.positive for station in transect.plan.sites)):
                plan = transect.plan
            if any(station in track.positive for station in plan.sites):
                return False
            if len(plan.sites) == 2 and all(station not in track.negative for station in plan.sites):
                plan = self.expected_probe_order(track, position, plan, budget, channel != self.robot.channel())

            hits = len(track.positive)
            for station in plan.sites:
                if station in track.negative:
                    continue
                self.robot.move(station)
                self.observe(channel)
                if len(track.positive) > hits:
                    break
            else:
                if plan.negative_cut is not None:
                    normal, cutoff = plan.negative_cut
                    reduced = clip(track.polygon, -normal[0], -normal[1], -cutoff - 1e-5)
                    if reduced:
                        track.polygon = reduced
                        track._expected_position = None

            position = self.robot.position()
            contact = self.guaranteed_contact(track, position)
            if contact is not None:
                return self.identify_and_eat(channel, contact.point)
            _, updated_radius = track.location()
            if updated_radius >= radius - .01:
                return False
            radius = updated_radius
            sites = track.identify_sites(position)
            order = route_order(position, sites)
            path = [position, *(sites[index] for index in order)]
            budget = (sum(math.dist(a, b) for a, b in zip(path, path[1:])) / SPEED
                      + 3. * len(sites) + IDENTIFY_RADIUS / SPEED - 3.)
        return False

    @staticmethod
    def expected_probe_order(track: Track, position: Point, plan: BearingFinish, time_budget: float,
                             switch_needed: bool) -> BearingFinish:
        """Compare both orders using the extra trip only in worlds where the first misses."""
        from flatbread_q4_belief import BearingBelief, BearingSite

        belief = BearingBelief(track, position_grid=(9, 32))
        if not belief.total:
            return plan
        first, second = (belief.site(point) for point in plan.sites)
        next_stop = 5. + math.dist(first.point, second.point) / SPEED
        reverse_worst = math.dist(position, second.point) / SPEED + 5. + switch_needed + next_stop
        if reverse_worst > time_budget:
            return plan
        reversed_plan = replace(plan, sites=plan.sites[::-1], worst_seconds=reverse_worst)
        if plan.radius_m < IDENTIFY_RADIUS:
            from flatbread_q4_beacon_policy import certified_beacon_time

            forward = certified_beacon_time(position, track, plan, switch_needed=switch_needed)
            reverse = certified_beacon_time(position, track, reversed_plan, switch_needed=switch_needed)
            if forward.upper_seconds < reverse.lower_seconds:
                return plan
            if reverse.upper_seconds < forward.lower_seconds:
                return reversed_plan

        def expectation(a: BearingSite, b: BearingSite) -> float:
            reached = a.hearing_mass
            missed = np.maximum(0., belief.weights - reached)
            continuation = reached @ (a.distance / SPEED) + missed @ (next_stop + b.distance / SPEED)
            return math.dist(position, a.point) / SPEED + float(continuation / belief.total)

        if expectation(second, first) < expectation(first, second) - .05:
            return reversed_plan
        return plan

    @staticmethod
    def directional_miss_cost(track: Track, receiver: Point) -> float:
        """Estimate extra optical work after a missed bearing from compatible worlds."""
        from flatbread_q4_belief import BearingBelief

        belief = BearingBelief(track, position_grid=(9, 32))
        if not belief.total:
            return 0.
        x, y = belief.points.T
        misses = np.maximum(0., belief.weights - belief.site(receiver).hearing_mass)
        if not misses.any():
            return 0.

        sites = nearest_optical_order(receiver, track.identify_sites(receiver))
        times = optical_sample_times(receiver, sites, x, y)
        supported = (misses > 0) & np.isfinite(times)
        direct = np.hypot(x[supported] - receiver[0], y[supported] - receiver[1]) / SPEED + 5.
        return float(misses[supported] @ (times[supported] - direct) / belief.total)

    def contact_before_bearing(self, channel: int, track: Track, station: Point) -> list[Point] | None:
        return None

    @staticmethod
    def has_weak_bearing_baseline(track: Track) -> bool:
        """Identify bearing directions that overlap within the combined measurement error."""
        if len(track.positive) < 2:
            return False
        position = track.route_estimate(*track.location())
        if any(math.dist(position, station) <= IDENTIFY_RADIUS for station in track.positive):
            return False
        directions = [math.atan2(y - position[1], x - position[0]) for x, y in track.positive]
        relative = [math.remainder(angle - directions[0], math.tau) for angle in directions]
        return max(relative) - min(relative) <= 2 * ERROR

    def contact_on_segment(self, estimate: Point, destination: Point) -> Point | None:
        """Propose an optical stop without adding distance to the planned segment."""
        position = self.robot.position()
        length = math.dist(position, destination)
        if length <= IDENTIFY_RADIUS:
            return None
        direction = ((destination[0] - position[0]) / length, (destination[1] - position[1]) / length)
        relative = (estimate[0] - position[0], estimate[1] - position[1])
        advance = max(0., dot(direction, relative))
        if advance > length - IDENTIFY_RADIUS:
            return None
        probe = offset(position, direction, advance)
        return probe if math.dist(probe, estimate) <= IDENTIFY_RADIUS / 2 else None

    def identify_and_eat(self, channel: int, site: Point) -> bool:
        self.robot.move(site)
        found = self.robot.identify(channel)
        if found is None:
            return False
        self.robot.move(found)
        if not self.robot.eat(channel):
            raise ArithmeticError("contact collection failed at the identified position")
        self.eaten.add(channel)
        del self.tracks[channel]
        self.opportunistic_scout(found)
        if self.question == 4:
            self.refine_at_contact(found)
        return True

    def refine_at_contact(self, station: Point) -> None:
        """Use a collection stop for one other bearing when the geometry is favorable."""
        choices = []
        for channel, track in self.tracks.items():
            if station in track.observed:
                continue
            center, radius = track.location()
            if radius < 62 or math.dist(station, center) > 1110:
                continue
            span = track.angular_span(station, center)
            if span < 4 * ERROR:
                continue
            direction = (station[0] - center[0], station[1] - center[1])
            if any(dot((point[0] - center[0], point[1] - center[1]), direction) >= 0 for point in track.positive):
                choices.append((radius * (1 - 2 * ERROR / span), channel))
        if choices:
            self.observe(max(choices)[1])

    def directional_pair(self, channel: int, track: Track, *, sweep_unknown: bool = True) -> None:
        """Keep at least one receiver in the beam for every sufficiently far point."""
        first = track.first_station
        if first is None:
            return
        cross = track.cross_axis
        _, _, y0, y1 = track.bounds()
        first_y = dot(first, track.axis)
        advance = (y0 + y1) / 2 - first_y
        center, radius = track.location()
        likely = dot(track.route_estimate(center, radius), track.axis) - first_y
        if 25 < likely < advance - 100:
            # Reuse the posterior when the signal history favors a closer
            # target. The two-station exclusion still uses the actual advance.
            advance = likely
        if advance <= 25:
            return
        side = max(advance * math.tan(ERROR + 1e-10), min(150., 0.30 * advance)) + 1e-4
        midpoint = offset(first, track.axis, advance)
        stations = [offset(midpoint, cross, sign * side) for sign in (-1, 1)]
        if any(station in track.positive for station in stations):
            return
        position = self.robot.position()
        for station in sorted(stations, key=lambda point: math.dist(position, point)):
            if station in track.observed:
                continue
            self.robot.move(station)
            positives = len(track.positive)
            if sweep_unknown:
                self.opportunistic_scout(station)
            if station not in track.observed:
                self.observe(channel)
            if len(track.positive) > positives:
                return
        if all(station in track.negative for station in stations):
            track.polygon = clip(track.polygon, -track.axis[0], -track.axis[1], -dot(midpoint, track.axis) - 1e-6)
            track._expected_position = None

    def arrange_surveys(self, position: Point, route: list[tuple[int | None, Point]],
                        required: list[Point], extras: tuple[Point, ...], found: int) -> None:
        if not required:
            return
        elapsed_seconds = self.robot.elapsed_seconds
        if (self.question == 4 and not route and elapsed_seconds is not None
                and elapsed_seconds() >= MAX_FLATBREADS * TIME_LIMITS[4]):
            # Any remaining collection is now beyond the longest possible deadline.
            if not self.confirmation_route:
                self.confirmation_route, _ = plan_confirmation_route(position, required)
            route.append((None, self.confirmation_route.pop(0)))
            return
        self.confirmation_route.clear()
        remaining = self.cover.remaining
        expected = self.cover.remaining_count(found)
        estimates = [(track, *track.location()) for track in self.tracks.values()]
        candidates = []
        inferred = ()
        if isinstance(self.cover, DirectionalCover) and not route and self.cover.remaining.mean() <= 0.24:
            inferred = self.cover.likely_receivers()
            available = tuple(dict.fromkeys(point for point in (*required, *extras, *inferred)
                                            if point not in self.scouted))
            planned = self.cover.choose_late_survey(position, available, 6 * len(self.unknown))
            if planned is not None:
                route.append((None, planned))
                return
        for point in (*required, *extras, *inferred):
            if point in self.scouted:
                continue
            refinement = 0.
            for track, center, radius in estimates:
                if radius <= 25 or point in track.observed or math.dist(point, center) > 1200:
                    continue
                span = track.angular_span(point, center)
                if span > 3 * ERROR:
                    refinement += min(1., (radius - 20) / 250) * (1 - 2 * ERROR / span)
            if self.question == 3:
                visible = remaining & self.cover.visible(point)
            else:
                visible = self.cover.gain(point)
            candidates.append((point, visible, refinement))
        residual = max(1e-8, float(np.mean(remaining)))
        for _ in range(2 if self.question == 3 else 1):
            best = None
            route_points = [position, *(point for _, point in route)]
            for station, visible, refinement in candidates:
                if any(channel is None and station == point for channel, point in route):
                    continue
                gain = np.mean(remaining & visible) if self.question == 3 else visible
                discovered = gain / residual * expected
                benefit = discovered + 0.65 * refinement
                if route and benefit < 0.40:
                    continue
                distance_from_start = 0.
                for leg, before in enumerate(route_points):
                    detour = math.dist(before, station)
                    if leg + 1 < len(route_points):
                        after = route_points[leg + 1]
                        direct = math.dist(before, after)
                        detour += math.dist(station, after) - direct
                    cost = 6 * len(self.unknown) + (detour + 0.16 * distance_from_start) / SPEED
                    value = benefit / cost
                    if best is None or value > best[0]:
                        best = (value, leg, station, visible)
                    if leg + 1 < len(route_points):
                        distance_from_start += direct
            if best is None or best[0] <= 0:
                break
            _, leg, station, visible = best
            route.insert(leg, (None, station))
            if self.question == 3:
                remaining = remaining & ~visible
        if not route:
            station = min(required, key=lambda point: math.dist(position, point))
            route.append((None, station))

    def run(self) -> None:
        origin = self.robot.position()
        self.scout(origin)
        initial_direction = 0.
        if self.tracks:
            closest = min(self.tracks.values(), key=lambda track: math.dist(origin, track.location()[0]))
            cx, cy = closest.location()[0]
            initial_direction = math.atan2(cy, cx)
        anchors = survey_anchors(self.question, initial_direction)
        if self.question == 3:
            extras = ring(14, 1120, initial_direction) + ring(14, 1400, initial_direction + math.tau / 28)
        else:
            extras = ring(16, 1450, initial_direction) + ring(16, 1930, initial_direction + math.tau / 32)

        while len(self.eaten) < MAX_FLATBREADS:
            position = self.robot.position()
            found = len(self.tracks) + len(self.eaten)
            stops = [station for station in anchors if station not in self.scouted] if found < MAX_FLATBREADS else []
            if self.question == 3:
                remaining = set(stops)
                for station in sorted(stops, key=lambda point: math.dist(position, point), reverse=True):
                    if covered_omni(self.scouted | (remaining - {station})):
                        remaining.remove(station)
                stops = [station for station in stops if station in remaining]
            targets = []
            for channel, track in self.tracks.items():
                center, radius = track.location()
                targets.append((channel, track.route_estimate(center, radius)))
            order = route_order(position, [point for _, point in targets])
            route = [targets[index] for index in order]
            self.arrange_surveys(position, route, stops, extras, found)
            if not route:
                return
            channel, destination = route[0]
            if channel is None:
                self.scout(destination)
            else:
                self.collect(channel)


def solve(robot: Robot, question: int) -> None:
    if question == 3:
        from flatbread_q3 import solve_q3

        solve_q3(robot)
    elif question == 4:
        Search(robot, question).run()
    else:
        raise ValueError("question must be 3 or 4")
