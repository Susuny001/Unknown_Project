"""Build the exact route problem from the machine dog's observations."""

from __future__ import annotations

from dataclasses import dataclass
from fractions import Fraction
from itertools import count

from flatbread_q4_bands import JointBearingRegion, bearing_bands, elementary_intervals
from flatbread_q4_coverage import CoverageWitness
from flatbread_q4_exact import Action, ExactCoverageRoute, Implication, plan_exact_coverage_route, plan_exact_route
from flatbread_q4_single import plan_single_bearing
from flatbread_search import Track
from flatbread_simulator import IDENTIFY_RADIUS, Point
from minimum_disk import minimum_disk


# pi < 355/113 and cos(x) >= 1 - x*x/2 give a radius below
# IDENTIFY_RADIUS * (2*cos(1 degree))**3 without rounding it upward.
HANDOFF_RADIUS = Fraction(IDENTIFY_RADIUS) * (2 - Fraction(355, 113 * 180)**2)**3


@dataclass(frozen=True)
class Waypoint:
    kind: str
    point: Point
    channel: int | None = None


@dataclass(frozen=True)
class ExactSnapshot:
    start: Point
    channel: int
    actions: tuple[Action, ...]
    waypoints: tuple[Waypoint, ...]
    required: int
    completed: int
    implications: tuple[Implication, ...]
    sweep_indices: frozenset[int]
    prior_sweeps: tuple[Point, ...]
    require_survey: bool
    single_bearing: tuple[JointBearingRegion, int] | None = None
    cover_basis: frozenset[int] = frozenset()

    def solve(self, *, state_limit: int | None = None, witness_limit: int | None = None,
              prior_witnesses: tuple[CoverageWitness, ...] = ()) -> ExactCoverageRoute:
        if self.require_survey:
            return plan_exact_coverage_route(
                self.start, self.actions, self.required, self.sweep_indices, self.prior_sweeps,
                current_channel=self.channel, state_limit=state_limit, witness_limit=witness_limit,
                implications=self.implications, completed=self.completed, prior_witnesses=prior_witnesses,
                cover_basis=self.cover_basis,
            )
        if self.single_bearing is None:
            route = plan_exact_route(self.start, self.actions, self.required, current_channel=self.channel,
                                     state_limit=state_limit, implications=self.implications, completed=self.completed)
        else:
            region, pickup = self.single_bearing
            route = plan_single_bearing(self.start, self.channel, region, self.actions, pickup, state_limit)
        return ExactCoverageRoute(route, (), True)


def geometric_center(polygon: list[Point]) -> Point:
    vertices = tuple(tuple(map(Fraction, point)) for point in polygon)
    pairs = zip(vertices, (*vertices[1:], vertices[0]))
    cross_sum = x_sum = y_sum = Fraction(0)
    for (x1, y1), (x2, y2) in pairs:
        cross = x1 * y2 - y1 * x2
        cross_sum += cross
        x_sum += (x1 + x2) * cross
        y_sum += (y1 + y2) * cross
    if not cross_sum:
        return tuple(float(sum(axis) / len(vertices)) for axis in zip(*vertices))
    return float(x_sum / (3 * cross_sum)), float(y_sum / (3 * cross_sum))


def _localized(track: Track) -> bool:
    _, upper = track.location()
    if upper < float(HANDOFF_RADIUS) - 0.000001:
        return True
    # A certified circle may be smaller than the bounding rectangle.
    disk = minimum_disk(tuple(tuple(map(Fraction, point)) for point in track.polygon))
    return disk is not None and disk[1] <= HANDOFF_RADIUS**2


def build_exact_snapshot(position: Point, active_channel: int, tracks: dict[int, Track],
                         unknown: tuple[int, ...], surveyed: set[Point], survey_options: tuple[Point, ...],
                         *, require_survey: bool) -> ExactSnapshot:
    actions = []
    waypoints = []
    rules = []
    bearing_tasks = []
    required = completed = 0
    bit_indices = count()
    shared = (position, *survey_options, *sorted(surveyed)) if require_survey else ()
    for channel, track in sorted(tracks.items()):
        requires = 0
        region = None
        if not _localized(track):
            first = track.first_station
            region = None if first is None else bearing_bands(first, track.axis, track.polygon, HANDOFF_RADIUS,
                                                             shared_stops=shared)
            if region is None:
                raise ValueError(f"channel {channel} has no certified joint bearing region")
            rule_set = _append_bearings(region, channel, track.observed, bit_indices, actions, waypoints)
            parts, necessary_reads, observed, band_rules = rule_set
            requires |= parts
            required |= necessary_reads
            completed |= observed
            rules.extend(band_rules)
        point = geometric_center(track.polygon)
        if region is not None:
            bearing_tasks.append((region, len(actions)))
        collected = 1 << next(bit_indices)
        required |= collected
        actions.append(Action(point, collected, requires, service_seconds=5))
        waypoints.append(Waypoint("pickup", point, channel))

    sweeps = set()
    cover_basis = set()
    if require_survey:
        basis_points = set(survey_options)
        points = tuple(dict.fromkeys((position, *survey_options, *(step.point for step in waypoints))))
        for point in points:
            if point not in surveyed:
                sweeps.add(len(actions))
                if point in basis_points:
                    cover_basis.add(len(actions))
                actions.append(Action(point, 0, channels=unknown))
                waypoints.append(Waypoint("sweep", point))
    single_bearing = None
    if len(bearing_tasks) == 1 and bearing_tasks[0][0].low < bearing_tasks[0][0].high:
        single_bearing = bearing_tasks[0]
    return ExactSnapshot(position, active_channel, tuple(actions), tuple(waypoints), required, completed,
                         tuple(rules), frozenset(sweeps), tuple(sorted(surveyed)), require_survey, single_bearing,
                         frozenset(cover_basis))


def _append_bearings(region: JointBearingRegion, channel: int, observed: set[Point], bit_indices,
                     actions: list[Action], waypoints: list[Waypoint]) -> tuple[int, int, int, list[Implication]]:
    intervals = [(low, high, 1 << next(bit_indices), 1 << next(bit_indices), 1 << next(bit_indices))
                 for low, high in elementary_intervals(region)]
    positions: dict[Point, int] = {}
    read_effects: dict[Point, int] = {}
    rules = []
    covered = 0
    for band in region.bands:
        included = [(whole, left, right) for low, high, whole, left, right in intervals
                    if band.low <= low and band.high >= high]
        if not included:
            continue
        required = 0
        for side, point in enumerate(band.stops, 1):
            if point not in positions:
                positions[point] = 1 << next(bit_indices)
                read_effects[point] = 0
            required |= positions[point]
            read_effects[point] |= sum(bits[side] for bits in included)
        effects = sum(bits[0] for bits in included)
        rules.append(Implication(required, effects))
        covered |= effects
    goal = sum(bit for _, _, bit, _, _ in intervals)
    if goal != covered:
        raise ValueError(f"channel {channel} has an interval without a certified probe pair")

    # Finishing the interval needs both sides of one pair. The separate
    # side bits expose necessary reads to the bound, while the actual
    # prerequisite still demands that a matching pair was measured.
    necessary_reads = sum(left | right for _, _, _, left, right in intervals)
    completed = 0
    for point, bit in positions.items():
        progress = bit | read_effects[point]
        if point in observed:
            completed |= progress
        else:
            actions.append(Action(point, progress, channels=(channel,)))
            waypoints.append(Waypoint("bearing", point, channel))
    return goal, necessary_reads, completed, rules
