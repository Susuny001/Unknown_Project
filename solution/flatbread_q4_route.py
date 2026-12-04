"""Open routes through Q4 sweeps, second bearings and pickups."""

from __future__ import annotations

import math
from dataclasses import dataclass

from flatbread_q3_global import StopSite, plan_fixed_sites
from flatbread_q4_forecast import Footprint, SweepForecast, UnknownCount
from flatbread_route import route_order
from flatbread_simulator import SPEED, Point


@dataclass(frozen=True)
class Trial:
    channel: int
    point: Point
    success: float
    joint_success: float
    expected_reduction: float

    @property
    def followup_seconds(self) -> float:
        return 21 * (1 - self.success) + 43 * (1 - self.joint_success)


@dataclass(frozen=True)
class Pickup:
    point: Point
    seconds: float


@dataclass(frozen=True)
class Stop:
    point: Point
    sweep: bool = False
    trials: tuple[Trial, ...] = ()
    pickup: int | None = None


class JointRoute:
    """Evaluate whole routes from a single fixed observation snapshot."""

    def __init__(self, position: Point, pickups: dict[int, Pickup], trials: dict[int, tuple[Trial, ...]],
                 required: tuple[Point, ...], optional: tuple[Point, ...], forecast: SweepForecast,
                 unknown: UnknownCount, unheard_channels: int) -> None:
        self.position = position
        self.pickups = pickups
        self.trials = trials
        self.required = required
        self.optional = optional
        self.forecast = forecast
        self.unknown = unknown
        self.unheard_channels = unheard_channels
        self.discoveries: dict[Point, Point] = {}
        by_point: dict[Point, list[Trial]] = {}
        for choices in trials.values():
            for choice in choices:
                by_point.setdefault(choice.point, []).append(choice)
        self.by_point = by_point

    def _at(self, point: Point, sweep: bool, awaiting: set[int]) -> Stop:
        return Stop(point, sweep, tuple(trial for trial in self.by_point.get(point, ()) if trial.channel in awaiting))

    def _sweep_cost(self, remaining: float) -> float:
        already_detected = self.unknown.expected_between(self.unknown.remaining, remaining)
        return max(5., 6 * (self.unheard_channels - already_detected))

    def _actions(self, position: Point, pending: set[int], awaiting: set[int],
                 required: set[Point], optional: set[Point], covered: Footprint, appetite: float):
        remaining = self.forecast.remaining(covered)
        scan_cost = self._sweep_cost(remaining)
        for point in sorted(required | optional):
            revised = covered.combined(self.forecast.footprint(point))
            found = self.unknown.expected_between(remaining, self.forecast.remaining(revised))
            denominator = math.dist(position, point) / SPEED + scan_cost
            guaranteed = (revised.guaranteed ^ covered.guaranteed).bit_count() / (360 * len(self.forecast.geometry.points))
            if point in optional and found < 0.01:
                continue
            stop = self._at(point, True, awaiting)
            value = appetite * (found + 0.08 * guaranteed) + sum(
                0.32 + 0.38 * trial.success for trial in stop.trials)
            yield value / (denominator + 6 * len(stop.trials)), stop
            if stop.trials:
                yield appetite * (found + 0.08 * guaranteed) / denominator, Stop(point, True)
        for point in self.by_point:
            stop = self._at(point, False, awaiting)
            if stop.trials:
                value = sum(0.39 + 0.56 * trial.success + 0.23 * trial.expected_reduction
                            for trial in stop.trials)
                duration = math.dist(position, point) / SPEED + 6 * len(stop.trials)
                # A reading carries its expected route to the pickup and
                # its reserve for a complementary bearing after a miss.
                tail = min(math.dist(point, self.pickups[trial.channel].point) / SPEED + trial.followup_seconds
                           for trial in stop.trials)
                yield value / (duration + 0.40 * tail + 10.), stop
        for channel in sorted(pending - awaiting):
            pickup = self.pickups[channel]
            yield 1 / (math.dist(position, pickup.point) / SPEED + pickup.seconds + 15.), Stop(pickup.point, pickup=channel)

    def _draft(self, appetite: float, first: Stop | None = None) -> list[Stop]:
        position, covered = self.position, self.forecast.actual
        pending, awaiting = set(self.pickups), set(self.trials)
        required, optional = set(self.required), set(self.optional)
        extra_sweeps = 0
        route: list[Stop] = []
        while pending or required:
            if first is None and not pending and self.unknown.survival(self.forecast.remaining(covered)) < 0.025:
                points = sorted(required)
                route.extend(Stop(points[index], True) for index in route_order(position, points))
                break
            if first is not None:
                stop, first = first, None
            else:
                choices = self._actions(position, pending, awaiting, required, optional, covered, appetite)
                _, stop = max(choices, key=lambda choice: choice[0])
            route.append(stop)
            position = stop.point
            if stop.sweep:
                if position not in required:
                    extra_sweeps += 1
                required.discard(position)
                optional.discard(position)
                if extra_sweeps >= 2:
                    optional.clear()
                covered = covered.combined(self.forecast.footprint(position))
            awaiting.difference_update(trial.channel for trial in stop.trials)
            if stop.pickup is not None:
                pending.remove(stop.pickup)
        return route

    def _score(self, route: list[Stop]) -> float:
        seconds = 0.
        position = self.position
        pending = len(self.pickups)
        covered = self.forecast.actual
        detections = []
        for index, stop in enumerate(route):
            remaining = self.forecast.remaining(covered)
            leg = math.dist(position, stop.point) / SPEED
            if stop.sweep:
                covered = covered.combined(self.forecast.footprint(stop.point))
                discovered = self.unknown.expected_between(remaining, self.forecast.remaining(covered))
                if discovered > 0.005:
                    detections.append((index, discovered))
                leg += self._sweep_cost(remaining)
            leg += sum(6 + trial.followup_seconds for trial in stop.trials)
            if stop.pickup is not None:
                leg += self.pickups[stop.pickup].seconds
            # Retain a preference for inexpensive confirmation when the
            # probability of a further pickup is small.
            probability = 1. if pending else self.unknown.survival(remaining)
            seconds += (0.015 + 0.985 * probability) * leg
            pending -= stop.pickup is not None
            position = stop.point

        for index, discovered in detections:
            point = route[index].point
            if point not in self.discoveries:
                self.discoveries[point] = self.forecast.new_center(point)
            center = self.discoveries[point]
            extra_distance = math.dist(route[-1].point, center)
            for before, after in zip(route[index:], route[index + 1:]):
                extra_distance = min(extra_distance, math.dist(before.point, center) + math.dist(center, after.point)
                                     - math.dist(before.point, after.point))
            seconds += discovered * (18. + max(0., extra_distance) / SPEED)
        return seconds

    def _legal(self, route: list[Stop]) -> bool:
        awaiting = set(self.trials)
        for stop in route:
            awaiting.difference_update(trial.channel for trial in stop.trials)
            if stop.pickup in awaiting:
                return False
        return True

    def _improve(self, route: list[Stop]) -> list[Stop]:
        """Move or reverse entire groups of stops using the same time cost."""
        best = self._score(route)
        # Changes late in the grid confirmation have little effect on the
        # next movement. Search the mixed-task prefixes of the full route.
        count = min(len(route), 13)
        for _ in range(2):
            updated = route
            for first in range(count - 1):
                for last in range(first + 1, count):
                    reversed_group = route[:first] + route[first:last + 1][::-1] + route[last + 1:]
                    for candidate in (reversed_group, route[:first] + [route[last]] + route[first:last] + route[last + 1:],
                                      route[:first] + route[first + 1:last + 1] + [route[first]] + route[last + 1:]):
                        if self._legal(candidate):
                            score = self._score(candidate)
                            if score < best - 1e-7:
                                best, updated = score, candidate
            if updated is route:
                break
            route = updated
        return route

    def _fixed_route(self) -> list[Stop]:
        tasks: list[list[StopSite]] = []
        prerequisites: list[int] = []
        options: list[list[Stop]] = []
        for channel, pickup in self.pickups.items():
            trial_mask = 0
            if channel in self.trials:
                trial_mask = 1 << len(tasks)
                choices = self.trials[channel]
                tasks.append([StopSite(trial.point, 6 + trial.followup_seconds) for trial in choices])
                options.append([Stop(trial.point, trials=(trial,)) for trial in choices])
                prerequisites.append(0)
            tasks.append([StopSite(pickup.point, pickup.seconds)])
            options.append([Stop(pickup.point, pickup=channel)])
            prerequisites.append(trial_mask)
        planned = plan_fixed_sites(self.position, tasks, prerequisites)
        assert planned is not None
        return [options[task][site] for task, site in planned[1]]

    def plan(self) -> list[Stop]:
        if not self.required and len(self.pickups) + len(self.trials) <= 10:
            return self._fixed_route()
        drafts = [self._draft(appetite) for appetite in (0.12, 0.50, 1., 1.55, 2.25)]
        starts = sorted(self._actions(self.position, set(self.pickups), set(self.trials),
                                      set(self.required), set(self.optional), self.forecast.actual, 1.),
                        key=lambda option: -option[0])
        seen = {draft[0] for draft in drafts if draft}
        for _, first in starts[:8]:
            if first not in seen:
                drafts.append(self._draft(1.25, first))
                seen.add(first)
        best = min(drafts, key=self._score)
        if self.pickups:
            best = self._improve(best)
        if len(best) > 1:
            first, second = best[:2]
            if (first.point == second.point and first.sweep != second.sweep
                    and first.pickup is None and second.pickup is None):
                return [Stop(first.point, True, first.trials + second.trials), *best[2:]]
        return best
