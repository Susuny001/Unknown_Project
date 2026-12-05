"""Open routes through Q4 sweeps, second bearings and pickups."""

from __future__ import annotations

import math
from dataclasses import dataclass

from flatbread_q4_forecast import Footprint, SweepForecast, UnknownCount
from flatbread_q4_local import BearingFinish
from flatbread_simulator import SPEED, Point


@dataclass(frozen=True)
class Trial:
    channel: int
    point: Point
    success: float
    joint_success: float
    expected_reduction: float
    followup_seconds: float
    alternate: Point | None
    certificate: BearingFinish | None = None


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
                 unknown: UnknownCount, unheard_channels: int, elapsed: float = 0.) -> None:
        self.position = position
        self.pickups = pickups
        self.trials = trials
        self.required = tuple(dict.fromkeys(required))
        self.optional = tuple(point for point in dict.fromkeys(optional) if point not in self.required)
        self.forecast = forecast
        self.unknown = unknown
        self.unheard_channels = unheard_channels
        self.elapsed = elapsed
        self.proved = False
        available = dict.fromkeys((*required, *optional))
        self._sweep_bits = {point: 1 << index for index, point in enumerate(available)}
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

    def _step_seconds(self, position: Point, stop: Stop, remaining: float) -> float:
        seconds = math.dist(position, stop.point) / SPEED
        if stop.sweep:
            seconds += self._sweep_cost(remaining)
        seconds += sum(6 + trial.followup_seconds for trial in stop.trials)
        if stop.pickup is not None:
            seconds += self.pickups[stop.pickup].seconds
        return seconds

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

    def score(self, route: list[Stop]) -> float:
        """Evaluate this finite route on the same objective as its solver."""
        return self._nominal(route)

    def _nominal(self, route: list[Stop]) -> float:
        seconds = 0.
        position = self.position
        covered = self.forecast.actual
        for stop in route:
            remaining = self.forecast.remaining(covered)
            seconds += self._step_seconds(position, stop, remaining)
            if stop.sweep:
                covered = covered.combined(self.forecast.footprint(stop.point))
            position = stop.point
        return seconds

    def _nearest_route(self) -> list[Stop]:
        """Feasible start for the search: always take the nearest legal stop."""
        position, covered = self.position, self.forecast.actual
        pending, awaiting = set(self.pickups), set(self.trials)
        required, optional = set(self.required), set(self.optional)
        route: list[Stop] = []
        while pending or required:
            choices = self._actions(position, pending, awaiting, required, optional, covered, 1.)
            options = [stop for _, stop in choices
                       if not (stop.pickup is not None and stop.pickup in awaiting)]
            if not options:
                break
            remaining = self.forecast.remaining(covered)
            stop = min(options, key=lambda stop: (self._step_seconds(position, stop, remaining)
                                                   + 30. * (stop.pickup is None and not stop.trials),
                                                   not stop.sweep))
            route.append(stop)
            position = stop.point
            if stop.sweep:
                required.discard(position)
                optional.discard(position)
                covered = covered.combined(self.forecast.footprint(position))
            awaiting.difference_update(trial.channel for trial in stop.trials)
            if stop.pickup is not None:
                pending.discard(stop.pickup)
        return route

    def plan(self) -> list[Stop]:
        from flatbread_q4_branch import optimize
        best = self._nearest_route()
        best, self.proved = optimize(self, best)
        # In this model co-located scans and reads commute: the sweep changes
        # only later sweep costs, not bearing cost or position. Canonicalize
        # that tied prefix into the executor's sweep-then-read order.
        if not best:
            return best
        first = best[0]
        sweep, trials = first.sweep, first.trials
        for index, second in enumerate(best[1:], 1):
            if second.point != first.point or second.pickup is not None or first.pickup is not None:
                return [Stop(first.point, sweep, trials, first.pickup), *best[index:]]
            sweep |= second.sweep
            trials += second.trials
        return [Stop(first.point, sweep, trials, first.pickup)]
