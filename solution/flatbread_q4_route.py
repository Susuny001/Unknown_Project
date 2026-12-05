"""Open routes through Q4 sweeps, second bearings and pickups."""

from __future__ import annotations

import math
from dataclasses import dataclass
from itertools import combinations

from flatbread_q3_global import StopSite, plan_fixed_sites
from flatbread_q4_forecast import Footprint, SweepForecast, UnknownCount
from flatbread_q4_local import BearingFinish
from flatbread_route import route_order
from flatbread_simulator import SPEED, TIME_LIMITS, Point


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
        self.required = required
        self.optional = optional
        self.forecast = forecast
        self.unknown = unknown
        self.unheard_channels = unheard_channels
        self.elapsed = elapsed
        self.discoveries: dict[Point, Point] = {}
        self.proved = False
        available = dict.fromkeys((*required, *optional))
        self._sweep_bits = {point: 1 << index for index, point in enumerate(available)}
        self._coverage = {0: (forecast.actual, forecast.remaining(forecast.actual))}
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

    def _step_fraction(self, remaining: float, pending: bool) -> float:
        probability = 1. if pending else self.unknown.survival(remaining)
        return 0.015 + 0.985 * probability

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

    def score(self, route: list[Stop]) -> float:
        seconds = 0.
        position = self.position
        pending = len(self.pickups)
        surveyed = 0
        covered, remaining = self._coverage[0]
        detections = []
        nominal = 0.
        known_done_at = 0.
        timeline: list[tuple[float, float]] = [(0., remaining)]
        for index, stop in enumerate(route):
            step = self._step_seconds(position, stop, remaining)
            nominal += step
            seconds += step * self._step_fraction(remaining, pending > 0)
            if stop.sweep:
                surveyed |= self._sweep_bits[stop.point]
                if surveyed not in self._coverage:
                    added = covered.combined(self.forecast.footprint(stop.point))
                    self._coverage[surveyed] = added, self.forecast.remaining(added)
                revised, after = self._coverage[surveyed]
                discovered = self.unknown.expected_between(remaining, after)
                covered, remaining = revised, after
                if discovered > 0.005:
                    detections.append((index, discovered))
                timeline.append((nominal, remaining))
            pending -= stop.pickup is not None
            if stop.pickup is not None and not pending:
                known_done_at = nominal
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
        if self.required:
            # The prize depends on the whole round meeting its own limit.
            # For each possible count, estimate all unheard beacons being
            # found before the remaining allowance for their collection.
            success = 0.
            for count, weight in self.unknown.weights:
                limit = (TIME_LIMITS[4] * (self.unknown.found + count) - self.elapsed
                         - 45. * count)
                if known_done_at >= limit:
                    continue
                residual = next(mass for time, mass in reversed(timeline) if time < limit)
                cleared = max(0., 1 - residual / self.unknown.remaining)
                success += weight * cleared**count
            seconds += 260. * (1 - success)
        return seconds

    def _insertion_route(self) -> list[Stop]:
        """Ring tour first, then cheapest insertion of bearings and pickups.

        Coverage is a union, so the sweep part is a plain tour of the arena
        ring; the movable tasks are inserted where they add the least seconds.
        """
        stations = sorted(set(self.required) | set(self.optional),
                          key=lambda point: math.atan2(point[1], point[0]))
        if not stations:
            return []
        start = min(range(len(stations)), key=lambda index: math.dist(self.position, stations[index]))
        stations = stations[start:] + stations[:start]
        route = [Stop(point, True) for point in stations]
        extras: list[Stop] = []
        for channel in sorted(self.trials):
            choices = self.trials[channel]
            best = min(choices, key=lambda trial: trial.followup_seconds)
            extras.append(Stop(best.point, trials=(best,)))
        for channel in sorted(self.pickups):
            extras.append(Stop(self.pickups[channel].point, pickup=channel))
        for stop in extras:
            options = []
            for index in range(len(route) + 1):
                candidate = route[:index] + [stop] + route[index:]
                if self._legal(candidate):
                    options.append((self.score(candidate), candidate))
            if not options:
                return []
            route = min(options, key=lambda option: option[0])[1]
        return route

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

    def _ring_order(self, route: list[Stop]) -> list[Stop]:
        """Visit pure sweeps in rotational order around the arena.

        Coverage is a union, so sweep order is free; going round the ring once
        costs a perimeter instead of the zig-zag a value-greedy draft leaves.
        """
        slots = [index for index, stop in enumerate(route)
                 if stop.sweep and not stop.trials and stop.pickup is None
                 and math.dist(stop.point, (0., 0.)) >= 1799.]
        if len(slots) < 3:
            return route
        ring = [route[index] for index in slots]
        angle = {stop.point: math.atan2(stop.point[1], stop.point[0]) for stop in ring}
        if len(set(angle.values())) < 3:
            return route
        ordered = sorted(ring, key=lambda stop: angle[stop.point])
        start = min(range(len(ordered)),
                    key=lambda index: math.dist(self.position, ordered[index].point))
        ordered = ordered[start:] + ordered[:start]
        rebuilt = list(route)
        for slot, stop in zip(slots, ordered):
            rebuilt[slot] = stop
        return rebuilt if self._legal(rebuilt) else route

    def _legal(self, route: list[Stop]) -> bool:
        awaiting = set(self.trials)
        for stop in route:
            awaiting.difference_update(trial.channel for trial in stop.trials)
            if stop.pickup in awaiting:
                return False
        return True

    def _improve(self, route: list[Stop]) -> list[Stop]:
        """Move or reverse entire groups of stops using the same time cost."""
        best = self.score(route)
        # Changes late in the grid confirmation have little effect on the
        # next movement. Search the mixed-task prefixes of the full route.
        count = len(route)
        for _ in range(2):
            updated = route
            for first in range(count - 1):
                for last in range(first + 1, count):
                    reversed_group = route[:first] + route[first:last + 1][::-1] + route[last + 1:]
                    for candidate in (reversed_group, route[:first] + [route[last]] + route[first:last] + route[last + 1:],
                                      route[:first] + route[first + 1:last + 1] + [route[first]] + route[last + 1:]):
                        if self._legal(candidate):
                            score = self.score(candidate)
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

    def _verify_small_route(self, incumbent: list[Stop]) -> list[Stop]:
        """Prove the finite-route optimum when the search exhausts all prefixes."""
        best, best_cost = incumbent, self.score(incumbent)
        prefix: list[Stop] = []
        expanded = 0

        def visit(position: Point, pending: set[int], awaiting: set[int], required: set[Point],
                  optional: set[Point], covered: Footprint, extra: int, lower: float) -> bool:
            nonlocal best, best_cost, expanded
            # Later movement, services and hypothetical pickups have
            # nonnegative costs, so this partial sum is a lower bound.
            if lower >= best_cost - 1e-9:
                return True
            if not pending and not required:
                cost = self.score(prefix)
                if cost < best_cost:
                    best, best_cost = prefix.copy(), cost
                return True
            if expanded == 12000:
                return False
            expanded += 1
            unseen = self.forecast.remaining(covered)
            choices = sorted(self._actions(position, pending, awaiting, required, optional, covered, 1.),
                             key=lambda option: -option[0])
            stops = [stop for _, stop in choices]
            for _, stop in choices:
                # The fast drafter groups all available readings at a site.
                # The certificate must also try leaving any of them for later.
                for size in range(1, len(stop.trials)):
                    stops.extend(Stop(stop.point, stop.sweep, subset, stop.pickup)
                                 for subset in combinations(stop.trials, size))
            for stop in stops:
                point = stop.point
                surveys = required - {point} if stop.sweep else required
                visited = covered.combined(self.forecast.footprint(point)) if stop.sweep else covered
                added = extra + (stop.sweep and point not in required)
                available = (optional - {point} if stop.sweep else optional) if added < 2 else set()
                waiting = awaiting.difference(trial.channel for trial in stop.trials)
                left = pending - {stop.pickup}
                prefix.append(stop)
                step = self._step_seconds(position, stop, unseen) * self._step_fraction(unseen, bool(pending))
                finished = visit(point, left, waiting, surveys, available, visited, added, lower + step)
                prefix.pop()
                if not finished:
                    return False
            return True

        self.proved = visit(self.position, set(self.pickups), set(self.trials), set(self.required),
                            set(self.optional), self.forecast.actual, 0, 0.)
        return best

    def plan(self) -> list[Stop]:
        fixed_tasks = len(self.pickups) + len(self.trials)
        if not self.required and not self.optional and (fixed_tasks <= 10 or not self.trials):
            self.proved = True
            return self._fixed_route()
        drafts = [self._draft(appetite) for appetite in (0.12, 0.50, 1., 1.55, 2.25)]
        ring = self._insertion_route()
        if ring:
            drafts.append(ring)
        starts = sorted(self._actions(self.position, set(self.pickups), set(self.trials),
                                      set(self.required), set(self.optional), self.forecast.actual, 1.),
                        key=lambda option: -option[0])
        seen = {draft[0] for draft in drafts if draft}
        for _, first in starts[:40]:
            if first not in seen:
                drafts.append(self._draft(1.25, first))
                seen.add(first)
        best = min(drafts, key=self.score)
        if self.pickups:
            best = self._improve(best)
        if len(self.required) + len(self.pickups) + len(self.trials) <= 7 and len(self.optional) <= 4:
            best = self._verify_small_route(best)
        import os
        if os.environ.get("Q4_GLOBAL_BNB") == "1":
            from flatbread_q4_branch import optimize
            best, self.proved = optimize(self, best)
        best = self._ring_order(best)
        if len(best) > 1:
            first, second = best[:2]
            if (first.point == second.point and first.sweep != second.sweep
                    and first.pickup is None and second.pickup is None):
                return [Stop(first.point, True, first.trials + second.trials), *best[2:]]
        return best
