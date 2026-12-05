"""Global branch-and-bound for the Q4 route: minimise the real stop clock.

The objective is the seconds the simulator will charge - travel at SPEED plus
sweep, bearing and pickup service - with no discount, no discovery bonus and no
risk surcharge.  Every mandatory stop (coverage sweep, second bearing, pickup)
is a branch, so the plan is the minimum over all orders rather than the best of
a few greedy drafts.  The bound is the minimum spanning tree over the stops
that are still outstanding, which is admissible because any open path through
them is a spanning tree.
"""

from __future__ import annotations

import math
import os
import time

SWEEP_FLOOR = 5.
LEFT = [900.]
PER_CALL = 45.


def start_budget(seconds: float) -> None:
    LEFT[0] = seconds


def _mst(points) -> float:
    points = list(points)
    if len(points) < 2:
        return 0.
    inside = [points[0]]
    outside = points[1:]
    total = 0.
    while outside:
        distance, chosen = min((min(math.dist(candidate, point) for point in inside), candidate)
                               for candidate in outside)
        total += distance
        inside.append(chosen)
        outside.remove(chosen)
    return total


class _Clock:
    def __init__(self, route, budget: float) -> None:
        self.route = route
        self.deadline = time.time() + budget
        self.out_of_time = False
        self.nodes = 0
        self.best: list = []
        self.best_cost = math.inf


def optimize(route, incumbent: list, seconds_per_game: float | None = None):
    """Return (best_route, proved) with the objective equal to stop seconds."""
    from flatbread_simulator import SPEED

    trials = list(route.trials)
    trial_bit = {channel: 1 << index for index, channel in enumerate(trials)}
    pickups = sorted(route.pickups)
    pickup_bit = {channel: 1 << index for index, channel in enumerate(pickups)}
    all_trials = (1 << len(trials)) - 1
    all_pickups = (1 << len(pickups)) - 1
    sweep_bit = route._sweep_bits
    required = set(route.required)

    budget = seconds_per_game if seconds_per_game is not None else min(LEFT[0], PER_CALL)
    clock = _Clock(route, budget)
    clock.best = list(incumbent)
    clock.best_cost = route._nominal(incumbent)

    remaining_cache: dict[int, float] = {0: route._coverage[0][1]}

    def remaining_of(mask: int) -> float:
        if mask not in remaining_cache:
            covered = route.forecast.actual
            for point, bit in sweep_bit.items():
                if mask & bit:
                    covered = covered.combined(route.forecast.footprint(point))
            remaining_cache[mask] = route.forecast.remaining(covered)
        return remaining_cache[mask]

    def service_floor(position, swept, awaiting, pending) -> float:
        total = 0.
        points = [position]
        for point in required:
            if not swept & sweep_bit[point]:
                total += SWEEP_FLOOR
                points.append(point)
        for channel in trials:
            if awaiting & trial_bit[channel]:
                total += 6. + min(choice.followup_seconds for choice in route.trials[channel])
                points.append(route.trials[channel][0].point)
        for channel in pickups:
            if pending & pickup_bit[channel]:
                total += route.pickups[channel].seconds
                points.append(route.pickups[channel].point)
        return total + _mst(points)

    seen: dict[tuple, float] = {}
    prefix: list = []
    proved = True

    def visit(position, swept, awaiting, pending, cost) -> None:
        nonlocal proved
        clock.nodes += 1
        if time.time() > clock.deadline:
            clock.out_of_time = True
            proved = False
            return
        state = (position, swept, awaiting, pending)
        if seen.get(state, math.inf) <= cost - 1e-9:
            return
        seen[state] = cost
        outstanding = any(not swept & sweep_bit[point] for point in required)
        if not pending and not outstanding:
            if cost < clock.best_cost - 1e-7:
                clock.best_cost, clock.best = cost, list(prefix)
            return
        if cost + service_floor(position, swept, awaiting, pending) >= clock.best_cost - 1e-7:
            return
        awaiting_set = {channel for channel in trials if awaiting & trial_bit[channel]}
        pending_set = {channel for channel in pickups if pending & pickup_bit[channel]}
        choices = route._actions(position, pending_set, awaiting_set,
                                 {point for point in required if not swept & sweep_bit[point]},
                                 set(route.optional), route.forecast.actual, 1.0)
        options, local = [], set()
        for _, stop in choices:
            key = (stop.point, stop.sweep, stop.pickup, tuple(trial.channel for trial in stop.trials))
            if key in local:
                continue
            if stop.pickup is not None and stop.pickup in awaiting_set:
                continue
            local.add(key)
            options.append(stop)
        remaining = remaining_of(swept)
        options.sort(key=lambda stop: route._step_seconds(position, stop, remaining))
        for stop in options:
            new_awaiting = awaiting
            new_pending = pending
            if stop.pickup is not None:
                new_pending &= ~pickup_bit[stop.pickup]
            if stop.trials:
                for trial in stop.trials:
                    new_awaiting &= ~trial_bit[trial.channel]
            new_swept = swept | sweep_bit[stop.point] if stop.sweep else swept
            prefix.append(stop)
            visit(stop.point, new_swept, new_awaiting, new_pending,
                  cost + route._step_seconds(position, stop, remaining))
            prefix.pop()

    visit(route.position, 0, all_trials, all_pickups, 0.)
    if seconds_per_game is None:
        LEFT[0] = max(0., LEFT[0] - (time.time() - (clock.deadline - budget)))
    return clock.best, proved and not clock.out_of_time
