"""Exact branch-and-bound over the whole Q4 stop set.

The planner used to build a handful of greedy drafts and polish their first
thirteen stops.  This module searches the complete space of stop orders: the
state is (position, swept points, awaiting bearings, pending pickups), every
legal stop is a branch, and the incumbent only cuts branches whose lower bound
already exceeds it.  When the search exhausts the space the returned route is
the minimum of the model, not of a neighbourhood.
"""

from __future__ import annotations

import math
import time

from flatbread_q4_route import Stop

SWEEP_FLOOR = 5.
BUDGET = {"left": 900.}


def start_budget(seconds: float) -> None:
    BUDGET["left"] = seconds


def _mst(points) -> float:
    """Minimum spanning tree length: a lower bound on any path through them."""
    points = list(points)
    if len(points) < 2:
        return 0.
    inside = [points[0]]
    outside = points[1:]
    total = 0.
    while outside:
        best = None
        for candidate in outside:
            distance = min(math.dist(candidate, point) for point in inside)
            if best is None or distance < best[0]:
                best = (distance, candidate)
        total += best[0]
        inside.append(best[1])
        outside.remove(best[1])
    return total


def optimize(route, time_limit: float | None = None, incumbent=None, on_tick=None):
    """Return (route, proved) minimising ``route.score`` over every stop order."""
    from flatbread_simulator import SPEED

    if time_limit is None:
        time_limit = min(max(BUDGET["left"], 0.5), 25.)
    if incumbent is None:
        incumbent = route.plan()
    best_route = list(incumbent)
    best = route.score(best_route)

    trials = list(route.trials)
    trial_index = {channel: 1 << index for index, channel in enumerate(trials)}
    pickups = sorted(route.pickups)
    pickup_index = {channel: 1 << index for index, channel in enumerate(pickups)}
    all_trials = (1 << len(trials)) - 1
    all_pickups = (1 << len(pickups)) - 1

    required = set(route.required)
    optional = set(route.optional)
    sweep_bits = route._sweep_bits

    seen: dict[tuple, float] = {}
    prefix: list[Stop] = []
    started = time.time()
    deadline = started + time_limit
    proved = True

    def remaining_of(mask: int) -> float:
        return route._coverage_of(mask) if hasattr(route, "_coverage_of") else _remaining_cached(mask)

    cache: dict[int, float] = {0: route._coverage[0][1]}

    def _remaining_cached(mask: int) -> float:
        if mask in cache:
            return cache[mask]
        covered = route.forecast.actual
        for point, bit in sweep_bits.items():
            if mask & bit:
                covered = covered.combined(route.forecast.footprint(point))
        cache[mask] = route.forecast.remaining(covered)
        return cache[mask]

    def lower_bound(position, swept, awaiting, pending) -> float:
        stops = []
        service = 0.
        for point in required:
            if not swept & sweep_bits[point]:
                stops.append(point)
                service += SWEEP_FLOOR
        for channel in trials:
            if awaiting & trial_index[channel]:
                stop = route._at(route.trials[channel][0].point, False, set())
                service += 6. + min(choice.followup_seconds for choice in route.trials[channel])
                stops.append(route.trials[channel][0].point)
        for channel in pickups:
            if pending & pickup_index[channel]:
                stops.append(route.pickups[channel].point)
                service += route.pickups[channel].seconds
        if not stops:
            return service
        return service + _mst([position, *stops])

    def step_cost(position, stop, swept, pending_left):
        remaining = _remaining_cached(swept)
        return route._step_seconds(position, stop, remaining) * route._step_fraction(remaining, pending_left > 0)

    def visit(position, swept, awaiting, pending, cost):
        nonlocal best, best_route, proved
        nodes[0] += 1
        if time.time() > deadline:
            proved = False
            return
        state = (position, swept, awaiting, pending)
        if seen.get(state, math.inf) <= cost - 1e-9:
            return
        seen[state] = cost
        if not pending and not any(not swept & sweep_bits[point] for point in required):
            candidate = list(prefix)
            score = route.score(candidate)
            if score < best - 1e-7:
                best, best_route = score, candidate
            return
        bound = cost + 0.015 * lower_bound(position, swept, awaiting, pending)
        if bound >= best - 1e-7:
            return
        awaiting_set = {channel for channel in trials if awaiting & trial_index[channel]}
        pending_set = {channel for channel in pickups if pending & pickup_index[channel]}
        choices = route._actions(position, pending_set, awaiting_set,
                                 {point for point in required if not swept & sweep_bits[point]},
                                 set(optional), route.forecast.actual, 1.0)
        options = [stop for _, stop in choices]
        unique = []
        local = set()
        for stop in options:
            key = (stop.point, stop.sweep, stop.pickup, tuple(trial.channel for trial in stop.trials))
            if key not in local:
                local.add(key)
                unique.append(stop)
        unique.sort(key=lambda stop: step_cost(position, stop, swept, len(pending_set)))
        for stop in unique:
            if stop.pickup is not None:
                channel = stop.pickup
                if channel in awaiting_set:
                    continue
                new_pending = pending & ~pickup_index[channel]
                new_awaiting = awaiting
            elif stop.trials:
                new_awaiting = awaiting
                for trial in stop.trials:
                    new_awaiting &= ~trial_index[trial.channel]
                new_pending = pending
            else:
                new_awaiting, new_pending = awaiting, pending
            new_swept = swept | sweep_bits[stop.point] if stop.sweep else swept
            prefix.append(stop)
            visit(stop.point, new_swept, new_awaiting, new_pending,
                  cost + step_cost(position, stop, swept, len(pending_set)))
            prefix.pop()

    nodes = [0]
    visit(route.position, 0, all_trials, all_pickups, 0.)
    spent = time.time() - started
    BUDGET["left"] = max(0., BUDGET["left"] - spent)
    if __import__("os").environ.get("Q4_TRACE"):
        print(f"[bnb] stops={len(best_route)} score={best:.1f} nodes={nodes[0]} spent={spent:.1f}s proved={proved}", flush=True)
    return best_route, proved and best < math.inf
