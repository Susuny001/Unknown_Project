"""Bounded exact ordering of the supplied finite Q4 surrogate, not an online proof.

The inputs freeze a coverage network, bearing options and estimated collection
stops and service times. The search minimizes the same nominal seconds used
to compare networks. Real observations (and the actual pickup exit) may
invalidate that prediction; the caller replans from the observed state.
"""

from __future__ import annotations

from functools import lru_cache
from math import dist, inf

from flatbread_q4_route import Stop
from flatbread_simulator import SPEED


def _mst_seconds(points) -> float:
    """A route through unavoidable fixed points contains a spanning tree."""
    inside, *rest = dict.fromkeys(points)
    cheapest = {point: dist(inside, point) for point in rest}
    total = 0.
    while cheapest:
        point = min(cheapest, key=cheapest.__getitem__)
        total += cheapest.pop(point)
        for target in cheapest:
            cheapest[target] = min(cheapest[target], dist(point, target))
    return total / SPEED


def optimize(route, incumbent: list[Stop], *, state_limit: int = 1100):
    """Return (best known order, optimum to 1e-7 s in the finite surrogate)."""
    if state_limit < 0:
        raise ValueError("state_limit cannot be negative")
    trial_bit = {channel: 1 << i for i, channel in enumerate(route.trials)}
    pickup_bit = {channel: 1 << i for i, channel in enumerate(route.pickups)}
    all_trials = sum(trial_bit.values())
    all_pickups = sum(pickup_bit.values())
    required = tuple(route.required)
    required_bits = route._sweep_bits
    required_mask = sum(required_bits[point] for point in required)
    optional = tuple(route.optional)
    trial_floors = {
        channel: 6. + min(t.followup_seconds for t in choices)
        for channel, choices in route.trials.items()
    }

    best = list(incumbent)
    best_cost = route._nominal(best)
    prefix: list[Stop] = []
    seen: dict[tuple, float] = {}
    expanded = 0

    @lru_cache(maxsize=None)
    def footprint(mask):
        if not mask:
            return route.forecast.actual
        bit = mask & -mask
        return footprint(mask ^ bit).combined(route.forecast.footprint(sweep_point[bit]))

    @lru_cache(maxsize=None)
    def remaining_of(mask):
        return route.forecast.remaining(footprint(mask))

    sweep_point = {bit: point for point, bit in required_bits.items()}

    @lru_cache(maxsize=None)
    def service_floor(position, unswept, awaiting, pending):
        fixed = [position]
        service = 5. * unswept.bit_count()
        max_bearing_detour = 0.
        for point in required:
            if unswept & required_bits[point]:
                fixed.append(point)
        for channel, pickup in route.pickups.items():
            if pending & pickup_bit[channel]:
                service += pickup.seconds
                fixed.append(pickup.point)
            if awaiting & trial_bit.get(channel, 0):
                service += trial_floors[channel]
                # Min over all sites for the same channel. A feasible suffix
                # must reach one of those sites and then the planned pickup.
                # Max combines overlapping requirements without double-counting.
                travel = min(dist(position, t.point) + dist(t.point, pickup.point)
                             for t in route.trials[channel]) / SPEED
                max_bearing_detour = max(max_bearing_detour, travel)
        return service + max(_mst_seconds(fixed), max_bearing_detour)

    def actions(swept, awaiting, pending):
        # Each same-site subset can be expressed as zero-distance atomic
        # actions. This avoids 2**n branching at a shared site while retaining
        # all subsets and all legal action orders in the nominal model.
        for point in (*required, *optional):
            if not swept & required_bits[point]:
                yield Stop(point, sweep=True), awaiting
        for point, trials in route.by_point.items():
            for trial in trials:
                bit = trial_bit[trial.channel]
                if awaiting & bit:
                    yield Stop(point, trials=(trial,)), awaiting & ~bit
        for channel, pickup in route.pickups.items():
            if pending & pickup_bit[channel] and not awaiting & trial_bit.get(channel, 0):
                yield Stop(pickup.point, pickup=channel), awaiting

    def visit(position, swept, awaiting, pending, cost):
        nonlocal best, best_cost, expanded
        unswept = required_mask & ~swept
        if not pending and not unswept:
            if cost < best_cost - 1e-7:
                best, best_cost = prefix.copy(), cost
            return True
        if cost + service_floor(position, unswept, awaiting, pending) >= best_cost - 1e-7:
            return True
        state = (position, swept, awaiting, pending)
        if seen.get(state, inf) <= cost:
            return True
        if expanded >= state_limit:
            return False
        expanded += 1
        seen[state] = cost
        remaining = remaining_of(swept)
        choices = []
        for stop, left in actions(swept, awaiting, pending):
            next_swept = swept | required_bits[stop.point] if stop.sweep else swept
            # A redundant optional sweep adds cost, never reduces any later
            # nominal service, and can be removed at the same place.
            if (stop.sweep and not (required_mask & required_bits[stop.point])
                    and footprint(swept) == footprint(next_swept)):
                continue
            new_pending = pending & ~pickup_bit.get(stop.pickup, 0)
            step = route._step_seconds(position, stop, remaining)
            predicted = step + service_floor(stop.point, required_mask & ~next_swept, left, new_pending)
            choices.append((predicted, not stop.sweep, -len(stop.trials), stop, left, new_pending, next_swept, step))
        for _, _, _, stop, left, new_pending, next_swept, step in sorted(choices, key=lambda v: v[:3]):
            prefix.append(stop)
            finished = visit(stop.point, next_swept, left, new_pending, cost + step)
            prefix.pop()
            if not finished:
                return False
        return True

    proved = visit(route.position, 0, all_trials, all_pickups, 0.)
    return best, proved
