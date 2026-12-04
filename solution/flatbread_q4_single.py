"""Prove visit order when only one remaining channel needs second bearings."""

from __future__ import annotations

from fractions import Fraction
from functools import lru_cache

from flatbread_q4_bands import JointBearingRegion
from flatbread_q4_exact import TIME_BITS, Action, ExactRoute, ExactTime, ScheduledAction, root_bounds
from flatbread_q4_path import mandatory_open_path
from flatbread_simulator import SPEED, Point


def plan_single_bearing(start: Point, active_channel: int, region: JointBearingRegion,
                        actions: tuple[Action, ...], pickup_index: int, state_limit: int | None) -> ExactRoute:
    """Select interval-covering probe pairs and order all their distinct reads.

    The input consists of one channel's unused probes and the mandatory
    pickups. A route that completes localization contains a chain of
    measured bands from the near end of the bearing polygon to the far
    end. Reads outside such a chain can be omitted. Other pickups may
    appear anywhere among the selected reads.
    """
    channel = next((action.channels[0] for action in actions if action.channels), active_channel)
    by_point = {action.point: 1 << index for index, action in enumerate(actions) if action.channels}
    pickups = tuple(index + 1 for index, action in enumerate(actions) if not action.channels)
    pickup_service = sum(actions[index - 1].service_seconds for index in pickups)
    target = pickup_index + 1
    other_pickups = tuple(site for site in pickups if site != target)
    options = tuple(sorted({(band.low, band.high, sum(by_point.get(point, 0) for point in band.stops))
                            for band in region.bands}, key=lambda band: (-band[1], band[0], band[2])))
    assigned = 0
    disjoint = True
    for _, _, reads in options:
        disjoint &= not (assigned & reads)
        assigned |= reads
    depth = region.high - region.low
    checkpoints = tuple(region.low + index * depth / 4 for index in range(1, 5))
    checkpoint_reads = tuple((point, tuple({reads for low, high, reads in options if low <= point <= high}))
                             for point in checkpoints)
    points = (start, *(action.point for action in actions))
    coordinates = tuple(tuple(map(Fraction, point)) for point in points)
    speed_squared = Fraction(SPEED)**2
    squares = tuple(tuple(sum((x - y)**2 for x, y in zip(a, b)) / speed_squared for b in coordinates)
                    for a in coordinates)
    distances = tuple(tuple(root_bounds(square, TIME_BITS)[0] for square in row) for row in squares)

    def indices(mask: int) -> tuple[int, ...]:
        result = []
        while mask:
            bit = mask & -mask
            result.append(bit.bit_length())
            mask ^= bit
        return tuple(result)

    def service(reads: int) -> int:
        return pickup_service + 5 * reads + (reads > 0 and channel != active_channel)

    expanded = 0
    splits = []
    for mask in range(1 << len(other_pickups)):
        # All bearing reads precede the target. Each other pickup can be
        # assigned to either side. Once that assignment is made, the two
        # pieces meet at a fixed point and their optimal times add.
        before = tuple(site for index, site in enumerate(other_pickups) if mask & (1 << index))
        after = (target, *(site for site in other_pickups if site not in before))
        remaining = None if state_limit is None else state_limit - expanded
        suffix = mandatory_open_path(tuple(points[site] for site in after), remaining)
        expanded += suffix.expanded
        if not suffix.proved:
            return ExactRoute((), None, False, distances[0][target] + (pickup_service << TIME_BITS), expanded)
        tail = tuple(after[index] for index in suffix.order)
        tail_time = ExactTime(0, tuple(squares[a][b] for a, b in zip(tail, tail[1:])))
        splits.append((before, tail[1:], tail_time.bounds()[0]))

    @lru_cache(maxsize=8192)
    def prefix_lower(mask: int, before: tuple[int, ...]) -> int:
        sites = (*indices(mask), *before, target)
        connections = {site: distances[0][site] for site in sites}
        tree = 0
        while connections:
            near = min(connections, key=connections.__getitem__)
            tree += connections.pop(near)
            for site in connections:
                connections[site] = min(connections[site], distances[near][site])
        all_sites = (0, *sites)
        incident = 0
        for offset, site in enumerate(all_sites):
            degree = 1 if offset in (0, len(all_sites) - 1) else 2
            legs = sorted(distances[site][other] for other in all_sites if other != site)
            incident += sum(legs[:degree])
        return max(tree, incident // 2)

    @lru_cache(maxsize=8192)
    def lower_bound(mask: int) -> int:
        travel = min(prefix_lower(mask, before) + suffix for before, _, suffix in splits)
        return travel + (service(mask.bit_count()) << TIME_BITS)

    @lru_cache(maxsize=8192)
    def extensions(previous: Fraction | None, frontier: Fraction) -> tuple[tuple[Fraction, int], ...]:
        return tuple((high, reads) for low, high, reads in options
                     if low <= frontier < high and (previous is None or previous < low))

    @lru_cache(maxsize=8192)
    def additional_reads(previous: Fraction | None, frontier: Fraction) -> int | None:
        if frontier == region.high:
            return 0
        costs = []
        for high, reads in extensions(previous, frontier):
            downstream = additional_reads(frontier, high)
            if downstream is not None:
                costs.append(downstream + (reads.bit_count() if disjoint else 0))
        return min(costs, default=None)

    @lru_cache(maxsize=8192)
    def remaining_bound(frontier: Fraction, selected: int) -> int:
        future = max((min(lower_bound(selected | probe) for probe in providers)
                      for point, providers in checkpoint_reads if frontier < point), default=0)
        return max(lower_bound(selected), future)

    pending = [(None, region.low, 0)]
    seen = set()
    finished = set()
    upper = None
    best = None
    schedule = ()
    proved = True
    while pending:
        previous, frontier, selected = pending.pop()
        state = previous, frontier, selected
        reads_due = additional_reads(previous, frontier)
        if state in seen or reads_due is None:
            continue
        guaranteed_reads = (service(selected.bit_count() + reads_due) - service(selected.bit_count())) << TIME_BITS
        if upper is not None and max(remaining_bound(frontier, selected), lower_bound(selected) + guaranteed_reads) >= upper:
            continue
        if state_limit is not None and expanded == state_limit:
            proved = False
            break
        seen.add(state)
        expanded += 1
        if frontier == region.high:
            if selected in finished:
                continue
            finished.add(selected)
            probes = indices(selected)
            service_seconds = service(selected.bit_count())
            choices = sorted(splits, key=lambda split: prefix_lower(selected, split[0]) + split[2])
            for before, after, suffix_lower in choices:
                lower = prefix_lower(selected, before) + suffix_lower + (service_seconds << TIME_BITS)
                if upper is not None and lower >= upper:
                    break
                sites = (0, *probes, *before, target)
                remaining = None if state_limit is None else state_limit - expanded
                tour = mandatory_open_path(tuple(points[index] for index in sites), remaining, last_index=len(sites) - 1)
                expanded += tour.expanded
                order = (*(sites[index] for index in tour.order), *after)
                time = ExactTime(service_seconds, tuple(squares[a][b] for a, b in zip(order, order[1:])))
                if best is None or time.compare(best) < 0:
                    schedule = tuple(ScheduledAction(site - 1, actions[site - 1].channels) for site in order[1:])
                    best = time
                    upper = time.bounds()[1]
                if not tour.proved:
                    proved = False
                    break
            if not proved:
                break
            continue
        # In a minimal cover the newest band cannot start before the
        # second-most-recent endpoint. Such a band would make the
        # most-recent band redundant.
        next_bands = {(frontier, high, selected | reads) for high, reads in extensions(previous, frontier)}
        pending.extend(sorted(next_bands, key=lambda step: (-step[1], remaining_bound(step[1], step[2])),
                              reverse=True))
    lower = best.bounds()[0] if proved and best is not None else remaining_bound(region.low, 0)
    return ExactRoute(schedule, best, proved, lower, expanded)
