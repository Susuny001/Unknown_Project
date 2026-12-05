"""Exact open-route solver for fixed candidate actions and logical obligations."""

from __future__ import annotations

import heapq
from collections import Counter
from dataclasses import dataclass, field, replace
from fractions import Fraction
from functools import lru_cache
from itertools import count
from math import isqrt, lcm

from flatbread_q4_coverage import CoverageWitness, certifies_arena_exact, uncovered_heading
from flatbread_simulator import SPEED, Point


TIME_BITS = 24


@lru_cache(maxsize=65536)
def root_bounds(square: Fraction, bits: int) -> tuple[int, int]:
    """Enclose a nonnegative square root in integer units of 2**-bits."""
    scaled = square.numerator << (2 * bits)
    lower = isqrt(scaled // square.denominator)
    return lower, lower + (lower * lower * square.denominator != scaled)


def rational_root(square: Fraction) -> Fraction | None:
    numerator = isqrt(square.numerator)
    denominator = isqrt(square.denominator)
    if numerator * numerator == square.numerator and denominator * denominator == square.denominator:
        return Fraction(numerator, denominator)
    return None


def exact_movement_squares(points: tuple[Point, ...]) -> tuple[tuple[tuple[int, int], ...], list[list[Fraction]]]:
    """Scale coordinates once and store each squared travel time once per undirected leg."""
    coordinates = tuple(tuple(map(Fraction, point)) for point in points)
    units = lcm(*(value.denominator for point in coordinates for value in point))
    integer_points = tuple(tuple(value.numerator * (units // value.denominator) for value in point)
                           for point in coordinates)
    speed = Fraction(SPEED)
    factor = speed.denominator**2
    denominator = (units * speed.numerator)**2
    zero = Fraction(0)
    squares = [[zero] * len(points) for _ in points]
    for first, (x, y) in enumerate(integer_points):
        for second in range(first):
            a, b = integer_points[second]
            square = Fraction(((x - a)**2 + (y - b)**2) * factor, denominator)
            squares[first][second] = squares[second][first] = square
    return integer_points, squares


@dataclass(frozen=True, slots=True)
class ExactTime:
    seconds: int = 0
    leg_squares: tuple[Fraction, ...] = ()
    _default_bounds: tuple[int, int] | None = field(default=None, init=False, repr=False, compare=False)

    def plus(self, seconds: int, leg_square: Fraction) -> ExactTime:
        legs = (*self.leg_squares, leg_square) if leg_square else self.leg_squares
        updated = ExactTime(self.seconds + seconds, legs)
        low, high = self.bounds()
        leg_low, leg_high = root_bounds(leg_square, TIME_BITS)
        fixed = seconds << TIME_BITS
        object.__setattr__(updated, "_default_bounds", (low + fixed + leg_low, high + fixed + leg_high))
        return updated

    def bounds(self, bits: int = TIME_BITS) -> tuple[int, int]:
        if bits == TIME_BITS and self._default_bounds is not None:
            return self._default_bounds
        lower = upper = self.seconds << bits
        for square in self.leg_squares:
            a, b = root_bounds(square, bits)
            lower += a
            upper += b
        if bits == TIME_BITS:
            object.__setattr__(self, "_default_bounds", (lower, upper))
        return lower, upper

    def compare(self, other: ExactTime) -> int:
        lower, upper = self.bounds()
        other_lower, other_upper = other.bounds()
        if upper < other_lower:
            return -1
        if lower > other_upper:
            return 1
        if self.seconds == other.seconds and self.leg_squares == other.leg_squares:
            return 0

        # Terms whose squares differ by a rational square are in the
        # same square class. Distinct square classes are linearly
        # independent over the rationals.
        rational = Fraction(self.seconds - other.seconds)
        counts = Counter(self.leg_squares)
        counts.subtract(other.leg_squares)
        groups: dict[Fraction, Fraction] = {}
        for square, coefficient in counts.items():
            if not coefficient:
                continue
            exact = rational_root(square)
            if exact is not None:
                rational += coefficient * exact
                continue
            for representative in groups:
                ratio = rational_root(square / representative)
                if ratio is not None:
                    groups[representative] += coefficient * ratio
                    break
            else:
                groups[square] = Fraction(coefficient)
        groups = {square: coefficient for square, coefficient in groups.items() if coefficient}
        if not groups:
            return (rational > 0) - (rational < 0)

        bits = TIME_BITS
        while True:
            bits *= 2
            low = high = rational * (1 << bits)
            for square, coefficient in groups.items():
                a, b = root_bounds(square, bits)
                if coefficient < 0:
                    a, b = b, a
                low += coefficient * a
                high += coefficient * b
            if high < 0:
                return -1
            if low > 0:
                return 1


@dataclass(frozen=True)
class Action:
    point: Point
    covers: int
    requires: int = 0
    channels: tuple[int, ...] = ()
    service_seconds: int = 0


@dataclass(frozen=True)
class Implication:
    requires: int
    covers: int


@dataclass(frozen=True)
class ScheduledAction:
    index: int
    channels: tuple[int, ...]


@dataclass(frozen=True)
class ExactRoute:
    actions: tuple[ScheduledAction, ...]
    time: ExactTime | None
    optimal: bool
    lower_units: int | None
    expanded_states: int


@dataclass(frozen=True)
class ExactCoverageRoute:
    route: ExactRoute
    witnesses: tuple[CoverageWitness, ...]
    field_covered: bool


def channel_orders(channels: tuple[int, ...], current: int) -> tuple[tuple[int, tuple[int, ...], int], ...]:
    """Cheapest way to perform the reads for each possible ending channel."""
    if not channels:
        return ((current, (), 0),)
    result = []
    for ending in channels:
        middle = tuple(channel for channel in channels if channel != ending)
        if current in middle:
            middle = (current, *(channel for channel in middle if channel != current))
        order = (*middle, ending)
        duration = 5 * len(order) + len(order) - 1 + (order[0] != current)
        result.append((ending, order, duration))
    return tuple(result)


@dataclass(frozen=True, slots=True)
class _State:
    visited: int
    place: int
    channel: int
    time: ExactTime
    route: tuple[ScheduledAction, ...]


def _close(mask: int, implications: tuple[Implication, ...]) -> int:
    while True:
        previous = mask
        for rule in implications:
            if rule.requires & mask == rule.requires:
                mask |= rule.covers
        if mask == previous:
            return mask


def _checked_schedule(start: Point, actions: tuple[Action, ...], goal: int, current: int, completed: int,
                      implications: tuple[Implication, ...], schedule: tuple[ScheduledAction, ...]) -> ExactRoute | None:
    """Recheck a proposed upper bound under this problem's actions and tuner state."""
    visited = _close(completed, implications)
    seconds = 0
    positions = [start]
    for step in schedule:
        if not 0 <= step.index < len(actions):
            return None
        action = actions[step.index]
        if action.requires & ~visited or sorted(action.channels) != sorted(step.channels):
            return None
        for channel in step.channels:
            seconds += 5 + (channel != current)
            current = channel
        seconds += action.service_seconds
        positions.append(action.point)
        visited = _close(visited | action.covers, implications)
    if visited & goal != goal:
        return None
    _, squares = exact_movement_squares(tuple(positions))
    time = ExactTime(seconds, tuple(squares[i][i + 1] for i in range(len(schedule))))
    return ExactRoute(schedule, time, False, None, 0)


def plan_exact_route(start: Point, actions: tuple[Action, ...], goal: int, *, current_channel: int = 1,
                     completed: int = 0, state_limit: int | None = None,
                     implications: tuple[Implication, ...] = (),
                     incumbent: tuple[ScheduledAction, ...] | None = None) -> ExactRoute:
    """Jointly select actions, sites and order. Certify travel with exact comparisons.

    Every action completes the bits in its cover. A pickup is represented
    by its own bit with the required bearing bits as prerequisites.
    A sweep can simultaneously cover many spatial and angular obligations.
    """
    if goal < 0 or completed < 0 or state_limit is not None and state_limit < 0:
        raise ValueError("use nonnegative masks and an optional nonnegative state limit")
    if any(action.covers <= 0 or action.requires < 0 or action.service_seconds < 0 or
           len(action.channels) != len(set(action.channels)) for action in actions):
        raise ValueError("action masks, channels and costs must allow finite progress")
    if any(rule.requires <= 0 or rule.covers <= 0 for rule in implications):
        raise ValueError("logical consequences must use positive masks")

    points = tuple(dict.fromkeys((start, *(action.point for action in actions))))
    point_indices = {point: index for index, point in enumerate(points)}
    locations = [point_indices[action.point] for action in actions]
    coordinates, squares = exact_movement_squares(points)
    distances = [[root_bounds(square, TIME_BITS)[0] for square in row] for row in squares]

    def bits(mask: int):
        while mask:
            bit = mask & -mask
            yield bit
            mask ^= bit

    @lru_cache(maxsize=16384)
    def closure(mask: int) -> int:
        return _close(mask, implications)

    completed = closure(completed)
    reference = (None if incumbent is None else
                 _checked_schedule(start, actions, goal, current_channel, completed, implications, incumbent))
    derived = 0
    possible = completed
    for rule in implications:
        derived |= rule.covers
    for action in actions:
        possible |= action.covers
    if goal & ~closure(possible):
        return ExactRoute((), None, True, None, 0)

    prerequisites = tuple((rule.covers, rule.requires) for rule in implications)
    prerequisites += tuple((action.covers, action.requires) for action in actions if action.requires)

    @lru_cache(maxsize=8192)
    def remaining_needs(visited: int) -> int:
        needed = goal & ~visited
        while True:
            previous = needed
            for provides, requires in prerequisites:
                if provides & needed:
                    needed |= requires & ~visited
            if needed == previous:
                return needed

    explicit_goal = goal & ~derived
    providers = {bit: tuple(index for index, action in enumerate(actions) if action.covers & bit)
                 for bit in bits(explicit_goal & ~completed)}
    service_costs = tuple(action.service_seconds + 5 * len(action.channels) + max(0, len(action.channels) - 1)
                          for action in actions)
    unique_providers = {bit: options[0] for bit, options in providers.items() if len(options) == 1}
    unique_bits = sum(unique_providers)
    shared_providers = [(bit, options) for bit, options in providers.items() if len(options) > 1]
    capacity = list(service_costs)
    charged: dict[int, int] = {}
    for bit, options in sorted(shared_providers, key=lambda item: len(item[1])):
        charge = min(capacity[index] for index in options)
        if charge:
            charged[charge] = charged.get(charge, 0) | bit
            for index in options:
                capacity[index] -= charge

    @lru_cache(maxsize=8192)
    def obligations(mask: int) -> tuple[tuple[int, ...], int, int]:
        unique = {unique_providers[bit] for bit in bits(mask & unique_bits)}
        sites = tuple(sorted({locations[index] for index in unique}))
        visit_seconds = sum(service_costs[index] for index in unique)
        unforced = mask
        for index in unique:
            unforced &= ~actions[index].covers
        # The root charges never exceed an action's service cost. After
        # accounting for forced visits, none of the residual bits has a
        # forced provider, so the remaining obligations can share them.
        visit_seconds += sum(charge * (unforced & group).bit_count() for charge, group in charged.items())
        return sites, unforced, visit_seconds

    @lru_cache(maxsize=8192)
    def tree(sites: tuple[int, ...]) -> int:
        if len(sites) < 2:
            return 0
        first, *rest = sites
        connections = {site: distances[first][site] for site in rest}
        total = 0
        while connections:
            nearest = min(connections, key=connections.__getitem__)
            total += connections.pop(nearest)
            for site in connections:
                connections[site] = min(connections[site], distances[nearest][site])
        return total

    @lru_cache(maxsize=8192)
    def mandatory_movement(place: int, sites: tuple[int, ...]) -> int:
        approach = distances[place]
        entry = min((approach[site] for site in sites), default=0)
        mandatory = entry + tree(sites)
        if len(sites) > 1:
            incident = entry
            terminal_credit = 0
            for site in sites:
                first, second, *_ = sorted([approach[site], *(distances[site][peer] for peer in sites if peer != site)])
                incident += first + second
                terminal_credit = max(terminal_credit, second)
            mandatory = max(mandatory, (incident - terminal_credit) // 2)
        return mandatory

    @lru_cache(maxsize=256)
    def approach_groups(place: int) -> tuple[tuple[int, int], ...]:
        approach = distances[place]
        groups: dict[int, int] = {}
        for bit, options in shared_providers:
            distance = min(approach[locations[index]] for index in options)
            groups[distance] = groups.get(distance, 0) | bit
        return tuple(sorted(groups.items(), reverse=True))

    def bound(state: _State) -> int:
        missing = explicit_goal & ~state.visited
        lower, _ = state.time.bounds()
        sites, ordinary, service = obligations(missing)
        mandatory = mandatory_movement(state.place, sites)
        far = next((distance for distance, group in approach_groups(state.place) if ordinary & group), 0) if ordinary else 0
        return lower + max(mandatory, far) + (service << TIME_BITS)

    signatures: dict[int, int] = {}
    for index, action in enumerate(actions):
        for channel in action.channels:
            signatures[channel] = signatures.get(channel, 0) | 1 << index

    @lru_cache(maxsize=4096)
    def tuned_orders(channels: tuple[int, ...], current: int):
        by_signature = {}
        for ending, order, duration in channel_orders(channels, current):
            signature = signatures.get(ending, 0)
            previous = by_signature.get(signature)
            if previous is None or duration < previous[2]:
                by_signature[signature] = ending, order, duration
        return tuple(by_signature.values())

    initial = _State(completed, 0, current_channel, ExactTime(), ())
    active_channel_sets = {tuple(sorted(action.channels)) for action in actions if action.channels}
    order_independent = not implications and len(active_channel_sets) <= 1 and all(not a.requires for a in actions)
    if order_independent and len(points) > 12:
        forced = sorted({indices[0] for indices in providers.values() if len(indices) == 1})
        marked = completed
        for index in forced:
            marked |= actions[index].covers
        if marked & goal == goal:
            from flatbread_q4_path import mandatory_open_path

            route_points = tuple(dict.fromkeys((start, *(actions[index].point for index in forced))))
            tour = mandatory_open_path(route_points, state_limit)
            ranked = {route_points[index]: rank for rank, index in enumerate(tour.order)}
            heading = current_channel
            position = 0
            travel_time = ExactTime()
            schedule = []
            for index in sorted(forced, key=lambda item: ranked[actions[item].point]):
                action = actions[index]
                heading, channels, duration = min(channel_orders(action.channels, heading), key=lambda order: order[2])
                place = locations[index]
                travel_time = travel_time.plus(action.service_seconds + duration, squares[position][place])
                schedule.append(ScheduledAction(index, channels))
                position = place
            lower = travel_time.bounds()[0] if tour.proved else bound(initial)
            if reference is not None and not tour.proved and reference.time.compare(travel_time) < 0:
                return replace(reference, lower_units=lower, expanded_states=tour.expanded)
            return ExactRoute(tuple(schedule), travel_time, tour.proved, lower, tour.expanded)

    @lru_cache(maxsize=32768)
    def side(first: int, second: int, point: int) -> int:
        x, y = coordinates[first]
        a, b = coordinates[second]
        u, v = coordinates[point]
        determinant = (a - x) * (v - y) - (b - y) * (u - x)
        return (determinant > 0) - (determinant < 0)

    def children(state: _State):
        path = (0, *(locations[step.index] for step in state.route)) if order_independent else ()
        needed = remaining_needs(state.visited)
        for index, action in enumerate(actions):
            if not action.covers & needed or action.requires & ~state.visited:
                continue
            place = locations[index]
            # A proper crossing can be shortened by reversing the middle
            # segment when visits have no dependence on their order.
            if any(side(a, b, state.place) * side(a, b, place) < 0 and
                   side(state.place, place, a) * side(state.place, place, b) < 0 for a, b in zip(path, path[1:])):
                continue
            visited = closure(state.visited | action.covers)
            for ending, order, duration in tuned_orders(action.channels, state.channel):
                time = state.time.plus(action.service_seconds + duration, squares[state.place][place])
                yield _State(visited, place, ending, time, (*state.route, ScheduledAction(index, order)))

    def greedy_upper(initial_state: _State) -> _State | None:
        state = initial_state
        while state.visited & goal != goal:
            lower, _ = state.time.bounds()
            options = children(state)
            chosen = min(options, key=lambda child: ((child.time.bounds()[1] - lower) /
                                                     (child.visited ^ state.visited).bit_count()), default=None)
            if chosen is None:
                return None
            state = chosen
        return state

    tickets = count()
    queue = [(bound(initial), next(tickets), initial)]
    # Once a bit cannot contribute to a remaining task, doing more work
    # to set it cannot improve a route. Equal remaining needs also imply
    # the same unmet prerequisites for every still useful action.
    def key(state: _State) -> tuple[int, int, int]:
        return remaining_needs(state.visited), state.place, signatures.get(state.channel, 0)

    initial_key = key(initial)
    shortest: dict[tuple[int, int, int], ExactTime] = {initial_key: initial.time}
    best = reference
    greedy = greedy_upper(initial)
    if greedy is not None and (best is None or greedy.time.compare(best.time) < 0):
        best = ExactRoute(greedy.route, greedy.time, False, None, 0)
    expanded = 0
    halted = False
    while queue:
        lower, _, state = heapq.heappop(queue)
        if shortest[key(state)] is not state.time:
            continue
        if best is not None and lower >= best.time.bounds()[1]:
            break
        if state.visited & goal == goal:
            if best is None or state.time.compare(best.time) < 0:
                best = ExactRoute(state.route, state.time, False, None, 0)
            continue
        if state_limit is not None and expanded >= state_limit:
            halted = True
            break
        expanded += 1
        for next_state in children(state):
            signature = key(next_state)
            old = shortest.get(signature)
            if old is not None and next_state.time.compare(old) >= 0:
                continue
            next_lower = bound(next_state)
            if best is not None and next_lower >= best.time.bounds()[1]:
                continue
            shortest[signature] = next_state.time
            heapq.heappush(queue, (next_lower, next(tickets), next_state))

    if best is None:
        return ExactRoute((), None, not halted, lower if halted else None, expanded)
    certified_lower = min(lower, best.time.bounds()[0]) if halted else best.time.bounds()[0]
    return replace(best, optimal=not halted, lower_units=certified_lower, expanded_states=expanded)


def plan_exact_coverage_route(start: Point, candidates: tuple[Action, ...], goal: int,
                              sweeps: frozenset[int], surveyed: tuple[Point, ...] = (), *,
                              current_channel: int = 1, state_limit: int | None = None,
                              witness_limit: int | None = None,
                              implications: tuple[Implication, ...] = (),
                              completed: int = 0, prior_witnesses: tuple[CoverageWitness, ...] = (),
                              cover_basis: frozenset[int] | None = None,
                              incumbent: tuple[ScheduledAction, ...] | None = None) -> ExactCoverageRoute:
    """Prove the shortest route for the supplied sites with continuous arena coverage.

    A witness adds a necessary requirement. When the cheapest relaxed
    route also passes the continuous coverage check, the route attains
    the relaxation's lower bound.
    """
    if any(index < 0 or index >= len(candidates) for index in sweeps):
        raise ValueError("each sweep must refer to one of the supplied actions")
    if cover_basis is not None and not cover_basis <= sweeps:
        raise ValueError("a coverage basis may only include survey actions")
    if witness_limit is not None and witness_limit <= 0:
        raise ValueError("the optional witness limit must be positive")
    if state_limit is not None and state_limit <= 0:
        raise ValueError("the optional state limit must be positive")
    actions = list(candidates)
    next_bit = 1 << max([goal.bit_length(), completed.bit_length(), *(a.covers.bit_length() for a in actions),
                         *(a.requires.bit_length() for a in actions), *(r.covers.bit_length() for r in implications),
                         *(r.requires.bit_length() for r in implications)])
    witnesses: list[CoverageWitness] = []
    receiver_sets: set[tuple[int, ...]] = set()
    reference = (None if incumbent is None else
                 _checked_schedule(start, candidates, goal, current_channel, completed, implications, incumbent))
    if reference is not None and not certifies_arena_exact(
            (*surveyed, *(candidates[step.index].point for step in reference.actions if step.index in sweeps))):
        reference = None
    reference_indices = set() if reference is None else {step.index for step in reference.actions}

    def add_requirement(witness: CoverageWitness) -> bool:
        nonlocal goal, next_bit
        receivers = tuple(index for index in by_point if witness.receives_at(actions[index].point))
        if receivers in receiver_sets:
            return False
        receiver_sets.add(receivers)
        witnesses.append(witness)
        for index in receivers:
            actions[index] = replace(actions[index], covers=actions[index].covers | next_bit)
        goal |= next_bit
        next_bit <<= 1
        return True

    def bounded_result(route: ExactRoute) -> ExactCoverageRoute:
        given = (None if reference is None else
                 replace(reference, lower_units=route.lower_units, expanded_states=route.expanded_states))
        if cover_basis is None or not certifies_arena_exact((*surveyed, *(actions[i].point for i in cover_basis))):
            if given is not None:
                return ExactCoverageRoute(given, tuple(witnesses), True)
            return ExactCoverageRoute(replace(route, optimal=False), tuple(witnesses), False)
        # A complete known cover supplies a feasible upper bound even
        # when the relaxed shortest routes found so far miss a heading.
        # Force its sweep actions and construct a legal nominal route.
        active = [i for i, action in enumerate(actions) if i in cover_basis or i not in sweeps and action.covers]
        mask = goal
        prepared = []
        bit = next_bit
        for index in active:
            action = actions[index]
            if index in cover_basis:
                action = replace(action, covers=action.covers | bit)
                mask |= bit
                bit <<= 1
            prepared.append(action)

        def reaches_goal(choices: list[Action]) -> bool:
            reached = completed
            while reached & mask != mask:
                previous = reached
                for rule in implications:
                    if reached & rule.requires == rule.requires:
                        reached |= rule.covers
                for choice in choices:
                    if reached & choice.requires == choice.requires:
                        reached |= choice.covers
                if reached == previous:
                    return False
            return True

        # Only the diagnostic route is reduced. The optimizer still
        # compares every legal combination of probes and sweeps.
        available = dict(zip(active, prepared))
        for index in sorted(available, key=lambda index: available[index].covers.bit_count()):
            if index in cover_basis:
                continue
            smaller = [action for key, action in available.items() if key != index]
            if reaches_goal(smaller):
                del available[index]
        active = tuple(available)
        full = plan_exact_route(start, tuple(available.values()), mask, current_channel=current_channel,
                                state_limit=0, implications=implications, completed=completed)
        if given is not None and (full.time is None or given.time.compare(full.time) < 0):
            return ExactCoverageRoute(given, tuple(witnesses), True)
        if full.time is None:
            return ExactCoverageRoute(replace(route, optimal=False), tuple(witnesses), False)
        schedule = tuple(replace(step, index=active[step.index]) for step in full.actions)
        upper = ExactRoute(schedule, full.time, False, route.lower_units, route.expanded_states)
        return ExactCoverageRoute(upper, tuple(witnesses), True)

    by_point = tuple(sorted(sweeps))
    possible_points = tuple(dict.fromkeys(candidates[index].point for index in by_point))
    for witness in prior_witnesses:
        if witness_limit is not None and len(witnesses) >= witness_limit:
            break
        if witness not in witnesses and not any(witness.receives_at(station) for station in surveyed):
            add_requirement(witness)
    seed_points = possible_points
    if len(seed_points) > 32 and cover_basis is not None:
        seed_points = tuple(dict.fromkeys(candidates[index].point for index in sorted(cover_basis)))
    if len(seed_points) <= 32:
        for omitted in seed_points:
            if witness_limit is not None and len(witnesses) >= witness_limit:
                break
            remaining = (*surveyed, *(site for site in seed_points if site != omitted))
            witness = uncovered_heading(remaining)
            if witness is not None and witness not in witnesses:
                add_requirement(witness)
    expanded = 0
    while True:
        active = [index for index, action in enumerate(actions) if action.covers or index in reference_indices]
        # A verified schedule may still have stops that are redundant
        # for the finite witnesses. Keep them available to rescore it.
        reduced = tuple(actions[index] if actions[index].covers else replace(actions[index], covers=next_bit)
                        for index in active)
        positions = {original: reduced_index for reduced_index, original in enumerate(active)}
        initial_order = (None if reference is None else
                         tuple(replace(step, index=positions[step.index]) for step in reference.actions))
        remaining = None if state_limit is None else state_limit - expanded
        result = plan_exact_route(start, reduced, goal,
                                  current_channel=current_channel, state_limit=remaining,
                                  implications=implications, completed=completed, incumbent=initial_order)
        expanded += result.expanded_states
        result = replace(result, actions=tuple(replace(step, index=active[step.index]) for step in result.actions),
                         expanded_states=expanded)
        if result.time is None:
            return ExactCoverageRoute(result, tuple(witnesses), False) if result.optimal else bounded_result(result)
        stations = (*surveyed, *(actions[step.index].point for step in result.actions if step.index in sweeps))
        witness = uncovered_heading(stations)
        if witness is None and certifies_arena_exact(stations):
            return ExactCoverageRoute(result, tuple(witnesses), True)
        if (witness is None or witness_limit is not None and len(witnesses) >= witness_limit or
                state_limit is not None and expanded >= state_limit):
            return bounded_result(result)
        if not add_requirement(witness):
            return bounded_result(result)
