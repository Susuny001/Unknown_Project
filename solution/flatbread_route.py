"""Open routes through fixed collection or coverage stops."""

from __future__ import annotations

import math
from fractions import Fraction
from functools import lru_cache
from math import isqrt

import numpy as np

from flatbread_simulator import Point

MILLIMETRES_PER_METRE = 1000


def distance_floor_mm(a: Point, b: Point) -> int:
    """Round down the distance between the exact binary input coordinates."""
    return distance_floor_units(a, b, MILLIMETRES_PER_METRE)


def distance_floor_units(a: Point, b: Point, units_per_metre: int) -> int:
    """Round down the exact binary-coordinate distance at a chosen scale."""
    squared = sum((Fraction(x) - Fraction(y)) ** 2 for x, y in zip(a, b))
    return isqrt(squared.numerator * units_per_metre**2 // squared.denominator)


def route_order(start: Point, points: list[Point]) -> list[int]:
    """Open nearest-neighbor tour improved with segment reversals."""
    distances = [[math.dist(point, other) for other in points] for point in [*points, start]]
    remaining = set(range(len(points)))
    previous = len(points)
    order = []
    while remaining:
        current = min(remaining, key=lambda index: (distances[previous][index], index))
        remaining.remove(current)
        order.append(current)
        previous = current
    for _ in range(3):
        improved = False
        previous = len(points)
        for first in range(len(order) - 1):
            left = order[first]
            for last in range(first + 1, len(order)):
                right = order[last]
                delta = distances[previous][right] - distances[previous][left]
                if last + 1 < len(order):
                    after = order[last + 1]
                    delta += distances[left][after] - distances[right][after]
                if delta < -1e-6:
                    order[first:last + 1] = reversed(order[first:last + 1])
                    left = right
                    improved = True
            previous = left
        if not improved:
            break
    return order


def open_route_costs(distances: np.ndarray) -> np.ndarray:
    """Find the shortest open path starting at each member of each subset."""
    count = len(distances)
    bits = 1 << np.arange(count)
    unreachable = np.iinfo(distances.dtype).max // 2
    costs = np.full((1 << count, count), unreachable, dtype=distances.dtype)
    costs[bits, np.arange(count)] = 0
    levels = [[] for _ in range(count + 1)]
    for subset in range(1, 1 << count):
        levels[subset.bit_count()].append(subset)
    for level in levels[2:]:
        subsets = np.array(level)
        for first, first_bit in enumerate(bits):
            starts_here = subsets[(subsets & first_bit) != 0]
            remaining = starts_here ^ first_bit
            costs[starts_here, first] = np.min(costs[remaining] + distances[first], axis=1)
    return costs


def precedence_route(start: Point, points: list[Point], prerequisites: list[int]) -> list[int] | None:
    """Return the shortest open order through fixed stops with prerequisite masks."""
    count = len(points)
    if len(prerequisites) != count or any(mask < 0 or mask >> count for mask in prerequisites):
        raise ValueError("a prerequisite mask must refer only to the supplied stops")
    if not points:
        return []
    distances = np.array([[math.dist(a, b) for b in points] for a in [*points, start]])
    bits = 1 << np.arange(count)
    costs = np.full((1 << count, count), np.inf)
    previous_stop = np.full((1 << count, count), -1, dtype=np.int32)
    for index, bit in enumerate(bits):
        if not prerequisites[index]:
            costs[bit, index] = distances[-1, index]

    by_size = [[] for _ in range(count + 1)]
    for mask in range(1, 1 << count):
        by_size[mask.bit_count()].append(mask)
    for masks in by_size[2:]:
        all_subsets = np.array(masks)
        for last, bit in enumerate(bits):
            before = all_subsets ^ bit
            allowed = ((all_subsets & bit) != 0) & ((before & prerequisites[last]) == prerequisites[last])
            subsets = all_subsets[allowed]
            choices = costs[before[allowed]] + distances[:-1, last]
            if len(subsets):
                previous = np.argmin(choices, axis=1)
                costs[subsets, last] = choices[np.arange(len(subsets)), previous]
                previous_stop[subsets, last] = previous

    last = int(np.argmin(costs[-1]))
    if math.isinf(costs[-1, last]):
        return None
    order = []
    remaining = (1 << count) - 1
    while remaining:
        order.append(last)
        old = int(previous_stop[remaining, last])
        remaining ^= 1 << last
        last = old
    return list(reversed(order))


def plan_confirmation_route(start: Point, stations: list[Point]) -> tuple[list[Point], bool]:
    """Minimize an open route over the given stations, using floor-millimetre edges.

    The second result says whether the minimum was proved within the search budget.
    Even when the budget is reached, the first result visits every station.
    """
    count = len(stations)
    if count < 2:
        return list(stations), True
    points = [*stations, start]
    distances = [[distance_floor_mm(a, b) for b in points] for a in points]
    remaining = (1 << count) - 1

    @lru_cache(maxsize=32768)
    def members(mask: int) -> tuple[int, ...]:
        indices = []
        while mask:
            first = mask & -mask
            indices.append(first.bit_length() - 1)
            mask ^= first
        return tuple(indices)

    if count <= 11:
        costs = open_route_costs(np.array(distances, dtype=np.int64)[:-1, :-1])
        current = count
        order = []
        while remaining:
            current = min(members(remaining), key=lambda index: distances[current][index] + costs[remaining, index])
            order.append(stations[current])
            remaining ^= 1 << current
        return order, True

    best_order = route_order(start, stations)
    upper = sum(distances[a][b] for a, b in zip([count, *best_order], best_order))
    cheapest_seen: dict[tuple[int, int], int] = {}
    expanded = 0

    @lru_cache(maxsize=32768)
    def spanning_tree_cost(mask: int) -> int:
        first, *rest = members(mask)
        costs = {index: distances[first][index] for index in rest}
        total = 0
        while costs:
            next_index = min(costs, key=costs.__getitem__)
            total += costs.pop(next_index)
            for index in costs:
                costs[index] = min(costs[index], distances[next_index][index])
        return total

    def lower_bound(current: int, mask: int) -> int:
        pending = members(mask)
        first_leg = min(distances[current][index] for index in pending)
        if len(pending) == 1:
            return first_leg
        # Both ends have degree one. Other points need two incident edges.
        degree_total = first_leg
        terminal_credit = 0
        for index in pending:
            first, second, *_ = sorted(distances[index][other]
                                       for other in (*pending, current) if index != other)
            degree_total += first + second
            terminal_credit = max(terminal_credit, second)
        return max(first_leg + spanning_tree_cost(mask), (degree_total - terminal_credit + 1) // 2)

    def improve(current: int, mask: int, length: int, prefix: list[int]) -> bool:
        nonlocal best_order, upper, expanded
        if not mask:
            if length < upper:
                upper = length
                best_order = prefix.copy()
            return True
        state = (current, mask)
        if length >= cheapest_seen.get(state, upper) or length + lower_bound(current, mask) >= upper:
            return True
        if expanded >= 20000:
            return False
        expanded += 1
        cheapest_seen[state] = length
        for index in sorted(members(mask), key=distances[current].__getitem__):
            prefix.append(index)
            finished = improve(index, mask ^ (1 << index), length + distances[current][index], prefix)
            prefix.pop()
            if not finished:
                return False
        return True

    proved = improve(count, remaining, 0, [])
    return [stations[index] for index in best_order], proved


