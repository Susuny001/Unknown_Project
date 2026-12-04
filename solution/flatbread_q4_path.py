"""Integer lower bounds for an open route through mandatory coordinates."""

from __future__ import annotations

from dataclasses import dataclass
from fractions import Fraction
from itertools import combinations

from flatbread_q4_exact import ExactTime, root_bounds
from flatbread_simulator import SPEED, Point


@dataclass(frozen=True)
class MandatoryPath:
    order: tuple[int, ...]
    proved: bool
    expanded: int


def mandatory_open_path(points: tuple[Point, ...], node_limit: int | None, *,
                        last_index: int | None = None) -> MandatoryPath:
    """Certify a shortest path starting at points[0], with any endpoint.

    A zero-length dummy return closes a path to a tour. Removing the
    dummy vertex leaves a spanning tree, so a minimum tree plus two
    dummy edges is a lower bound. Integer vertex penalties favor degree
    two and cancel in every tour, irrespective of how they were chosen.
    """
    end = len(points)
    if last_index is not None and not 0 < last_index < end:
        raise ValueError("a fixed destination must be an index after the start")
    if end < 3:
        return MandatoryPath(tuple(range(end)), True, 0)
    bits = 44
    edges = tuple(combinations(range(end + 1), 2))
    edge_ids = {edge: index for index, edge in enumerate(edges)}
    points_exact = tuple(tuple(map(Fraction, point)) for point in points)
    squares = tuple(Fraction(0) if b == end else
                    sum((x - y)**2 for x, y in zip(points_exact[a], points_exact[b])) / Fraction(SPEED)**2
                    for a, b in edges)
    costs = tuple(root_bounds(square, bits)[0] for square in squares)
    incident = tuple(frozenset(index for index, edge in enumerate(edges) if vertex in edge)
                     for vertex in range(end + 1))

    def edge(a: int, b: int) -> int:
        return edge_ids[min(a, b), max(a, b)]

    def order_cost(order: list[int]) -> ExactTime:
        return ExactTime(0, tuple(squares[edge(a, b)] for a, b in zip(order, order[1:])))

    best_order = [0]
    waiting = set(range(1, end))
    if last_index is not None:
        waiting.remove(last_index)
    while waiting:
        nearest = min(waiting, key=lambda point: costs[edge(best_order[-1], point)])
        best_order.append(nearest)
        waiting.remove(nearest)
    if last_index is not None:
        best_order.append(last_index)
    best_order.append(end)
    while True:
        improvement = 0
        for i, (a, b) in enumerate(zip(best_order, best_order[1:])):
            for j in range(i + 2, end - (last_index is not None)):
                c, d = best_order[j], best_order[j + 1]
                saved = costs[edge(a, b)] + costs[edge(c, d)] - costs[edge(a, c)] - costs[edge(b, d)]
                if saved > improvement:
                    improvement, left, right = saved, i, j
        if improvement <= 0:
            break
        best_order[left + 1:right + 1] = reversed(best_order[left + 1:right + 1])
    best_time = order_cost(best_order)
    upper = best_time.bounds(bits)[1]

    def propagate(forced: frozenset[int], excluded: frozenset[int]):
        while True:
            require, forbid = set(forced), set(excluded)
            for connections in incident:
                needed = connections & forced
                allowed = connections - excluded
                if len(needed) > 2 or len(allowed) < 2:
                    return None
                if len(needed) == 2:
                    forbid.update(allowed - needed)
                if len(allowed) == 2:
                    require.update(allowed)
            if require & forbid:
                return None
            if require == forced and forbid == excluded:
                return forced, excluded
            forced, excluded = frozenset(require), frozenset(forbid)

    def minimum_tree(forced: frozenset[int], excluded: frozenset[int], penalties: tuple[int, ...]):
        adjusted = tuple(cost + penalties[a] + penalties[b] for cost, (a, b) in zip(costs, edges))
        parent = list(range(end))

        def root(vertex: int) -> int:
            while parent[vertex] != vertex:
                parent[vertex] = parent[parent[vertex]]
                vertex = parent[vertex]
            return vertex

        chosen = list(forced - incident[end])
        for index in chosen:
            a, b = edges[index]
            left, right = root(a), root(b)
            if left == right:
                return None
            parent[left] = right
        for index in sorted(set(range(len(edges))) - forced - excluded - incident[end], key=adjusted.__getitem__):
            if len(chosen) == end - 1:
                break
            a, b = edges[index]
            left, right = root(a), root(b)
            if left != right:
                parent[left] = right
                chosen.append(index)
        if len(chosen) != end - 1:
            return None
        exits = forced & incident[end]
        choices = sorted(incident[end] - excluded - exits, key=adjusted.__getitem__)
        chosen.extend(exits)
        chosen.extend(choices[:2 - len(exits)])
        degree = [-2] * (end + 1)
        for index in chosen:
            a, b = edges[index]
            degree[a] += 1
            degree[b] += 1
        lower = sum(adjusted[index] for index in chosen) - 2 * sum(penalties)
        return lower, chosen, degree

    def tour_order(chosen: list[int]) -> list[int]:
        neighbors: list[list[int]] = [[] for _ in incident]
        for index in chosen:
            a, b = edges[index]
            neighbors[a].append(b)
            neighbors[b].append(a)
        order = [0]
        previous = end
        while order[-1] != end:
            vertex = order[-1]
            left, right = neighbors[vertex]
            order.append(right if left == previous else left)
            previous = vertex
        return order

    endpoint_edges = {edge(0, end)}
    if last_index is not None:
        endpoint_edges.add(edge(last_index, end))
    pending = [(frozenset(endpoint_edges), frozenset(), (0,) * (end + 1))]
    expanded = 0
    while pending:
        forced, excluded, penalties = pending.pop()
        constraints = propagate(forced, excluded)
        if constraints is None:
            continue
        if node_limit is not None and expanded == node_limit:
            return MandatoryPath(tuple(best_order[:-1]), False, expanded)
        expanded += 1
        forced, excluded = constraints
        strongest = minimum_tree(forced, excluded, penalties), penalties
        for iteration in range(64 if expanded == 1 else 18):
            result = strongest[0] if iteration == 0 else minimum_tree(forced, excluded, penalties)
            if result is None or result[0] >= upper or not any(result[2]):
                strongest = result, penalties
                break
            lower, _, degree = result
            if lower > strongest[0][0]:
                strongest = result, penalties
            factor = 3 if iteration < 12 else 1
            step = max(1, factor * (upper - lower) // (2 * sum(error**2 for error in degree)))
            penalties = tuple(value + step * error for value, error in zip(penalties, degree))
        result, penalties = strongest
        if result is None or result[0] >= upper:
            continue
        _, chosen, degree = result
        if not any(degree):
            order = tour_order(chosen)
            time = order_cost(order)
            if time.compare(best_time) < 0:
                best_order, best_time = order, time
                upper = time.bounds(bits)[1]
            # Estimates rounded down can leave close alternatives. A
            # different tour must omit at least one edge of this tour.
            omit = [index for index in chosen if index not in forced]
        else:
            vertex = max(range(end), key=degree.__getitem__)
            optional = (incident[vertex] & set(chosen)) - forced
            needed = 3 - len(incident[vertex] & forced)
            omit = sorted(optional, key=costs.__getitem__, reverse=True)[:needed]
        # Partition by the first omitted edge. In the degree case no
        # valid tour can keep all these edges at this vertex.
        for index in omit:
            pending.append((forced, excluded | {index}, penalties))
            forced = forced | {index}
    return MandatoryPath(tuple(best_order[:-1]), True, expanded)
