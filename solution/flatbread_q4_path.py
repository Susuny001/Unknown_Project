"""Certified open order through a set of mandatory coordinates."""

from __future__ import annotations

from fractions import Fraction
from itertools import combinations
from math import atan2, hypot

from flatbread_q4_exact import ExactTime, TIME_BITS, root_bounds
from flatbread_simulator import SPEED, Point


def mandatory_open_path(points: tuple[Point, ...], node_limit: int | None) -> tuple[int, ...] | None:
    """Return a proved route through distinct points, starting at points[0].

    The integer edge objective is rounded down. The integer lower bound
    for all remaining circuits must exceed the radical upper bound of
    the current route after its equal or close candidates are compared.
    """
    if len(points) < 2:
        return tuple(range(len(points)))
    try:
        import numpy as np
        from scipy.optimize import Bounds, LinearConstraint, milp
        from scipy.sparse import csr_matrix
    except ImportError:
        return None

    path_end = len(points)
    edges = tuple(combinations(range(path_end + 1), 2))
    indices = {edge: index for index, edge in enumerate(edges)}
    integer_bits = 18
    ratio = 1 << (TIME_BITS - integer_bits)
    scale = Fraction(SPEED)**2
    squares = tuple(Fraction(0) if b == path_end else
                    sum((Fraction(x) - Fraction(y))**2 for x, y in zip(points[a], points[b])) / scale
                    for a, b in edges)
    costs = np.array([root_bounds(square, integer_bits)[0] for square in squares], dtype=float)
    if sum(costs) >= 2**50:
        return None
    lower_bounds = np.zeros(len(edges))
    lower_bounds[indices[(0, path_end)]] = 1.
    rows = [np.array([int(vertex in edge) for edge in edges]) for vertex in range(path_end + 1)]
    lower = [2.] * len(rows)
    upper = lower.copy()
    options = {"mip_rel_gap": 0.}
    if node_limit is not None:
        options["node_limit"] = node_limit

    def circuit(selected: tuple[tuple[int, int], ...]) -> tuple[int, ...] | None:
        links: list[list[int]] = [[] for _ in range(path_end + 1)]
        for a, b in selected:
            links[a].append(b)
            links[b].append(a)
        if any(len(neighbors) != 2 for neighbors in links) or path_end not in links[0]:
            raise ValueError("integer solver did not return a circuit")
        remaining = set(range(path_end + 1))
        parts = []
        while remaining:
            vertex = remaining.pop()
            group = {vertex}
            pending = links[vertex].copy()
            while pending:
                vertex = pending.pop()
                if vertex in group:
                    continue
                group.add(vertex)
                remaining.remove(vertex)
                pending.extend(links[vertex])
            parts.append(group)
        if len(parts) > 1:
            for group in parts:
                rows.append(np.array([int((a in group) != (b in group)) for a, b in edges]))
                lower.append(2.)
                upper.append(np.inf)
            return None
        order = [0]
        previous, vertex = 0, next(neighbor for neighbor in links[0] if neighbor != path_end)
        while vertex != path_end:
            order.append(vertex)
            previous, vertex = vertex, next(neighbor for neighbor in links[vertex] if neighbor != previous)
        return tuple(order)

    # Rotating or reflecting rings produces other feasible routes through
    # the same mandatory sites. Evaluate each exactly before excluding it.
    circles: dict[int, list[int]] = {}
    for index in range(1, path_end):
        x, y = points[index]
        circles.setdefault(round(hypot(x, y) * 1000), []).append(index)
    rings = [sorted(group, key=lambda i: atan2(points[i][1], points[i][0])) for group in circles.values()]
    rotations = max(map(len, rings), default=1)
    seen = set()
    best: tuple[ExactTime, tuple[int, ...]] | None = None
    while True:
        answer = milp(costs, integrality=np.ones(len(edges)), bounds=Bounds(lower_bounds, np.ones(len(edges))),
                      constraints=LinearConstraint(csr_matrix(np.asarray(rows)), lower, upper), options=options)
        if answer.status == 2:
            return None if best is None else best[1]
        if answer.status != 0 or answer.x is None:
            return None
        dual = answer.mip_dual_bound
        # Integer objectives below 2**50 are exactly representable. The
        # extra unit prevents floating-point solver tolerance from raising
        # the lower bound used for the radical comparison.
        if best is not None and (int(dual) - 1) * ratio >= best[0].bounds()[1]:
            return best[1]
        selected = tuple(edge for edge, value in zip(edges, answer.x) if value > 0.5)
        order = circuit(selected)
        if order is None:
            continue
        for direction in (-1, 1):
            for shift in range(rotations):
                mapping = {0: 0, path_end: path_end}
                for ring in rings:
                    mapping.update((index, ring[(direction * offset + shift) % len(ring)])
                                   for offset, index in enumerate(ring))
                transformed = tuple(mapping[index] for index in order)
                walk = (*transformed, path_end, 0)
                candidate = tuple(sorted(tuple(sorted((a, b))) for a, b in zip(walk, walk[1:])))
                if candidate in seen:
                    continue
                seen.add(candidate)
                time = ExactTime(0, tuple(squares[indices[edge]] for edge in candidate if path_end not in edge))
                if best is None or time.compare(best[0]) < 0:
                    best = time, transformed
                chosen = set(candidate)
                rows.append(np.array([int(edge in chosen) for edge in edges]))
                lower.append(-np.inf)
                upper.append(float(len(candidate) - 1))
