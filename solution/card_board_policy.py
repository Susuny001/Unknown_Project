"""Offline card-board puzzle. No simulator, network, sensors or hidden-state input at play."""
from dataclasses import dataclass
from functools import lru_cache


@dataclass
class Node:
    worst: int
    action: tuple
    branches: dict


def plan(start, layouts, flip_cost):
    """Check squares or pay to return to start and reveal a card. Stop only when sure."""
    layouts = tuple(sorted({tuple(sorted(set(w))) for w in layouts}))
    if (type(start) is not int or type(flip_cost) is not int or flip_cost < 0
        or not layouts or any(type(x) is not int or x == start for w in layouts for x in w)):
        raise ValueError("use integer squares, unmarked start and nonnegative integer flip cost")
    worlds = tuple(frozenset(w) for w in layouts)

    @lru_cache(None)
    def choose(pos, checked, possible):
        remaining = set().union(*(worlds[i] for i in possible)) - checked
        if not remaining:
            return Node(0, ("stop",), {})
        best = None
        for square in sorted(remaining):
            groups = {}
            for i in possible:
                answer = square in worlds[i]
                groups.setdefault(answer, []).append(i)
            branches = {a: choose(square, checked | {square}, tuple(ids))
                        for a, ids in groups.items()}
            cost = abs(pos-square) + max(n.worst for n in branches.values())
            if best is None or cost < best.worst:
                best = Node(cost, ("check", square), branches)
        if len(possible) > 1:
            branches = {layouts[i]: choose(start, checked, (i,)) for i in possible}
            cost = abs(pos-start) + flip_cost + max(n.worst for n in branches.values())
            if cost < best.worst:
                best = Node(cost, ("flip",), branches)
        return best

    return choose(start, frozenset(), tuple(range(len(worlds))))


if __name__ == "__main__":
    tree = plan(2, [(0,), (4,)], 3)
    print("first:", tree.action, "worst total:", tree.worst)
