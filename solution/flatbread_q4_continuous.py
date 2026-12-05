"""Bound the shortest approach to a closing sweep over all receiver coordinates."""

from __future__ import annotations

import heapq
from dataclasses import dataclass
from fractions import Fraction
from itertools import count

from flatbread_q4_coverage import CoverageWitness, certifies_arena_exact, uncovered_heading
from flatbread_q4_exact import TIME_BITS, root_bounds
from flatbread_simulator import MIN_RECEPTION, Point


@dataclass(frozen=True)
class ClosingSweep:
    point: Point
    lower_square_m: Fraction
    upper_square_m: Fraction
    any_route_lower_m: Fraction
    boxes: int
    witnesses: int


@dataclass(frozen=True)
class _Box:
    low: tuple[Fraction, Fraction]
    high: tuple[Fraction, Fraction]

    def nearest(self, point):
        return tuple(max(lo, min(hi, coordinate)) for lo, hi, coordinate in zip(self.low, self.high, point))

    def divide(self):
        axis = max(range(2), key=lambda i: self.high[i] - self.low[i])
        middle = (self.low[axis] + self.high[axis]) / 2
        high = tuple(value if i != axis else middle for i, value in enumerate(self.high))
        low = tuple(value if i != axis else middle for i, value in enumerate(self.low))
        return _Box(self.low, high), _Box(low, self.high)


def _square(first, second):
    return sum((a - b)**2 for a, b in zip(first, second))


def _dot(first, second):
    return sum(a * b for a, b in zip(first, second))


def _keep_half_plane(polygon, normal, cutoff):
    clipped = []
    for a, b in zip(polygon, (*polygon[1:], polygon[0])):
        left, right = _dot(normal, a) - cutoff, _dot(normal, b) - cutoff
        if left >= 0:
            clipped.append(a)
        if (left < 0 < right) or (right < 0 < left):
            fraction = left / (left - right)
            clipped.append(tuple(x + fraction * (y - x) for x, y in zip(a, b)))
    if not clipped:
        raise ArithmeticError("a necessary half-plane excluded the verified receiver")
    return tuple(dict.fromkeys(clipped))


def _project_to_boundary(point, polygon):
    candidates = []
    for a, b in zip(polygon, (*polygon[1:], polygon[0])):
        side = tuple(y - x for x, y in zip(a, b))
        square = _dot(side, side)
        length = _dot(tuple(x - y for x, y in zip(point, a)), side)
        fraction = max(Fraction(0), min(Fraction(1), length / square)) if square else Fraction(0)
        candidates.append(tuple(x + fraction * y for x, y in zip(a, side)))
    return min(candidates, key=lambda candidate: _square(candidate, point))


def plan_closing_sweep(start: Point, surveyed: tuple[Point, ...], feasible: Point, *,
                       box_limit: int = 8000, gap_m: Fraction = Fraction(1, 50)) -> ClosingSweep:
    """Optimize a single new sweep, including places far from the supplied feasible one.

    A negative witness is a physically possible beacon and heading not
    heard at any past sweep. Every closing receiver must be in both its
    reception disk and forward half-plane. Boxes are never discarded
    based on sampled coverage. The feasible endpoint is checked in the
    continuous arena, and the unclosed boxes give a lower bound.
    """
    stations = tuple(sorted(set(surveyed)))
    if not certifies_arena_exact((*stations, feasible)):
        raise ValueError("the supplied receiver must close the entire field")
    first = uncovered_heading(stations)
    if first is None:
        raise ValueError("a checked uncovered position and heading is required")
    if gap_m < 0 or box_limit < 0:
        raise ValueError("search limits must be nonnegative")
    radius = Fraction(MIN_RECEPTION)
    origin = tuple(map(Fraction, start))
    scale = 1 << TIME_BITS

    point = tuple(map(Fraction, first.point))
    x, y = point
    initial = _Box((x - radius, y - radius), (x + radius, y + radius))
    polygon = ((x - radius, y - radius), (x + radius, y - radius),
               (x + radius, y + radius), (x - radius, y + radius))
    existing = tuple(tuple(map(Fraction, receiver)) for receiver in stations)
    constraints = set()
    discs = set()
    sides = set()
    any_route_lower = Fraction(0)

    def cut(heading, plane):
        nonlocal polygon
        if (heading, plane) not in sides:
            sides.add((heading, plane))
            polygon = _keep_half_plane(polygon, heading, plane)

    def add(witness: CoverageWitness):
        nonlocal any_route_lower
        if witness in constraints:
            return
        point, heading = tuple(map(Fraction, witness.point)), tuple(map(Fraction, witness.heading))
        plane = _dot(point, heading)
        constraints.add(witness)
        cut(heading, plane)
        disk_lower = Fraction(root_bounds(_square(origin, point), TIME_BITS)[0], scale) - radius
        gap = plane - _dot(origin, heading)
        side_lower = (Fraction(root_bounds(gap**2 / _dot(heading, heading), TIME_BITS)[0], scale)
                      if gap > 0 else Fraction(0))
        any_route_lower = max(any_route_lower, disk_lower, side_lower)
        if point in discs:
            return
        discs.add(point)
        relative = [tuple(a - b for a, b in zip(receiver, point)) for receiver in existing
                    if _square(receiver, point) <= radius**2]
        # At a fixed uncovered point, every normal on the boundary of the
        # cone of missed headings is a limit of strict misses. Approach it
        # from the known missed heading. A closing receiver obeys its
        # closed half-plane too, even where an old receiver lies on the edge.
        for a, b in relative:
            for normal in ((-b, a), (b, -a)):
                if normal != (0, 0) and all(_dot(normal, vector) <= 0 for vector in relative):
                    cut(normal, _dot(normal, point))
        if not relative:
            for normal in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                cut(normal, _dot(normal, point))

    def possible(box: _Box) -> bool:
        if any(_square(box.nearest(point), point) > radius**2 for point in discs):
            return False
        for heading, plane in sides:
            support = sum(direction * (hi if direction > 0 else lo)
                          for lo, hi, direction in zip(box.low, box.high, heading))
            if support < plane:
                return False
        return True

    add(first)
    best_point = feasible
    upper = _square(origin, tuple(map(Fraction, feasible)))
    tried = {feasible}

    def evaluate(coordinates):
        nonlocal best_point, upper
        point = tuple(map(float, coordinates))
        if point in tried:
            return
        tried.add(point)
        actual = tuple(map(Fraction, point))
        square = _square(origin, actual)
        if (square >= upper or any(_square(actual, p) > radius**2 for p in discs) or
                any(_dot(actual, u) < a for u, a in sides)):
            return
        witness = uncovered_heading((*stations, point), max_depth=10)
        if witness is not None:
            add(witness)
        elif certifies_arena_exact((*stations, point)):
            best_point, upper = point, square

    linear_lower = Fraction(0)
    target = origin
    for _ in range(32):
        target = (origin if initial.nearest(origin) == origin and all(_dot(origin, u) >= a for u, a in sides)
                  else _project_to_boundary(origin, polygon))
        linear_lower = _square(origin, target)
        outside = [point for point in sorted(discs) if _square(point, target) > radius**2]
        if outside:
            for point in outside:
                # Every normal gives a valid support bound. Use a dyadic
                # normal so successive tangents do not inflate denominators.
                normal = tuple(Fraction(round((a - b) * scale), scale) for a, b in zip(point, target))
                upper_projection = Fraction(root_bounds(_dot(normal, normal), TIME_BITS)[1], scale) * radius
                cut(normal, _dot(normal, point) - upper_projection)
            continue
        count_before = len(sides)
        evaluate(target)
        if len(sides) == count_before:
            break

    # Improving a feasible receiver along this segment supplies an upper
    # bound. The box search still covers all other directions.
    low, high = Fraction(0), Fraction(1)
    endpoint = tuple(map(Fraction, best_point))
    for _ in range(12):
        middle = (low + high) / 2
        old_upper = upper
        evaluate(tuple(a + (b - a) * middle for a, b in zip(target, endpoint)))
        if upper < old_upper:
            high = middle
        else:
            low = middle

    tickets = count()
    frontier = [(_square(origin, initial.nearest(origin)), next(tickets), initial)]
    boxes = 0
    while frontier and boxes < box_limit:
        lower, _, box = heapq.heappop(frontier)
        lower = max(lower, linear_lower)
        if lower >= upper:
            return ClosingSweep(best_point, upper, upper, any_route_lower, boxes, len(constraints))
        if not possible(box):
            continue
        difference = root_bounds(upper, TIME_BITS)[1] - root_bounds(lower, TIME_BITS)[0]
        if Fraction(difference, scale) <= gap_m:
            return ClosingSweep(best_point, lower, upper, any_route_lower, boxes, len(constraints))
        boxes += 1
        evaluate(box.nearest(origin))
        evaluate(tuple((a + b) / 2 for a, b in zip(box.low, box.high)))
        for child in box.divide():
            candidate = _square(origin, child.nearest(origin))
            if candidate < upper and possible(child):
                heapq.heappush(frontier, (candidate, next(tickets), child))
    lower = min(upper, max(linear_lower, frontier[0][0])) if frontier else upper
    return ClosingSweep(best_point, lower, upper, any_route_lower, boxes, len(constraints))
