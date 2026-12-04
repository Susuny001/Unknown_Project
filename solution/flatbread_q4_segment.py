"""Jointly choose a continuous stop on a certified segment and an open order."""

from __future__ import annotations

from dataclasses import replace
from fractions import Fraction
from math import dist

from flatbread_q4_coverage import certifies_arena_exact, uncovered_heading
from flatbread_q4_exact import Action, ExactRoute, ExactTime, Implication, plan_exact_route
from flatbread_q4_path import mandatory_open_path
from flatbread_simulator import SPEED, Point


def closest_detour(previous: Point, following: Point | None, start: Point,
                   end: Point) -> tuple[Fraction, Fraction]:
    """Minimize the sum of the incoming and outgoing lengths on a segment."""
    x, y = map(Fraction, start)
    dx, dy = Fraction(end[0]) - x, Fraction(end[1]) - y
    length_squared = dx**2 + dy**2
    if length_squared == 0:
        return x, y

    def coordinates(point: Point) -> tuple[Fraction, Fraction]:
        px, py = Fraction(point[0]) - x, Fraction(point[1]) - y
        return (px * dx + py * dy) / length_squared, abs(dx * py - dy * px)

    first, height = coordinates(previous)
    projection = first
    if following is not None:
        last, second_height = coordinates(following)
        if height + second_height:
            # Unfold the broken path by placing its two ends on opposite
            # sides of the supporting line with the same unsigned heights.
            projection = (first * second_height + last * height) / (height + second_height)
    offset = max(Fraction(0), min(Fraction(1), projection))
    return x + dx * offset, y + dy * offset


def plan_one_continuous_stop(start: Point, fixed: tuple[Action, ...], movable: Action,
                             feasible: tuple[Point, Point], goal: int, *, current_channel: int = 1,
                             implications: tuple[Implication, ...] = ()) -> tuple[tuple[Action, ...], ExactRoute]:
    """Solve the joint choice and order when one action has a certified segment.

    Its logical effects must hold at each point of the segment. In every
    possible route the movable action has fixed neighbours, except for
    the open endpoint, so the optimal coordinate occurs in the set below.
    """
    points = tuple(dict.fromkeys(action.point for action in fixed))
    candidates = dict.fromkeys(closest_detour(before, after, *feasible)
                               for before in (start, *points) for after in (*points, None))
    actions = (*fixed, *(replace(movable, point=point) for point in candidates))
    return actions, plan_exact_route(start, actions, goal, current_channel=current_channel,
                                     implications=implications)


def refine_confirmation_order(start: Point, stops: tuple[Point, ...], surveyed: set[Point]) -> tuple[Point, ...]:
    """Improve an already shortest fixed order by certifying one movable receiver."""
    if not stops:
        return stops
    path = tuple(dict.fromkeys((start, *stops)))
    speed_squared = Fraction(SPEED)**2

    def time_for(order) -> ExactTime:
        legs = tuple(sum((Fraction(a) - Fraction(b))**2 for a, b in zip(first, second)) / speed_squared
                     for first, second in zip(order, order[1:]))
        return ExactTime(0, legs)

    original_time = time_for(path)
    best, best_time = stops, original_time
    for index, station in enumerate(path[1:], 1):
        following = path[index + 1] if index + 1 < len(path) else None
        prior = path[index - 1]
        focus = prior if following is None else tuple((a + b) / 2 for a, b in zip(prior, following))
        length = dist(station, focus)
        if length < 25:
            continue
        fixed = tuple(point for point in stops if point != station)
        covered = surveyed | set(fixed)
        for reach in (350., 210., 130., 70., 25.):
            weight = min(1., reach / length)
            endpoint = tuple(a + (b - a) * weight for a, b in zip(station, focus))
            distance_squared = sum((Fraction(a) - Fraction(b))**2 for a, b in zip(station, endpoint))
            if best_time.plus(0, 4 * distance_squared / speed_squared).compare(original_time) <= 0:
                continue
            if uncovered_heading((*covered, endpoint), max_depth=5) is not None:
                continue
            if certifies_arena_exact(covered, moving=((station, endpoint),)):
                break
        else:
            continue

        # Every possible order leaves just two fixed neighbours of the
        # movable station (or one neighbour if the route ends there).
        locations = tuple(dict.fromkeys((start, *fixed)))
        candidates = dict.fromkeys(closest_detour(before, after, station, endpoint)
                                   for before in locations for after in (*locations[1:], None) if after != before)
        segment_best, segment_time = None, best_time
        for candidate in candidates:
            points = (*locations, candidate)
            tour = mandatory_open_path(points, 2400)
            if not tour.proved:
                break
            ordered = tuple(points[place] for place in tour.order)
            duration = time_for(ordered)
            if duration.compare(segment_time) < 0:
                segment_best, segment_time = ordered, duration
        else:
            if segment_best is None:
                continue
            rounded = tuple(tuple(map(float, point)) for point in segment_best)
            rounded_time = time_for(rounded)
            receivers = rounded if start in stops else rounded[1:]
            if rounded_time.compare(best_time) < 0 and certifies_arena_exact(surveyed | set(receivers)):
                best, best_time = receivers, rounded_time
    return best
