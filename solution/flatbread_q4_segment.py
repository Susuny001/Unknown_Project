"""Jointly choose a continuous stop on a certified segment and an open order."""

from __future__ import annotations

from dataclasses import replace
from fractions import Fraction

from flatbread_q4_exact import Action, ExactRoute, Implication, plan_exact_route
from flatbread_simulator import Point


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
