"""Observation-only Q4 collection actions for route planning.

A pickup certificate is for the restricted one-identification problem, not a
lower bound for arbitrary whole-game policies.  Optional scans and measurements
are separate route actions: neither their costs nor their benefits are hidden here.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal, Protocol, Sequence

from flatbread_q4_contact import contact_through
from flatbread_q4_local import (
    narrow_after_miss, narrow_after_miss_pair, optimize_bearing_transect, plan_bearing_finish,
)
from flatbread_simulator import IDENTIFY_RADIUS, SPEED, STRONG_RADIUS, Point, Robot
from question2_certify import clip

IDENTIFICATION_SECONDS = 3.
PICKUP_SECONDS = 2.
BEARING_SECONDS = 5.
SWITCH_SECONDS = 1.


class CollectionTrack(Protocol):
    """Only the public observation-derived parts of a Q4 track."""
    @property
    def polygon(self) -> Sequence[Point]: ...

    @property
    def positive(self) -> Sequence[Point]: ...

    @property
    def negative(self) -> Sequence[Point]: ...

    @property
    def axis(self) -> Point: ...


@dataclass(frozen=True)
class OneContactLeg:
    start: Point
    site: Point
    exit_polygon: tuple[Point, ...]
    onward: Point
    lower_seconds: float
    upper_seconds: float
    pickup_upper_seconds: float
    replan_after_identify: bool = True


def one_contact_leg(track: CollectionTrack, start: Point, onward: Point, *,
                    tolerance_seconds: float = .01, node_limit: int = 1600) -> OneContactLeg | None:
    """Certify motion to a guaranteed optical point, actual pickup, and a fixed onward point.

    The minimax objective is |start-s| + max_x(|s-x|+|x-onward|), with x
    in the observation-derived convex enclosure, plus the two action times.
    The bound does not include the next action at onward.  It bounds the
    restricted robust problem only, not a schedule that can take more reads
    or a smaller exact, possibly nonconvex, set than the enclosure.
    """
    polygon = list(track.polygon)
    if not polygon:
        return None
    for miss in dict.fromkeys(track.negative):
        if len(track.positive) >= 2:
            polygon = narrow_after_miss(polygon, miss, track.positive)
    polygon = narrow_after_miss_pair(polygon, track.positive, track.negative)
    polygon = tuple(dict.fromkeys(polygon))
    bound = contact_through(start, onward, polygon, tolerance_seconds=tolerance_seconds, node_limit=node_limit)
    if bound is None:
        return None
    radius = max(math.dist(bound.point, point) for point in polygon)
    if radius >= IDENTIFY_RADIUS:
        return None
    pickup_upper = (
        IDENTIFICATION_SECONDS + PICKUP_SECONDS + (math.dist(start, bound.point) + radius) / SPEED
    )
    return OneContactLeg(start, bound.point, polygon, onward, bound.lower_seconds,
                         bound.upper_seconds, math.nextafter(pickup_upper, math.inf))


@dataclass(frozen=True)
class ContactReading:
    kind: Literal['picked_up', 'absent']
    position: Point


def execute_one_contact_leg(robot: Robot, channel: int, leg: OneContactLeg) -> ContactReading:
    """Run only the certified primitive; return the actual exit or an unexpected miss.

    Confirm no movement or actions after the pickup here. The caller can
    replan or move to the saved onward point. It must update track bookkeeping
    from the returned observation, and can explicitly plan opportunistic scans.
    """
    if robot.position() != leg.start:
        raise ValueError('collection starts at a different position; replan')
    robot.move(leg.site)
    found = robot.identify(channel)
    if found is None:
        return ContactReading('absent', leg.site)
    robot.move(found)
    if not robot.eat(channel):
        raise ArithmeticError('pickup failed after an actual optical identification')
    return ContactReading('picked_up', found)


@dataclass(frozen=True)
class BearingLeg:
    sites: tuple[Point, ...]
    worst_seconds: float
    reading_seconds: float
    first_switch_seconds: float
    positive_max_radius_m: float
    all_absent_cut: tuple[Point, float] | None
    replan_after_read: bool = True


def certified_bearing_leg(track: CollectionTrack, start: Point, channel: int, current_channel: int,
                          target_radius_m: float, *, continuous: bool = False) -> BearingLeg | None:
    """Expose a genuine one-/two-position reduction without pretending it is a pickup.

    A positive ('bearing' or 'strong') uses the actual reading and replans.
    On the first absent read of a two-position leg, the second can remain an
    available continuation. The cut is valid only after all sites have
    actually returned absent; (normal, c) removes the side normal·x > c.
    A plan with no cut has provably at least one positive read. Unknown or
    merely likely observations are not labeled as certified here.
    """
    if len(track.positive) < 2 or target_radius_m <= STRONG_RADIUS:
        return None
    switch = channel != current_channel
    plan = plan_bearing_finish(start, track.polygon, track.positive, track.axis,
                              target_radius_m, switch_needed=switch)
    def fresh(sites: tuple[Point, ...]) -> bool:
        return all(site not in track.positive and site not in track.negative for site in sites)

    if continuous:
        proof = optimize_bearing_transect(start, track.polygon, track.positive, track.axis,
                                          target_radius_m, switch_needed=switch)
        if proof is not None and fresh(proof.plan.sites) and (
            plan is None or not fresh(plan.sites) or proof.plan.worst_seconds < plan.worst_seconds
        ):
            plan = proof.plan
    if plan is None or not fresh(plan.sites):
        return None
    return BearingLeg(plan.sites, plan.worst_seconds, BEARING_SECONDS, SWITCH_SECONDS if switch else 0.,
                      plan.radius_m, plan.negative_cut)


def confirmed_all_absent_region(track: CollectionTrack, leg: BearingLeg) -> tuple[Point, ...] | None:
    """Return the conservative kept region only after each certified point really missed.

    The caller must have obtained new observations on the same target without
    changing its physical state. An impossible or numerically empty result does
    not erase the track: retain the pre-cut enclosure and investigate the state.
    """
    if leg.all_absent_cut is None or any(p not in track.negative or p in track.positive for p in leg.sites):
        return None
    (nx, ny), cutoff = leg.all_absent_cut
    remaining = clip(list(track.polygon), -nx, -ny, -cutoff - 1e-5)
    return tuple(remaining) if remaining else None


def pointwise_contact_dominance(start: Point, polygon: Sequence[Point], candidate: Point, reference: Point, *,
                                minimum_gain_seconds: float = 0., piece_limit: int = 512) -> bool:
    """Certify the new single identification is uniformly faster by the requested margin.

    The common actual pickup location cancels all continuation travel after it.
    For distinct foci, a stationary distance difference in the interior of the
    polygon lies on an external ray where the difference is constant, and the
    ray reaches the boundary.  The maximum can therefore be verified on
    edges.  The difference is 2-Lipschitz there. Budget exhaustion is unknown,
    never a certificate.  Both points must guarantee one identification.
    """
    if not polygon or minimum_gain_seconds < 0. or piece_limit < 0:
        return False
    vertices = tuple(dict.fromkeys(polygon))
    # Coordinates in the local game are in metres and order few thousand.
    # Use a conservative distance margin throughout these float computations.
    margin = 1e-8
    if any(math.dist(v, s) > IDENTIFY_RADIUS - margin
           for v in vertices for s in (candidate, reference)):
        return False
    if candidate == reference:
        return minimum_gain_seconds == 0.
    offset = math.dist(start, candidate) - math.dist(start, reference)
    allowed = -minimum_gain_seconds * SPEED - offset - margin
    if math.dist(candidate, reference) <= allowed:
        return True

    def difference(point: Point) -> float:
        return math.dist(point, candidate) - math.dist(point, reference)

    if any(difference(p) > allowed for p in vertices):
        return False
    if len(vertices) == 1:
        return True
    pending = list(zip(vertices, (*vertices[1:], vertices[0]))) if len(vertices) > 2 else [vertices]
    for _ in range(piece_limit):
        if not pending:
            return True
        a, b = pending.pop()
        center = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
        value = difference(center)
        if value > allowed:
            return False
        if value + math.dist(a, b) <= allowed:
            continue
        if center == a or center == b:
            return False
        pending.extend(((center, b), (a, center)))
    return not pending
