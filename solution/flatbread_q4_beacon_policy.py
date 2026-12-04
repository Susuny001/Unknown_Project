"""Time certificates for fixed bearing orders ending in guaranteed optical contact."""

from __future__ import annotations

import heapq
import math
from collections.abc import Sequence
from dataclasses import dataclass, replace

import numpy as np

from flatbread_q4_belief import BearingBelief
from flatbread_q4_local import BearingFinish, optical_finish
from flatbread_route import distance_floor_units
from flatbread_search import ERROR, Track
from flatbread_simulator import IDENTIFY_RADIUS, SPEED, STRONG_RADIUS, Point
from question2_certify import clip


@dataclass(frozen=True)
class BeaconTime:
    lower_seconds: float
    upper_seconds: float


def _direction_wedge(polygon: list[Point], receiver: Point, lo: float, hi: float, margin: float) -> list[Point]:
    for nx, ny in ((-math.sin(lo), math.cos(lo)), (math.sin(hi), -math.cos(hi))):
        polygon = clip(polygon, nx, ny, nx * receiver[0] + ny * receiver[1] - margin)
    return polygon


def _possible_samples(track: Track, polygon: Sequence[Point], *, heard: Point | None = None,
                      missed: tuple[Point, ...] = (), strong: bool = False) -> tuple[Point, ...]:
    if not polygon:
        return ()
    samples = set(polygon)
    centroid = tuple(sum(point[axis] for point in polygon) / len(polygon) for axis in (0, 1))
    samples.add(centroid)
    for a, b in zip(polygon, (*polygon[1:], polygon[0])):
        samples.add(((a[0] + b[0]) / 2, (a[1] + b[1]) / 2))
    # A prior strong reading would already put the whole track in optical
    # range. Remaining compatible positions must admit the prior bearings.
    eligible = [point for point in sorted(samples)
                if all(math.dist(point, site) > STRONG_RADIUS for site in track.positive)
                and (heard is None or (math.dist(point, heard) <= STRONG_RADIUS) == strong)]
    if not eligible:
        return ()
    observed = replace(track, positive=[*track.positive, *((heard,) if heard is not None else ())],
                       negative=[*track.negative, *missed])
    weights = BearingBelief(observed, position_samples=np.asarray(eligible)).weights
    return tuple(point for point, weight in zip(eligible, weights) if weight > 1e-8)


def _direct_lower(start: Point, witnesses: Sequence[Point]) -> float:
    if not witnesses:
        return 0.
    return max(distance_floor_units(start, point, 10**9) for point in witnesses) / (10**9 * SPEED) + 5.


def _bearing_continuations(track: Track, receiver: Point, missed: tuple[Point, ...],
                           nodes: int = 120) -> BeaconTime:
    polygon = track.polygon
    center = tuple(sum(point[k] for point in polygon) / len(polygon) for k in (0, 1))
    base = math.atan2(center[1] - receiver[1], center[0] - receiver[0])
    angles = [math.remainder(math.atan2(y - receiver[1], x - receiver[0]) - base, math.tau)
              for x, y in polygon]
    lo, hi = base + min(angles) - ERROR - 1e-10, base + max(angles) + ERROR + 1e-10
    if hi - lo >= math.tau - 2 * ERROR:
        return BeaconTime(0., math.inf)

    # A strong result starts in optical range; charging all five metres is
    # safe even if these particular prior observations rule out that result.
    lower = _direct_lower(receiver, _possible_samples(track, polygon, heard=receiver, missed=missed, strong=True))
    completed_upper = 5. + STRONG_RADIUS / SPEED

    def evaluate(a: float, b: float) -> float:
        nonlocal lower
        enclosing = _direction_wedge(polygon, receiver, a - ERROR - 1e-10, b + ERROR + 1e-10, 1e-7)
        if not enclosing:
            return 0.
        bearing = (a + b) / 2
        witness_polygon = _direction_wedge(polygon, receiver, bearing - ERROR + 1e-8,
                                           bearing + ERROR - 1e-8, -1e-7)
        lower = max(lower, _direct_lower(receiver, _possible_samples(track, witness_polygon, heard=receiver,
                                                                     missed=missed)))
        if all(point == receiver for point in enclosing):
            return 5.
        finish = optical_finish(receiver, enclosing)
        return math.inf if finish is None else finish.worst_seconds

    divisions = max(1, math.ceil((hi - lo) / (math.pi / 2)))
    cuts = [lo + (hi - lo) * index / divisions for index in range(divisions + 1)]
    queue = [(-evaluate(a, b), a, b) for a, b in zip(cuts, cuts[1:])]
    heapq.heapify(queue)
    for _ in range(nodes):
        neg_upper, a, b = heapq.heappop(queue)
        if -neg_upper <= lower + .025 or b - a < 1e-6:
            heapq.heappush(queue, (neg_upper, a, b))
            break
        mid = (a + b) / 2
        for x, y in ((a, mid), (mid, b)):
            heapq.heappush(queue, (-evaluate(x, y), x, y))
    return BeaconTime(lower, max(completed_upper, -queue[0][0]))


def certified_beacon_time(start: Point, track: Track, probe: BearingFinish, *,
                         switch_needed: bool = False) -> BeaconTime:
    """Bound a fixed probe order and its optimal one-contact continuation.

    The supplied certificate must finish inside the optical radius after one
    positive, or after both negatives. The policy can choose a different final
    contact location for every measured angle.
    """
    if not track.polygon or not 1 <= len(probe.sites) <= 2 or probe.radius_m >= IDENTIFY_RADIUS:
        return BeaconTime(0., math.inf)

    def leg(a: Point, b: Point) -> BeaconTime:
        scale = 10**9 * SPEED
        floor = distance_floor_units(a, b, 10**9)
        return BeaconTime(floor / scale, (floor + (a != b)) / scale)

    first = probe.sites[0]
    approach = leg(start, first)
    first_lower = approach.lower_seconds + 5. + switch_needed
    first_upper = approach.upper_seconds + 5. + switch_needed
    early = _bearing_continuations(track, first, ())
    lower, upper = first_lower + early.lower_seconds, first_upper + early.upper_seconds
    if len(probe.sites) == 2:
        second = probe.sites[1]
        crossing = leg(first, second)
        second_lower = first_lower + crossing.lower_seconds + 5.
        second_upper = first_upper + crossing.upper_seconds + 5.
        later = _bearing_continuations(track, second, (first,))
        lower = max(lower, second_lower + later.lower_seconds) if later.lower_seconds else lower
        upper = max(upper, second_upper + later.upper_seconds)
        if probe.negative_cut is None:
            return BeaconTime(lower, math.inf)
        normal, cutoff = probe.negative_cut
        retained = clip(track.polygon, -normal[0], -normal[1], -cutoff - 1e-5)
        if retained:
            contact = optical_finish(second, retained)
            upper = max(upper, second_upper + (contact.worst_seconds if contact is not None else math.inf))
            missed = _direct_lower(second, _possible_samples(track, retained, missed=probe.sites))
            if missed:
                lower = max(lower, second_lower + missed)
    return BeaconTime(max(0., lower - 1e-7), upper + 1e-7)
