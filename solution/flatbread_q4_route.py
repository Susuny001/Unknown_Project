"""Open routes through Q4 sweeps, second bearings and pickups."""

from __future__ import annotations

import math
from dataclasses import dataclass
from itertools import groupby

from flatbread_q3_global import StopSite, plan_fixed_sites, plan_open_sites
from flatbread_q4_forecast import SweepForecast, UnknownCount
from flatbread_q4_local import BearingFinish
from flatbread_route import route_order
from flatbread_simulator import SPEED, Point


@dataclass(frozen=True)
class Trial:
    channel: int
    point: Point
    success: float
    joint_success: float
    expected_reduction: float
    followup_seconds: float
    alternate: Point | None
    certificate: BearingFinish | None = None


@dataclass(frozen=True)
class Pickup:
    point: Point
    seconds: float


@dataclass(frozen=True)
class Stop:
    point: Point
    sweep: bool = False
    trials: tuple[Trial, ...] = ()
    pickup: int | None = None


class JointRoute:
    """Evaluate whole routes from a single fixed observation snapshot."""

    def __init__(self, position: Point, pickups: dict[int, Pickup], trials: dict[int, tuple[Trial, ...]],
                 required: tuple[Point, ...], optional: tuple[Point, ...], forecast: SweepForecast,
                 unknown: UnknownCount, unheard_channels: int, elapsed: float = 0.) -> None:
        self.position = position
        self.pickups = pickups
        self.trials = trials
        self.required = required
        # Optional stations are considered as substitutions by the coverage
        # planner. An extra sweep alone cannot shorten a fixed open tour.
        self.sweep_seconds = 6. * unheard_channels
        self.proved = False

    def score(self, route: list[Stop]) -> float:
        """Charge every leg through active stop, even after the last bite."""
        sweeps = {stop.point for stop in route if stop.sweep}
        if not sweeps.issuperset(self.required):
            return math.inf
        pending = set(self.pickups)
        awaiting = set(self.trials)
        seconds = 0.
        previous = self.position
        for stop in route:
            seconds += math.dist(previous, stop.point) / SPEED
            previous = stop.point
            if stop.sweep:
                seconds += self.sweep_seconds
            for trial in stop.trials:
                if trial.channel not in awaiting or trial.point != stop.point:
                    return math.inf
                awaiting.remove(trial.channel)
                seconds += 6. + trial.followup_seconds
            if stop.pickup is not None:
                if stop.pickup not in pending or stop.pickup in awaiting:
                    return math.inf
                pending.remove(stop.pickup)
                seconds += self.pickups[stop.pickup].seconds
        return math.inf if pending or awaiting else seconds

    def plan(self, *, keep_order: bool = False) -> list[Stop]:
        tasks = [[StopSite(point, self.sweep_seconds)] for point in self.required]
        options = [[Stop(point, sweep=True)] for point in self.required]
        prerequisites = [0] * len(tasks)
        for channel, pickup in self.pickups.items():
            trial_mask = 0
            if channel in self.trials:
                trial_mask = 1 << len(tasks)
                choices = self.trials[channel]
                tasks.append([StopSite(trial.point, 6 + trial.followup_seconds) for trial in choices])
                options.append([Stop(trial.point, trials=(trial,)) for trial in choices])
                prerequisites.append(0)
            tasks.append([StopSite(pickup.point, pickup.seconds)])
            options.append([Stop(pickup.point, pickup=channel)])
            prerequisites.append(trial_mask)
        # The same additive times enter score, exact DP and larger tours.
        # No survival discount or threshold bonus enters any bound.
        if len(tasks) <= 9 or (not self.trials and len(tasks) <= 12):
            planned = plan_fixed_sites(self.position, tasks, prerequisites)
            assert planned is not None
            _, order = planned
            self.proved = True
        else:
            backbone = (tuple(range(len(self.required))) if keep_order
                        else tuple(route_order(self.position, list(self.required))))
            order = plan_open_sites(self.position, tasks, prerequisites, backbone)
        stops = [options[task][site] for task, site in order]
        # Merge coincident listens. Keep pickups separate: actual optical
        # contact can move the robot away from its predicted position.
        route = []
        for point, group in groupby(stops, key=lambda stop: stop.point):
            pending = []
            for stop in group:
                if stop.pickup is not None:
                    if pending:
                        route.append(self._combine(point, pending))
                        pending.clear()
                    route.append(stop)
                else:
                    pending.append(stop)
            if pending:
                route.append(self._combine(point, pending))
        return route

    @staticmethod
    def _combine(point: Point, stops: list[Stop]) -> Stop:
        return Stop(point, any(stop.sweep for stop in stops),
                    tuple(trial for stop in stops for trial in stop.trials))


def ring_backbone(start: Point, inner: tuple[Point, ...], outer: tuple[Point, ...],
                  contacts: list[Point]) -> tuple[Point, ...]:
    """Screen both ring orders, both directions and every possible bridge.

    Independent cheapest insertions are a screening estimate only. Rebuild
    the actual mixed route with all service costs before accepting a mesh.
    """
    import numpy as np

    def paths(sites):
        return [sites[i:] + sites[:i] for i in range(len(sites))] + [
            (sites[i:] + sites[:i])[::-1] for i in range(len(sites))]

    rings = paths(inner), paths(outer)
    orders = [a + b for first, second in (rings, rings[::-1]) for a in first for b in second]
    points = np.asarray([(start, *order) for order in orders])
    legs = np.linalg.norm(np.diff(points, axis=1), axis=2)
    lengths = legs.sum(axis=1)
    for point in contacts:
        distances = np.linalg.norm(points - point, axis=2)
        extra = distances[:, :-1] + distances[:, 1:] - legs
        lengths += np.minimum(extra.min(axis=1), distances[:, -1])
    return orders[int(lengths.argmin())]
