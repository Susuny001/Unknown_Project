"""Compare first actions with the same observation-based tour forecast."""

from __future__ import annotations

from copy import copy
from dataclasses import dataclass
import math

from flatbread_route import route_order
from flatbread_search import ERROR, Search, Track
from flatbread_simulator import MAX_FLATBREADS, SPEED, Point


@dataclass(frozen=True)
class Step:
    kind: str
    point: Point
    channel: int | None = None


@dataclass(frozen=True)
class Pending:
    track: Track
    pickup: Step
    center: Point
    radius: float
    bearing: Point | None


@dataclass(frozen=True)
class Forecast:
    steps: tuple[Step, ...]
    score_s: float
    expected_s: float
    known_done_s: float
    finish_s: float
    walk_s: float
    extra_walk_s: float
    first_unseen_fraction: float
    first_bearing_channels: tuple[int, ...]


MIN_IMPROVEMENT_S = 15.
RETURN_WEIGHT = 0.25


class Crossing:
    def __init__(self, search: Search, position: Point, targets: list[tuple[int, Point]],
                 required: list[Point], found: int) -> None:
        self.position = position
        self.cover = search.cover
        self.unknown = len(search.unknown)
        self.stations = [Step("sweep", point) for point in required]
        self.pending: dict[int, Pending] = {}
        for channel, point in targets:
            track = search.tracks[channel]
            center, radius = track.location()
            bearing = search.local_station(track, center, radius) if radius > 29 else None
            self.pending[channel] = Pending(track, Step("collect", point, channel), center, radius, bearing)
        self.pickups = [pending.pickup for pending in self.pending.values()]
        self.remaining = float(self.cover.remaining.mean())
        counts = range(max(10, found), MAX_FLATBREADS + 1)
        mass = max(1e-8, self.remaining)
        weights = [math.comb(count, found) * mass**(count - found) for count in counts]
        total = sum(weights)
        self.masses = tuple((count - found, weight / total) for count, weight in zip(counts, weights))
        self.reference_walk_s = self.walk_time(position, self.order(position, self.stations + self.pickups))
        self.known_bearings: dict[Step, dict[int, float]] = {}

    @staticmethod
    def order(position: Point, steps: list[Step]) -> list[Step]:
        return [steps[index] for index in route_order(position, [step.point for step in steps])]

    @staticmethod
    def walk_time(position: Point, steps: list[Step]) -> float:
        points = [position, *(step.point for step in steps)]
        return sum(math.dist(a, b) for a, b in zip(points, points[1:])) / SPEED

    def unfinished_probability(self, residual: float) -> float:
        if self.remaining <= 0:
            return 0.
        seen_fraction = min(1., max(0., 1 - residual / self.remaining))
        return sum(weight * (1 - seen_fraction**count) for count, weight in self.masses)

    def bearing_effects(self, step: Step) -> dict[int, float]:
        if step in self.known_bearings:
            return self.known_bearings[step]
        effects = {}
        if step.kind == "collect":
            return effects
        for channel, pending in self.pending.items():
            track, center, radius = pending.track, pending.center, pending.radius
            if step.kind == "bearing" and channel != step.channel:
                continue
            if step.kind == "sweep" and (step.point in track.observed or radius <= 14
                                          or math.dist(step.point, center) > 1200):
                continue
            span = track.angular_span(step.point, center)
            if step.kind == "sweep" and span <= 3 * ERROR:
                continue
            # Score a possible new bearing using the same angle tolerance as Search.
            # A view far from all earlier receiving sides is less likely to hear it.
            angle = math.atan2(step.point[1] - center[1], step.point[0] - center[0])
            change = min(abs(math.remainder(angle - math.atan2(y - center[1], x - center[0]), math.tau))
                         for x, y in track.positive)
            effects[channel] = (1 - change / math.pi) * (1 - 2 * ERROR / max(2 * ERROR, span))
        self.known_bearings[step] = effects
        return effects

    def forecast(self, steps: list[Step]) -> Forecast:
        cover = copy(self.cover)
        cover.gains = {}
        pending = set(self.pending)
        progress = dict.fromkeys(pending, 0.)
        position, residual = self.position, self.remaining
        walk_s = expected_s = elapsed_s = known_done_s = first_unseen = 0.
        first_bearings = ()
        for index, step in enumerate(steps):
            travel = math.dist(position, step.point) / SPEED
            walk_s += travel
            effects = self.bearing_effects(step)
            if step.kind == "collect":
                radius = self.pending[step.channel].radius
                # A fixed contact/eat cost plus a radius of local positioning.
                service = 5 + radius * (1 - progress[step.channel]) / SPEED
            elif step.kind == "sweep":
                service = 6 * (self.unknown + len(pending & effects.keys()))
            else:
                service = 6.
            elapsed_s += travel + service
            expected_s += (travel + service) * (1. if pending else self.unfinished_probability(residual))
            if step.kind == "collect":
                pending.remove(step.channel)
                known_done_s = elapsed_s
            if step.kind == "sweep":
                cover.add(step.point)
                residual = float(cover.remaining.mean())
            if index == 0:
                first_unseen = (self.remaining - residual) / self.remaining if self.remaining else 0.
                first_bearings = tuple(sorted(effects))
            for channel in pending & effects.keys():
                progress[channel] = max(progress[channel], effects[channel])
            position = step.point
        extra_walk_s = walk_s - self.reference_walk_s
        score = expected_s + RETURN_WEIGHT * extra_walk_s
        return Forecast(tuple(steps), score, expected_s, known_done_s, elapsed_s, walk_s, extra_walk_s,
                        first_unseen, first_bearings)

    def best_after(self, first: Step) -> Forecast:
        stations = [station for station in self.stations if station != first]
        pickups = [pickup for pickup in self.pickups if pickup != first]
        together = self.order(first.point, stations + pickups)
        pickups_first = self.order(first.point, pickups)
        then_sweeps = self.order(pickups_first[-1].point if pickups_first else first.point, stations)
        forecasts = (self.forecast([first, *suffix]) for suffix in (together, pickups_first + then_sweeps))
        return min(forecasts, key=lambda plan: plan.score_s)

    def compare(self, original: Step, extras: tuple[Point, ...]) -> tuple[Forecast, Forecast, list[Forecast]]:
        first_steps = [original, *self.pickups, *self.stations, *(Step("sweep", point) for point in extras)]
        first_steps.extend(Step("bearing", pending.bearing, channel) for channel, pending in self.pending.items()
                           if pending.bearing is not None)
        forecasts = sorted((self.best_after(step) for step in dict.fromkeys(first_steps)),
                           key=lambda plan: plan.score_s)
        original_plan = next(plan for plan in forecasts if plan.steps[0] == original)
        best = forecasts[0]
        chosen = best if original_plan.score_s - best.score_s >= MIN_IMPROVEMENT_S else original_plan
        return original_plan, chosen, forecasts

    def localized(self, channel: int) -> bool:
        task = self.pending[channel]
        # Match the existing contact-on-approach limit and bearing count.
        return task.radius <= 60 and len(task.track.positive) >= 2

    def departure(self, original: Forecast, alternative: Forecast) -> tuple[Forecast, str]:
        old, new = original.steps[0], alternative.steps[0]
        if old == new:
            return original, "forecast_margin"
        if old.kind == "sweep" and not all(self.localized(channel) for channel in self.pending):
            return original, "retain_sweep_with_broad_tracks"
        if old.kind == "collect" and (new.kind != "collect" or not self.localized(new.channel)):
            return original, "retain_collection_until_another_pickup_is_localized"
        return alternative, "schedule_change"
