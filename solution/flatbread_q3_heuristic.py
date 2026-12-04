"""Whole-route heuristic for the third question, driven by recorded observations."""

from __future__ import annotations

import argparse
import json
import math
from collections.abc import Iterator
from copy import copy, deepcopy
from dataclasses import asdict
from pathlib import Path
from random import Random

import numpy as np

from flatbread_q3 import JointOmniSearch, Visit, field_covered, shared_second_bearings
from flatbread_search import ERROR, OPTICAL_CLEARANCE, Track, ring
from flatbread_simulator import (
    ARENA_RADIUS, MAX_FLATBREADS, MAX_RECEPTION, MIN_RECEPTION, SPEED, Flatbread, Point, Scenario, Simulator, generate,
)


def route_neighborhood(order: tuple[int, ...]) -> Iterator[tuple[int, ...]]:
    """Try reversals and moves of a single task within the complete itinerary."""
    for start in range(len(order) - 1):
        for end in range(start + 2, len(order) + 1):
            yield order[:start] + order[start:end][::-1] + order[end:]
    for index, item in enumerate(order):
        brief = order[:index] + order[index + 1:]
        for destination in range(len(order)):
            if destination != index:
                yield brief[:destination] + (item,) + brief[destination:]


class RouteEstimate:
    """Time estimates for all tasks from one observation snapshot."""

    def __init__(self, search: JointOmniSearch, position: Point, visits: list[Visit],
                 positions: dict[int, np.ndarray], radii: dict[int, float],
                 optional_bearings: dict[Point, dict[int, float]]) -> None:
        self.search = search
        self.visits = visits
        self.radii = radii
        self.unknown = len(search.unknown)
        self.initial_mass = max(1e-8, float(search.range_cover.remaining.sum()))
        weights, total = search.count_weights(self.initial_mass / len(search.range_cover.remaining))
        self.expected_unknown = sum(count * weight for count, weight in weights) / total
        self.effects = shared_second_bearings(search.tracks, (visit.point for visit in visits if visit.survey or visit.bearings))
        self.optional_bearings = optional_bearings
        samples = [np.broadcast_to(position, (9, 2))]
        samples.extend(positions[visit.pickup] if visit.pickup is not None else np.broadcast_to(visit.point, (9, 2))
                       for visit in visits)
        points = np.asarray(samples)
        diffs = points[:, None, :, None] - points[None, :, None, :]
        self.travel = np.sqrt(np.sum(diffs * diffs, axis=-1)).mean(axis=(2, 3)) / SPEED
        self.paired_points = points.copy()
        for index, visit in enumerate(visits, 1):
            if visit.pickup is not None:
                indices = (np.arange(9) * (1 + 3 * (visit.pickup % 3)) + visit.pickup) % 9
                self.paired_points[index] = self.paired_points[index, indices]
        self.sample = slice(None, None, 4)
        discovery_points = np.column_stack((search.range_cover.x[self.sample], search.range_cover.y[self.sample]))
        arrival = np.linalg.norm(points[:, :, None, :] - discovery_points[None, None, :, :], axis=-1)
        self.arrival = arrival.mean(axis=1) / SPEED
        self.insertion = np.maximum(0., self.arrival[:, None] + self.arrival[None, :] - self.travel[:, :, None])
        self.discovery_density = self.expected_unknown / max(1e-8, float(search.range_cover.remaining[self.sample].sum()))
        self._remaining = {0: search.range_cover.remaining}
        self._survey_time = {}
        self._discoveries = {}
        self._costs = {}
        self.needs_first = {visit.pickup: sum(1 << index for index, other in enumerate(visits)
                                            if visit.pickup in other.bearings)
                            for visit in visits if visit.pickup is not None}

    def remaining(self, surveyed: int) -> np.ndarray:
        if surveyed not in self._remaining:
            bit = surveyed & -surveyed
            previous = self.remaining(surveyed ^ bit)
            self._remaining[surveyed] = self.search.range_cover.after(self.visits[bit.bit_length() - 1].point, previous)
        return self._remaining[surveyed]

    def survey_time(self, surveyed: int) -> float:
        if surveyed not in self._survey_time:
            fraction = min(1., float(self.remaining(surveyed).sum()) / self.initial_mass)
            self._survey_time[surveyed] = 6 * (self.unknown - self.expected_unknown * (1 - fraction))
        return self._survey_time[surveyed]

    def discoveries(self, surveyed: int, index: int) -> np.ndarray:
        key = (surveyed, index)
        if key not in self._discoveries:
            eligible = self.remaining(surveyed)[self.sample] - self.remaining(surveyed | 1 << index)[self.sample]
            self._discoveries[key] = eligible * self.discovery_density
        return self._discoveries[key]

    def cost(self, order: tuple[int, ...]) -> float:
        if order not in self._costs:
            self._costs[order] = self.route_time(order)
        return self._costs[order]

    def paired_costs(self, order: tuple[int, ...], estimate: float) -> np.ndarray:
        path = np.asarray([0, *(index + 1 for index in order)])
        nominal = self.travel[path[:-1], path[1:]].sum()
        samples = self.paired_points[path]
        sampled = np.linalg.norm(samples[1:] - samples[:-1], axis=-1).sum(axis=0) / SPEED
        return estimate - nominal + sampled

    def route_time(self, order: tuple[int, ...]) -> float:
        pending = self.radii.copy()
        visited = surveyed = previous = 0
        survey_prefixes = {}
        seconds = 0.
        for index in order:
            visit = self.visits[index]
            if self.needs_first.get(visit.pickup, 0) & ~visited:
                return math.inf
            seconds += self.travel[previous, index + 1]
            if visit.survey:
                seconds += self.survey_time(surveyed)
                survey_prefixes[index] = surveyed
                surveyed |= 1 << index
            if visit.bearings:
                estimates = self.optional_bearings.get(visit.point, self.effects.get(visit.point, {}))
                for channel in visit.bearings:
                    pending[channel] = min(pending[channel], estimates.get(channel, pending[channel]))
                    seconds += 6.
            if visit.survey:
                for channel, bound in self.effects.get(visit.point, {}).items():
                    if channel in pending and self.search.service(pending[channel]) - self.search.service(bound) > 6.:
                        pending[channel] = min(pending[channel], bound)
                        seconds += 6.
            if visit.pickup is not None:
                seconds += self.search.service(pending.pop(visit.pickup))
            previous = index + 1
            visited |= 1 << index
        if survey_prefixes:
            # Once found at a given station, a target can be inserted anywhere
            # on the remaining itinerary, including after the final stop.
            extra = self.arrival[order[-1] + 1]
            for index, following in zip(reversed(order), (None, *reversed(order[1:]))):
                if following is not None:
                    extra = np.minimum(extra, self.insertion[index + 1, following + 1])
                if index in survey_prefixes:
                    seconds += float(extra @ self.discoveries(survey_prefixes[index], index))
        return float(seconds)

    def search_order(self, start: tuple[int, ...]) -> tuple[float, tuple[int, ...]]:
        order = start
        cost = self.cost(order)
        for _ in range(4):
            revised = min(route_neighborhood(order), key=self.cost, default=order)
            revised_cost = self.cost(revised)
            if revised_cost >= cost - 1e-7:
                break
            order, cost = revised, revised_cost
        return cost, order


class GeometricRoute(JointOmniSearch):
    """Common search primitives without the other contestant's global planner."""

    def globally_bounded_route(self, position: Point) -> None:
        return None

    def global_collection_route(self, position: Point) -> None:
        return None


class HeuristicOmniSearch(GeometricRoute):
    """Compare reordered complete routes using the possible pickup positions."""

    def survey_near_origin(self) -> None:
        # A near-origin bearing is an optional route task, like any later one.
        return

    def worth_refining_after_survey(self, track: Track, center: Point, radius: float) -> bool:
        if len(track.positive) >= 2 and radius <= OPTICAL_CLEARANCE:
            x, y, weights = track.omnidirectional_samples(11, 48)
            if weights.any():
                mean_gap = float(np.average(np.hypot(x - center[0], y - center[1]), weights=weights))
                # Two route legs meeting at a target can gain at most twice
                # the error of approaching its already safe optical center.
                if 2 * mean_gap / SPEED < 5.:
                    return False
        if len(track.positive) >= 2 and radius <= 65.:
            channel = next(channel for channel, item in self.tracks.items() if item is track)
            if self.contact_before_bearing(channel, track, self.robot.position()) is not None:
                return False
        return super().worth_refining_after_survey(track, center, radius)

    def opening_worlds(self, positions: dict[int, np.ndarray]) -> list[Scenario]:
        rng = Random(4381)
        mass = self.range_cover.remaining
        weights, total = self.count_weights(float(mass.mean()))
        worlds = []
        for index in range(3):
            quantile = total * (index + .5) / 3
            for extra, weight in weights:
                quantile -= weight
                if quantile <= 0:
                    break
            targets = []
            for channel, points in positions.items():
                x, y = map(float, points[rng.randrange(len(points))])
                track = self.tracks[channel]
                lo = max([MIN_RECEPTION, *(math.dist((x, y), point) for point in track.positive)])
                hi = min([MAX_RECEPTION, *(math.dist((x, y), point) for point in track.negative)])
                if lo > hi:
                    break
                targets.append(Flatbread(channel, (x, y), rng.uniform(lo, hi)))
            if len(targets) != len(positions):
                continue
            if extra and mass.any():
                channels = rng.sample(sorted(self.unknown), extra)
                indices = rng.choices(range(len(mass)), weights=mass, k=extra)
                for channel, i in zip(channels, indices):
                    point = float(self.range_cover.x[i]), float(self.range_cover.y[i])
                    high = MIN_RECEPTION + (MAX_RECEPTION - MIN_RECEPTION) * float(mass[i])
                    targets.append(Flatbread(channel, point, rng.uniform(MIN_RECEPTION, high)))
            if targets:
                worlds.append(Scenario(3, 4381 + index, tuple(targets)))
        return worlds

    def complete_world(self, world: Scenario, route: list[Visit], rings: list[tuple[Point, ...]]) -> float:
        virtual = Simulator(world)
        virtual.robot.move(self.robot.position())
        # Retain the acquired readings. The virtual simulator only supplies
        # the readings that have yet to happen in this possible world.
        follower = GeometricRoute(virtual.robot)
        follower.tracks = deepcopy(self.tracks)
        follower.eaten = self.eaten.copy()
        follower.unknown = self.unknown.copy()
        follower.scouted = self.scouted.copy()
        follower.cover = copy(self.cover)
        follower.cover.remaining = self.cover.remaining.copy()
        follower.range_cover = copy(self.range_cover)
        follower.range_cover.absent_mass = self.range_cover.absent_mass.copy()
        follower.range_cover.remaining = self.range_cover.remaining.copy()
        follower.planned_route = route
        follower.planned_surveys = tuple(visit.point for visit in route if visit.survey)
        visit = route[0]
        for _ in range(70):
            if visit.survey:
                follower.scout(visit.point)
                offers = shared_second_bearings(follower.tracks, [visit.point])
                follower.measure_shared_station(visit.point, offers.get(visit.point, ()))
            elif visit.bearings:
                follower.measure_shared_station(visit.point, visit.bearings)
            else:
                follower.collect(visit.pickup)
                follower.refine_at_contact(virtual.robot.position())
            known = len(follower.eaten) + len(follower.tracks)
            search = known < MAX_FLATBREADS and not field_covered(follower.scouted)
            if not search and not follower.tracks:
                result = virtual.result()
                return result["time_until_strategy_stops_s"] if result["complete"] else math.inf
            visit = follower.choose_visit(virtual.robot.position(), rings, search)
        return math.inf

    def samples(self, pickups: list[Visit]) -> dict[int, np.ndarray]:
        positions = {}
        for pickup in pickups:
            x, y, weights = self.tracks[pickup.pickup].omnidirectional_samples(9, 31)
            cumulative = np.cumsum(weights)
            if not cumulative.size or cumulative[-1] <= 0.:
                positions[pickup.pickup] = np.broadcast_to(pickup.point, (9, 2))
                continue
            quantiles = cumulative[-1] * (np.arange(9) + .5) / 9
            indexes = np.searchsorted(cumulative, quantiles)
            positions[pickup.pickup] = np.column_stack((x[indexes], y[indexes]))
        return positions

    def initial_bearings(self, position: Point, pickups: list[Visit], radii: dict[int, float],
                         positions: dict[int, np.ndarray]) -> dict[Point, dict[int, float]]:
        if len(self.scouted) == 1:
            sites = [point for radius in (220., 420., 620.) for point in ring(12, radius)]
        elif position in self.scouted:
            sites = [(position[0] + x, position[1] + y) for radius in (200., 400.) for x, y in ring(12, radius)]
        else:
            sites = []
        sites.append(position)
        hypotheses = {}
        for channel, points in positions.items():
            track = self.tracks[channel]
            if len(track.positive) != 1 or radii[channel] <= 29.:
                continue
            first_distance = np.linalg.norm(points - track.positive[0], axis=1)
            low = np.maximum(MIN_RECEPTION, first_distance)
            high = np.full_like(low, MAX_RECEPTION)
            for station in track.negative:
                high = np.minimum(high, np.linalg.norm(points - station, axis=1))
            displacement = points[:, None, :] - points[None, :, :]
            pair_distances = np.linalg.norm(displacement, axis=2)
            hypotheses[channel] = points, low, high, pair_distances
        scored = []
        for point in sites:
            if math.hypot(*point) > ARENA_RADIUS:
                continue
            estimates = {}
            savings = 0.
            for channel, (points, low, high, pair_distances) in hypotheses.items():
                if point in self.tracks[channel].observed:
                    continue
                difference = points - point
                distance = np.linalg.norm(difference, axis=1)
                reception = np.clip((high - distance) / np.maximum(1e-7, high - low), 0., 1.)
                angles = np.arctan2(difference[:, 1], difference[:, 0])
                delta = np.abs((angles[:, None] - angles[None, :] + math.pi) % math.tau - math.pi)
                spread = np.where(delta <= 2 * ERROR, pair_distances, 0.).max(axis=1)
                # Preserve a radius for all the unsampled points between these hypotheses.
                floor = max(12., radii[channel] / 10.)
                after = np.minimum(radii[channel], spread + floor)
                estimate = float(np.mean(reception * after + (1 - reception) * radii[channel]))
                gain = self.service(radii[channel]) - self.service(estimate) - 6.
                if gain > 0.:
                    estimates[channel] = estimate
                    savings += gain
            if estimates:
                extra = (math.dist(position, point) + min(math.dist(point, pickup.point) for pickup in pickups)
                         - min(math.dist(position, pickup.point) for pickup in pickups)) / SPEED
                scored.append((savings - extra, point, estimates))
        results = {point: estimates for _, point, estimates in sorted(scored, key=lambda row: row[0], reverse=True)[:3]}
        if position == (0., 0.) and len(pickups) >= 4:
            nominal = self.near_origin_station()
            estimates = next((guesses for _, point, guesses in scored if point == nominal), {})
            for channel, track in self.tracks.items():
                center, radius = track.location()
                if radius > 14 and math.dist(nominal, center) < 1100 and track.angular_span(nominal, center) >= 4 * ERROR:
                    estimates.setdefault(channel, radius)
            if estimates:
                results[nominal] = estimates
        return results

    def coverage_routes(self, position: Point, pickups: list[Visit], rings: list[tuple[Point, ...]]) -> list[list[Visit]]:
        inner = []
        for count in (7, 8):
            angle = math.pi / count
            radius = ARENA_RADIUS * math.cos(angle) - math.sqrt(MIN_RECEPTION**2 - (ARENA_RADIUS * math.sin(angle))**2) + 4.
            inner.extend(ring(count, radius, step * math.tau / (count * 5)) for step in range(5))
        shapes = list(self.coverage_options(position, [*rings, *inner]))
        shapes.append(list(self.planned_surveys))
        ranked = []
        for sites in dict.fromkeys(tuple(shape) for shape in shapes):
            tasks = pickups + [Visit(point, survey=True) for point in sites]
            route = self.ordered(position, tasks)
            time = self.travel(position, route) + 6 * len(self.unknown) * len(sites)
            ranked.append((time, route, sites))
        ranked.sort(key=lambda row: row[0])
        plans = [route for _, route, _ in ranked[:3]]
        for _, route, sites in ranked[:5]:
            needed = set(sites)
            for point in sorted(sites, key=lambda site: (-math.dist(position, site), site)):
                if field_covered(self.scouted | (needed - {point})):
                    needed.remove(point)
            if len(needed) < len(sites):
                plans.append([visit for visit in route if not visit.survey or visit.point in needed])
        return plans

    def choose_visit(self, position: Point, rings: list[tuple[Point, ...]], needs_survey: bool) -> Visit:
        super().choose_visit(position, rings, needs_survey)
        baseline = self.planned_route
        pickups = [visit for visit in baseline if visit.pickup is not None]
        radii = {channel: track.location()[1] for channel, track in self.tracks.items()}
        positions = self.samples(pickups)
        alternatives = [baseline]
        if needs_survey:
            alternatives.extend(self.coverage_routes(position, pickups, rings))
        optional_bearings = self.initial_bearings(position, pickups, radii, positions) if pickups else {}
        alternatives.extend([Visit(point, bearings=tuple(estimates)), *(stop for stop in baseline if not stop.bearings)]
                            for point, estimates in optional_bearings.items())

        optimized_routes = []
        original_order = tuple(range(len(baseline)))
        original = RouteEstimate(self, position, baseline, positions, radii, optional_bearings)
        original_times = original.paired_costs(original_order, original.cost(original_order))
        for route in dict.fromkeys(tuple(route) for route in alternatives):
            if needs_survey and not field_covered(self.scouted | {visit.point for visit in route if visit.survey}):
                continue
            estimate = RouteEstimate(self, position, list(route), positions, radii, optional_bearings)
            ordered = tuple(range(len(route)))
            cost, optimized = estimate.search_order(ordered)
            if math.isfinite(cost):
                path = [route[index] for index in optimized]
                saving = original_times - estimate.paired_costs(optimized, cost)
                optimized_routes.append((cost, path, float(np.quantile(saving, .2))))
        optimized_routes.sort(key=lambda entry: entry[0])
        selected = next((route for _, route, gain in optimized_routes if gain > 6.), None)
        if selected is not None:
            self.planned_route = selected
        if pickups and position == (0., 0.) and len(self.scouted) == 1:
            distinct = {baseline[0]: baseline, self.planned_route[0]: self.planned_route}
            if len(pickups) >= 4:
                point = self.near_origin_station()
                if point in optional_bearings:
                    bearing = Visit(point, bearings=tuple(optional_bearings[point]))
                    distinct[bearing] = [bearing, *(stop for stop in baseline if not stop.bearings)]
            for _, route, _ in optimized_routes:
                if len(distinct) >= 4:
                    break
                distinct.setdefault(route[0], route)
            worlds = self.opening_worlds(positions)
            if worlds and len(distinct) > 1:
                trials = []
                for route in distinct.values():
                    try:
                        end_times = [self.complete_world(world, route, rings) for world in worlds]
                    except (ArithmeticError, ValueError):
                        continue
                    if all(math.isfinite(value) for value in end_times):
                        trials.append((sum(end_times) / len(worlds), route))
                if trials:
                    _, self.planned_route = min(trials, key=lambda entry: entry[0])
        self.planned_surveys = tuple(visit.point for visit in self.planned_route if visit.survey)
        return self.planned_route[0]


def main() -> None:
    parser = argparse.ArgumentParser(description="Run one question-three case with the whole-route heuristic.")
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--log", type=Path)
    args = parser.parse_args()
    scenario = generate(3, args.seed)
    simulation = Simulator(scenario, log=args.log is not None)
    HeuristicOmniSearch(simulation.robot).run()
    result = simulation.result()
    result.update(seed=args.seed, threshold_seconds=200.)
    if args.log is not None:
        args.log.parent.mkdir(parents=True, exist_ok=True)
        args.log.write_text(json.dumps({"scenario": asdict(scenario), "result": result}) + "\n", encoding="utf-8")
        del result["actions"]
    print(json.dumps(result, ensure_ascii=False))


if __name__ == "__main__":
    main()
