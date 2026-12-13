"""Observation-driven joint search for mixed omnidirectional and directional beacons."""

from __future__ import annotations

import math
from collections.abc import Callable

from flatbread_q4_belief import LOCALIZED_RADIUS, BearingBelief, BearingSite
from flatbread_q4_coverage import CertifiedNetwork
from flatbread_q4_forecast import SweepForecast, UnknownCount
from flatbread_q4_local import BearingFinish, plan_bearing_finish
from flatbread_q4_route import JointRoute, Pickup, Stop, Trial, ring_backbone
from flatbread_search import DirectionalCover, Search, Track, dot, offset, ring, survey_anchors
from flatbread_simulator import MAX_FLATBREADS, SPEED, Point, Robot
from question2_certify import clip


class JointDirectionalSearch(Search):
    def __init__(self, robot: Robot, *, trace: Callable[[dict], None] | None = None) -> None:
        super().__init__(robot, 4)
        self.cover: DirectionalCover
        self.forecast = SweepForecast()
        self.trace = trace
        self.stalled_trials: dict[int, int] = {}
        self.pending_sides: dict[int, Point] = {}
        self.bearing_cuts: dict[int, BearingFinish] = {}
        self.network = CertifiedNetwork()
        self.pending: tuple[Point, ...] = ()
        self.opening_mesh: dict | None = None
        self.adjusted_bands: set[int] = set()
        self.outer_aligned = False
        self.planned_seconds = 0.
        self.route_proved = False

    def scout(self, station: Point) -> None:
        self.robot.move(station)
        for channel in sorted(self.unknown, key=lambda ch: (ch != self.robot.channel(), ch)):
            if len(self.eaten) + len(self.tracks) == MAX_FLATBREADS:
                break
            self.observe(channel)
        self.scouted.add(station)
        self.cover.add(station)
        self.forecast.add(station)

    def opportunistic_scout(self, station: Point) -> None:
        # The next joint plan can explicitly include this stop as a sweep.
        return

    def refine_at_contact(self, station: Point) -> None:
        # Treat the contact as the next common starting point for planning.
        return

    def _bearings(self, channel: int, track: Track, belief: BearingBelief, position: Point,
                  receivers: tuple[Point, ...], pickup: Point, neighbors: list[Point]) -> tuple[Trial, ...]:
        first = track.first_station
        if first is None:
            return ()
        stalled = belief.total <= 0. or self.stalled_trials.get(channel, 0) >= 2
        sparse = len(self.tracks) <= 2 and self.forecast.remaining(self.forecast.actual) <= 0.20
        fallback_seconds = 24. + min(120., belief.radius / 7.)
        safe = self._safe_bearing(channel, track, belief, position, fallback_seconds) if sparse or stalled else None
        if stalled:
            return () if safe is None else (safe,)
        along = dot((pickup[0] - first[0], pickup[1] - first[1]), track.axis)
        candidates = [position, *receivers, *neighbors]
        alternate_from_miss = self.pending_sides.get(channel)
        if alternate_from_miss is not None:
            candidates.append(alternate_from_miss)
        if sparse:
            for fraction in (0.22, 0.42):
                center = offset(first, track.axis, along * fraction)
                candidates.extend(offset(center, track.cross_axis, sign * side)
                                  for side in (55., 125.) for sign in (-1, 1))
        for fraction in (0.60, 0.87, 1.08):
            center = offset(first, track.axis, along * fraction)
            candidates.extend(offset(center, track.cross_axis, sign * side)
                              for side in (90., 210., 380.) for sign in (-1, 1))
        scored: list[tuple[float, float, float, BearingSite]] = []
        selected_points = set(receivers) | set(neighbors)
        for point in dict.fromkeys(candidates):
            if point in track.observed:
                continue
            site = belief.site(point)
            probability = belief.good_union(site)
            reduction = belief.expected_reduction(site)
            if probability < 0.12 and reduction < 0.06:
                continue
            detour = math.dist(position, point) + math.dist(point, pickup) - math.dist(position, pickup)
            cost = 8. + (detour + 0.22 * math.dist(position, point)) / SPEED
            if point in selected_points:
                cost = min(cost, 36.)
            merit = (probability + 0.6 * reduction) / cost
            scored.append((merit, probability, reduction, site))
        scored.sort(key=lambda row: -row[0])
        trials = []
        options = scored[:5]
        if sparse and scored:
            nearest = min(scored, key=lambda row: math.dist(position, row[3].point))
            if all(nearest[3].point != row[3].point for row in options):
                options.append(nearest)
        for option in scored[5:]:
            if option[3].point == alternate_from_miss and all(option[3].point != row[3].point for row in options):
                options.append(option)
        for _, probability, reduction, site in options:
            joint = probability
            alternate = None
            followup = (1 - probability) * fallback_seconds
            for _, _, _, other in scored[:10]:
                if site.point != other.point and math.dist(site.point, other.point) <= 760:
                    union = belief.good_union(site, other)
                    cost = belief.expected_switch(site, other) + (1 - union) * fallback_seconds
                    if cost < followup:
                        joint, alternate, followup = union, other.point, cost
            trials.append(Trial(channel, site.point, probability, joint, reduction, followup, alternate))
        if safe is not None:
            # Retain one candidate per channel and position. Where the
            # site coincides, keep the better-ranked continuation.
            trials = [trial for trial in trials if trial.point != safe.point or
                      trial.followup_seconds < safe.followup_seconds]
            if all(trial.point != safe.point for trial in trials):
                trials.append(safe)
        return tuple(trials)

    def _safe_bearing(self, channel: int, track: Track, belief: BearingBelief, position: Point,
                      fallback_seconds: float) -> Trial | None:
        target = max(LOCALIZED_RADIUS - 1e-5, 0.60 * belief.radius)
        candidates = (self.bearing_cuts.get(channel),
                      plan_bearing_finish(position, track.polygon, track.positive, track.axis, target))
        trials = []
        for plan in candidates:
            if plan is None or plan.radius_m >= belief.radius or any(point in track.positive for point in plan.sites):
                continue
            pending = tuple(point for point in plan.sites if point not in track.observed)
            if not pending:
                continue
            first = belief.site(pending[0])
            second = belief.site(pending[1]) if len(pending) == 2 else None
            probability = belief.good_union(first)
            union = belief.good_union(first, second)
            reduction = math.log(belief.radius / max(plan.radius_m, LOCALIZED_RADIUS))
            remaining = max(0., plan.radius_m - LOCALIZED_RADIUS) / max(1., belief.radius - LOCALIZED_RADIUS)
            followup = (1 - union) * fallback_seconds * min(1., remaining)
            if second is not None:
                followup += belief.expected_switch(first, second)
            trials.append(Trial(channel, first.point, probability, union, reduction, followup,
                                None if second is None else second.point, plan))
        return min(trials, key=lambda trial: math.dist(position, trial.point) / SPEED + trial.followup_seconds,
                   default=None)

    def _apply_negative_cut(self, channel: int, track: Track) -> None:
        certificate = self.bearing_cuts.get(channel)
        if certificate is None or not all(point in track.observed for point in certificate.sites):
            return
        self.bearing_cuts.pop(channel)
        if certificate.negative_cut is not None and all(point in track.negative for point in certificate.sites):
            normal, cutoff = certificate.negative_cut
            polygon = clip(track.polygon, -normal[0], -normal[1], -cutoff - 1e-5)
            if polygon:
                track.polygon = polygon
                track._expected_position = None

    def _opening(self, rotation: float, centers: list[Point], evaluate) -> tuple[Point, ...]:
        # Outer-ring phase is periodic in 30 degrees. For an 8-site
        # inner ring, try both certified alignments per sampled phase.
        origin = self.robot.position()
        candidates = []
        for step in range(4):
            angle = rotation + step * math.pi / 24
            outer = ring(12, 1865., angle)
            for radius in (998., 995.):
                for phase in (0., math.pi / 12):
                    inner = ring(8, radius, angle + phase)
                    order = ring_backbone(origin, inner, outer, centers)
                    cost, _, _ = evaluate(order, True)
                    candidates.append((cost, radius, angle, phase, order))
        for cost, radius, angle, phase, order in sorted(candidates, key=lambda row: row[0]):
            if self.network.verifies(self.scouted | set(order)):
                self.opening_mesh = dict(inner_m=radius, angle_rad=angle, phase_rad=phase, predicted_s=cost)
                return order
        fallback = survey_anchors(4, rotation)
        if not self.network.verifies(self.scouted | set(fallback)):
            raise ArithmeticError("directional cover could not be certified")
        return fallback

    def _outer_options(self, route: list[Stop]):
        """Just before leaving for the outer ring, align it to current pickups.

        The inner mesh, including any already moved stations, stays fixed.
        Keep the incumbent available when an alignment lacks a proof.
        """
        if self.outer_aligned or not self.opening_mesh or not route or not route[0].sweep:
            return
        if math.hypot(*route[0].point) < 1800.:
            return
        self.outer_aligned = True
        inner = tuple(s.point for s in route if s.sweep and math.hypot(*s.point) < 1800.)
        if len(inner) + 12 != sum(s.sweep for s in route):
            return
        angle = self.opening_mesh['angle_rad']
        for shift in (math.pi / 12, 0.):
            proposed = (*inner, *ring(12, 1865., angle + shift))
            if set(proposed) != {s.point for s in route if s.sweep}:
                yield proposed

    def _paired_sweeps(self, start: Point, route: list[Stop]) -> tuple[Point, ...] | None:
        """Try the adjacent free sweep pair with the largest combined detour."""
        free = [i for i, stop in enumerate(route) if stop.sweep and not stop.trials]
        if len(free) < 2:
            return None
        band = len(self.scouted) // 8
        if band in self.adjusted_bands:
            return None
        self.adjusted_bands.add(band)
        path = [start, *(stop.point for stop in route)]

        def detour(i: int) -> float:
            extra = math.dist(path[i], path[i+1])
            if i+2 < len(path):
                extra += math.dist(path[i+1], path[i+2]) - math.dist(path[i], path[i+2])
            return extra

        def projection(i: int) -> Point:
            a, b = path[i], path[i+2] if i+2 < len(path) else path[i]
            axis = b[0]-a[0], b[1]-a[1]
            delta = path[i+1][0]-a[0], path[i+1][1]-a[1]
            return offset(a, axis, max(0., min(1., dot(axis, delta) / max(1e-12, dot(axis, axis)))))

        i, j = max(zip(free, free[1:]), key=lambda indices: sum(map(detour, indices)))
        pair = route[i].point, route[j].point
        fixed = self.scouted | {stop.point for k, stop in enumerate(route) if stop.sweep and k not in (i, j)}
        revised = self.network.contract_pair(fixed, pair, (projection(i), projection(j)))
        if revised == pair:
            return None
        moved = dict(zip(pair, revised))
        return tuple(moved.get(s.point, s.point) for s in route if s.sweep)

    def _plan(self, rotation: float | None = None) -> list[Stop]:
        position = self.robot.position()
        found = len(self.eaten) + len(self.tracks)
        required = tuple(p for p in self.pending if p not in self.scouted) if found < MAX_FLATBREADS else ()
        unknown = UnknownCount(found, self.forecast.remaining(self.forecast.actual))
        estimates = {}
        beliefs = {}
        for channel, track in self.tracks.items():
            center, radius = track.location()
            estimates[channel] = (track.route_estimate(center, radius), radius)
            if radius >= LOCALIZED_RADIUS:
                beliefs[channel] = BearingBelief(track)
                estimates[channel] = beliefs[channel].mean_position(estimates[channel][0]), radius
        centers = [point for point, _ in estimates.values()]
        trials = {}
        pickups = {}
        for channel, (point, radius) in estimates.items():
            belief = beliefs.get(channel)
            options = () if belief is None else self._bearings(channel, self.tracks[channel], belief, position,
                     required, point, [other for other in centers if other != point])
            if options:
                trials[channel] = options
            distance_reserve = min(radius, LOCALIZED_RADIUS) / 15.
            if belief is not None and not options:
                distance_reserve = min(180., radius / 3.)
            pickups[channel] = Pickup(point, 6. + distance_reserve)

        def evaluate(network: tuple[Point, ...], keep_order: bool = False):
            planner = JointRoute(position, pickups, trials, network, (), self.forecast, unknown,
                                 len(self.unknown))
            candidate = planner.plan(keep_order=keep_order)
            return planner.score(candidate), candidate, planner.proved

        # Keep the previous certified network until a complete replacement
        # route improves the predicted time through the final confirmation.
        if rotation is not None and found < MAX_FLATBREADS:
            # Opening trial sites are common across all meshes. Recompute
            # shared bearing options for the chosen certified receivers.
            self.pending = self._opening(rotation, centers, evaluate)
            return self._plan()
        best, route, proved = evaluate(required)
        if required and not proved:
            continuation = evaluate(required, True)
            if continuation[0] < best:
                best, route, proved = continuation
        contacts = (position, *centers, *(stop.point for stop in route if stop.trials))
        for alternative in self.network.substitutions(self.scouted, required, contacts):
            seconds, candidate, optimal = evaluate(alternative)
            if seconds < best:
                best, route, proved = seconds, candidate, optimal
        for aligned in self._outer_options(route):
            seconds, candidate, optimal = evaluate(aligned)
            if seconds < best and self.network.verifies(self.scouted | set(aligned)):
                best, route, proved = seconds, candidate, optimal
        paired = self._paired_sweeps(position, route)
        if paired:
            seconds, candidate, optimal = evaluate(paired, True)
            if seconds < best:
                best, route, proved = seconds, candidate, optimal
        self.pending = tuple(stop.point for stop in route if stop.sweep)
        actual_plan = self.scouted | {stop.point for stop in route if stop.sweep}
        if not math.isfinite(best) or (found < MAX_FLATBREADS and not self.network.verifies(actual_plan)):
            raise ArithmeticError("no certified route to active stop")
        self.planned_seconds = best
        self.route_proved = proved
        return route

    def _perform(self, stop: Stop) -> None:
        if stop.sweep:
            self.scout(stop.point)
        elif stop.trials:
            self.robot.move(stop.point)
        for trial in stop.trials:
            channel = trial.channel
            track = self.tracks[channel]
            radius = track.location()[1]
            if trial.certificate is not None:
                self.bearing_cuts[channel] = trial.certificate
            self.observe(channel)
            self._apply_negative_cut(channel, track)
            updated = track.location()[1]
            if updated > 0.92 * radius:
                self.stalled_trials[channel] = self.stalled_trials.get(channel, 0) + 1
            else:
                self.stalled_trials.pop(channel, None)
            if updated >= LOCALIZED_RADIUS and trial.alternate is not None:
                self.pending_sides[channel] = trial.alternate
            else:
                self.pending_sides.pop(channel, None)
        if stop.pickup is not None:
            self.collect(stop.pickup)
            self.stalled_trials.pop(stop.pickup, None)
            self.pending_sides.pop(stop.pickup, None)
            self.bearing_cuts.pop(stop.pickup, None)

    def run(self) -> None:
        origin = self.robot.position()
        self.scout(origin)
        rotation = 0.
        if self.tracks:
            first = min(self.tracks.values(), key=lambda track: math.dist(origin, track.location()[0]))
            x, y = first.location()[0]
            rotation = math.atan2(y, x)
        while len(self.eaten) < MAX_FLATBREADS:
            plan = self._plan(rotation)
            rotation = None
            if not plan:
                return
            if self.trace is not None:
                self.trace({
                    "position": self.robot.position(),
                    "elapsed_s": None if self.robot.elapsed_seconds is None else self.robot.elapsed_seconds(),
                    "found": sorted(self.eaten | self.tracks.keys()),
                    "eaten": sorted(self.eaten),
                    "finite_route_optimum_proved": self.route_proved,
                    "proved_full_confirmation": not self.tracks and self.route_proved,
                    "termination_basis": ("count_limit" if len(self.eaten) + len(self.tracks) == MAX_FLATBREADS
                                          else "certified_network"),
                    "opening_mesh": self.opening_mesh,
                    "coverage_witnesses": len(self.network.witnesses),
                    "predicted_remaining_s": self.planned_seconds,
                    "plan": [{"position": stop.point, "sweep": stop.sweep, "pickup": stop.pickup,
                              "bearings": [trial.channel for trial in stop.trials],
                              "continuations": [{"channel": trial.channel, "alternate": trial.alternate,
                                                 "p_first": trial.success, "p_union": trial.joint_success,
                                                 "expected_s": trial.followup_seconds,
                                                 "certified_radius_m": (None if trial.certificate is None
                                                                        else trial.certificate.radius_m)}
                                                for trial in stop.trials]}
                             for stop in plan],
                })
            self._perform(plan[0])


def solve_q4(robot: Robot, *, trace: Callable[[dict], None] | None = None) -> None:
    JointDirectionalSearch(robot, trace=trace).run()
