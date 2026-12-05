"""Observation-driven joint search for mixed omnidirectional and directional beacons."""

from __future__ import annotations

import math
from collections.abc import Callable

from flatbread_q4_belief import LOCALIZED_RADIUS, BearingBelief, BearingSite
from flatbread_q4_collection import (
    OneContactLeg, execute_one_contact_leg, one_contact_leg, pointwise_contact_dominance, two_guaranteed_pickups,
)
from flatbread_q4_coverage import certifies_arena, certifies_arena_exact
from flatbread_q4_exact_model import build_exact_snapshot
from flatbread_q4_forecast import SweepForecast, UnknownCount
from flatbread_q4_local import BearingFinish, plan_bearing_finish
from flatbread_q4_route import JointRoute, Pickup, Stop, Trial
from flatbread_q4_segment import refine_confirmation_order
from flatbread_search import DirectionalCover, Search, Track, dot, offset, ring, survey_anchors
from flatbread_simulator import MAX_FLATBREADS, SPEED, Point, Robot
from question2_certify import clip


class JointDirectionalSearch(Search):
    def __init__(self, robot: Robot, *, trace: Callable[[dict], None] | None = None,
                 experimental_robust_contact: bool = False,
                 experimental_two_pickups: bool = False) -> None:
        super().__init__(robot, 4)
        self.cover: DirectionalCover
        self.forecast = SweepForecast()
        self.trace = trace
        self.stalled_trials: dict[int, int] = {}
        self.pending_sides: dict[int, Point] = {}
        self.bearing_cuts: dict[int, BearingFinish] = {}
        self.extra_sweeps = 0
        self.required_sweeps: set[Point] = set()
        self.route_proved = False
        self.experimental_robust_contact = experimental_robust_contact
        self.experimental_two_pickups = experimental_two_pickups

    def scout(self, station: Point) -> None:
        self.robot.move(station)
        before = len(self.tracks)
        for channel in sorted(self.unknown, key=lambda ch: (ch != self.robot.channel(), ch)):
            if len(self.eaten) + len(self.tracks) == MAX_FLATBREADS:
                break
            self.observe(channel)
        self.scouted.add(station)
        self.cover.add(station)
        self.forecast.add(station)
        if len(self.tracks) > before:
            self.extra_sweeps = 0

    def opportunistic_scout(self, station: Point) -> None:
        # The next joint plan can explicitly include this stop as a sweep.
        return

    def refine_at_contact(self, station: Point) -> None:
        # Treat the contact as the next common starting point for planning.
        return

    def _survey_choices(self, position: Point, required: tuple[Point, ...],
                        extras: tuple[Point, ...], estimates: list[Point], unknown: UnknownCount) -> tuple[Point, ...]:
        if not required or self.extra_sweeps >= 3:
            return ()
        known = self.scouted | set(required)
        inferred = self.cover.likely_receivers() if unknown.remaining < 0.28 else ()
        candidates = tuple(dict.fromkeys(point for point in (position, *estimates, *extras, *inferred)
                                        if point not in known))
        current = self.forecast.actual
        scan_time = 6 * len(self.unknown)

        def value(point: Point) -> float:
            after = self.forecast.remaining(current.combined(self.forecast.footprint(point)))
            expected = unknown.expected_between(unknown.remaining, after)
            if expected < 0.012:
                return 0.
            return expected / (scan_time + math.dist(position, point) / SPEED)

        scored = sorted(((value(point), point) for point in candidates), reverse=True)
        choices = [point for gain, point in scored[:9] if gain]
        if 0.015 < unknown.remaining < 0.25:
            # Sample nearby positions in the surviving cones. Compare only
            # meaningful improvements and keep them as rival full routes.
            for initial, point in scored[:3]:
                distance = math.dist(position, point)
                if initial <= 0. or distance <= 100.:
                    continue
                forward = ((point[0] - position[0]) / distance, (point[1] - position[1]) / distance)
                sideways = (-forward[1], forward[0])
                neighbors = [offset(offset(point, forward, shift), sideways, cross)
                             for shift, cross in ((-180., 0.), (140., 0.), (0., 180.), (0., -180.),
                                                  (-90., 125.), (-90., -125.))]
                improved, best = max(((value(site), site) for site in neighbors if site not in known),
                                     default=(0., point))
                if improved >= 1.12 * initial:
                    choices.append(best)
        return tuple(dict.fromkeys(choices))

    def _shared_sweeps(self, position: Point, required: tuple[Point, ...], optional: tuple[Point, ...],
                       trials: dict[int, tuple[Trial, ...]], unknown: UnknownCount) -> tuple[Point, ...]:
        if not required or self.extra_sweeps >= 3:
            return ()
        assigned = self.scouted | set(required) | set(optional)
        candidates: dict[Point, list[Trial]] = {}
        for choices in trials.values():
            for trial in choices:
                if trial.point not in assigned:
                    candidates.setdefault(trial.point, []).append(trial)
        scores = []
        for point, services in candidates.items():
            covered = self.forecast.actual.combined(self.forecast.footprint(point))
            detections = unknown.expected_between(unknown.remaining, self.forecast.remaining(covered))
            if detections >= 0.12:
                benefit = detections + sum(0.3 + 0.35 * trial.success for trial in services)
                cost = math.dist(position, point) / SPEED + 6 * (len(self.unknown) + len(services))
                scores.append((benefit / cost, point))
        return tuple(point for _, point in sorted(scores, reverse=True)[:6])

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

    def _plan(self, anchors: tuple[Point, ...], extras: tuple[Point, ...]) -> list[Stop]:
        position = self.robot.position()
        found = len(self.eaten) + len(self.tracks)
        required = self.forecast.required(self.scouted, anchors, position) if found < MAX_FLATBREADS else ()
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
        optional = self._survey_choices(position, required, extras, centers, unknown)
        trials = {}
        pickups = {}
        for channel, (point, radius) in estimates.items():
            belief = beliefs.get(channel)
            options = () if belief is None else self._bearings(channel, self.tracks[channel], belief, position,
                     (*required, *optional), point, [other for other in centers if other != point])
            if options:
                trials[channel] = options
            distance_reserve = min(radius, LOCALIZED_RADIUS) / 15.
            if belief is not None and not options:
                distance_reserve = min(180., radius / 3.)
            pickups[channel] = Pickup(point, 6. + distance_reserve)
        optional += self._shared_sweeps(position, required, optional, trials, unknown)
        replacement = self.forecast.replacement(self.scouted, required, (position, *centers, *optional), position, centers)
        networks = (required,) if replacement is None else (required, replacement)
        best = math.inf
        route = []
        self.route_proved = True
        elapsed = self.robot.elapsed_seconds() if self.robot.elapsed_seconds is not None else 0.
        for network in networks:
            choices = tuple(point for point in optional if point not in network)
            planner = JointRoute(position, pickups, trials, network, choices, self.forecast, unknown,
                                 len(self.unknown), elapsed)
            candidate = planner.plan()
            self.route_proved &= planner.proved
            score = planner.score(candidate)
            if score < best:
                best, route = score, candidate
                self.required_sweeps = set(network)
        return route

    def _perform(self, stop: Stop, onward: Point | None = None) -> None:
        if stop.sweep:
            if stop.point not in self.required_sweeps:
                self.extra_sweeps += 1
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
            if onward is None or not self._collect_through(stop.pickup, onward):
                self.collect(stop.pickup)
            self.stalled_trials.pop(stop.pickup, None)
            self.pending_sides.pop(stop.pickup, None)
            self.bearing_cuts.pop(stop.pickup, None)

    def _execute_certified_contact(self, channel: int, leg: OneContactLeg) -> Point | None:
        reading = execute_one_contact_leg(self.robot, channel, leg)
        if reading.kind == "absent":
            return None
        self.eaten.add(channel)
        del self.tracks[channel]
        self.stalled_trials.pop(channel, None)
        self.pending_sides.pop(channel, None)
        self.bearing_cuts.pop(channel, None)
        self.opportunistic_scout(reading.position)
        self.refine_at_contact(reading.position)
        return reading.position

    def _try_finish_two(self) -> bool:
        """Experimental: no outstanding coverage, and a provable robust pair order."""
        if len(self.tracks) != 2 or len(self.eaten) + 2 != MAX_FLATBREADS:
            return False
        a, b = sorted(self.tracks)
        start = self.robot.position()
        decision = two_guaranteed_pickups(self.tracks[a], self.tracks[b], start, node_limit=500)
        if decision is None or decision.proved_first is None:
            return False
        first, second, order = ((a, b, decision.a_then_b) if decision.proved_first == "a"
                                else (b, a, decision.b_then_a))
        actual = self._execute_certified_contact(first, order.first)
        if actual is None:
            return False
        tail = order.continuation(actual)
        if tail is None:
            return False
        finish = self._execute_certified_contact(second, tail)
        if finish is None:
            return False
        if self.trace is not None:
            self.trace({"q4_two_pickups": [first, second], "first_actual_exit": actual,
                        "second_site": tail.site, "second_actual_exit": finish,
                        "pair_worst_lower_s": order.lower_seconds, "pair_worst_upper_s": order.upper_seconds,
                        "route_proof_scope": "two tracked targets, one optical identification each, robust"})
        return True

    def _collect_through(self, channel: int, onward: Point) -> bool:
        """Use the successor only to choose the optical point, never as a forced move."""
        track = self.tracks[channel]
        start = self.robot.position()
        reference = self.guaranteed_contact(track, start)
        if reference is None:
            return False  # Keep the existing multi-observation path.
        leg = one_contact_leg(track, start, onward, tolerance_seconds=.02, node_limit=500)
        if leg is None or leg.upper_seconds - leg.lower_seconds > .02:
            return False
        old_worst = 5. + (math.dist(start, reference.point) + max(
            math.dist(reference.point, point) + math.dist(point, onward)
            for point in leg.exit_polygon)) / SPEED
        if leg.upper_seconds >= old_worst - .05:
            return False
        # A fixed-successor worst case can improve while the true target
        # takes longer. Production accepts the new site only when it is
        # faster throughout the enclosure without relying on that successor.
        if (not self.experimental_robust_contact and not pointwise_contact_dominance(
                start, leg.exit_polygon, leg.site, reference.point, minimum_gain_seconds=.05)):
            return False
        actual = self._execute_certified_contact(channel, leg)
        if actual is None:
            if self.trace is not None:
                self.trace({"q4_collect_through": channel, "start": start, "site": leg.site,
                            "unexpected_absent": True})
            return False  # A surprising real observation takes the original fallback.
        if self.trace is not None:
            self.trace({"q4_collect_through": channel, "start": start, "site": leg.site,
                        "original_site": reference.point, "actual_exit": actual,
                        "candidate_continuation": onward, "old_worst_s": old_worst,
                        "new_worst_upper_s": leg.upper_seconds, "new_worst_lower_s": leg.lower_seconds})
        return True

    def _confirmation_route(self, anchors: tuple[Point, ...]) -> list[Stop] | None:
        snapshot = build_exact_snapshot(self.robot.position(), self.robot.channel(), {},
                                        tuple(sorted(self.unknown)), self.scouted, anchors, require_survey=True)
        proof = snapshot.solve(state_limit=12_000)
        if not proof.field_covered or not proof.route.optimal:
            return None
        stations = tuple(snapshot.waypoints[action.index].point for action in proof.route.actions)
        refined = refine_confirmation_order(snapshot.start, stations, self.scouted)
        plan = [Stop(point, sweep=True) for point in refined]
        self.required_sweeps = {stop.point for stop in plan}
        self.route_proved = refined == stations
        return plan

    def run(self) -> None:
        origin = self.robot.position()
        self.scout(origin)
        rotation = 0.
        if self.tracks:
            first = min(self.tracks.values(), key=lambda track: math.dist(origin, track.location()[0]))
            x, y = first.location()[0]
            rotation = math.atan2(y, x)
        anchors = survey_anchors(4, rotation)
        extras = ring(12, 1200., rotation) + ring(16, 1730., rotation + math.pi / 16)
        confirmation = None
        while len(self.eaten) < MAX_FLATBREADS:
            if self.experimental_two_pickups and self._try_finish_two():
                return
            if self.tracks:
                confirmation = None
            elif confirmation is None:
                confirmation = self._confirmation_route(anchors)
            plan = self._plan(anchors, extras) if confirmation is None else confirmation
            if not plan:
                if self.tracks or not (certifies_arena(self.scouted) or certifies_arena_exact(self.scouted)):
                    raise RuntimeError("Q4 has unfinished targets or no full directional coverage certificate")
                return
            if self.trace is not None:
                self.trace({
                    "position": self.robot.position(),
                    "elapsed_s": None if self.robot.elapsed_seconds is None else self.robot.elapsed_seconds(),
                    "found": sorted(self.eaten | self.tracks.keys()),
                    "eaten": sorted(self.eaten),
                    "finite_route_optimum_proved": self.route_proved,
                    "route_proof_scope": ("fixed confirmation candidates" if confirmation is not None
                                          else "finite snapshot with estimated remaining services"),
                    "proved_full_confirmation": confirmation is not None,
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
            self._perform(plan[0], plan[1].point if len(plan) > 1 else None)
            if confirmation is not None:
                # While all reads stay negative the remaining suffix is
                # still shortest through the same stationary candidates.
                confirmation = confirmation[1:]


def solve_q4(robot: Robot, *, trace: Callable[[dict], None] | None = None) -> None:
    JointDirectionalSearch(robot, trace=trace).run()
