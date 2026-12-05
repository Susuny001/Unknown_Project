"""Execute the first action of a proved observation-state route in Q4."""

from __future__ import annotations

from collections.abc import Callable

from flatbread_q4_contact import ContactThrough, contact_pair_orders, contact_through
from flatbread_q4_coverage import CoverageWitness
from flatbread_q4_exact import TIME_BITS, ExactCoverageRoute
from flatbread_q4_exact_model import ExactSnapshot, build_exact_snapshot
from flatbread_search import Search, survey_anchors
from flatbread_simulator import MAX_FLATBREADS, Point, Robot


class UnprovedRoute(RuntimeError):
    def __init__(self, snapshot: ExactSnapshot, result: ExactCoverageRoute) -> None:
        self.snapshot = snapshot
        self.result = result
        super().__init__(f"Q4 route proof unfinished for {len(snapshot.actions)} candidate actions")


class CertifiedDirectionalSearch(Search):
    """Optimize the complete current hypothesis and replan after observations."""

    def __init__(self, robot: Robot, *, state_limit: int | None = None, witness_limit: int | None = None,
                 trace: Callable[[dict], None] | None = None) -> None:
        super().__init__(robot, 4)
        self.state_limit = state_limit
        self.witness_limit = witness_limit
        self.trace = trace

    def opportunistic_scout(self, station: Point) -> None:
        return

    def refine_at_contact(self, station: Point) -> None:
        return

    def _proved_pickup_pair(
        self, start: Point, channels: tuple[int, int],
    ) -> tuple[tuple[int, int], ContactThrough] | None:
        first, second = (self.guaranteed_contact(self.tracks[channel], start) for channel in channels)
        if first is None or second is None:
            return None
        forward, reverse = contact_pair_orders(start, first.polygon, second.polygon)
        if forward is None or reverse is None:
            return None
        if forward.upper_seconds < reverse.lower_seconds:
            return channels, forward
        if reverse.upper_seconds < forward.lower_seconds:
            return (channels[1], channels[0]), reverse
        return None

    def run(self, survey_options: tuple[Point, ...] | None = None) -> None:
        if survey_options is None:
            survey_options = ((0., 0.), *survey_anchors(4, 0.))
        witnesses: tuple[CoverageWitness, ...] = ()
        while True:
            found = len(self.eaten) + len(self.tracks)
            need_sweep = found < MAX_FLATBREADS
            snapshot = build_exact_snapshot(
                self.robot.position(), self.robot.channel(), self.tracks, tuple(sorted(self.unknown)),
                self.scouted, survey_options, require_survey=need_sweep,
            )
            result = snapshot.solve(state_limit=self.state_limit, witness_limit=self.witness_limit,
                                    prior_witnesses=witnesses)
            witnesses = result.witnesses
            route = result.route
            if not route.optimal or not result.field_covered or route.time is None:
                raise UnprovedRoute(snapshot, result)
            if not route.actions:
                return
            step = route.actions[0]
            waypoint = snapshot.waypoints[step.index]
            optical = None
            onward = None
            pair = None
            if waypoint.kind == "pickup" and len(route.actions) > 1:
                following = snapshot.waypoints[route.actions[1].index]
                if not need_sweep and len(route.actions) == 2 and following.kind == "pickup":
                    pair = self._proved_pickup_pair(snapshot.start, (waypoint.channel, following.channel))
                if pair is None:
                    onward = following.point
                    contact = self.guaranteed_contact(self.tracks[waypoint.channel], snapshot.start)
                    if contact is not None:
                        optical = contact_through(snapshot.start, onward, contact.polygon)
            if self.trace is not None:
                low, high = route.time.bounds()
                self.trace({
                    "position": snapshot.start,
                    "known_targets": sorted(self.tracks),
                    "eaten": sorted(self.eaten),
                    "assumed_route_time_bounds_s": (low / (1 << TIME_BITS), high / (1 << TIME_BITS)),
                    "pickup_through_next": None if optical is None else {
                        "identification_position": optical.point,
                        "onward_position": onward,
                        "worst_time_bounds_s": (optical.lower_seconds, optical.upper_seconds),
                    },
                    "optical_pickup_pair": None if pair is None else {
                        "order": pair[0], "identification_position": pair[1].point,
                        "worst_time_bounds_s": (pair[1].lower_seconds, pair[1].upper_seconds),
                    },
                    "witness_count": len(result.witnesses),
                    "expanded_states": route.expanded_states,
                    "route": [{"position": snapshot.waypoints[step.index].point,
                               "kind": snapshot.waypoints[step.index].kind,
                               "channel": snapshot.waypoints[step.index].channel,
                               "listening_order": step.channels} for step in route.actions],
                })
            if waypoint.kind == "pickup":
                channel, contact = (waypoint.channel, optical) if pair is None else (pair[0][0], pair[1])
                if contact is None:
                    self.collect(channel)
                elif not self.identify_and_eat(channel, contact.point):
                    raise ArithmeticError("a guaranteed one-stop pickup missed the tracked flatbread")
                continue
            self.robot.move(waypoint.point)
            for channel in step.channels:
                self.observe(channel)
                if waypoint.kind == "sweep" and len(self.eaten) + len(self.tracks) == MAX_FLATBREADS:
                    break
            if waypoint.kind == "sweep":
                self.scouted.add(waypoint.point)


def solve_q4_exact(robot: Robot, *, state_limit: int | None = None, witness_limit: int | None = None,
                   trace: Callable[[dict], None] | None = None) -> None:
    CertifiedDirectionalSearch(robot, state_limit=state_limit, witness_limit=witness_limit, trace=trace).run()
