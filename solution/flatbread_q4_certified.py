"""Execute the first action of a proved observation-state route in Q4."""

from __future__ import annotations

from collections.abc import Callable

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

    def run(self) -> None:
        anchors = survey_anchors(4, 0.)
        while True:
            found = len(self.eaten) + len(self.tracks)
            need_sweep = found < MAX_FLATBREADS
            snapshot = build_exact_snapshot(
                self.robot.position(), self.robot.channel(), self.tracks, tuple(sorted(self.unknown)),
                self.scouted, ((0., 0.), *anchors), require_survey=need_sweep,
            )
            result = snapshot.solve(state_limit=self.state_limit, witness_limit=self.witness_limit)
            route = result.route
            if not route.optimal or not result.field_covered or route.time is None:
                raise UnprovedRoute(snapshot, result)
            if not route.actions:
                return
            if self.trace is not None:
                low, high = route.time.bounds()
                self.trace({
                    "position": snapshot.start,
                    "known_targets": sorted(self.tracks),
                    "eaten": sorted(self.eaten),
                    "remaining_time_bounds_s": (low / (1 << TIME_BITS), high / (1 << TIME_BITS)),
                    "witness_count": len(result.witnesses),
                    "expanded_states": route.expanded_states,
                    "route": [{"position": snapshot.waypoints[step.index].point,
                               "kind": snapshot.waypoints[step.index].kind,
                               "channel": snapshot.waypoints[step.index].channel,
                               "listening_order": step.channels} for step in route.actions],
                })
            step = route.actions[0]
            waypoint = snapshot.waypoints[step.index]
            if waypoint.kind == "pickup":
                self.collect(waypoint.channel)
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
