"""Try a planned outer sweep before the first north-to-northeast crossing."""

import json
from math import dist, hypot

from flatbread_q4 import JointDirectionalSearch
from flatbread_simulator import ARENA_RADIUS, MIN_RECEPTION, Simulator, generate


class EarlyNorthSweep(JointDirectionalSearch):
    def __init__(self, robot, trace):
        super().__init__(robot, trace=trace)
        self.changed = None

    def _plan(self, anchors, extras):
        route = super()._plan(anchors, extras)
        start = self.robot.position()
        # Use the observed fork in this development replay once. The
        # alternatives are already part of the policy's survey plan.
        if self.changed is not None or self.eaten or not route or len(self.tracks) != 6 or start[1] <= 0:
            return route
        first = route[0]
        direct = dist(start, first.point)
        if not first.sweep or first.point[1] <= 0 or direct < MIN_RECEPTION:
            return route
        alternatives = [stop for stop in route[1:]
                        if stop.sweep and stop.point in self.required_sweeps and hypot(*stop.point) >= ARENA_RADIUS
                        and stop.point[1] >= max(start[1], first.point[1])]
        if not alternatives:
            return route

        def via(stop):
            return dist(start, stop.point) + dist(stop.point, first.point)

        chosen = min(alternatives, key=via)
        self.changed = {"time": self.robot.elapsed_seconds(), "start": start, "first": first.point,
                        "first_if_swapped": chosen.point, "added_m_if_original_followed": via(chosen) - direct,
                        "known": sorted(self.tracks), "unknown": sorted(self.unknown)}
        return [chosen, *(stop for stop in route if stop != chosen)]


def main() -> None:
    seed = 64127
    game = Simulator(generate(4, seed), log=True)
    trace = []
    search = EarlyNorthSweep(game.robot, trace.append)
    search.run()
    if search.changed is None:
        raise RuntimeError("comparison did not reach the chosen decision")
    print(json.dumps({"seed": seed, "change": search.changed, "result": game.result(), "decision_trace": trace},
                     separators=(",", ":")))


if __name__ == "__main__":
    main()
