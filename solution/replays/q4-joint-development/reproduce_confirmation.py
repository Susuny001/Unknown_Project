"""Replay the same 64120 prefix, then run the certified confirmation route."""

from __future__ import annotations

import json
from collections import defaultdict
from math import atan2
from pathlib import Path
from zipfile import ZipFile

from flatbread_q4 import JointDirectionalSearch
from flatbread_q4_coverage import certifies_arena_exact
from flatbread_search import Track, survey_anchors
from flatbread_simulator import Reading, Simulator, generate


def restore_observations(simulation, search, prefix, *, include_historical_misses=True):
    robot = simulation.robot
    heard = defaultdict(set)
    earlier_misses = defaultdict(set)
    first_readings = {}
    for action in prefix:
        kind, location = action["action"], tuple(action["position_m"])
        channel = action.get("channel")
        if kind == "move":
            robot.move(location)
        elif kind == "listen":
            unknown = channel in search.unknown
            search.observe(channel)
            if include_historical_misses and unknown:
                if action["result"] == "absent":
                    earlier_misses[channel].add(location)
                else:
                    track = search.tracks[channel]
                    for missed in sorted(earlier_misses.pop(channel, ())):
                        if missed not in track.observed:
                            track.add(missed, Reading("absent"))
            heard[location].add(channel)
            if action["result"] != "absent" and location == (0., 0.) and channel not in first_readings:
                track = Track()
                track.add(location, Reading(action["result"], action["bearing_deg"]))
                first_readings[channel] = track
        elif kind == "identify":
            robot.identify(channel)
        elif kind == "eat" and robot.eat(channel):
            search.eaten.add(channel)
            del search.tracks[channel]
    if json.loads(json.dumps(simulation.result()["actions"])) != prefix:
        raise ArithmeticError("the original simulator actions changed")
    search.scouted = {point for point, channels in heard.items() if search.unknown <= channels}
    first = min(first_readings.values(), key=lambda track: sum(value**2 for value in track.location()[0]))
    x, y = first.location()[0]
    return survey_anchors(4, atan2(y, x))


def main() -> None:
    archive = Path(__file__).with_name("deadline-replays.zip")
    with ZipFile(archive) as replays:
        old = json.loads(replays.read("conditional-late/64120-late.json"))["result"]
    prefix = old["actions"][:351]
    simulation = Simulator(generate(4, 64120), log=True)
    search = JointDirectionalSearch(simulation.robot)
    anchors = restore_observations(simulation, search, prefix)
    if search.tracks:
        raise ArithmeticError("there should be no pending pickup at the checkpoint")
    plan = search._confirmation_route(anchors)
    if plan is None:
        raise ArithmeticError("no certified confirmation route")
    for step in plan:
        search._perform(step)
        if search.tracks:
            raise ArithmeticError("the new read would require a mixed replan")
    if not certifies_arena_exact(search.scouted):
        raise ArithmeticError("confirmation did not cover all poses")

    new = simulation.result()
    additions = new.pop("actions")[len(prefix):]
    print(json.dumps({"seed": 64120, "prefix_actions": len(prefix),
                      "old_stop_s": old["time_until_strategy_stops_s"], "new_result": new,
                      "confirmation_actions": additions}, separators=(",", ":")))


if __name__ == "__main__":
    main()
