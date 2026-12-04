"""Replay the 64124 pickup and sweep decision with the proved-route policy."""

from __future__ import annotations

import json
from argparse import ArgumentParser
from pathlib import Path
from zipfile import ZipFile

from flatbread_q4_certified import CertifiedDirectionalSearch, UnprovedRoute
from flatbread_q4_exact import TIME_BITS
from flatbread_simulator import Simulator, generate
from reproduce_confirmation import restore_observations


def main() -> None:
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--state-limit", type=int, default=12_000)
    parser.add_argument("--southeast", action="store_true", help="Resume after the southeast scan discovers channel 13.")
    args = parser.parse_args()
    if args.southeast:
        with ZipFile(Path(__file__).with_name("mixed-64124-replays.zip")) as replays:
            old = json.loads(replays.read("64124-southeast-original.json"))["result"]
            prefix = json.loads(replays.read("64124-southeast-proof-limit.json"))["result"]["actions"]
    else:
        with ZipFile(Path(__file__).with_name("deadline-replays.zip")) as replays:
            old = json.loads(replays.read("fresh/64124-joint.json"))["result"]
        prefix = old["actions"][:365]
    simulation = Simulator(generate(4, 64124), log=True)
    decisions = []
    search = CertifiedDirectionalSearch(simulation.robot, state_limit=args.state_limit, trace=decisions.append)
    anchors = restore_observations(simulation, search, prefix)
    unproved = None
    try:
        search.run(((0., 0.), *anchors))
    except UnprovedRoute as error:
        route = error.result.route
        unproved = {
            "position": error.snapshot.start,
            "actions": len(error.snapshot.actions),
            "expanded_states": route.expanded_states,
            "covered_by_candidate": error.result.field_covered,
            "lower_s": None if route.lower_units is None else route.lower_units / (1 << TIME_BITS),
            "upper_s": (None if route.time is None or not error.result.field_covered else
                        route.time.bounds()[1] / (1 << TIME_BITS)),
        }
    result = simulation.result()
    additions = result.pop("actions")[len(prefix):]
    print(json.dumps({"seed": 64124, "prefix_actions": len(prefix), "old_stop_s": old["time_until_strategy_stops_s"],
                      "result": result, "action_suffix": additions, "decision_trace": decisions,
                      "unfinished_proof": unproved}, separators=(",", ":")))


if __name__ == "__main__":
    main()
