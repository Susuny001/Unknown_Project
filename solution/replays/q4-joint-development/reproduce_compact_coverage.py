"""Compare the original and compact receiver banks on identical observations."""

from __future__ import annotations

import json
from argparse import ArgumentParser
from math import atan2
from pathlib import Path
from zipfile import ZipFile

from flatbread_q4_certified import CertifiedDirectionalSearch
from flatbread_q4_coverage import certifies_arena_exact
from flatbread_q4_exact import TIME_BITS
from flatbread_q4_exact_model import build_exact_snapshot
from flatbread_search import ring, survey_anchors
from flatbread_simulator import CHANNELS, Simulator, generate
from reproduce_confirmation import restore_observations


def compare(position, tuner, unknown, surveyed, anchors, state_limit):
    angle = atan2(anchors[0][1], anchors[0][0])
    compact = (*anchors[:12], *ring(9, 990., angle))
    previous = tuple(sorted(surveyed))
    variants = []
    for name, receivers in (("original", anchors), ("compact", compact)):
        bank = ((0., 0.), *receivers)
        if not certifies_arena_exact(bank):
            raise ArithmeticError(f"{name} receivers did not certify the entire arena")
        snapshot = build_exact_snapshot(position, tuner, {}, unknown, surveyed, bank, require_survey=True)
        proof = snapshot.solve(state_limit=state_limit)
        route = proof.route
        variants.append({
            "variant": name, "bank": bank, "proof_complete": route.optimal and proof.field_covered,
            "states": route.expanded_states,
            "lower_seconds": None if route.lower_units is None else route.lower_units / (1 << TIME_BITS),
            "time_bounds_seconds": None if route.time is None else [n / (1 << TIME_BITS) for n in route.time.bounds()],
            "route": [(snapshot.waypoints[step.index].point, step.channels) for step in route.actions],
        })
    return {"position": position, "surveyed": previous, "unknown": unknown, "variants": variants}


def main() -> None:
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--state-limit", type=int, default=22000)
    args = parser.parse_args()
    here = Path(__file__).parent
    checkpoints = [{"prefix": 0, **compare((0., 0.), 1, CHANNELS, set(), survey_anchors(4, 0.), args.state_limit)}]
    for seed, actions, zip_name, entry in (
        (64120, 351, "deadline-replays.zip", "conditional-late/64120-late.json"),
        (64126, 383, "64126-64127-replays.zip", "64126-committed-joint.json"),
    ):
        with ZipFile(here / zip_name) as replays:
            source = json.loads(replays.read(entry))["result"]["actions"][:actions]
        simulation = Simulator(generate(4, seed), log=True)
        search = CertifiedDirectionalSearch(simulation.robot)
        anchors = restore_observations(simulation, search, source)
        if search.tracks:
            raise ArithmeticError("this checkpoint must have no pending known target")
        variants = compare(simulation.robot.position(), simulation.robot.channel(), tuple(sorted(search.unknown)),
                           search.scouted, anchors, args.state_limit)
        checkpoint = {"seed": seed, "prefix": actions, **variants}
        original, compact = variants["variants"]
        if (seed == 64120 and original["proof_complete"] and compact["proof_complete"] and
                compact["time_bounds_seconds"][1] < original["time_bounds_seconds"][0]):
            for point, channels in compact["route"]:
                simulation.robot.move(point)
                for channel in channels:
                    search.observe(channel)
                search.scouted.add(point)
                if search.tracks:
                    break
            result = simulation.result()
            suffix = result.pop("actions")[actions:]
            checkpoint["replay"] = {"result": result, "confirmation_actions": suffix,
                                    "requires_replan": bool(search.tracks),
                                    "field_covered": certifies_arena_exact(search.scouted)}
        checkpoints.append(checkpoint)
    print(json.dumps(checkpoints, separators=(",", ":")))


if __name__ == "__main__":
    main()
