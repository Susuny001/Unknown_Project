"""Compare the original and compact receiver banks on identical observations."""

from __future__ import annotations

import json
from argparse import ArgumentParser
from math import atan2
from pathlib import Path
from zipfile import ZipFile

from flatbread_q4_certified import CertifiedDirectionalSearch
from flatbread_q4_coverage import certifies_arena_exact
from flatbread_q4_exact import TIME_BITS, ScheduledAction, plan_exact_coverage_route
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


def combine(record, tuner, state_limit):
    surveyed = {tuple(point) for point in record["surveyed"]}
    position = tuple(record["position"])
    banks = tuple(dict.fromkeys(tuple(point) for variant in record["variants"] for point in variant["bank"]))
    snapshot = build_exact_snapshot(position, tuner, {}, tuple(record["unknown"]), surveyed, banks, require_survey=True)
    indices = {snapshot.actions[index].point: index for index in snapshot.sweep_indices}
    faster = min((variant for variant in record["variants"] if variant["proof_complete"]),
                 key=lambda variant: variant["time_bounds_seconds"][1])
    incumbent = tuple(ScheduledAction(indices[tuple(point)], tuple(channels)) for point, channels in faster["route"])
    proof = plan_exact_coverage_route(snapshot.start, snapshot.actions, snapshot.required, snapshot.sweep_indices,
                                      snapshot.prior_sweeps, current_channel=tuner, state_limit=state_limit,
                                      cover_basis=frozenset(step.index for step in incumbent), incumbent=incumbent)
    route = proof.route
    return {"seed": record.get("seed"), "prefix": record["prefix"], "upper_from": faster["variant"],
            "proof_complete": route.optimal and proof.field_covered, "field_covered": proof.field_covered,
            "states": route.expanded_states,
            "lower_seconds": None if route.lower_units is None else route.lower_units / (1 << TIME_BITS),
            "time_bounds_seconds": None if route.time is None else [n / (1 << TIME_BITS) for n in route.time.bounds()],
            "route": [(snapshot.waypoints[step.index].point, step.channels) for step in route.actions]}


def main() -> None:
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--state-limit", type=int, default=22000)
    parser.add_argument("--combine", action="store_true", help="Search the union of the archived receiver banks.")
    args = parser.parse_args()
    here = Path(__file__).parent
    if args.combine:
        with ZipFile(here / "64126-64127-replays.zip") as replays:
            records = {record.get("seed"): record for record in json.loads(replays.read("compact-coverage-proofs.json"))}
        checkpoints = [combine(records[None], 1, args.state_limit)]
    else:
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
        if args.combine:
            checkpoints.append(combine(records[seed], simulation.robot.channel(), args.state_limit))
            continue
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
