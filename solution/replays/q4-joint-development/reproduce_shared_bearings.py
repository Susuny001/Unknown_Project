"""Compare reuse of sweep stations as bearing pairs from two saved prefixes."""

from __future__ import annotations

import json
from argparse import ArgumentParser
from pathlib import Path
from unittest.mock import patch
from zipfile import ZipFile

from flatbread_q4_bands import bearing_bands
from flatbread_q4_certified import CertifiedDirectionalSearch
from flatbread_q4_exact import TIME_BITS
from flatbread_q4_exact_model import _localized, build_exact_snapshot
from flatbread_simulator import Simulator, generate
from reproduce_confirmation import restore_observations


def dedicated_bands(first, axis, polygon, radius, *, shared_stops=()):
    return bearing_bands(first, axis, polygon, radius)


def main() -> None:
    prefixes = {64126: 481, 64127: 335}
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("seed", type=int, choices=prefixes)
    parser.add_argument("--state-limit", type=int, default=6000)
    parser.add_argument("--legacy-prefix", action="store_true",
                        help="Reproduce the original comparison without misses from before discovery.")
    args = parser.parse_args()
    prefix_actions = prefixes[args.seed]
    archive = Path(__file__).with_name("64126-64127-replays.zip")
    with ZipFile(archive) as replays:
        source = json.loads(replays.read(f"{args.seed}-committed-joint.json"))
    simulation = Simulator(generate(4, args.seed), log=True)
    search = CertifiedDirectionalSearch(simulation.robot)
    prefix = source["result"]["actions"][:prefix_actions]
    anchors = restore_observations(simulation, search, prefix, include_historical_misses=not args.legacy_prefix)
    if not args.legacy_prefix:
        for channel, track in search.tracks.items():
            missed = {tuple(action["position_m"]) for action in prefix if action["action"] == "listen"
                      and action["channel"] == channel and action["result"] == "absent"}
            if missed != set(track.negative):
                raise ArithmeticError(f"the prefix did not restore all misses for channel {channel}")
    params = (simulation.robot.position(), simulation.robot.channel(), search.tracks,
              tuple(sorted(search.unknown)), search.scouted, anchors)
    print(json.dumps({"seed": args.seed, "prefix": prefix_actions, "position": simulation.robot.position(),
                      "prior_sweeps": len(search.scouted),
                      "targets": {c: _localized(t) for c, t in search.tracks.items()}}))
    with patch("flatbread_q4_exact_model.bearing_bands", dedicated_bands):
        baseline = build_exact_snapshot(*params, require_survey=True)
    shared = build_exact_snapshot(*params, require_survey=True)
    for name, snapshot in (("original", baseline), ("shared", shared)):
        proof = snapshot.solve(state_limit=args.state_limit)
        route = proof.route
        waypoints = [(snapshot.waypoints[step.index], step.channels) for step in route.actions]
        print(json.dumps({
            "variant": name, "states": route.expanded_states, "candidates": len(snapshot.actions),
            "complete_cover": proof.field_covered, "proved": route.optimal,
            "lower_s": None if route.lower_units is None else route.lower_units / (1 << TIME_BITS),
            "time_bounds_s": None if route.time is None else [n / (1 << TIME_BITS) for n in route.time.bounds()],
            "route": [(point.kind, point.point, point.channel, channels) for point, channels in waypoints],
        }))


if __name__ == "__main__":
    main()
