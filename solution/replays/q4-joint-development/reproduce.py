"""Reproduce paired Q4 development games from a supplied checkout."""

import argparse
import json
from dataclasses import asdict
from pathlib import Path
from time import perf_counter

from flatbread_q4 import JointDirectionalSearch
from flatbread_search import Search
from flatbread_simulator import Simulator, generate


def play(seed: int, joint: bool, output: Path) -> None:
    scenario = generate(4, seed)
    decisions = []
    simulation = Simulator(scenario, log=True)
    policy = JointDirectionalSearch(simulation.robot, trace=decisions.append) if joint else Search(simulation.robot, 4)
    started = perf_counter()
    policy.run()
    result = simulation.result()
    result.update(seed=seed, program_wall_time_s=perf_counter() - started)
    game = {"scenario": asdict(scenario), "result": result, "decision_trace": decisions}
    name = "joint" if joint else "legacy"
    output.joinpath(f"{seed}-{name}.json").write_text(json.dumps(game) + "\n", encoding="utf-8")
    print(seed, name, f"{result['eaten']}/{result['total']}", f"{result['seconds_per_flatbread']:.3f}", flush=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("seeds", nargs="*", type=int, default=[64120, 64121, 64122])
    args = parser.parse_args()
    if len(args.seeds) > 5:
        parser.error("each seed runs two games and a development batch is limited to ten games")
    args.output.mkdir(parents=True, exist_ok=True)
    for seed in args.seeds:
        for joint in (False, True):
            play(seed, joint, args.output)


if __name__ == "__main__":
    main()
