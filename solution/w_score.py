"""Diagnostic runs outside the official set. For acceptance run flatbread_official.py."""

from __future__ import annotations

import argparse
import csv
import json
from concurrent.futures import ProcessPoolExecutor
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
from statistics import fmean, stdev

from flatbread_search import solve
from flatbread_simulator import MAX_FLATBREADS, Simulator, generate


def load_policy(path: Path | None) -> None:
    global solve
    if path is not None:
        spec = spec_from_file_location("archived_search", path)
        if spec is None or spec.loader is None:
            raise ValueError(f"Cannot load {path}")
        policy = module_from_spec(spec)
        spec.loader.exec_module(policy)
        solve = policy.solve


def score(case: tuple[int, int]) -> dict:
    question, seed = case
    sim = Simulator(generate(question, seed), log=True)
    solve(sim.robot, question)
    result = sim.result()
    end = result["time_until_strategy_stops_s"]
    count = result["total"]
    # Include actions after the last bite in every category as well.
    seconds = dict.fromkeys(("move", "switch", "listen", "identify", "eat"), 0.)
    for action in result["actions"]:
        seconds[action["action"]] += action["duration_s"]
    if abs(sum(seconds.values()) - end) > 1e-6:
        raise ArithmeticError(f"Inconsistent clock for Q{question}, seed {seed}")
    return dict(question=question, seed=seed, total=count, eaten=result["eaten"],
                stop=end, per_item=end / count, **seconds)


def summary(rows: list[dict]) -> dict:
    missed = [r["seed"] for r in rows if r["eaten"] != r["total"]]
    included = [r for r in rows if r["total"] != MAX_FLATBREADS]
    values = [r["per_item"] for r in included] if not missed else []
    return {
        "games": len(rows), "non16": len(included), "missed_seeds": missed,
        "mean": fmean(values) if values else None,
        "standard_error": stdev(values) / len(values)**.5 if len(values) > 1 else None,
        "seconds_per_item": {
            key: fmean(r[key] / r["total"] for r in included)
            for key in ("move", "switch", "listen", "identify", "eat")
        } if values else None,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--question", type=int, choices=(3, 4))
    parser.add_argument("--seed", type=int, default=50001)
    parser.add_argument("--rounds", type=int, default=3000)
    parser.add_argument("--workers", type=int, default=3)
    parser.add_argument("--policy", type=Path, help="Archived flatbread_search.py to test")
    parser.add_argument("--csv", type=Path)
    args = parser.parse_args()
    if args.rounds < 1 or args.workers < 1:
        parser.error("rounds and workers must be positive")
    questions = [args.question] if args.question else [3, 4]
    jobs = [(q, s) for q in questions for s in range(args.seed, args.seed + args.rounds)]
    with ProcessPoolExecutor(args.workers, initializer=load_policy, initargs=(args.policy,)) as pool:
        rows = list(pool.map(score, jobs, chunksize=10))
    if args.csv:
        with args.csv.open("w", encoding="utf-8", newline="") as f:
            writer = csv.DictWriter(f, rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
    report = {q: summary([r for r in rows if r["question"] == q]) for q in questions}
    print(json.dumps(report, indent=2))
    if any(result["missed_seeds"] for result in report.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
