"""Evaluate question 3 or 4 on a consecutive sequence of hidden cases."""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict
from pathlib import Path
from time import perf_counter

from flatbread_search import solve
from flatbread_simulator import TIME_LIMITS, Simulator, generate


def evaluate(question: int, seed: int, rounds: int, log_dir: Path | None = None,
             *, stop_at_streak: bool = False) -> dict:
    if rounds <= 0:
        raise ValueError("positive number of rounds required")
    if log_dir is not None:
        log_dir.mkdir(parents=True, exist_ok=True)
    results = []
    streak = longest = 0
    first_pass = None
    for case_seed in range(seed, seed + rounds):
        scenario = generate(question, case_seed)
        simulation = Simulator(scenario, log=log_dir is not None)
        start = perf_counter()
        solve(simulation.robot, question)
        wall_seconds = perf_counter() - start
        result = simulation.result()
        result.update(seed=case_seed, program_wall_time_s=wall_seconds)
        if log_dir is not None:
            path = log_dir / f"question{question}-seed{case_seed}.json"
            path.write_text(json.dumps({"scenario": asdict(scenario), "result": result}, indent=2) + "\n",
                            encoding="utf-8")
            del result["actions"]
        results.append(result)
        streak = streak + 1 if result["passes"] else 0
        longest = max(longest, streak)
        if streak == 10 and first_pass is None:
            first_pass = [case_seed - 9, case_seed]
            if stop_at_streak:
                break
    return {
        "question": question, "threshold_seconds": TIME_LIMITS[question],
        "start_seed": seed, "rounds": len(results), "longest_streak": longest,
        "first_accepted_streak_seeds": first_pass, "passes_10_in_a_row": first_pass is not None,
        "cases": results,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--question", type=int, required=True, choices=TIME_LIMITS)
    parser.add_argument("--seed", type=int, required=True, help="First evaluation seed.")
    parser.add_argument("--rounds", type=int, default=10, help="Number of consecutive seeds to evaluate.")
    parser.add_argument("--log-dir", type=Path, help="Optional folder for detailed case and action logs.")
    parser.add_argument("--stop-at-streak", action="store_true", help="End at the first verified streak of ten.")
    args = parser.parse_args()
    try:
        report = evaluate(args.question, args.seed, args.rounds, args.log_dir, stop_at_streak=args.stop_at_streak)
    except ValueError as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2))
    if not report["passes_10_in_a_row"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
