"""Evaluate question 3 or 4 on a consecutive sequence of hidden cases."""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict
from pathlib import Path
from time import perf_counter
from typing import Literal

from flatbread_active import TARGETS, run_active
from flatbread_simulator import TIME_LIMITS, Simulator, generate


def evaluate(question: int, seed: int, rounds: int, log_dir: Path | None = None,
             *, stop_at_streak: bool = False, joint_q4: bool = False, exact_q4: bool = False,
             state_limit: int | None = None, clock: Literal["last-bite", "stop"] = "stop") -> dict:
    if rounds <= 0:
        raise ValueError("positive number of rounds required")
    if joint_q4 and exact_q4:
        raise ValueError("select one Q4 policy")
    if (joint_q4 or exact_q4) and (question != 4 or rounds > 10):
        raise ValueError("the new Q4 policies require question 4 and at most ten games")
    if state_limit is not None and (not exact_q4 or state_limit <= 0):
        raise ValueError("a positive state limit is available with the exact Q4 policy")
    if clock not in ("last-bite", "stop"):
        raise ValueError("clock must be last-bite or stop")
    if joint_q4:
        from flatbread_q4 import solve_q4
    if exact_q4:
        from flatbread_q4_certified import UnprovedRoute, solve_q4_exact
        from flatbread_q4_exact import TIME_BITS

    if log_dir is not None:
        log_dir.mkdir(parents=True, exist_ok=True)
    results = []
    streak = longest = 0
    first_pass = None
    for case_seed in range(seed, seed + rounds):
        scenario = generate(question, case_seed)
        simulation = Simulator(scenario, log=log_dir is not None)
        decisions = [] if (joint_q4 or exact_q4) and log_dir is not None else None
        trace = None if decisions is None else decisions.append
        unfinished = None
        start = perf_counter()
        if joint_q4:
            solve_q4(simulation.robot, trace=trace)
        elif exact_q4:
            try:
                solve_q4_exact(simulation.robot, state_limit=state_limit, trace=trace)
            except UnprovedRoute as error:
                proof = error.result.route
                unfinished = {
                    "position_m": error.snapshot.start,
                    "candidate_actions": len(error.snapshot.actions),
                    "covered_by_candidate_route": error.result.field_covered,
                    "expanded_states": proof.expanded_states,
                    "witness_count": len(error.result.witnesses),
                    "lower_s": None if proof.lower_units is None else proof.lower_units / (1 << TIME_BITS),
                    "upper_s": (proof.time.bounds()[1] / (1 << TIME_BITS)
                                if error.result.field_covered and proof.time is not None else None),
                }
        else:
            _, evidence = run_active(simulation.robot, question)
        wall_seconds = perf_counter() - start
        result = simulation.result()
        if not joint_q4 and not exact_q4 and evidence is not None:
            result["course_strategy"] = evidence
        finish = result["collection_time_s"] if clock == "last-bite" else result["time_until_strategy_stops_s"]
        mean = finish / result["total"] if finish is not None else None
        result.update(seconds_per_flatbread=mean, acceptance_clock=clock,
                      passes=unfinished is None and result["complete"] and mean is not None
                      and mean < TIME_LIMITS[question])
        if unfinished is not None:
            unfinished["interrupted_at_s"] = result["time_until_strategy_stops_s"]
            result["unfinished_route_proof"] = unfinished
        result.update(seed=case_seed, program_wall_time_s=wall_seconds)
        if log_dir is not None:
            path = log_dir / f"question{question}-seed{case_seed}.json"
            replay = {"scenario": asdict(scenario), "result": result}
            if decisions is not None:
                replay["decision_trace"] = decisions
            path.write_text(json.dumps(replay, indent=2) + "\n", encoding="utf-8")
            del result["actions"]
        results.append(result)
        streak = streak + 1 if result["passes"] else 0
        longest = max(longest, streak)
        if streak == 10 and first_pass is None:
            first_pass = [case_seed - 9, case_seed]
            if stop_at_streak:
                break
        if unfinished is not None:
            break
    return {
        "question": question, "threshold_seconds": TIME_LIMITS[question],
        "algorithm_entrypoint": ("flatbread_q4.solve_q4" if joint_q4 else
                                 "flatbread_q4_certified.solve_q4_exact" if exact_q4 else TARGETS[question]),
        "joint_q4": joint_q4, "exact_q4": exact_q4, "acceptance_clock": clock,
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
    parser.add_argument("--q4-joint", action="store_true", help="Use the joint directional development policy.")
    parser.add_argument("--q4-exact", action="store_true", help="Require a route proof before each Q4 action.")
    parser.add_argument("--state-limit", type=int, help="Optional total state limit per Q4 observation snapshot.")
    parser.add_argument("--clock", choices=("last-bite", "stop"), default="stop",
                        help="Cutoff used to evaluate each game (default: strategy stop).")
    args = parser.parse_args()
    try:
        report = evaluate(args.question, args.seed, args.rounds, args.log_dir,
                          stop_at_streak=args.stop_at_streak, joint_q4=args.q4_joint, exact_q4=args.q4_exact,
                          state_limit=args.state_limit, clock=args.clock)
    except ValueError as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2))
    if not report["passes_10_in_a_row"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
