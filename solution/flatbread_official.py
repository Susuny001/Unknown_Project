"""离线官方评测（固定种子 1–15000；Python 3.10+）。"""
import argparse
import json
import math
import os

from flatbread_search import solve
from flatbread_simulator import MAX_FLATBREADS, Simulator, generate

FIRST_SEED = 1
LAST_SEED = 15000


def run_chunk(job):
    question, start, end = job
    scores = []
    count16 = failures = 0
    for seed in range(start, end):
        try:
            simulator = Simulator(generate(question, seed))
            solve(simulator.robot, question)
            result = simulator.result()
            total = result["total"]
            time = result["time_until_strategy_stops_s"]
            if total == MAX_FLATBREADS:
                count16 += 1
            if not result["complete"] or not (0 <= time < math.inf) or total <= 0:
                failures += 1
            elif total != MAX_FLATBREADS:
                scores.append(time / total)
        except Exception:
            failures += 1
    return question, end - start, count16, failures, len(scores), math.fsum(scores)


def aggregate(rows, expected):
    report = {}
    for question in (3, 4):
        data = [row for row in rows if row[0] == question]
        done, count16, failures, eligible = (sum(row[i] for row in data) for i in range(1, 5))
        valid = done == expected and failures == 0 and eligible > 0 and eligible + count16 == done
        report[f"Q{question}"] = {
            "valid": valid, "rounds": done, "max_rounds": count16, "non_max_rounds": eligible,
            "failures": failures,
            "seconds_per_flatbread": format(math.fsum(row[5] for row in data) / eligible, ".2f") if valid else None,
        }
    return report


def main():
    from concurrent.futures import ProcessPoolExecutor
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs", type=int, default=min(8, os.cpu_count() or 1), help="并行工作进程数量")
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("--jobs must be positive")
    stop = LAST_SEED + 1
    chunks = [(q, start, min(start + 128, stop)) for q in (3, 4) for start in range(FIRST_SEED, stop, 128)]
    if args.jobs == 1:
        rows = list(map(run_chunk, chunks))
    else:
        with ProcessPoolExecutor(max_workers=args.jobs) as pool:
            rows = list(pool.map(run_chunk, chunks))
    report = aggregate(rows, LAST_SEED - FIRST_SEED + 1)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if all(row["valid"] for row in report.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
