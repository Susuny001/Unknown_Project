#!/usr/bin/env python3
"""独立批量测试：对固定种子集逐局运行第四问，统计每局“单个取食平均值”的均值。

用法:
  python3 run_batch.py --question 4 --seed 400000 --rounds 1000 --out data/q4_400000_400999.json
"""
from __future__ import annotations

import argparse
import json
import os
import statistics
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

SRC = Path(__file__).resolve().parent / "src" / "solution"
sys.path.insert(0, str(SRC))


def one(args):
    question, seed = args
    import time as _t

    from flatbread_search import solve
    from flatbread_simulator import Simulator, generate

    t0 = _t.time()
    scenario = generate(question, seed)
    sim = Simulator(scenario)
    solve(sim.robot, question)
    r = sim.result()
    return {
        "seed": seed,
        "eaten": r["eaten"],
        "total": r["total"],
        "complete": r["complete"],
        "seconds_per_flatbread": r["seconds_per_flatbread"],
        "collection_time_s": r["collection_time_s"],
        "strategy_stop_s": r["time_until_strategy_stops_s"],
        "passes": r["passes"],
        "wall_s": round(_t.time() - t0, 3),
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--question", type=int, default=4)
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--rounds", type=int, default=1000)
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2)))
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--commit", default="")
    args = ap.parse_args()

    seeds = [(args.question, s) for s in range(args.seed, args.seed + args.rounds)]
    t0 = time.time()
    rows = []
    with ProcessPoolExecutor(max_workers=args.workers) as ex:
        for i, r in enumerate(ex.map(one, seeds, chunksize=4), 1):
            rows.append(r)
            if i % 100 == 0:
                print(f"progress {i}/{len(seeds)}", flush=True)
    wall = time.time() - t0
    rows.sort(key=lambda r: r["seed"])

    ts = [r["seconds_per_flatbread"] for r in rows if r["seconds_per_flatbread"] is not None]
    complete = sum(1 for r in rows if r["complete"])
    passes = [r["passes"] for r in rows]
    streak = longest = 0
    for p in passes:
        streak = streak + 1 if p else 0
        longest = max(longest, streak)

    summary = {
        "question": args.question,
        "start_seed": args.seed,
        "rounds": len(rows),
        "commit": args.commit,
        "finished_at": time.strftime("%Y-%m-%d %H:%M:%S %z"),
        "wall_seconds": round(wall, 1),
        "mean_seconds_per_flatbread": round(statistics.fmean(ts), 4),
        "median_seconds_per_flatbread": round(statistics.median(ts), 4),
        "stdev_seconds_per_flatbread": round(statistics.pstdev(ts), 4),
        "min_seconds_per_flatbread": round(min(ts), 4),
        "max_seconds_per_flatbread": round(max(ts), 4),
        "complete_games": complete,
        "complete_rate": round(complete / len(rows), 4),
        "passes_under_threshold": sum(passes),
        "pass_rate": round(sum(passes) / len(rows), 4),
        "longest_pass_streak": longest,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(
        json.dumps({"summary": summary, "cases": rows}, ensure_ascii=False, indent=1) + "\n",
        encoding="utf-8",
    )
    # CSV 便于直接比对
    csv_path = args.out.with_suffix(".csv")
    with csv_path.open("w", encoding="utf-8") as f:
        f.write("seed,eaten,total,complete,seconds_per_flatbread,collection_time_s,strategy_stop_s,passes,wall_s\n")
        for r in rows:
            f.write(
                f"{r['seed']},{r['eaten']},{r['total']},{int(r['complete'])},"
                f"{r['seconds_per_flatbread']:.6f},{r['collection_time_s']:.6f},"
                f"{r['strategy_stop_s']:.6f},{int(r['passes'])},{r['wall_s']}\n"
            )
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
