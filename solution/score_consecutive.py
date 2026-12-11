"""Score one declared batch of ten benchmark JSON logs; never runs a solver."""
import argparse
import json
import math
from pathlib import Path

LIMITS = {3: (200,), 4: (500, 450, 400, 350)}
METRICS = ("seconds-per-item", "total-seconds")


def score(question, start, logs, metric):
    if question not in LIMITS or metric not in METRICS:
        raise ValueError("unknown question or metric")
    rows = [j["result"] for j in logs]
    if (len(rows) != 10 or
        any(type(r.get("seed")) is not int or r.get("question") != question for r in rows) or
        {r["seed"] for r in rows} != set(range(start, start + 10))):
        raise ValueError("expected exactly ten distinct consecutive seeds of the same question")
    cases = []
    for r in sorted(rows, key=lambda row: row["seed"]):
        total, eaten, stop = r.get("total"), r.get("eaten"), r.get("time_until_strategy_stops_s")
        if (type(total) is not int or total < 1 or type(eaten) is not int or not 0 <= eaten <= total
            or type(stop) not in (int, float) or not math.isfinite(stop) or stop < 0):
            raise ValueError("invalid counts or stop time in seed %s" % r["seed"])
        official = stop / total if metric == "seconds-per-item" else stop
        complete = r.get("complete") is True and eaten == total and "unfinished_route_proof" not in r
        cases.append(dict(seed=r["seed"], total=total, eaten=eaten, complete=complete,
                          stop_seconds=stop, seconds_per_item=stop/total, score=official))
    return dict(question=question, metric=metric, start_seed=start, cases=cases,
                thresholds={str(t): all(c["complete"] and c["score"] <= t for c in cases)
                            for t in LIMITS[question]})


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--question", type=int, required=True, choices=LIMITS)
    p.add_argument("--start-seed", type=int, required=True)
    p.add_argument("--metric", required=True, choices=METRICS)
    p.add_argument("logs", nargs=10, type=Path)
    a = p.parse_args()
    try:
        report = score(a.question, a.start_seed,
                       [json.loads(f.read_text(encoding="utf-8")) for f in a.logs], a.metric)
    except (OSError, ValueError, KeyError, TypeError) as e:
        p.error(str(e))
    print(json.dumps(report, indent=2, allow_nan=False))
    raise SystemExit(0 if report["thresholds"][str(LIMITS[a.question][-1])] else 1)
