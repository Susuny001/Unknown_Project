"""Paired development runs using the official scorer on disjoint seeds."""

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
from pathlib import Path
from statistics import stdev

from flatbread_official import LAST_SEED, aggregate, run_chunk


def summarize(rows, first, rounds, baseline=None):
    """Each row covers one seed, in question-major order."""
    def validate(batch):
        if len(batch) != 2 * rounds:
            raise ValueError("wrong number of rounds")
        for i, row in enumerate(batch):
            q, count, full, failed, eligible, value = row
            if (q != 3 + i // rounds or count != 1 or failed or full not in (0, 1)
                    or eligible != 1 - full or not math.isfinite(value) or value < 0
                    or (full and value != 0)):
                raise ValueError(f"invalid Q{q} result at seed {first + i % rounds}")

    validate(rows)
    report = aggregate(rows, rounds)
    if baseline is None:
        return report
    if baseline["first"] != first or baseline["rounds"] != rounds:
        raise ValueError("different seed range")
    before = baseline["rows"]
    validate(before)
    for q in (3, 4):
        diffs = []
        for row, old in zip(rows, before):
            if row[0] != q:
                continue
            if row[2] != old[2]:
                raise ValueError("mismatched 16-item cases")
            if row[4]:
                diffs.append(row[5] - old[5])
        if diffs:
            report[f"Q{q}"].update(
                delta=math.fsum(diffs) / len(diffs),
                paired_se=stdev(diffs) / math.sqrt(len(diffs)) if len(diffs) > 1 else None,
                faster=sum(d < 0 for d in diffs), slower=sum(d > 0 for d in diffs))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--first", required=True, type=int)
    parser.add_argument("--rounds", required=True, type=int)
    parser.add_argument("--jobs", default=4, type=int)
    parser.add_argument("--save", type=Path, help="write a new reference file")
    parser.add_argument("--against", type=Path, help="compare to a saved reference")
    args = parser.parse_args()
    if args.first <= LAST_SEED or min(args.rounds, args.jobs) < 1:
        parser.error("use first > 15000 and positive rounds and jobs")
    baseline = json.loads(args.against.read_text()) if args.against else None
    jobs = ((q, i, i + 1) for q in (3, 4)
            for i in range(args.first, args.first + args.rounds))
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        rows = list(pool.map(run_chunk, jobs, chunksize=16))
    report = summarize(rows, args.first, args.rounds, baseline)
    print(json.dumps(report, indent=2))
    if not all(r["valid"] for r in report.values()):
        return 1
    if args.save:
        with args.save.open("x") as f:
            json.dump(dict(first=args.first, rounds=args.rounds, rows=rows), f)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
