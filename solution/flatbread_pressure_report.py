"""Aggregate only the completed batches of the frozen pressure campaign."""

from __future__ import annotations

import argparse
from collections import Counter
import gzip
import json
from pathlib import Path


def report(root: Path, group: str) -> dict:
    campaign = json.loads((root / "manifest" / "campaign.json").read_text())
    version = campaign["frozen_baseline"]
    batches = sorted((root / "results" / version / group).glob("[0-9][0-9][0-9][0-9][0-9]/summary.json"))
    totals: Counter = Counter()
    kinds: Counter = Counter()
    intervals: Counter = Counter()
    examples: dict[str, list[dict]] = {}
    best = candidate = 0
    best_mother = candidate_mother = 0
    previous = None
    previous_mother = None
    previous_round = None
    current_start = None
    longest_start = None
    longest_end = None
    mothers = 0
    by_partial_mother: Counter = Counter()
    for summary_path in batches:
        summary = json.loads(summary_path.read_text())
        if summary["version"] != version or summary["group"] != group:
            raise ValueError(f"incorrect batch identity at {summary_path}")
        totals.update({key: summary.get(key, 0) for key in
                       ("attempted", "evaluated", "full", "passed", "missed", "timeout", "errors", "abnormal")})
        kinds.update(summary["category_cases"])
        intervals.update(summary["observed_interval_s"])
        rows = 0
        with gzip.open(summary_path.with_name("games.jsonl.gz"), "rt", encoding="utf-8") as source:
            for line in source:
                row = json.loads(line)
                rows += 1
                index, mother, ordinal = row["i"], row["mother"], row["round"]
                if previous is not None and index <= previous:
                    raise ValueError(f"duplicate or unordered result at index {index}")
                by_partial_mother[mother] += 1
                if by_partial_mother[mother] == campaign["rounds_per_mother"]:
                    mothers += 1
                    del by_partial_mother[mother]
                if row["pass_case"]:
                    if previous is None or index != previous + 1 or not candidate:
                        candidate = 0
                        current_start = index
                    candidate += 1
                    if candidate > best:
                        best, longest_start, longest_end = candidate, current_start, index
                    if mother != previous_mother or ordinal != previous_round + 1:
                        candidate_mother = 0
                    candidate_mother += 1
                    best_mother = max(best_mother, candidate_mother)
                else:
                    candidate = candidate_mother = 0
                previous, previous_mother, previous_round = index, mother, ordinal
                if group == "development" and not row["pass_case"]:
                    for kind, (_, _, strongest, interval) in row["diag"].items():
                        samples = examples.setdefault(kind, [])
                        item = {"seed": row["seed"], "index": index, "t": row["t"],
                                "span_s": strongest, "actions": interval, "batch": summary["batch"]}
                        if len(samples) < 4 or strongest > samples[-1]["span_s"]:
                            samples.append(item)
                            samples.sort(key=lambda sample: (-sample["span_s"], sample["index"]))
                            del samples[4:]
        if rows != summary["attempted"]:
            raise ValueError(f"incomplete batch result at {summary_path}")
    attempted = totals["attempted"]
    evaluated = totals["evaluated"]
    return {"campaign": campaign["campaign"], "group": group, "version": version,
            "batches_finished": len(batches), "mothers_with_all_rounds_recorded": mothers,
            "attempted": attempted, "evaluated": evaluated, "errors": totals["errors"],
            "full": totals["full"], "passed": totals["passed"], "missed": totals["missed"], "timeout": totals["timeout"],
            "abnormal": totals["abnormal"], "abnormal_rate": totals["abnormal"] / attempted if attempted else None,
            "pass_rate": totals["passed"] / evaluated if evaluated else None,
            "full_rate": totals["full"] / evaluated if evaluated else None,
            "longest_adjacent_manifest_streak": best, "longest_adjacent_manifest_indices": [longest_start, longest_end],
            "longest_within_mother": best_mother,
            "categories": [{"type": kind, "cases": count, "observed_span_s": round(intervals[kind], 3),
                            "example_candidates": examples.get(kind, [])}
                           for kind, count in kinds.most_common()]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True, type=Path)
    parser.add_argument("--group", choices=("development", "validation"), default="development")
    args = parser.parse_args()
    print(json.dumps(report(args.root, args.group), indent=2))


if __name__ == "__main__":
    main()
