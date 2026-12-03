"""Replay selected development forks and their guards using full simulator precision."""

from __future__ import annotations

import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))

from cross_region import Crossing, Step
from flatbread_search import Search
from flatbread_simulator import Simulator, generate


def round_seed(campaign, ordinal):
    mother, _ = divmod(ordinal, campaign["rounds_per_mother"])
    if not 0 <= mother < campaign["mothers"] or mother % 5 == 4:
        raise ValueError(f"ordinal {ordinal} is outside the development partition")
    formula = campaign["seed_formula"]
    mixed = (ordinal * formula["multiplier"] + formula["increment"]) & formula["mask"]
    return formula["round_prefix"] | mixed


class ReplaySearch(Search):
    def __init__(self, simulation, action, guarded):
        super().__init__(simulation.robot, 4)
        self.log = simulation._actions
        self.action = action
        self.guarded = guarded
        self.fork = None
        self.decisions = []
        self.bearing = None

    def arrange_surveys(self, position, route, required, extras, found):
        targets = list(route)
        super().arrange_surveys(position, route, required, extras, found)
        if self.fork is not None or not route:
            return
        channel, point = route[0]
        action = len(self.log) + 1
        # The guard cases use the first long move out of an already-entered region.
        eligible = bool(targets and required and math.hypot(*position) >= 500
                        and math.dist(position, point) >= 800)
        if (self.action is None and not eligible) or (self.action is not None and action != self.action):
            return
        if not targets or not required:
            raise ValueError(f"action {action} has no pending pickup or coverage constraint")
        old = Step("sweep" if channel is None else "collect", point, channel)
        model = Crossing(self, position, targets, required, found)
        available = tuple(point for point in extras if point not in self.scouted)
        original, proposed, alternatives = model.compare(old, available)
        chosen, reason = model.departure(original, proposed) if self.guarded else (proposed, "unrestricted")
        entry = {
            "action": action,
            "elapsed_s": self.robot.elapsed_seconds(),
            "position_m": position,
            "beacon_channel": self.robot.channel(),
            "eaten": sorted(self.eaten),
            "unknown_channels": sorted(self.unknown),
            "required": required,
            "scouted": sorted(self.scouted),
            "unseen_sample_mass": model.remaining,
            "pending": {
                ch: {"estimate_m": task.pickup.point, "center_m": task.center, "radius_m": task.radius,
                     "positive": task.track.positive.copy(), "negative": task.track.negative.copy(),
                     "existing_station_m": task.bearing}
                for ch, task in model.pending.items()
            },
            "original": asdict(original),
            "proposed": asdict(proposed),
            "chosen": asdict(chosen),
            "reason": reason,
            "alternatives": [{"first": asdict(plan.steps[0]), "score_s": plan.score_s,
                              "extra_walk_s": plan.extra_walk_s,
                              "expected_s": plan.expected_s,
                              "known_done_s": plan.known_done_s,
                              "first_unseen_fraction": plan.first_unseen_fraction,
                              "first_bearing_channels": plan.first_bearing_channels}
                             for plan in alternatives],
        }
        self.decisions.append(entry)
        first = chosen.steps[0]
        if first == old:
            return
        self.fork = entry
        if first.kind == "bearing":
            self.bearing = first
        route[:] = [(first.channel, first.point)]

    def collect(self, channel):
        if self.bearing is None:
            super().collect(channel)
            return
        self.robot.move(self.bearing.point)
        self.observe(channel)
        self.bearing = None


def serial(value):
    return json.dumps(value, ensure_ascii=False, separators=(",", ":"))


def replay(scenario, *, candidate=False, action=None, guarded=True):
    simulation = Simulator(scenario, log=True)
    search = ReplaySearch(simulation, action, guarded) if candidate else Search(simulation.robot, 4)
    search.run()
    result = simulation.result()
    result["seed"] = scenario.seed
    audit = {"fork": search.fork, "decisions": search.decisions} if candidate else None
    return {"scenario": asdict(scenario), "result": result}, audit


def compare(campaign, ordinal, action, output, baseline_dir=None, *, guarded=True):
    seed = round_seed(campaign, ordinal)
    scenario = generate(4, seed)
    if baseline_dir is None:
        original, _ = replay(scenario)
    else:
        original = json.loads((baseline_dir / f"{ordinal}.json").read_text(encoding="utf-8"))
        if serial(original["scenario"]) != serial(asdict(scenario)):
            raise ValueError(f"cached case {ordinal} does not match the frozen scenario")
        original = {key: original[key] for key in ("scenario", "result")}
    candidate, audit = replay(scenario, candidate=True, action=action, guarded=guarded)
    fork = audit["fork"]
    if action is not None and not audit["decisions"]:
        raise ValueError(f"action {action} is not a decision boundary in case {ordinal}")
    before, after = (game["result"] for game in (original, candidate))
    same = 0
    for first, second in zip(before["actions"], after["actions"]):
        if serial(first) != serial(second):
            break
        same += 1
    if fork:
        if same < fork["action"] - 1 or not any(row["action"] == "eat" and row["result"]
                                               for row in before["actions"][fork["action"] - 1:]):
            raise ValueError(f"the comparison for {ordinal} does not branch before the last bite")
        fork["same_prefix_actions"] = same
    elif serial(before["actions"]) != serial(after["actions"]):
        raise ValueError(f"actions changed in {ordinal} without a decision")
    directory = output / str(ordinal)
    directory.mkdir(parents=True, exist_ok=True)
    for name, data in (("original", original), ("candidate", candidate), ("decisions", audit)):
        (directory / f"{name}.json").write_text(serial(data) + "\n", encoding="utf-8")
    shared_fields = ("total", "eaten", "collection_time_s", "seconds_per_flatbread", "passes", "action_seconds")
    return {
        "ordinal": ordinal, "seed": str(seed), "fork_action": fork["action"] if fork else None,
        "same_prefix_actions": same,
        "reviews": [{"action": row["action"], "reason": row["reason"]} for row in audit["decisions"]],
        "original": {key: before[key] for key in shared_fields},
        "candidate": {key: after[key] for key in shared_fields},
        "delta_collection_s": after["collection_time_s"] - before["collection_time_s"],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--case", action="append", metavar="ORDINAL[:ACTION]",
                        help="Use a fixed, one-based action, or the first eligible crossing when omitted.")
    parser.add_argument("--baseline-dir", type=Path, help="Reuse full baseline replays from development inspection.")
    parser.add_argument("--unrestricted", action="store_true", help="Reproduce the forecast-only experiment.")
    args = parser.parse_args()
    campaign = json.loads((HERE.parent / "q4-pressure-v1/campaign.json").read_text(encoding="utf-8"))
    if args.case:
        cases = []
        for item in args.case:
            ordinal, separator, number = item.partition(":")
            cases.append({"ordinal": int(ordinal), "action": int(number) if separator else None})
    else:
        cases = json.loads((HERE / "selection.json").read_text(encoding="utf-8"))["paired_cases"]
    args.output.mkdir(parents=True, exist_ok=True)
    rows = [compare(campaign, case["ordinal"], case["action"], args.output, args.baseline_dir,
                    guarded=not args.unrestricted) for case in cases]
    (args.output / "summary.json").write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
    for row in rows:
        print(row["ordinal"], row["seed"], row["fork_action"],
              round(row["original"]["seconds_per_flatbread"], 3),
              round(row["candidate"]["seconds_per_flatbread"], 3),
              round(row["delta_collection_s"], 3), row["candidate"]["passes"])


if __name__ == "__main__":
    main()
