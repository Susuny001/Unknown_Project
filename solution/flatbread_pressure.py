"""Run the frozen question 4 pressure campaign in resumable batches."""

from __future__ import annotations

import argparse
import base64
import csv
from collections import Counter
from dataclasses import asdict
import fcntl
import gzip
import hashlib
from itertools import groupby
import json
import math
import multiprocessing
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
from time import perf_counter

BLOCK_MOTHERS = 16
DISTANCE_UNIT = 10
CLOCK_UNIT = 10
MOVE = struct.Struct("<hhH")
ANGLE = struct.Struct("<H")
ROOT: Path
CAMPAIGN: dict


def write_json(path, record):
    path.write_text(json.dumps(record, ensure_ascii=False, separators=(",", ":")) + "\n", encoding="utf-8")


def batches(root, group, version):
    with gzip.open(root / "manifest" / "mapping.csv.gz", "rt", newline="") as stream:
        rows = csv.DictReader(stream)
        partition = lambda row: int(row["mother_index"]) // BLOCK_MOTHERS
        for index, members in groupby(rows, key=partition):
            target = root / "results" / version / group / f"{index:05d}"
            if target.is_dir():
                continue
            selected = [(int(r["index"]), int(r["mother_seed"]), int(r["round"]), int(r["round_seed"]))
                        for r in members if r["group"] == group]
            if selected:
                yield target, selected


def trace_actions(actions):
    """Encode every action, including confirmations, with compact quantized coordinates."""
    data = bytearray()
    for action in actions:
        kind = action["action"]
        channel = action.get("channel", 0)
        if kind == "move":
            x, y = action["position_m"]
            data.append(0)
            data.extend(MOVE.pack(round(x * DISTANCE_UNIT), round(y * DISTANCE_UNIT),
                                  round(action["duration_s"] * CLOCK_UNIT)))
        elif kind == "switch":
            data.append(0x20 | channel)
        elif kind == "listen":
            result = action["result"]
            if result == "bearing":
                data.append(0x60 | channel)
                data.extend(ANGLE.pack(round(action["bearing_deg"] * 100) % 36000))
            else:
                data.append((0x80 if result == "strong" else 0x40) | channel)
        elif kind == "identify":
            data.append((0xC0 if action["result"] is not None else 0xA0) | channel)
        elif action["result"]:
            data.append(0xE0 | channel)
        else:
            data.extend((1, channel))
    return base64.b64encode(data).decode("ascii")


def localize_from_two(first, second):
    """Flag a small feasible intersection based only on recorded bearings."""
    first_site, first_angle = first
    second_site, second_angle = second
    if math.dist(first_site, second_site) < 40:
        return False
    separation = abs(math.remainder(first_angle - second_angle, 180))
    if separation < 4:
        return False
    points = []
    for a in (first_angle - 1, first_angle + 1):
        for b in (second_angle - 1, second_angle + 1):
            angle_a, angle_b = math.radians(a), math.radians(b)
            dx, dy = second_site[0] - first_site[0], second_site[1] - first_site[1]
            ux, uy = math.cos(angle_a), math.sin(angle_a)
            vx, vy = math.cos(angle_b), math.sin(angle_b)
            cross = ux * vy - uy * vx
            along = (dx * vy - dy * vx) / cross
            across = (dx * uy - dy * ux) / cross
            if not (0 <= along <= 1500 and 0 <= across <= 1500):
                return False
            points.append((first_site[0] + along * ux, first_site[1] + along * uy))
    return max(math.dist(a, b) for a in points for b in points) <= 40


def diagnose(actions, cutoff):
    """Report patterns from the pre-collection action stream without using hidden truth."""
    heard = set()
    located = {}
    bearings = {}
    metrics = {}
    position = (0., 0.)
    previous_move = None
    missed_optics = []
    scan_run = []
    scan = None
    largest_sample = {}

    def event(kind, entries, seconds, channel=None):
        if not entries:
            return
        count, total, maximum = metrics.get(kind, (0, 0., 0.))
        metrics[kind] = (count + 1, total + seconds, max(maximum, seconds))
        if seconds >= maximum:
            largest_sample[kind] = [entries[0], entries[-1], round(seconds, 3), channel]

    def close_optical():
        if len(missed_optics) >= 4:
            first, last = missed_optics[0][0], missed_optics[-1][0]
            before = max(0, first - 1)
            start = actions[before]["elapsed_s"] - actions[before]["duration_s"]
            event("optical_miss_chain", [first, last],
                  actions[last]["elapsed_s"] - start, missed_optics[0][1])
        missed_optics.clear()

    def close_scan():
        nonlocal scan
        if scan and len(scan["unknown"]) >= 5:
            if scan["found"]:
                if len(scan_run) >= 3:
                    event("empty_sweep_chain", [scan_run[0][0], scan_run[-1][1]], scan_run[-1][3] - scan_run[0][2])
                scan_run.clear()
            else:
                scan_run.append((scan["start_index"], scan["stop_index"], scan["start_s"], scan["stop_s"]))
        scan = None

    for index, action in enumerate(actions):
        now = action["elapsed_s"]
        if now > cutoff:
            break
        kind, channel = action["action"], action.get("channel")
        if kind == "move":
            close_scan()
            next_position = action["position_m"]
            direction = next_position[0] - position[0], next_position[1] - position[1]
            if previous_move:
                old_index, old_position, old_direction, old_seconds = previous_move
                old_length, length = math.hypot(*old_direction), math.hypot(*direction)
                dot = old_direction[0] * direction[0] + old_direction[1] * direction[1]
                if min(old_length, length) >= 12 and dot <= -.45 * old_length * length:
                    if max(old_length, length) <= 130 or math.dist(old_position, next_position) < .55 * max(old_length, length):
                        event("local_reverse_move", [old_index, index], min(old_seconds, action["duration_s"]))
            previous_move = (index, position, direction, action["duration_s"])
            position = next_position
            scan = {"start_index": index, "start_s": now - action["duration_s"]}
            scan.update(unknown=set(), found=False, stop_index=index, stop_s=now)
            continue
        if kind == "listen":
            close_optical()
            if scan is None:
                scan = {"start_index": index, "start_s": now - action["duration_s"], "unknown": set(),
                        "found": False, "stop_index": index, "stop_s": now}
            if channel not in heard:
                scan["unknown"].add(channel)
                scan["stop_index"], scan["stop_s"] = index, now
            if action["result"] != "absent":
                scan["found"] = scan["found"] or channel not in heard
                heard.add(channel)
                previous_move = None
                if action["result"] == "strong":
                    located.setdefault(channel, (index, now))
                elif channel not in located:
                    observation = position, action["bearing_deg"]
                    seen = bearings.setdefault(channel, [])
                    if any(localize_from_two(earlier, observation) for earlier in seen[-4:]):
                        located[channel] = index, now
                    seen.append(observation)
            continue
        if kind == "identify":
            if action["result"] is None:
                if missed_optics and missed_optics[-1][1] != channel:
                    close_optical()
                missed_optics.append((index, channel))
            else:
                close_optical()
                located.setdefault(channel, (index, now))
                previous_move = None
        elif kind == "eat" and action["result"]:
            close_optical()
            previous_move = None
            if channel in located:
                first_index, first_time = located[channel]
                if now - first_time >= 180:
                    event("located_wait", [first_index, index], now - first_time, channel)

    close_scan()
    close_optical()
    if len(scan_run) >= 3:
        event("empty_sweep_chain", [scan_run[0][0], scan_run[-1][1]], scan_run[-1][3] - scan_run[0][2])
    return {kind: [count, round(seconds, 3), round(maximum, 3), largest_sample[kind]]
            for kind, (count, seconds, maximum) in metrics.items()}


def run_batch(task):
    from flatbread_search import solve
    from flatbread_simulator import Simulator, generate

    target, cases = task
    temporary = target.with_name(f".{target.name}.{os.getpid()}.partial")
    if temporary.exists():
        shutil.rmtree(temporary)
    temporary.mkdir(parents=True)
    count = Counter()
    categories = Counter()
    observed_seconds = Counter()
    started = perf_counter()
    with gzip.open(temporary / "games.jsonl.gz", "wt", encoding="utf-8", compresslevel=3) as stream:
        for ordinal, mother, round_number, seed in cases:
            item = {"i":ordinal, "mother":mother, "round":round_number, "seed":seed}
            scenario = generate(4, seed)
            simulator = Simulator(scenario, log=True)
            count["attempted"] += 1
            try:
                solve(simulator.robot, 4)
            except Exception as error:
                item["error"] = f"{type(error).__name__}: {error}"
                count["errors"] += 1
            else:
                count["evaluated"] += 1
            result = simulator.result()
            actions = result.pop("actions")
            cutoff = result["collection_time_s"] if result["complete"] else result["time_until_strategy_stops_s"]
            flags = diagnose(actions, cutoff)
            item.update(n=result["total"], e=result["eaten"], t=result["seconds_per_flatbread"],
                        bite_s=result["collection_time_s"], stop_s=result["time_until_strategy_stops_s"],
                        pass_case=result["passes"] and "error" not in item,
                        trace=trace_actions(actions), action_count=len(actions), diag=flags)
            if "error" not in item:
                count["full"] += int(result["complete"])
                count["passed"] += int(result["passes"])
                count["missed"] += int(not result["complete"])
                count["timeout"] += int(not result["passes"] and result["complete"])
            if flags:
                count["abnormal"] += 1
                for category, (_, seconds, _, _) in flags.items():
                    categories[category] += 1
                    observed_seconds[category] += seconds
            if ("error" in item or not result["complete"]
                    or any(metrics[2] >= 180 for name, metrics in flags.items() if name != "located_wait")):
                replay_dir = temporary / "replay"
                replay_dir.mkdir(exist_ok=True)
                with gzip.open(replay_dir / f"{seed}.json.gz", "wt", encoding="utf-8", compresslevel=3) as replay:
                    json.dump({"algorithm_commit": CAMPAIGN["frozen_baseline"], "scenario": asdict(scenario),
                               "result": {**result, "actions": actions}, "diagnostic": flags}, replay,
                              separators=(",", ":"))
            stream.write(json.dumps(item, separators=(",", ":")) + "\n")
    summary = {"version": CAMPAIGN["frozen_baseline"], "first_index": cases[0][0], "last_index": cases[-1][0],
               "group": target.parent.name, "batch": target.name, **dict(count),
               "category_cases": dict(categories), "observed_interval_s": dict(observed_seconds),
               "elapsed_wall_s": round(perf_counter() - started, 3)}
    write_json(temporary / "summary.json", summary)
    temporary.rename(target)
    return summary


def main():
    global ROOT, CAMPAIGN
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True, type=Path)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--group", choices=("development", "validation", "all"), default="all")
    args = parser.parse_args()
    ROOT = args.root.resolve()
    CAMPAIGN = json.loads((ROOT / "manifest" / "campaign.json").read_text())
    mapping = ROOT / "manifest" / "mapping.csv.gz"
    if hashlib.sha256(mapping.read_bytes()).hexdigest() != CAMPAIGN["mapping_sha256"]:
        parser.error("frozen seed mapping hash mismatch")
    checkout = ROOT / "baseline"
    version = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=checkout, text=True).strip()
    if version != CAMPAIGN["frozen_baseline"]:
        parser.error("frozen baseline checkout mismatch")
    if subprocess.check_output(["git", "status", "--porcelain"], cwd=checkout, text=True).strip():
        parser.error("frozen baseline checkout is dirty")
    sys.path.insert(0, str(checkout / "solution"))
    with (ROOT / "run.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        groups = ("development", "validation") if args.group == "all" else (args.group,)
        with multiprocessing.get_context("fork").Pool(args.workers) as pool:
            for group in groups:
                parent = ROOT / "results" / version / group
                parent.mkdir(parents=True, exist_ok=True)
                totals = Counter()
                for summary in pool.imap_unordered(run_batch, batches(ROOT, group, version), chunksize=1):
                    totals.update({name: summary.get(name, 0) for name in
                                   ("attempted", "evaluated", "passed", "full", "missed", "timeout", "errors", "abnormal")})
                    print(json.dumps({**summary, "this_process_group_totals": dict(totals)}), flush=True)


if __name__ == "__main__":
    main()
