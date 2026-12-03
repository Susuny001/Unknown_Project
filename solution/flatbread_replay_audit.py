"""Review movement against simulator truth after a game has finished."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

from flatbread_simulator import IDENTIFY_RADIUS, Point


def segment_gap(target: Point, start: Point, end: Point) -> float:
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_squared = dx * dx + dy * dy
    if not length_squared:
        return math.dist(target, start)
    projection = ((target[0] - start[0]) * dx + (target[1] - start[1]) * dy) / length_squared
    t = min(1.0, max(0.0, projection))
    return math.dist(target, (start[0] + t * dx, start[1] + t * dy))


def audit(game: dict) -> dict:
    scenario, result = game["scenario"], game["result"]
    breads = {bread["channel"]: tuple(bread["position"]) for bread in scenario["flatbreads"]}
    actions = result["actions"]
    heard = set()
    eaten = set()
    position = (0., 0.)
    passes = []
    moves = []
    heard_at = {}
    eaten_at = {}

    for index, action in enumerate(actions):
        action_type = action["action"]
        elapsed = action["elapsed_s"]
        if action_type == "listen" and action["result"] != "absent":
            channel = action["channel"]
            heard_at.setdefault(channel, elapsed)
            heard.add(channel)
        elif action_type == "eat" and action["result"]:
            channel = action["channel"]
            eaten.add(channel)
            eaten_at[channel] = elapsed
        elif action_type == "move":
            start, end = position, tuple(action["position_m"])
            position = end
            moves.append({
                "action_index": index, "start_m": start, "end_m": end,
                "distance_m": action["distance_m"], "end_time_s": elapsed,
                "remaining_channels": sorted(breads.keys() - eaten),
                "heard_uneaten_channels": sorted(heard - eaten),
            })
            checked_here = set()
            for following in actions[index + 1:]:
                if following["action"] == "move":
                    break
                if following["action"] in ("identify", "eat"):
                    checked_here.add(following["channel"])
            for channel in breads.keys() - eaten - checked_here:
                gap = segment_gap(breads[channel], start, end)
                if gap <= IDENTIFY_RADIUS:
                    passes.append({
                        "action_index": index, "channel": channel, "min_distance_m": gap,
                        "heard_before_move": channel in heard, "move_end_time_s": elapsed,
                    })

    order = sorted(breads, key=lambda channel: eaten_at.get(channel, math.inf))
    return {
        "question": scenario["question"], "seed": scenario["seed"],
        "seconds_per_flatbread": result["seconds_per_flatbread"],
        "eaten": result["eaten"], "total": result["total"],
        "action_seconds": result["action_seconds"],
        "channels": [{"channel": channel, "first_heard_s": heard_at.get(channel),
                      "eaten_s": eaten_at.get(channel)} for channel in order],
        "near_passes_without_contact_try": passes,
        "longest_moves": sorted(moves, key=lambda move: move["distance_m"], reverse=True)[:10],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("replays", nargs="+", type=Path, help="JSON files containing scenario and result.actions.")
    args = parser.parse_args()
    reports = [audit(json.loads(path.read_text(encoding="utf-8"))) for path in args.replays]
    print(json.dumps(reports, indent=2))


if __name__ == "__main__":
    main()
