"""Review movement against simulator truth after a game has finished."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

from flatbread_simulator import CHANNELS, IDENTIFY_RADIUS, Point


def segment_gap(target: Point, start: Point, end: Point) -> float:
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_squared = dx * dx + dy * dy
    if not length_squared:
        return math.dist(target, start)
    projection = ((target[0] - start[0]) * dx + (target[1] - start[1]) * dy) / length_squared
    t = min(1.0, max(0.0, projection))
    return math.dist(target, (start[0] + t * dx, start[1] + t * dy))


def survey_stops(actions: list[dict], cutoff: float | None) -> list[dict]:
    """Group unknown-channel attempts at one station and track first detections."""
    reports = []
    heard: set[int] = set()
    eaten: set[int] = set()
    previous_attempts: dict[Point, set[int]] = {}
    stop_start = 0
    for index in range(1, len(actions) + 1):
        if index < len(actions):
            action = actions[index]
            crossed_cutoff = cutoff is not None and actions[index - 1]["elapsed_s"] <= cutoff < action["elapsed_s"]
            if action["action"] != "move" and not crossed_cutoff:
                continue
        stop = actions[stop_start:index]
        first = stop[0]
        position = tuple(first["position_m"])
        unknown = set(CHANNELS) - heard
        attempts = set()
        discoveries = []
        known_on_arrival = sorted(heard - eaten)
        for offset, action in enumerate(stop, stop_start):
            if action["action"] == "eat" and action["result"]:
                eaten.add(action["channel"])
            if action["action"] != "listen" or action["channel"] not in unknown:
                continue
            channel = action["channel"]
            attempts.add(channel)
            if action["result"] != "absent" and channel not in heard:
                heard.add(channel)
                discoveries.append({"channel": channel, "action_index": offset, "elapsed_s": action["elapsed_s"]})
        if attempts:
            past = previous_attempts.setdefault(position, set())
            reports.append({
                "action_index": stop_start,
                "last_action_index": index - 1,
                "position_m": position,
                "arrival_s": first["elapsed_s"] if first["action"] == "move" else first["elapsed_s"] - first["duration_s"],
                "incoming_move_m": first.get("distance_m", 0.0),
                "after_last_bite": cutoff is not None and first["elapsed_s"] > cutoff,
                "known_on_arrival": known_on_arrival,
                "unknown_channels_checked": sorted(attempts),
                "all_unknown_channels_checked": attempts == unknown,
                "rechecked_channels_at_same_position": sorted(attempts & past),
                "new_detections": discoveries,
            })
            past.update(attempts)
        stop_start = index
    return reports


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
    ranked_moves = sorted(moves, key=lambda move: move["distance_m"], reverse=True)
    last_bite = max(eaten_at.values(), default=None)
    timed_moves = [move for move in ranked_moves if last_bite is not None and move["end_time_s"] <= last_bite]
    after_bite_totals = {}
    for action in actions:
        if last_bite is not None and action["elapsed_s"] > last_bite:
            action_type = action["action"]
            after_bite_totals[action_type] = after_bite_totals.get(action_type, 0.0) + action["duration_s"]
    return {
        "question": scenario["question"], "seed": scenario["seed"],
        "seconds_per_flatbread": result["seconds_per_flatbread"],
        "eaten": result["eaten"], "total": result["total"],
        "action_seconds": result["action_seconds"],
        "channels": [{"channel": channel, "first_heard_s": heard_at.get(channel),
                      "eaten_s": eaten_at.get(channel)} for channel in order],
        "near_passes_without_contact_try": passes,
        "longest_moves": ranked_moves[:10],
        "longest_moves_through_last_bite": timed_moves[:10],
        "action_seconds_after_last_bite": after_bite_totals,
        "survey_stops": survey_stops(actions, last_bite),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("replays", nargs="+", type=Path, help="JSON files containing scenario and result.actions.")
    args = parser.parse_args()
    reports = [audit(json.loads(path.read_text(encoding="utf-8"))) for path in args.replays]
    print(json.dumps(reports, indent=2))


if __name__ == "__main__":
    main()
