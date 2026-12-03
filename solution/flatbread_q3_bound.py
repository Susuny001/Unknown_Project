"""Audit generated question 3 cases or either question's saved replays.

This offline diagnostic grants the robot all remaining locations.
"""

from __future__ import annotations

import argparse
import json
from fractions import Fraction
from math import isqrt
from pathlib import Path

import numpy as np

from flatbread_simulator import MAX_FLATBREADS, SPEED, TIME_LIMITS, Point, generate

MILLIMETRES_PER_METRE = 1000
IDENTIFY_AND_EAT_SECONDS = 5


def distance_floor_mm(a: Point, b: Point) -> int:
    """Round down the distance between the exact binary input coordinates."""
    squared = sum((Fraction(x) - Fraction(y)) ** 2 for x, y in zip(a, b))
    return isqrt(squared.numerator * MILLIMETRES_PER_METRE**2 // squared.denominator)


def travel_suffix_costs(points: tuple[Point, ...]) -> np.ndarray:
    """Find the shortest open path starting at each member of each subset."""
    total = len(points)
    if not 1 <= total <= MAX_FLATBREADS:
        raise ValueError(f"expected between 1 and {MAX_FLATBREADS} positions")

    distances = np.array([[distance_floor_mm(a, b) for b in points] for a in points], dtype=np.int64)
    costs = np.full((1 << total, total), np.iinfo(np.int64).max // 2, dtype=np.int64)
    bits = 1 << np.arange(total)
    costs[bits, np.arange(total)] = 0

    masks_by_size = [[] for _ in range(total + 1)]
    for mask in range(1, 1 << total):
        masks_by_size[mask.bit_count()].append(mask)
    for same_size in masks_by_size[2:]:
        masks = np.array(same_size)
        for first, first_bit in enumerate(bits):
            subsets = masks[(masks & first_bit) != 0]
            remaining = subsets ^ first_bit
            costs[subsets, first] = np.min(costs[remaining] + distances[first], axis=1)
    return costs


def minimum_remaining_floor_mm(position: Point, points: tuple[Point, ...],
                               mask: int, suffix_costs: np.ndarray) -> int:
    if not mask:
        return 0
    return min(distance_floor_mm(position, point) + int(suffix_costs[mask, index])
               for index, point in enumerate(points) if mask & (1 << index))


def minimum_travel_floor_mm(points: tuple[Point, ...]) -> int:
    """Minimize origin-to-target path length with a free endpoint (Held–Karp)."""
    return minimum_remaining_floor_mm((0., 0.), points, (1 << len(points)) - 1, travel_suffix_costs(points))


def replay_deadline(game: dict) -> dict:
    """Locate the first action that exhausts the replay's geometric time margin."""
    scenario, result = game["scenario"], game["result"]
    question = scenario["question"]
    if question not in TIME_LIMITS:
        raise ValueError("replay deadline diagnostic expects question 3 or 4")
    breads = scenario["flatbreads"]
    points = tuple(tuple(bread["position"]) for bread in breads)
    bits = {bread["channel"]: 1 << index for index, bread in enumerate(breads)}
    if len(bits) != len(points):
        raise ValueError("replay channels must be unique")
    remaining = (1 << len(points)) - 1
    suffix_costs = travel_suffix_costs(points)
    deadline = Fraction(TIME_LIMITS[question]) * len(points)
    identified = 0
    heard = 0

    def state(index, kind, position, elapsed, distance):
        travel = minimum_remaining_floor_mm(position, points, remaining, suffix_costs)
        count = remaining.bit_count()
        # Successful optical identifications already paid their three seconds.
        mandatory = 2 * count + 3 * (remaining & ~identified).bit_count()
        margin = deadline - Fraction(elapsed) - Fraction(travel, MILLIMETRES_PER_METRE) / Fraction(SPEED) - mandatory
        # Round up for display and use the exact fraction for the comparison.
        margin_ms = -((-margin.numerator * 1000) // margin.denominator)
        return {
            "action_index": index, "action": kind, "elapsed_s": elapsed,
            "position_m": position, "move_m": distance, "remaining_count": count,
            "known_uneaten": sorted(channel for channel, bit in bits.items() if bit & remaining & heard),
            "remaining_travel_lower_bound_mm": travel, "margin_upper_bound_ms": margin_ms,
            "cannot_pass": margin < 0,
        }

    initial = state(None, "start", (0., 0.), 0, 0)
    first_miss = initial if initial["cannot_pass"] else None
    before_first_miss = None
    previous = initial
    losses = []
    for index, action in enumerate(result["actions"]):
        if first_miss is not None:
            break
        kind = action["action"]
        bit = bits.get(action.get("channel"), 0)
        if kind == "listen" and action["result"] != "absent":
            heard |= bit
        elif kind == "identify" and action["result"] is not None:
            identified |= bit
        elif kind == "eat" and action["result"]:
            remaining &= ~bit
        current = state(index, kind, tuple(action["position_m"]), action["elapsed_s"], action.get("distance_m", 0))
        loss = previous["margin_upper_bound_ms"] - current["margin_upper_bound_ms"]
        losses.append({**current, "lost_margin_ms": loss})
        if current["cannot_pass"]:
            first_miss = current
            before_first_miss = previous
        previous = current
        if not remaining:
            break
    return {
        "seed": scenario["seed"], "deadline_s": float(deadline), "initial": initial,
        "first_miss": first_miss, "before_first_miss": before_first_miss,
        "largest_losses_before_first_miss": sorted(losses, key=lambda row: row["lost_margin_ms"], reverse=True)[:5],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--seed", type=int, help="First evaluation seed.")
    source.add_argument("--replay", nargs="+", type=Path, help="Replay JSON files to audit action by action.")
    parser.add_argument("--rounds", type=int, default=10)
    parser.add_argument("--historical-limit", action="store_true",
                        help="Use the original strict threshold of 150 seconds per flatbread.")
    args = parser.parse_args()
    if args.rounds < 1:
        parser.error("--rounds must be positive")
    if args.replay:
        if args.historical_limit:
            parser.error("--replay uses the current acceptance threshold")
        records = [replay_deadline(json.loads(path.read_text(encoding="utf-8"))) for path in args.replay]
        print(json.dumps(records, indent=2))
        return

    limit = 150 if args.historical_limit else TIME_LIMITS[3]
    records = []
    for seed in range(args.seed, args.seed + args.rounds):
        points = tuple(bread.position for bread in generate(3, seed).flatbreads)
        travel = minimum_travel_floor_mm(points)
        lower_bound = Fraction(travel, MILLIMETRES_PER_METRE * len(points)) / Fraction(SPEED)
        lower_bound += IDENTIFY_AND_EAT_SECONDS
        # Display a conservative decimal as well as the exact comparison value.
        microseconds = lower_bound.numerator * 10**6 // lower_bound.denominator
        records.append({
            "seed": seed, "total": len(points), "distance_lower_bound_mm": travel,
            "seconds_per_flatbread_lower_bound": microseconds / 10**6,
            "seconds_per_flatbread_lower_bound_exact": str(lower_bound),
            "threshold_seconds": limit,
            "threshold_inclusive": not args.historical_limit,
            "cannot_pass": lower_bound >= limit if args.historical_limit else lower_bound > limit,
        })
    print(json.dumps(records, indent=2))


if __name__ == "__main__":
    main()
