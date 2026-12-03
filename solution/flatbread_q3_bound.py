"""Audit question 3 using a lower bound that grants the robot all locations.

This offline diagnostic is separate from the blind strategy.
"""

from __future__ import annotations

import argparse
import json
from fractions import Fraction
from math import isqrt

import numpy as np

from flatbread_simulator import MAX_FLATBREADS, SPEED, TIME_LIMITS, Point, generate

MILLIMETRES_PER_METRE = 1000
IDENTIFY_AND_EAT_SECONDS = 5


def distance_floor_mm(a: Point, b: Point) -> int:
    """Round down the distance between the exact binary input coordinates."""
    squared = sum((Fraction(x) - Fraction(y)) ** 2 for x, y in zip(a, b))
    return isqrt(squared.numerator * MILLIMETRES_PER_METRE**2 // squared.denominator)


def minimum_travel_floor_mm(points: tuple[Point, ...]) -> int:
    """Minimize origin-to-target path length with a free endpoint (Held–Karp)."""
    total = len(points)
    if not 1 <= total <= MAX_FLATBREADS:
        raise ValueError(f"expected between 1 and {MAX_FLATBREADS} positions")

    distances = np.array([[distance_floor_mm(a, b) for b in points] for a in points], dtype=np.int64)
    costs = np.full((1 << total, total), np.iinfo(np.int64).max // 2, dtype=np.int64)
    bits = 1 << np.arange(total)
    costs[bits, np.arange(total)] = [distance_floor_mm((0., 0.), point) for point in points]

    masks_by_size = [[] for _ in range(total + 1)]
    for mask in range(1, 1 << total):
        masks_by_size[mask.bit_count()].append(mask)
    for same_size in masks_by_size[2:]:
        masks = np.array(same_size)
        for end, end_bit in enumerate(bits):
            visits_end = masks[(masks & end_bit) != 0]
            previous = visits_end ^ end_bit
            costs[visits_end, end] = np.min(costs[previous] + distances[:, end], axis=1)
    return int(costs[-1].min())


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, required=True, help="First evaluation seed.")
    parser.add_argument("--rounds", type=int, default=10)
    parser.add_argument("--historical-limit", action="store_true",
                        help="Use the original strict threshold of 150 seconds per flatbread.")
    args = parser.parse_args()
    if args.rounds < 1:
        parser.error("--rounds must be positive")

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
