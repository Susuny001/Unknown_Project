"""Offline lower bounds for Q3 with full exclusion of unheard channels.

This diagnostic uses completed replay positions. Never import it in a policy.
"""
from __future__ import annotations

import argparse
import json
from fractions import Fraction
from pathlib import Path

from flatbread_q3_bound import minimum_travel_floor_mm
from flatbread_simulator import ARENA_RADIUS, CHANNELS, IDENTIFY_RADIUS, MAX_FLATBREADS, MIN_RECEPTION, SPEED


def check_boundary_costs() -> None:
    """Rational upper bounds on the half angles cut from the boundary."""
    radio = Fraction(59, 100)
    optical = Fraction(11112, 1000000)
    for angle, radius in ((radio, MIN_RECEPTION), (optical, IDENTIFY_RADIUS)):
        if not 0 < angle < 1 or angle - angle**3 / 6 <= Fraction(radius) / Fraction(ARENA_RADIUS):
            raise ArithmeticError("recheck the arc bounds for this geometry")
    # sin(x) >= x - x^3/6 on [0,1]. Each disk cuts at most 2*angle.
    # In 30 s, fewer than six listens cannot cover the entire boundary.
    pi_lower = Fraction(314, 100)
    if any(n * radio + ((30 - 5*n) // 3) * optical >= pi_lower for n in range(6)):
        raise ArithmeticError("mixed observation lower bound inconclusive")
    if 282 * optical >= pi_lower:
        raise ArithmeticError("optical-only lower bound inconclusive")


def exclusion_bound(points: tuple[tuple[float, float], ...]) -> dict:
    check_boundary_costs()
    n = len(points)
    if not 1 <= n <= MAX_FLATBREADS:
        raise ValueError("invalid number of flatbreads")
    length = minimum_travel_floor_mm(points)
    travel = Fraction(length, 1000) / Fraction(SPEED)
    service = 5 * n
    m = len(CHANNELS) - n
    if n == MAX_FLATBREADS:
        return dict(count=n, travel_mm=length, lower_s=str(travel + service), basis="count_limit")
    # With fewer than 31*m integer seconds for missing channels and
    # switches, each must use exactly six listens and one channel block.
    # Each disjoint block visits both antipodal reception disks.
    runs_length = 2 * m * (Fraction(ARENA_RADIUS) - Fraction(MIN_RECEPTION))
    branches = {
        "optical_only_channel": travel + service + 283 * 3 + 30 * (m - 1),
        "extra_service_or_switch": travel + service + 31 * m,
        "one_block_per_channel": max(travel, runs_length / Fraction(SPEED)) + service + 31 * m - 1,
    }
    lower = min(branches.values())
    return dict(count=n, travel_mm=length, missing=m, lower_s=str(lower),
                branches_s={k: str(v) for k, v in branches.items()},
                excess_over_200_s=str(lower - n * 200), exceeds_200=lower > n * 200)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("replays", type=Path, nargs="+")
    for replay in parser.parse_args().replays:
        scene = json.loads(replay.read_text(encoding="utf-8"))["scenario"]
        if scene["question"] != 3:
            parser.error("expected a Q3 replay")
        points = tuple(tuple(bread["position"]) for bread in scene["flatbreads"])
        print(json.dumps(dict(seed=scene["seed"], **exclusion_bound(points))))


if __name__ == "__main__":
    main()
