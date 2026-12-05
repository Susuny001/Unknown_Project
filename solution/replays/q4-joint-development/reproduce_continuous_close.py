"""Optimize the final receiver in the plane and replay the 64120 confirmation."""

from __future__ import annotations

import json
from argparse import ArgumentParser
from fractions import Fraction
from pathlib import Path
from zipfile import ZipFile

from flatbread_q4_certified import CertifiedDirectionalSearch
from flatbread_q4_continuous import plan_closing_sweep
from flatbread_q4_coverage import certifies_arena_exact
from flatbread_q4_exact import TIME_BITS, channel_orders, root_bounds
from flatbread_simulator import SPEED, Simulator, generate
from reproduce_confirmation import restore_observations


def main() -> None:
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--box-limit", type=int, default=256)
    args = parser.parse_args()
    directory = Path(__file__).parent
    with ZipFile(directory / "64126-64127-replays.zip") as archive:
        record = next(row for row in json.loads(archive.read("compact-coverage-proofs.json"))
                      if row.get("seed") == 64120)
    with ZipFile(directory / "deadline-replays.zip") as archive:
        initial = json.loads(archive.read("conditional-late/64120-late.json"))["result"]["actions"][:record["prefix"]]
    confirmation = record["replay"]["confirmation_actions"]
    final_move = max(index for index, action in enumerate(confirmation) if action["action"] == "move")
    original = tuple(confirmation[final_move]["position_m"])
    prefix = [*initial, *confirmation[:final_move]]

    simulation = Simulator(generate(4, 64120), log=True)
    search = CertifiedDirectionalSearch(simulation.robot)
    restore_observations(simulation, search, prefix)
    if search.tracks:
        raise ArithmeticError("pending pickups require a mixed route proof")
    surveyed = tuple(sorted(search.scouted))
    start = simulation.robot.position()
    report = plan_closing_sweep(start, surveyed, original, box_limit=args.box_limit, gap_m=Fraction(1, 10))
    channels = tuple(sorted(search.unknown))
    _, order, seconds = min(channel_orders(channels, simulation.robot.channel()), key=lambda choice: choice[2])
    speed = Fraction(SPEED)
    lower = Fraction(root_bounds(report.lower_square_m, TIME_BITS)[0], 1 << TIME_BITS) / speed + seconds
    upper = Fraction(root_bounds(report.upper_square_m, TIME_BITS)[1], 1 << TIME_BITS) / speed + seconds
    two_lower = report.any_route_lower_m / speed + 2 * (6 * len(channels) - 1)

    simulation.robot.move(report.point)
    for channel in order:
        search.observe(channel)
    result = simulation.result()
    suffix = result.pop("actions")[len(prefix):]
    print(json.dumps({
        "seed": 64120, "prefix_actions": len(prefix), "position": start, "original_receiver": original,
        "receiver": report.point, "surveyed_before": surveyed, "boxes": report.boxes, "witnesses": report.witnesses,
        "movement_square_bounds_m2": [str(report.lower_square_m), str(report.upper_square_m)],
        "closing_seconds_bounds": [str(lower), str(upper)], "two_or_more_sweeps_lower_seconds": str(two_lower),
        "any_sweep_count_seconds_bounds": [str(min(lower, two_lower)), str(upper)],
        "field_covered": certifies_arena_exact((*surveyed, report.point)), "requires_replan": bool(search.tracks),
        "result": result, "closing_actions": suffix,
    }, separators=(",", ":")))


if __name__ == "__main__":
    main()
