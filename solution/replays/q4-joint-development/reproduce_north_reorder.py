"""At the same north checkpoint, jointly reorder its visible pending actions."""

from __future__ import annotations

import json
from argparse import ArgumentParser
from dataclasses import replace
from fractions import Fraction
from pathlib import Path
from zipfile import ZipFile

from flatbread_q4_coverage import certifies_arena_exact
from flatbread_q4_certified import CertifiedDirectionalSearch
from flatbread_q4_exact import (TIME_BITS, Action, ExactTime, channel_orders, exact_movement_squares,
                               plan_exact_coverage_route, plan_exact_route)
from flatbread_q4_exact_model import _localized, geometric_center
from flatbread_q4_probability import detection_mass_bounds, shorter_discovery_wait_after
from flatbread_simulator import MAX_FLATBREADS, Simulator, generate
from reproduce_confirmation import restore_observations
from reproduce_north_sweep import EarlyNorthSweep


def ordered_time(position, active, actions):
    tuner = {active: 0}
    for action in actions:
        choices = {}
        for channel, seconds in tuner.items():
            for ending, _, duration in channel_orders(action.channels, channel):
                value = seconds + duration + action.service_seconds
                choices[ending] = min(choices.get(ending, value), value)
        tuner = choices
    _, squares = exact_movement_squares((position, *(action.point for action in actions)))
    return ExactTime(min(tuner.values()), tuple(squares[i][i + 1] for i in range(len(actions))))


def seconds(value):
    return tuple(bound / (1 << TIME_BITS) for bound in value.bounds())


class NorthOrderComparison(EarlyNorthSweep):
    def __init__(self, robot, trace, checkpoint):
        super().__init__(robot, trace)
        self.checkpoint = checkpoint
        self.comparison = None

    def _plan(self, anchors, extras):
        plan = super()._plan(anchors, extras)
        if self.comparison is not None or self.robot.elapsed_seconds() != self.checkpoint:
            return plan
        surveyed = self.scouted | {stop.point for stop in plan if stop.sweep}
        if not certifies_arena_exact(surveyed):
            raise ArithmeticError("the archived action set lost its continuous coverage proof")

        preconditions = {}
        actions = []
        movable_pickups = set()
        for index, stop in enumerate(plan):
            covers = 1 << index
            if stop.pickup is not None:
                track = self.tracks[stop.pickup]
                point = stop.point
                if _localized(track):
                    movable_pickups.add(index)
                    point = geometric_center(track.polygon)
                actions.append(Action(point, covers, requires=preconditions.get(stop.pickup, 0), service_seconds=5))
                continue
            channels = set(self.unknown) if stop.sweep else set()
            for trial in stop.trials:
                channels.add(trial.channel)
                preconditions[trial.channel] = preconditions.get(trial.channel, 0) | covers
            actions.append(Action(stop.point, covers, channels=tuple(sorted(channels))))

        chained = []
        previous = 0
        for index, action in enumerate(actions):
            if index in movable_pickups:
                chained.append(action)
            else:
                chained.append(replace(action, requires=action.requires | previous))
                previous = action.covers

        position, tuner = self.robot.position(), self.robot.channel()
        goal = (1 << len(actions)) - 1
        movable = plan_exact_route(position, tuple(chained), goal, current_channel=tuner, state_limit=15000)
        mixed = plan_exact_route(position, tuple(actions), goal, current_channel=tuner, state_limit=45000)
        if not movable.optimal or not mixed.optimal:
            raise ArithmeticError("the fixed-coordinate comparison did not finish its proof")
        self.comparison = {"start": position, "ordered_time": seconds(ordered_time(position, tuner, actions)),
                           "reorder_pickups_time": seconds(movable.time), "reorder_all_time": seconds(mixed.time),
                           "reorder_all_states": mixed.expanded_states,
                           "reorder_all_positions": [actions[step.index].point for step in mixed.actions]}
        # Apply the proved first choice for the comparison, then replan
        # from the actual sweep outcomes in the ordinary policy.
        return [plan[step.index] for step in mixed.actions]


def choose_sweeps(source, seed, prefix_actions, *, south_first=False):
    simulation = Simulator(generate(4, seed), log=True)
    search = CertifiedDirectionalSearch(simulation.robot)
    restore_observations(simulation, search, source["result"]["actions"][:prefix_actions])
    elapsed = simulation.robot.elapsed_seconds()
    plan = next(decision["plan"] for decision in source["decision_trace"] if decision["elapsed_s"] == elapsed)
    actions, waypoints = [], []
    swept = set()
    preconditions = {}
    goal = 0
    for step in plan:
        point = tuple(step["position"])
        if step["sweep"]:
            swept.add(len(actions))
            actions.append(Action(point, 0, channels=tuple(sorted(search.unknown))))
            waypoints.append(("sweep", point, None))
        channels = tuple(sorted(step["bearings"]))
        if channels:
            bit = 1 << len(actions)
            actions.append(Action(point, bit, channels=channels))
            waypoints.append(("bearing", point, channels))
            goal |= bit
            for channel in channels:
                preconditions[channel] = preconditions.get(channel, 0) | bit
        pickup = step["pickup"]
        if pickup is not None:
            track = search.tracks[pickup]
            if _localized(track):
                point = geometric_center(track.polygon)
            bit = 1 << len(actions)
            actions.append(Action(point, bit, requires=preconditions.get(pickup, 0), service_seconds=5))
            waypoints.append(("pickup", point, pickup))
            goal |= bit

    position, tuner = simulation.robot.position(), simulation.robot.channel()
    covered = set(search.scouted)
    prefix = []
    prefix_square = Fraction(0)
    prefix_service = 0
    if south_first:
        point = tuple(plan[0]["position"])
        first = next(index for index in swept if actions[index].point == point)
        channels = actions[first].channels
        group = set(channels)
        if any(group.intersection(action.channels) and not group.issubset(action.channels) for action in actions):
            raise ArithmeticError("the first sweep's ending channels are distinguishable in the suffix")
        # If the sweep hears nothing, any ending channel in the group
        # has the same suffix cost by relabeling the common sweep channels.
        tuner, _, prefix_service = min(channel_orders(channels, tuner), key=lambda choice: choice[2])
        _, squares = exact_movement_squares((position, point))
        prefix_square = squares[0][1]
        position = point
        covered.add(point)
        swept.remove(first)
        prefix.append(waypoints[first])

    report = plan_exact_coverage_route(position, tuple(actions), goal, frozenset(swept),
                                       tuple(sorted(covered)), current_channel=tuner,
                                       state_limit=85000, cover_basis=frozenset(swept))
    if not report.route.optimal or not report.field_covered or report.route.time is None:
        raise ArithmeticError("the variable sweep choice did not finish its proof")
    total = report.route.time.plus(prefix_service, prefix_square)
    return {"prefix_actions": prefix_actions, "candidate_actions": len(actions),
            "sweep_options": len(swept) + len(prefix), "time_bounds_s": seconds(total),
            "states": report.route.expanded_states, "witnesses": len(report.witnesses),
            "route": [*prefix, *(waypoints[step.index] for step in report.route.actions)]}


def main() -> None:
    parser = ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--choose-sweeps", action="store_true",
                      help="Prove optional sweep selection at the recorded checkpoint.")
    mode.add_argument("--south-first-proof", action="store_true",
                      help="Prove the shortest nominal route constrained to sweep south first.")
    mode.add_argument("--detection-bounds", action="store_true",
                      help="Compare certified detection probabilities for the two first sweeps.")
    args = parser.parse_args()
    seed, prefix_actions = 64127, 141
    archive = Path(__file__).with_name("64126-64127-replays.zip")
    with ZipFile(archive) as replays:
        source = json.loads(replays.read("64127-early-north.json"))
        if args.detection_bounds:
            proof = json.loads(replays.read("64127-optional-sweeps-proof.json"))
    if args.choose_sweeps or args.south_first_proof:
        report = choose_sweeps(source, seed, prefix_actions, south_first=args.south_first_proof)
        print(json.dumps(report, separators=(",", ":")))
        return
    old = source["result"]["actions"]
    game = Simulator(generate(4, seed), log=True)
    checkpoint = old[prefix_actions - 1]["elapsed_s"]
    if args.detection_bounds:
        search = CertifiedDirectionalSearch(game.robot)
        restore_observations(game, search, old[:prefix_actions])
        baseline = next(decision["plan"][0] for decision in source["decision_trace"]
                        if decision["elapsed_s"] == checkpoint)
        stations = tuple(baseline["position"]), tuple(proof["route"][0][1])
        bounds = detection_mass_bounds(tuple(sorted(search.scouted)), stations, depth=7, range_slabs=32)
        probabilities = bounds.conditional()
        _, squares = exact_movement_squares((game.robot.position(), *stations))
        channels = tuple(sorted(search.unknown))
        read_time = min(cost for _, _, cost in channel_orders(channels, game.robot.channel()))
        finish = [tuple(Fraction(bound, 1 << TIME_BITS) for bound in ExactTime(read_time, (square,)).bounds())
                  for square in squares[0][1:]]
        known = len(search.tracks) + len(search.eaten)
        counts = range(max(0, 10 - known), MAX_FLATBREADS - known + 1)
        deadline = (None if probabilities is None else
                    shorter_discovery_wait_after(finish[0][1], finish[1][0],
                                                 probabilities[0][0], probabilities[1][1], counts))
        print(json.dumps({"positions": stations, "unheard": bounds.unheard, "new_hits": bounds.new_hits,
                          "conditional_probabilities": (None if probabilities is None else
                                                        [[str(x), str(y)] for x, y in probabilities]),
                          "first_sweep_seconds": [[str(x), str(y)] for x, y in finish],
                          "possible_remaining_counts": list(counts),
                          "shorter_discovery_wait_after_s": None if deadline is None else str(deadline)},
                         separators=(",", ":")))
        return
    decisions = []
    search = NorthOrderComparison(game.robot, decisions.append, checkpoint)
    search.run()
    result = game.result()
    if (search.comparison is None or
            json.loads(json.dumps(result["actions"][:prefix_actions])) != old[:prefix_actions]):
        raise ArithmeticError("the comparison did not use the same observed prefix")
    print(json.dumps({"seed": seed, "prefix_actions": prefix_actions, "comparison": search.comparison,
                      "result": result, "decision_trace": decisions}, separators=(",", ":")))


if __name__ == "__main__":
    main()
