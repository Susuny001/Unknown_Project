import math
import unittest
from itertools import permutations
from unittest.mock import patch

from flatbread_q3_global import StopSite, plan_open_sites
from flatbread_q4_coverage import CertifiedNetwork
from flatbread_q4_forecast import SweepForecast, UnknownCount
from flatbread_q4_route import JointRoute, Pickup, Stop, Trial
from flatbread_search import ring, survey_anchors
from flatbread_q4_route import ring_backbone
from flatbread_simulator import SPEED


class OpenPlanTests(unittest.TestCase):
    def test_final_sweep_costs_full_time_even_with_no_remaining_mass(self):
        start = (0., 0.)
        last = (1000., 0.)
        pickup = Pickup(start, 5.)
        planner = JointRoute(start, {1: pickup}, {}, (last,), (), SweepForecast(), UnknownCount(15, 0.), 5)
        bite = Stop(start, pickup=1)
        self.assertTrue(math.isinf(planner.score([bite])))
        self.assertEqual(planner.score([bite, Stop(last, True)]), 5 + 1000 / SPEED + 30)

    def test_joint_site_and_order_match_exhaustive_search(self):
        start = (0., 0.)
        stations = ((80., 50.), (160., 30.))
        pickups = {1: Pickup((155., 75.), 5.), 2: Pickup((60., 70.), 6.)}
        trials = {1: tuple(Trial(1, p, 1., 1., 0., t, None) for p, t in zip(stations, [2., 4.]))}
        planner = JointRoute(start, pickups, trials, stations, (), SweepForecast(), UnknownCount(14, .05), 6)
        stops = [Stop(p, True) for p in stations] + [Stop(v.point, pickup=k) for k, v in pickups.items()]
        best = min(planner.score(order) for trial in trials[1]
                   for order in permutations([*stops, Stop(trial.point, trials=(trial,))]))
        self.assertAlmostEqual(planner.score(planner.plan()), best)
        self.assertTrue(planner.proved)

    def test_large_route_keeps_all_predecessors(self):
        tasks = [[StopSite(point), StopSite((0., 0.), 1000.)] for point in ring(16, 100.)]
        masks = [0] * 8 + [1 << i for i in range(8)]
        order = plan_open_sites((0., 0.), tasks, masks, tuple(range(8)))
        self.assertEqual(sorted(order), [(i, 0) for i in range(16)])
        for i in range(8):
            self.assertLess(order.index((i, 0)), order.index((i + 8, 0)))

    def test_tight_mesh_and_missing_direction(self):
        for rotation in (0., .17):
            network = CertifiedNetwork()
            stations = ((0., 0.), *ring(12, 1865., rotation), *ring(8, 995., rotation))
            self.assertTrue(network.verifies(stations))
            self.assertFalse(network.verifies(stations[:-1]))
            witness = network.witnesses[-1]
            self.assertTrue(witness.receives_at(stations[-1]))
            self.assertFalse(any(witness.receives_at(s) for s in stations[:-1]))

    def test_compact_phases_and_bridge(self):
        origin = (0., 0.)
        outer = ring(12, 1865., .33)
        for phase in (0., math.pi / 12):
            inner = ring(8, 998., .33 + phase)
            path = ring_backbone(origin, inner, outer, [(160., -350.)])
            self.assertEqual(set(path), set(inner + outer))
            self.assertEqual(len(path), 20)
            self.assertTrue(CertifiedNetwork().verifies((origin, *path)))

    def test_joint_motion_rejects_holes_and_preserves_a_certified_pair(self):
        stations = survey_anchors(4, 0.)
        fixed = {(0., 0.), *stations[:-2]}
        pair = stations[-2:]
        goals = tuple((x * .8, y * .8) for x, y in pair)
        network = CertifiedNetwork()
        revised = network.contract_pair(fixed, pair, goals)
        self.assertTrue(network.witnesses)
        self.assertNotEqual(goals, revised)
        self.assertNotEqual(pair, revised)
        self.assertTrue(CertifiedNetwork().verifies((*fixed, *revised)))

    def test_inconclusive_witness_search_does_not_clear_the_field(self):
        with patch('flatbread_q4_coverage.uncovered_heading', return_value=None):
            self.assertFalse(CertifiedNetwork().verifies([(0., 0.)]))


class OmniPlanTests(unittest.TestCase):
    def test_adjacent_arc_migration_preserves_the_intersection_and_shortens_tour(self):
        from flatbread_q3 import JointOmniSearch, Visit, field_covered
        from flatbread_simulator import Flatbread, Scenario, Simulator
        origin = (0., 0.)
        robot = Simulator(Scenario(3, 0, (Flatbread(1, origin, 1000.),))).robot
        search = JointOmniSearch(robot)
        search.scout(origin)
        route = [Visit(p, survey=True) for p in ring(6, 1250.)]
        revised = search.adjust_arcs(origin, route)
        self.assertTrue(field_covered({origin, *(v.point for v in revised)}))
        self.assertLess(search.travel(origin, revised), search.travel(origin, route))

    def test_last_sweep_has_full_cost_in_both_q3_solvers(self):
        from flatbread_q3 import JointOmniSearch, Visit
        from flatbread_simulator import Flatbread, Scenario, Simulator
        origin = (0., 0.)
        search = JointOmniSearch(Simulator(Scenario(3, 1, (Flatbread(1, origin, 1000.),))).robot)
        search.scout(origin)
        route = [Visit((1000., 0.), survey=True)]
        full = 1000 / SPEED + len(search.unknown) * 6
        self.assertEqual(search.forecast(origin, route, {}, {}), full)
        self.assertEqual(search.exact_forecast_route(origin, route, {}, {}, lambda _: 0.)[0], full)

    def test_coverage_bound_accounts_for_channel_runs_and_count_limit(self):
        from flatbread_coverage_bound import exclusion_bound
        from fractions import Fraction
        sites = ((0., 0.),) * 10
        certificate = exclusion_bound(sites)
        self.assertEqual(Fraction(certificate['lower_s']), 360)
        self.assertEqual(Fraction(certificate['branches_s']['one_block_per_channel']), 3559)
        self.assertEqual(exclusion_bound(((0., 0.),) * 16)['basis'], 'count_limit')


class ReplayAuditTests(unittest.TestCase):
    def test_a_missed_channel_cannot_borrow_another_channels_receivers(self):
        from flatbread_coverage_audit import audit
        from flatbread_simulator import CHANNELS
        stations = ((0., 0.), *ring(6, 1130.))
        actions = [dict(action='eat', channel=1, result=True, duration_s=2.)]
        for channel in CHANNELS[1:]:
            for point in stations:
                actions.append(dict(action='listen', channel=channel, position_m=point, duration_s=5.))

        def replay():
            elapsed = sum(a['duration_s'] for a in actions)
            return dict(scenario=dict(question=3, seed=0, flatbreads=[dict(channel=1)]),
                        result=dict(actions=actions, total=1, eaten=1, time_until_strategy_stops_s=elapsed,
                                    seconds_per_flatbread_until_stop=elapsed))

        self.assertTrue(audit(replay())['verified'])
        actions.pop()
        report = audit(replay())
        self.assertFalse(report['verified'])
        self.assertEqual(report['unproved'], [CHANNELS[-1]])
