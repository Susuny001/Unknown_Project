import math
import unittest
from dataclasses import replace

from flatbread_q4_collection import (
    certified_bearing_leg, confirmed_all_absent_region, execute_one_contact_leg, one_contact_leg,
    pointwise_contact_dominance, two_guaranteed_pickups,
)
from flatbread_q4_local import optical_finish
from flatbread_search import Track
from flatbread_simulator import Flatbread, Scenario, Simulator, SPEED


POLYGON = ((-9., -14.), (2., -1.), (1., 12.), (-4., 5.))
START = (-67., 65.)
ONWARD = (-54., -55.)


class OneContactLegTests(unittest.TestCase):
    def test_including_onward_changes_site_and_improves_certified_worst_route(self):
        leg = one_contact_leg(Track(polygon=list(POLYGON)), START, ONWARD)
        self.assertIsNotNone(leg)
        nearest = optical_finish(START, POLYGON).point
        self.assertGreater(math.dist(nearest, leg.site), 1.)
        old_upper = 5. + (math.dist(START, nearest)
                          + max(math.dist(nearest, p) + math.dist(p, ONWARD) for p in POLYGON)) / SPEED
        self.assertLess(leg.upper_seconds, old_upper - .8)
        self.assertLessEqual(leg.upper_seconds - leg.lower_seconds, .01)
        self.assertEqual(leg.exit_polygon, POLYGON)
        self.assertTrue(leg.replan_after_identify)

    def test_program_uses_real_contact_point_and_accounts_exact_action_durations(self):
        for hidden in (*POLYGON, (-3., 0.)):
            with self.subTest(hidden=hidden):
                scenario = Scenario(4, 24477, (Flatbread(9, hidden, 1125., 171.),))
                sim = Simulator(scenario, log=True)
                robot = sim.robot
                robot.move(START)
                before = robot.elapsed_seconds()
                leg = one_contact_leg(Track(polygon=list(POLYGON)), START, ONWARD)
                reading = execute_one_contact_leg(robot, 9, leg)
                self.assertEqual((reading.kind, reading.position, robot.position()), ('picked_up', hidden, hidden))
                self.assertLessEqual(robot.elapsed_seconds() - before, leg.pickup_upper_seconds)
                robot.move(ONWARD)
                self.assertLessEqual(robot.elapsed_seconds() - before, leg.upper_seconds + 1e-12)
                actions = sim.result()['actions']
                self.assertEqual([(a['action'], a['duration_s']) for a in actions if a['action'] != 'move'],
                                 [('identify', 3.), ('eat', 2.)])
                self.assertEqual(robot.channel(), 1)
                self.assertTrue(sim.result()['complete'])

    def test_no_certificate_when_disk_cannot_cover_continuous_enclosure(self):
        track = Track(polygon=[(-23., -2.), (23., -2.), (23., 2.), (-23., 2.)])
        self.assertIsNone(one_contact_leg(track, (0., 0.), (10., 5.)))

    def test_stale_start_does_not_spend_time_and_unexpected_miss_does_not_eat(self):
        sim = Simulator(Scenario(4, 24477, (Flatbread(3, (500., 500.), 1000.),)), log=True)
        track = Track(polygon=list(POLYGON))
        leg = one_contact_leg(track, START, ONWARD)
        with self.assertRaises(ValueError):
            execute_one_contact_leg(sim.robot, 3, leg)
        self.assertEqual(sim.result()['actions'], [])
        sim.robot.move(START)
        reading = execute_one_contact_leg(sim.robot, 3, leg)
        self.assertEqual((reading.kind, reading.position), ('absent', leg.site))
        self.assertFalse(sim.result()['complete'])
        self.assertNotIn('eat', [a['action'] for a in sim.result()['actions']])

    def test_known_negative_beacon_shadows_can_enable_safe_optical_leg(self):
        old = Track(polygon=[(-14., 1.), (14., 1.), (14., 50.), (-14., 50.)],
                    positive=[(0., -40.), (0., -45.)], negative=[(-30., 15.), (30., 15.)])
        plain = replace(old, negative=[])
        self.assertIsNone(one_contact_leg(plain, (0., 0.), (0., 3.)))
        certified = one_contact_leg(old, (0., 0.), (0., 3.))
        self.assertIsNotNone(certified)
        self.assertLess(max(p[1] for p in certified.exit_polygon), 15.01)


class TwoPickupTests(unittest.TestCase):
    def setUp(self):
        self.a = Track(polygon=[(1., -.01), (19., -.01), (19., .01), (1., .01)])
        self.b = Track(polygon=[(-11., 0.)])

    def test_worst_case_ranks_the_farther_center_first(self):
        orders = two_guaranteed_pickups(self.a, self.b, (0., 0.))
        self.assertIsNotNone(orders)
        self.assertEqual(orders.proved_first, 'b')
        self.assertLess(orders.b_then_a.upper_seconds, orders.a_then_b.lower_seconds)

    def test_executes_both_orders_against_real_vertices_and_interiors_within_upper_bound(self):
        result = two_guaranteed_pickups(self.a, self.b, (0., 0.))
        for x in (*self.a.polygon, (10., 0.), (6., .002)):
            for decision, first, second in ((result.a_then_b, 1, 2), (result.b_then_a, 2, 1)):
                sim = Simulator(Scenario(4, 24477, (Flatbread(1, x, 1000.), Flatbread(2, (-11., 0.), 1100.))))
                hit = execute_one_contact_leg(sim.robot, first, decision.first)
                self.assertEqual(hit.kind, 'picked_up')
                self.assertIsNone(decision.continuation((200., 200.)))
                tail = decision.continuation(hit.position)
                self.assertIsNotNone(tail)
                self.assertEqual(execute_one_contact_leg(sim.robot, second, tail).kind, 'picked_up')
                self.assertTrue(sim.result()['complete'])
                self.assertLessEqual(sim.robot.elapsed_seconds(), decision.upper_seconds)

    def test_interpolated_second_site_depends_on_the_real_first_exit(self):
        a = Track(polygon=[(-15., -8.), (15., -8.), (15., 8.), (-15., 8.)])
        b = Track(polygon=[(-6., -11.), (16., -11.), (16., 11.), (-6., 11.)])
        start = (-25., -4.)
        decision = two_guaranteed_pickups(a, b, start).a_then_b
        self.assertGreater(len(set(decision.second_sites_at_first_vertices)), 1)
        left, right = (-5., 0.), (5., 1.)
        self.assertNotEqual(decision.continuation(left).site, decision.continuation(right).site)
        for x in (left, right):
            for y in (*b.polygon[:2], (9., 4.)):
                sim = Simulator(Scenario(4, 24477, (Flatbread(1, x, 1000.), Flatbread(2, y, 1000.))))
                sim.robot.move(start)
                begin = sim.robot.elapsed_seconds()
                hit = execute_one_contact_leg(sim.robot, 1, decision.first)
                tail = decision.continuation(hit.position)
                self.assertEqual(execute_one_contact_leg(sim.robot, 2, tail).kind, 'picked_up')
                self.assertLessEqual(sim.robot.elapsed_seconds() - begin, decision.upper_seconds)

    def test_intersecting_time_intervals_are_not_a_proved_order(self):
        left = Track(polygon=[(-10., 0.)])
        right = Track(polygon=[(10., 0.)])
        self.assertIsNone(two_guaranteed_pickups(left, right, (0., 0.)).proved_first)

    def test_no_certain_two_pickup_strategy_if_one_cannot_have_a_sure_identification(self):
        self.assertIsNone(two_guaranteed_pickups(Track(polygon=[(-22., 0.), (22., 0.)]), self.b, (0., 0.)))


class ContactDominanceTests(unittest.TestCase):
    def test_better_worst_case_is_not_uniform_improvement(self):
        leg = one_contact_leg(Track(polygon=list(POLYGON)), START, ONWARD)
        old = optical_finish(START, POLYGON).point
        self.assertFalse(pointwise_contact_dominance(START, POLYGON, leg.site, old))
        self.assertGreater(math.dist(START, leg.site) + math.dist(leg.site, POLYGON[0]),
                           math.dist(START, old) + math.dist(old, POLYGON[0]))

    def test_an_edge_interior_can_be_worse_when_every_vertex_is_better(self):
        polygon = ((0., -10.), (1., -10.), (1., 10.), (0., 10.))
        start, new, old = (2., 0.), (3., 0.), (0., 0.)
        for vertex in polygon:
            self.assertLess(math.dist(start, new) + math.dist(new, vertex),
                            math.dist(start, old) + math.dist(old, vertex))
        self.assertFalse(pointwise_contact_dominance(start, polygon, new, old))

    def test_uniform_improvement_is_certified_for_a_true_detour_removed(self):
        polygon = ((-11., -1.), (-9., -1.), (-9., 1.), (-11., 1.))
        self.assertTrue(pointwise_contact_dominance((-50., 0.), polygon, (3., 0.), (8., 0.),
                                                    minimum_gain_seconds=1.95))


class BearingLegTests(unittest.TestCase):
    def test_one_read_certificate_includes_real_switch_and_listen_costs(self):
        track = Track(polygon=[(-4., 40.), (4., 40.), (4., 120.), (-4., 120.)],
                      positive=[(-100., 80.), (100., 80.)])
        leg = certified_bearing_leg(track, (0., 80.), 3, 1, 21.)
        self.assertIsNotNone(leg)
        self.assertEqual(len(leg.sites), 1)
        self.assertIsNone(leg.all_absent_cut)
        self.assertEqual(leg.first_switch_seconds, 1.)
        self.assertEqual(leg.reading_seconds, 5.)
        self.assertTrue(leg.replan_after_read)
        self.assertAlmostEqual(leg.worst_seconds, 6.8, places=4)
        repeated = replace(track, negative=list(leg.sites))
        self.assertIsNone(certified_bearing_leg(repeated, (0., 80.), 3, 1, 21.))

    def test_two_reads_may_return_absent_and_then_cut_only_the_certified_side(self):
        track = Track(polygon=[(-4., 40.), (4., 40.), (4., 120.), (-4., 120.)],
                      positive=[(0., 0.), (0., -2.)])
        leg = certified_bearing_leg(track, (0., 80.), 3, 3, 21.)
        self.assertIsNotNone(leg)
        self.assertEqual(len(leg.sites), 2)
        self.assertEqual(leg.all_absent_cut, ((0., 1.), 80.))
        self.assertLess(leg.worst_seconds, 13.)
        self.assertEqual(leg.positive_max_radius_m, 21.)


    def test_only_actual_misses_apply_the_cut_and_a_real_positive_prevents_it(self):
        enclosure = [(-4., 40.), (4., 40.), (4., 120.), (-4., 120.)]
        earlier = ((0., 0.), (0., -2.))
        start = (0., 80.)
        for true_target, all_absent in (((0., 50.), True), ((0., 110.), False)):
            sim = Simulator(Scenario(4, 24477, (Flatbread(1, true_target, 1000., 270.),)), log=True)
            robot = sim.robot
            track = Track(polygon=enclosure.copy(), positive=list(earlier))
            robot.move(start)
            leg = certified_bearing_leg(track, start, 1, 1, 21.)
            self.assertIsNotNone(leg)
            self.assertIsNone(confirmed_all_absent_region(track, leg))
            robot.move(leg.sites[0])
            first = robot.listen(1)
            track.add(leg.sites[0], first)
            self.assertIsNone(confirmed_all_absent_region(track, leg))
            if first.kind == 'absent':
                robot.move(leg.sites[1])
                track.add(leg.sites[1], robot.listen(1))
            cut = confirmed_all_absent_region(track, leg)
            if all_absent:
                self.assertIsNotNone(cut)
                self.assertAlmostEqual(max(y for _, y in cut), 80.00001)
                self.assertLessEqual(min(y for _, y in cut), true_target[1])
                self.assertLessEqual(true_target[1], max(y for _, y in cut))
            else:
                self.assertIsNone(cut)

    def test_continuous_transect_is_kept_only_as_a_feasible_action(self):
        track = Track(polygon=[(-4., 40.), (4., 40.), (4., 120.), (-4., 120.)],
                      positive=[(0., 0.), (0., -2.)])
        fixed = certified_bearing_leg(track, (0., 80.), 3, 3, 21.)
        moved = certified_bearing_leg(track, (0., 80.), 3, 3, 21., continuous=True)
        self.assertIsNotNone(fixed)
        self.assertIsNotNone(moved)
        self.assertLessEqual(moved.worst_seconds, fixed.worst_seconds)
        self.assertEqual(moved.positive_max_radius_m, 21.)
        self.assertEqual(len(moved.sites), 2)


if __name__ == '__main__':
    unittest.main()
