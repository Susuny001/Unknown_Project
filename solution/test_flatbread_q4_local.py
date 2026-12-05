import math
import unittest
from dataclasses import replace

from flatbread_q4_contact import certified_contact_policy, contact_dominates, contact_pair_orders, contact_through
from flatbread_q4_local import (
    BearingFinish, bearing_gap_interval, narrow_after_miss, narrow_after_miss_pair, optical_finish, optimize_bearing_transect,
    plan_bearing_finish,
    shortest_optical_tour, smallest_bearing_disk, strip_optical_tour,
)
from flatbread_search import Search, Track
from flatbread_q4_beacon_policy import certified_beacon_time
from flatbread_simulator import Flatbread, Scenario, Simulator


class OpticalFinishTests(unittest.TestCase):
    def test_already_inside_every_optical_disk(self):
        solution = optical_finish((0., 0.), ((-10., 0.), (10., 0.)))
        self.assertIsNotNone(solution)
        self.assertEqual(solution.point, (0., 0.))
        self.assertAlmostEqual(solution.worst_seconds, 7.)

    def test_nearest_station_can_be_at_the_intersection_of_two_circles(self):
        solution = optical_finish((0., 100.), ((-12., 0.), (12., 0.)), clearance_m=15.)
        self.assertIsNotNone(solution)
        self.assertAlmostEqual(solution.point[0], 0.)
        self.assertAlmostEqual(solution.point[1], 9.)
        self.assertAlmostEqual(solution.worst_seconds, (91. + 15.) / 5. + 5.)

    def test_one_circle_can_be_active_away_from_the_enclosing_center(self):
        solution = optical_finish((80., 0.), ((-6., 0.), (6., 0.)), clearance_m=16.)
        self.assertIsNotNone(solution)
        self.assertEqual(solution.point, (10., 0.))
        self.assertAlmostEqual(solution.worst_seconds, 86. / 5. + 5.)

    def test_pairwise_intersection_does_not_guarantee_a_common_point(self):
        polygon = ((-19., 0.), (19., 0.), (0., 19. * math.sqrt(3.)))
        self.assertIsNone(optical_finish((50., 20.), polygon))

    def test_optical_cover_checks_edge_midpoints_as_well_as_vertices(self):
        polygon = ((-30., -4.), (30., -4.), (30., 4.), (-30., 4.))
        self.assertIsNone(shortest_optical_tour((0., 0.), polygon, ((-30., 0.), (30., 0.))))

    def test_a_negative_optical_probe_removes_the_need_to_revisit_its_side(self):
        polygon = ((-30., -4.), (30., -4.), (30., 4.), (-30., 4.))
        west, east = (-15., 0.), (15., 0.)
        cover = shortest_optical_tour(west, polygon, (west, east), (west,))
        self.assertIsNotNone(cover)
        self.assertEqual(cover.sites, (east,))
        self.assertAlmostEqual(cover.worst_seconds, 15.)

    def test_shortest_cover_can_omit_redundant_sites(self):
        polygon = ((-18., -3.), (18., -3.), (18., 3.), (-18., 3.))
        cover = shortest_optical_tour((15., 0.), polygon, ((-16., 0.), (0., 0.), (16., 0.)))
        self.assertIsNotNone(cover)
        self.assertEqual(cover.sites, ((0., 0.),))

    def test_posterior_prioritizes_the_likely_side_within_the_worst_time_budget(self):
        polygon = ((-30., -4.), (30., -4.), (30., 4.), (-30., 4.))
        west, east = (-15., 0.), (15., 0.)
        cover = shortest_optical_tour((0., 0.), polygon, (west, east),
                                      posterior=(((-28., 0.), .1), ((28., 0.), .9)), budget_seconds=21.)
        self.assertIsNotNone(cover)
        self.assertEqual(cover.sites, (east, west))
        self.assertAlmostEqual(cover.expected_seconds, 11.5)
        self.assertAlmostEqual(cover.worst_seconds, 21.)

    def test_visit_limit_is_part_of_the_optimization(self):
        polygon = ((-35., -4.), (35., -4.), (35., 4.), (-35., 4.))
        west, center, east = (-18., 0.), (0., 0.), (18., 0.)
        sites = (west, center, east)
        weights = (((0., 0.), .9), ((34., 0.), .1))
        free = shortest_optical_tour(center, polygon, sites, posterior=weights)
        limited = shortest_optical_tour(center, polygon, sites, posterior=weights, visit_limit=2)
        self.assertIsNotNone(free)
        self.assertIsNotNone(limited)
        self.assertEqual(free.sites[0], center)
        self.assertEqual(limited.sites, (east, west))

    def test_a_known_optical_miss_allows_jumping_over_the_middle_of_a_strip(self):
        polygon = ((-4., 0.), (4., 0.), (4., 100.), (-4., 100.))
        checked = ((0., 51.),)
        cover = strip_optical_tour((0., -10.), polygon, (0., 1.), checked)
        self.assertIsNotNone(cover)
        self.assertEqual(len(cover.sites), 2)
        verified = shortest_optical_tour((0., -10.), polygon, cover.sites, checked)
        self.assertIsNotNone(verified)
        self.assertAlmostEqual(verified.worst_seconds, cover.worst_seconds)

    def test_continuous_strip_uses_the_smallest_required_span(self):
        polygon = ((-4., 0.), (4., 0.), (4., 90.), (-4., 90.))
        cover = strip_optical_tour((0., -20.), polygon, (0., 1.))
        self.assertIsNotNone(cover)
        self.assertEqual(len(cover.sites), 3)
        reach = math.sqrt((20. - 1e-4)**2 - 4.**2)
        self.assertAlmostEqual(cover.sites[0][1], reach)
        self.assertAlmostEqual(cover.sites[-1][1], 90. - reach)
        self.assertIsNotNone(shortest_optical_tour((0., -20.), polygon, cover.sites))


class BearingFinishTests(unittest.TestCase):
    def setUp(self):
        self.polygon = ((-4., 40.), (4., 40.), (4., 120.), (-4., 120.))

    def test_optimal_offset_interval_meets_both_extreme_positive_outcomes(self):
        error = math.radians(1.)
        lower, upper = bearing_gap_interval(24., 60., 35., error)

        def height(gap):
            angle = math.atan(60. / (gap + 24.)) - 2 * error
            return 60. - gap * math.tan(angle)

        self.assertAlmostEqual(height(lower), 35.)
        self.assertAlmostEqual(height(upper), 35.)
        self.assertLess(height((lower + upper) / 2), 35.)
        self.assertGreater(height(lower / 2), 35.)

    def test_crossbar_guarantees_a_bearing_for_far_side_in_all_compatible_directions(self):
        known = ((0., 0.),)
        plan = plan_bearing_finish((0., 80.), self.polygon, known, (0., 1.), 21.)
        self.assertIsNotNone(plan)
        self.assertEqual(plan.negative_cut, ((0., 1.), 80.))
        self.assertEqual(len(plan.sites), 2)
        self.assertLess(plan.worst_seconds, 13.)
        for x in (-4., 0., 4.):
            for y in (80., 100., 120.):
                for angle in range(360):
                    heading = (math.cos(math.radians(angle)), math.sin(math.radians(angle)))
                    if -heading[0] * x - heading[1] * y >= 0.:
                        self.assertGreaterEqual(max(heading[0] * (s[0] - x) + heading[1] * (s[1] - y)
                                                    for s in plan.sites), -1e-12)

    def test_two_existing_positive_receivers_can_make_only_one_new_read_necessary(self):
        plan = plan_bearing_finish((0., 80.), self.polygon, ((-100., 80.), (100., 80.)), (0., 1.), 21.,
                                   switch_needed=True)
        self.assertIsNotNone(plan)
        self.assertIsNone(plan.negative_cut)
        self.assertEqual(len(plan.sites), 1)
        self.assertAlmostEqual(plan.worst_seconds, 6.8, places=4)

    def test_smallest_disk_uses_the_time_budget_without_rounding_away_the_cut(self):
        inputs = ((0., 80.), self.polygon, ((0., 0.),), (0., 1.), 30.)
        self.assertIsNone(smallest_bearing_disk(*inputs, 8.))
        plan = smallest_bearing_disk(*inputs, 13.)
        self.assertIsNotNone(plan)
        smallest = math.hypot(8., 40.) / 2
        self.assertGreaterEqual(plan.radius_m, smallest)
        self.assertLessEqual(plan.radius_m - smallest, .01)

    def test_continuous_cut_has_a_global_bound_and_can_beat_the_midpoint(self):
        inputs = ((0., 40.), self.polygon, ((0., 0.),), (0., 1.), 25.)
        fixed = plan_bearing_finish(*inputs)
        result = optimize_bearing_transect(*inputs)
        self.assertIsNotNone(result)
        self.assertLessEqual(result.plan.worst_seconds - result.lower_seconds, .05)
        self.assertLess(result.plan.worst_seconds, fixed.worst_seconds - 3.)
        for height in range(40, 121):
            option = plan_bearing_finish(*inputs, transect_m=height)
            if option is not None:
                self.assertGreaterEqual(option.worst_seconds, result.lower_seconds)

    def test_pair_approach_and_crossing_bound_use_the_same_inward_station(self):
        polygon = ((-20., 400.), (20., 400.), (20., 1300.), (-20., 1300.))
        result = optimize_bearing_transect((-450., 1180.), polygon, ((0., 0.),), (0., 1.), 275.,
                                           node_limit=10)
        self.assertIsNotNone(result)
        self.assertLessEqual(result.plan.worst_seconds - result.lower_seconds, .05)
        self.assertGreater(result.lower_seconds, 115.6)

    def test_a_directional_miss_can_exclude_the_shared_shadow_of_two_positive_stops(self):
        polygon = [(-8., 10.), (8., 10.), (8., 100.), (-8., 100.)]
        result = narrow_after_miss(polygon, (0., 20.), ((-4., 0.), (4., 0.)))
        self.assertLess(max(y for _, y in result), 60.001)
        self.assertIn((8., 10.), result)
        self.assertIn((-8., 10.), result)

    def test_one_positive_or_collinear_stops_do_not_exclude_a_backside_miss(self):
        polygon = [(-8., 10.), (8., 10.), (8., 100.), (-8., 100.)]
        self.assertEqual(narrow_after_miss(polygon, (0., 20.), ((-4., 0.),)), polygon)
        self.assertEqual(narrow_after_miss(polygon, (0., 20.), ((0., 0.), (0., -50.))), polygon)

    def test_observed_beacon_shadow_can_enable_one_guaranteed_optical_action(self):
        polygon = [(-8., 10.), (8., 10.), (8., 50.), (-8., 50.)]
        positive = [(-12., 0.), (12., 0.)]
        missed = (0., 20.)
        direction = math.degrees(math.atan2(-.65, 1.)) % 360.
        simulator = Simulator(Scenario(4, 0, (Flatbread(4, (7.5, 31.), 1000., direction),)))
        for position in positive:
            simulator.robot.move(position)
            self.assertEqual(simulator.robot.listen(4).kind, "bearing")
        simulator.robot.move(missed)
        self.assertEqual(simulator.robot.listen(4).kind, "absent")
        self.assertIsNone(optical_finish(missed, polygon))
        track = Track(polygon=polygon, positive=positive, negative=[missed])
        finish = Search.guaranteed_contact(track, missed)
        self.assertIsNotNone(finish)
        simulator.robot.move(finish.point)
        self.assertEqual(simulator.robot.identify(4), (7.5, 31.))

    def test_two_in_range_misses_can_exclude_a_far_side_after_one_hit(self):
        polygon = [(-12., 35.), (12., 35.), (12., 82.), (-12., 82.)]
        hit, misses = (0., -100.), ((-18., 60.), (18., 60.))
        simulator = Simulator(Scenario(4, 0, (Flatbread(4, (9., 46.), 1000., 270.),)))
        simulator.robot.move(hit)
        self.assertEqual(simulator.robot.listen(4).kind, "bearing")
        for position in misses:
            simulator.robot.move(position)
            self.assertEqual(simulator.robot.listen(4).kind, "absent")
        self.assertIsNone(optical_finish(misses[-1], polygon))
        self.assertIs(narrow_after_miss_pair(polygon, [hit], misses[:1]), polygon)
        out_of_range = ((-1000., 60.), (1000., 60.))
        self.assertIs(narrow_after_miss_pair(polygon, [hit], out_of_range), polygon)
        finish = Search.guaranteed_contact(Track(polygon=polygon, positive=[hit], negative=list(misses)), misses[-1])
        self.assertIsNotNone(finish)
        self.assertLess(max(y for _, y in finish.polygon), 60.001)
        onward = contact_through(misses[-1], (35., 60.), finish.polygon)
        self.assertIsNotNone(onward)
        simulator.robot.move(onward.point)
        self.assertEqual(simulator.robot.identify(4), (9., 46.))

    def test_a_farther_hit_can_prove_a_missed_point_is_also_in_range(self):
        polygon = [(-12., 35.), (12., 35.), (12., 82.), (-12., 82.)]
        hit, misses = (0., -1350.), ((-1030., 60.), (1030., 60.))
        simulator = Simulator(Scenario(4, 0, (Flatbread(4, (9., 46.), 1450., 270.),)))
        simulator.robot.move(hit)
        self.assertEqual(simulator.robot.listen(4).kind, "bearing")
        for position in misses:
            simulator.robot.move(position)
            self.assertEqual(simulator.robot.listen(4).kind, "absent")
        self.assertTrue(all(math.dist(miss, vertex) > 1000. for miss in misses for vertex in polygon))
        self.assertIs(narrow_after_miss_pair(polygon, [(0., -100.)], misses), polygon)
        finish = Search.guaranteed_contact(Track(polygon=polygon, positive=[hit], negative=list(misses)), misses[-1])
        self.assertIsNotNone(finish)
        simulator.robot.move(finish.point)
        self.assertEqual(simulator.robot.identify(4), (9., 46.))

    def test_expected_bearing_order_can_go_to_the_more_reliable_side_first(self):
        track = Track(polygon=[(-2., -2.), (2., -2.), (2., 2.), (-2., 2.)], positive=[(100., 0.)])
        position, west, east = (-1., 0.), (-10., 0.), (10., 0.)
        plan = BearingFinish((west, east), 15.8, 20.)
        self.assertEqual(Search.expected_probe_order(track, position, plan, 16.5, False).sites, (east, west))
        self.assertEqual(Search.expected_probe_order(track, position, plan, 16., False).sites, plan.sites)


class ContinuousContactPolicyTests(unittest.TestCase):
    def test_time_through_both_pickups_can_reverse_the_assumed_centre_route(self):
        uncertain = ((1., -.01), (19., -.01), (19., .01), (1., .01))
        known = ((-11., 0.),)
        start = (0., 0.)
        uncertain_first, known_first = contact_pair_orders(start, uncertain, known)
        self.assertIsNotNone(uncertain_first)
        self.assertIsNotNone(known_first)
        self.assertLess(known_first.upper_seconds, uncertain_first.lower_seconds)
        self.assertGreater(uncertain_first.lower_seconds, 19.799)
        self.assertLess(known_first.upper_seconds, 18.201)

    def test_pair_order_solver_needs_guaranteed_single_contact_for_both(self):
        cannot_identify_in_one_stop = ((-23., 0.), (23., 0.))
        self.assertEqual(contact_pair_orders((0., 0.), cannot_identify_in_one_stop, ((-11., 0.),)), (None, None))

    def test_already_in_optical_range_attains_the_direct_path_lower_bound(self):
        polygon = ((-5., -11.), (4., -11.), (4., 11.), (-5., 11.))
        start, onward = (0., 0.), (5., 10.)
        result = contact_through(start, onward, polygon)
        self.assertIsNotNone(result)
        self.assertEqual(result.point, start)
        exact = 5. + max(math.dist(start, v) + math.dist(v, onward) for v in polygon) / 5.
        self.assertLessEqual(result.lower_seconds, exact)
        self.assertGreaterEqual(result.upper_seconds, exact)
        self.assertLess(result.upper_seconds - result.lower_seconds, 1e-8)

    def test_onward_leg_can_change_the_best_identification_position(self):
        polygon = ((-5., -11.), (4., -11.), (4., 11.), (-5., 11.))
        start, onward = (-34., -3.), (50., 40.)
        direct = optical_finish(start, polygon)
        result = contact_through(start, onward, polygon)
        coarse = contact_through(start, onward, polygon, node_limit=0)
        self.assertIsNotNone(direct)
        self.assertIsNotNone(result)
        self.assertIsNotNone(coarse)
        direct_score = 5. + (math.dist(start, direct.point) + max(
            math.dist(direct.point, v) + math.dist(v, onward) for v in polygon)) / 5.
        self.assertTrue(all(math.dist(result.point, v) < 20. for v in polygon))
        self.assertLess(result.upper_seconds, direct_score - .4)
        self.assertLess(result.upper_seconds - result.lower_seconds, .010001)
        self.assertLessEqual(coarse.lower_seconds, result.lower_seconds)
        self.assertGreaterEqual(coarse.upper_seconds, result.upper_seconds)
        self.assertIsNone(contact_through(start, onward, ((-21., 0.), (21., 0.))))

    def test_actual_local_worst_time_accounts_for_the_last_radial_walk(self):
        polygon = ((-30., -2.), (30., -2.), (30., 2.), (-30., 2.))
        west, east = (-15., 0.), (15., 0.)
        result = certified_contact_policy((-40., 0.), polygon, (east, west))
        self.assertIsNotNone(result)
        self.assertTrue(result.optimal_order_proved)
        self.assertEqual(result.sites, (west, east))
        exact = 19. + math.hypot(15., 2.) / 5.
        self.assertLessEqual(result.lower_seconds, exact)
        self.assertGreaterEqual(result.upper_seconds, exact)
        self.assertLess(result.upper_seconds - result.lower_seconds, 1e-5)

    def test_equal_start_does_not_claim_an_order_is_unique(self):
        polygon = ((-30., -2.), (30., -2.), (30., 2.), (-30., 2.))
        result = certified_contact_policy((0., 0.), polygon, ((-15., 0.), (15., 0.)))
        self.assertIsNotNone(result)
        self.assertFalse(result.optimal_order_proved)
        self.assertLess(result.upper_seconds - result.lower_seconds, 1e-5)

    def test_dominance_requires_each_possible_first_hit_to_finish_no_later(self):
        polygon = ((-30., -2.), (30., -2.), (30., 2.), (-30., 2.))
        west, east, irrelevant = (-15., 0.), (15., 0.), (-40., 30.)
        self.assertTrue(contact_dominates((-40., 0.), polygon, (west, east), (irrelevant, west, east)))
        self.assertFalse(contact_dominates((-40., 0.), polygon, (west, east), (east, west)))
        self.assertFalse(contact_dominates((-40., 0.), polygon, (irrelevant,), (west, east)))

    def test_beacon_order_certificate_includes_both_misses_and_the_actual_contact_walk(self):
        polygon = [(-4., 40.), (4., 40.), (4., 90.), (-4., 90.)]
        start = (-50., 65.)
        track = Track(polygon=polygon, axis=(0., 1.), first_station=(0., 0.), positive=[(0., 0.)])
        plan = plan_bearing_finish(start, polygon, track.positive, track.axis, 17.)
        self.assertIsNotNone(plan)
        forward = certified_beacon_time(start, track, plan)
        backward = certified_beacon_time(start, track, replace(plan, sites=plan.sites[::-1]))
        self.assertLess(forward.upper_seconds, backward.lower_seconds)
        self.assertLess(forward.upper_seconds - forward.lower_seconds, 1e-5)
        self.assertGreater(forward.lower_seconds, plan.worst_seconds + 5.)


if __name__ == "__main__":
    unittest.main()
