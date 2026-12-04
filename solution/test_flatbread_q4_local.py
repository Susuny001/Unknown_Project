import math
import unittest

from flatbread_q4_local import (
    bearing_gap_interval, optical_finish, optimize_bearing_transect, plan_bearing_finish, smallest_bearing_disk,
)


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


if __name__ == "__main__":
    unittest.main()
