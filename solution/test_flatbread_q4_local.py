import math
import unittest

from flatbread_q4_local import optical_finish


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


if __name__ == "__main__":
    unittest.main()
