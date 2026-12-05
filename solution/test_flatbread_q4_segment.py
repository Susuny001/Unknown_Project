import unittest
from fractions import Fraction

from flatbread_q4_exact import Action, ExactTime
from flatbread_q4_segment import closest_detour, plan_one_continuous_region, plan_one_continuous_stop


class ContinuousStopTests(unittest.TestCase):
    def test_choice_of_interior_point_is_made_with_actual_route_neighbours(self):
        actions, answer = plan_one_continuous_stop(
            (0., 3.), (Action((12., 1.), 2, requires=1, service_seconds=5),),
            Action((0., 0.), 1, channels=(1,)), ((0., 0.), (11., 0.)), 3,
        )
        self.assertTrue(answer.optimal)
        self.assertEqual(actions[answer.actions[0].index].point, (9, 0))
        self.assertEqual(answer.time.compare(ExactTime(10, (Fraction(32, 5),))), 0)

    def test_open_endpoint_uses_projection_and_clamps_at_the_boundary(self):
        self.assertEqual(closest_detour((2., 4.), None, (0., 0.), (1., 0.)), (1, 0))
        self.assertEqual(closest_detour((2., 4.), None, (0., 0.), (3., 0.)), (2, 0))

    def test_receiver_moves_into_the_direct_leg_to_a_pending_pickup(self):
        polygon = ((2., 2.), (6., 2.), (6., 4.), (2., 4.))
        actions, answer = plan_one_continuous_region(
            (0., 0.), (Action((10., 6.), 2, service_seconds=5),),
            Action((0., 0.), 1, channels=(2, 3)), polygon, 3,
        )
        self.assertTrue(answer.optimal)
        self.assertEqual(actions[answer.actions[0].index].point, (Fraction(10, 3), 2))
        self.assertEqual(actions[answer.actions[1].index].covers, 2)
        self.assertEqual(answer.time.compare(ExactTime(17, (Fraction(136, 25),))), 0)
