import unittest
from fractions import Fraction

from flatbread_q4_continuous import plan_closing_sweep, plan_closing_sweep_with_pickups
from flatbread_q4_coverage import certifies_arena_exact
from flatbread_q4_exact import ExactTime
from flatbread_search import survey_anchors


class ContinuousClosingSweepTests(unittest.TestCase):
    def test_the_last_receiver_can_move_outside_the_supplied_candidates(self):
        origin, start, old = (0., 0.), (1710., 0.), (1880., 0.)
        surveyed = (origin, *survey_anchors(4, 0.)[1:])
        result = plan_closing_sweep(start, surveyed, old, box_limit=32)
        self.assertLess(result.upper_square_m, 170**2)
        self.assertLessEqual(result.lower_square_m, result.upper_square_m)
        self.assertTrue(certifies_arena_exact((*surveyed, result.point)))
        self.assertNotIn(result.point, (*surveyed, old))

    def test_zero_travel_is_the_exact_optimum_if_the_current_stop_closes_the_field(self):
        anchors = survey_anchors(4, 0.)
        result = plan_closing_sweep(anchors[0], ((0., 0.), *anchors[1:]), anchors[0], box_limit=1)
        self.assertEqual(result.point, anchors[0])
        self.assertEqual((result.lower_square_m, result.upper_square_m), (0, 0))

    def test_a_sweep_on_the_way_to_pickup_attains_the_unrestricted_bound(self):
        anchors = survey_anchors(4, 0.)
        prior = ((0., 0.), *anchors[1:])
        start, target = (1980., -200.), (1750., 200.)
        result = plan_closing_sweep_with_pickups(start, prior, anchors[0], (target,), (2, 3), box_limit=0)
        self.assertTrue(result.route.optimal)
        sweep, pickup = (result.actions[step.index] for step in result.route.actions)
        self.assertTrue(certifies_arena_exact((*prior, sweep.point)))
        self.assertEqual(pickup.point, target)
        direct = ExactTime(17, (Fraction(230**2 + 400**2, 25),))
        self.assertEqual(result.route.time.compare(direct), 0)
        self.assertGreater(result.more_sweeps_lower.compare(direct), 0)
