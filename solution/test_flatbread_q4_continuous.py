import unittest

from flatbread_q4_continuous import plan_closing_sweep
from flatbread_q4_coverage import certifies_arena_exact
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
