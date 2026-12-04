import math
import unittest
from itertools import permutations

from flatbread_q3_global import (
    StopSite, plan_fixed_sites, plan_one_survey, plan_one_survey_sites, plan_two_surveys, uncovered_point,
)
from flatbread_search import ring
from flatbread_simulator import MIN_RECEPTION


class GlobalSurveyTests(unittest.TestCase):
    def setUp(self):
        regular = ring(6, 1130.)
        self.remaining_station = regular[0]
        self.already_scanned = {(0., 0.), *regular[1:]}

    def test_location_improves_even_when_no_pickups_are_pending(self):
        plan = plan_one_survey((0., 0.), [], [0], self.already_scanned, self.remaining_station)
        self.assertIsNotNone(plan)
        self.assertEqual(plan.order, (0,))
        self.assertLess(plan.upper_m, 1117.)
        self.assertLessEqual(plan.upper_m - plan.lower_m, 1.)
        self.assertIsNone(uncovered_point(self.already_scanned | {plan.station}, MIN_RECEPTION))

    def test_joint_order_and_location_respect_required_bearing(self):
        position = (0., 0.)
        jobs = [(300., 600.), (785., -400.), (-150., 700.)]
        plan = plan_one_survey(position, jobs, [0, 1, 0, 0], self.already_scanned, self.remaining_station)
        self.assertIsNotNone(plan)
        self.assertLess(plan.order.index(0), plan.order.index(1))
        self.assertLessEqual(plan.upper_m - plan.lower_m, 1.)
        self.assertIsNone(uncovered_point(self.already_scanned | {plan.station}, MIN_RECEPTION))
        stops = jobs + [plan.station]

        def distance(order):
            chain = [position, *(stops[index] for index in order)]
            return sum(math.dist(a, b) for a, b in zip(chain, chain[1:]))

        legal = (order for order in permutations(range(len(stops))) if order.index(0) < order.index(1))
        self.assertAlmostEqual(distance(plan.order), min(map(distance, legal)))

    def test_infeasible_incumbent_is_not_returned_as_a_certificate(self):
        self.assertIsNone(plan_one_survey((0., 0.), [], [0], self.already_scanned, (0., 0.)))

    def test_joint_order_chooses_a_farther_bearing_site_that_lies_on_the_route(self):
        tasks = [[StopSite((75., 20.), 6.), StopSite((180., 0.), 6.)],
                 [StopSite((200., 0.), 5.)], [StopSite((60., 0.), 5.)]]
        plan = plan_fixed_sites((0., 0.), tasks, [0, 1, 0])
        self.assertIsNotNone(plan)
        seconds, order = plan
        self.assertEqual(order, ((2, 0), (0, 1), (1, 0)))
        self.assertAlmostEqual(seconds, 56.)

    def test_selects_bearing_site_jointly_with_a_continuous_survey(self):
        tasks = [[(700., 200.), (1000., 0.)], [(1450., 0.)]]
        plan = plan_one_survey_sites(
            (0., 0.), tasks, [0, 1, 0], self.already_scanned, self.remaining_station,
        )
        self.assertIsNotNone(plan)
        self.assertEqual(plan.order, (0, 2, 1))
        self.assertEqual(plan.choices, (1, 0, 0))
        self.assertLessEqual(plan.upper_m - plan.lower_m, 1.)
        self.assertIsNone(uncovered_point(self.already_scanned | {plan.station}, MIN_RECEPTION))

    def test_joint_search_closes_two_opposite_coverage_gaps(self):
        stations = ring(6, 1130.)
        scanned = {(0., 0.), *(stations[index] for index in (1, 2, 4, 5))}
        plan = plan_two_surveys((0., 0.), [], [], scanned, (stations[0], stations[3]))
        self.assertIsNotNone(plan)
        self.assertEqual(set(plan.order), {0, 1})
        self.assertLess(plan.upper_m, 3390.)
        self.assertLessEqual(plan.upper_m - plan.lower_m, 1.)
        self.assertIsNone(uncovered_point(scanned | set(plan.stations), MIN_RECEPTION))

    def test_two_surveys_require_evidence_that_one_cannot_suffice(self):
        self.assertIsNone(plan_two_surveys((0., 0.), [], [], self.already_scanned,
                                          (self.remaining_station, (0., 0.))))


if __name__ == "__main__":
    unittest.main()
