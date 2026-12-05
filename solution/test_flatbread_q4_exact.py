import unittest
from fractions import Fraction
from itertools import permutations

from flatbread_q4_coverage import certifies_arena_exact
from flatbread_q4_exact import Action, ExactTime, Implication, plan_exact_coverage_route, plan_exact_route
from flatbread_q4_path import mandatory_open_path
from flatbread_search import survey_anchors


class ExactRouteTests(unittest.TestCase):
    def test_budget_keeps_a_feasible_full_cover_as_an_upper_bound(self):
        origin = (0., 0.)
        basis = (origin, *survey_anchors(4, 0.))
        candidates = (*basis, *((8000., float(index)) for index in range(10)))
        actions = tuple(Action(point, 0, channels=(2, 3)) for point in candidates)
        report = plan_exact_coverage_route(origin, actions, 0, frozenset(range(len(actions))), state_limit=1, witness_limit=1,
                                           cover_basis=frozenset(range(len(basis))))
        self.assertTrue(report.field_covered)
        self.assertFalse(report.route.optimal)
        self.assertLessEqual(report.route.expanded_states, 1)
        used = tuple(actions[step.index].point for step in report.route.actions)
        self.assertTrue(certifies_arena_exact(used))

    def test_a_verified_cover_survives_a_limited_search_over_more_candidates(self):
        origin = (0., 0.)
        points = (origin, *survey_anchors(4, 0.))
        original = tuple(Action(point, 0, channels=(2, 3)) for point in points)
        cover = frozenset(range(len(original)))
        established = plan_exact_coverage_route(origin, original, 0, cover).route
        self.assertTrue(established.optimal)
        extra = (Action((1880., 0.), 0, channels=(2, 3)),)
        available = (*original, *extra)
        expanded_cover = frozenset(range(len(available)))
        limited = plan_exact_coverage_route(origin, available, 0, expanded_cover, state_limit=1, witness_limit=1,
                                            incumbent=established.actions)
        self.assertTrue(limited.field_covered)
        self.assertFalse(limited.route.optimal)
        self.assertLessEqual(limited.route.time.compare(established.time), 0)
        self.assertLessEqual(limited.route.lower_units, limited.route.time.bounds()[1])

    def test_compare_equal_radicals_and_distinguish_close_times(self):
        self.assertEqual(ExactTime(0, (Fraction(18),)).compare(ExactTime(0, (Fraction(2), Fraction(8)))), 0)
        slower = ExactTime(0, (Fraction(25, 9) + Fraction(1, 10**100),))
        faster = ExactTime(1, (Fraction(4, 9),))
        self.assertGreater(slower.compare(faster), 0)
        self.assertLess(faster.compare(slower), 0)

    def test_choose_sweep_site_and_legal_open_order_together(self):
        actions = (
            Action((20., 0.), 1, channels=(5, 6)),
            Action((0., 15.), 1, channels=(5, 6)),
            Action((18., 0.), 2, channels=(6, 7)),
            Action((17., 0.), 4, requires=2, service_seconds=5),
        )
        proof = plan_exact_route((0., 0.), actions, 7)
        self.assertTrue(proof.optimal)
        self.assertEqual(tuple(action.index for action in proof.actions), (2, 3, 0))
        self.assertEqual(proof.actions[0].channels, (7, 6))
        self.assertEqual(proof.actions[2].channels, (6, 5))
        expected = ExactTime(32, (Fraction(4, 25),))
        self.assertEqual(proof.time.compare(expected), 0)

    def test_cross_region_pickups_share_the_route_with_the_last_outer_probe(self):
        # Observed candidate centres and survey sites after action 352 in
        # development replay 64124, before channel 13 had been heard.
        start = (561.8206360827628, -1484.6463551185846)
        channels = (8, 13, 16, 19, 20)
        actions = (
            Action((510.5873450148368, -650.2691568523019), 1, service_seconds=5),
            Action((173.70440831511846, -739.2961502046081), 2, service_seconds=5),
            Action((-205.28439557623548, -86.38385393547381), 4, service_seconds=5),
            Action((1486.210603123338, -1126.677879060277), 8, channels=channels),
        )
        open_order = plan_exact_route(start, actions, 15)
        retained_survey = Action((1700., -550.), 16, requires=15, channels=channels)
        continued = plan_exact_route(start, (*actions, retained_survey), 31)
        self.assertTrue(open_order.optimal)
        self.assertTrue(continued.optimal)
        self.assertEqual(tuple(step.index for step in open_order.actions), (3, 0, 1, 2))
        self.assertEqual(tuple(step.index for step in continued.actions), (1, 2, 0, 3, 4))

    def test_limited_search_distinguishes_incomplete_and_impossible_routes(self):
        actions = (
            Action((20., 0.), 1, channels=(5, 6)),
            Action((22., 0.), 1, channels=(5, 6)),
            Action((0., 15.), 2, requires=1, service_seconds=5),
            Action((0., 16.), 2, requires=1, service_seconds=5),
            Action((30., 30.), 4, requires=2, service_seconds=5),
        )
        attempt = plan_exact_route((0., 0.), actions, 7, state_limit=1)
        self.assertFalse(attempt.optimal)
        self.assertIsNotNone(attempt.lower_units)
        impossible = plan_exact_route((0., 0.), actions, 15)
        self.assertTrue(impossible.optimal)
        self.assertIsNone(impossible.time)

    def test_uncovered_heading_drives_exact_replacement_of_an_outer_stop(self):
        anchors = survey_anchors(4, 0.)
        swept = (0., 0.), *anchors[1:]
        actions = (
            Action(anchors[0], 0, channels=(2, 3)),
            Action((1880., 0.), 0, channels=(2, 3)),
            Action((1750., 0.), 1, service_seconds=5),
        )
        result = plan_exact_coverage_route((1700., 0.), actions, 1, frozenset((0, 1)), swept)
        self.assertTrue(result.field_covered)
        self.assertTrue(result.route.optimal)
        self.assertTrue(result.witnesses)
        self.assertEqual([step.index for step in result.route.actions], [2, 0])
        self.assertTrue(all(not any(witness.receives_at(site) for site in swept) for witness in result.witnesses))

    def test_joint_bearing_can_satisfy_pickup_prerequisite_in_either_order(self):
        actions = (
            Action((-10., 0.), 1, channels=(2,)),
            Action((10., 0.), 2, channels=(2,)),
            Action((11., 0.), 8, requires=4, service_seconds=5),
        )
        rule = Implication(3, 4)
        answer = plan_exact_route((12., 0.), actions, 8, implications=(rule,))
        self.assertTrue(answer.optimal)
        self.assertEqual([step.index for step in answer.actions], [1, 0, 2])
        continued = plan_exact_route((12., 0.), actions, 8, implications=(rule,), completed=2)
        self.assertTrue(continued.optimal)
        self.assertEqual([step.index for step in continued.actions], [0, 2])

    def test_mandatory_path_solver_compares_integer_bound_to_exact_time(self):
        points = tuple((float(index), 0.) for index in range(1, 14))
        actions = tuple(Action(point, 1 << index, channels=(1, 2)) for index, point in enumerate(points))
        result = plan_exact_route((0., 0.), actions, (1 << len(actions)) - 1)
        self.assertTrue(result.optimal)
        self.assertEqual(tuple(step.index for step in result.actions), tuple(range(len(actions))))
        self.assertEqual(result.time.compare(ExactTime(145, (Fraction(9, 25),))), 0)

    def test_integer_tree_certificate_matches_all_open_orders(self):
        points = ((2, 1), (5, 16), (-1, 0), (0, 3), (-1, -7), (6, 7), (8, -3))
        solution = mandatory_open_path(points, None)
        self.assertTrue(solution.proved)
        order = solution.order
        self.assertEqual(set(order), set(range(len(points))))

        def travel(order):
            squares = tuple(Fraction(sum((x-y)**2 for x, y in zip(points[a], points[b])), 25)
                            for a, b in zip(order, order[1:]))
            return ExactTime(0, squares)

        result = travel(order)
        self.assertEqual(order[0], 0)
        self.assertTrue(all(result.compare(travel((0, *end))) <= 0 for end in permutations(range(1, len(points)))))
