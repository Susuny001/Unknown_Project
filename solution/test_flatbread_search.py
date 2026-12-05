import unittest
from unittest.mock import patch

from flatbread_benchmark import evaluate
from flatbread_route import plan_confirmation_route
from flatbread_search import DirectionalCover, Search, Track, covered_omni, solve, survey_anchors
from flatbread_simulator import Flatbread, Scenario, Simulator, generate


class FlatbreadSearchTests(unittest.TestCase):
    def test_benchmark_acceptance_defaults_to_strategy_stop(self):
        scenario = Scenario(4, 0, (Flatbread(1, (0., 0.), 1000.),))

        def collect_and_confirm(robot, question):
            robot.identify(1)
            robot.eat(1)
            robot.move((1300., 0.))

        with patch("flatbread_benchmark.generate", return_value=scenario), patch(
            "flatbread_benchmark.solve", side_effect=collect_and_confirm
        ):
            formal = evaluate(4, 0, 1)["cases"][0]
            comparison = evaluate(4, 0, 1, clock="last-bite")["cases"][0]
        self.assertTrue(formal["complete"])
        self.assertEqual((formal["acceptance_clock"], formal["seconds_per_flatbread"]), ("stop", 265.))
        self.assertFalse(formal["passes"])
        self.assertEqual(comparison["seconds_per_flatbread"], 5.)
        self.assertTrue(comparison["passes"])

    def test_omnidirectional_anchors_cover_all_sectors(self):
        for rotation in (0., 0.25, 1.4):
            self.assertTrue(covered_omni({(0., 0.), *survey_anchors(3, rotation)}))

    def test_directional_prior_intersects_unobserved_half_circles(self):
        cover = DirectionalCover(size=1)
        cover.x[0] = cover.y[0] = 0.
        cover.add((100., 0.))
        self.assertAlmostEqual(float(cover.remaining[0]), 0.25)
        self.assertAlmostEqual(cover.gain((0., 100.)), 0.125)
        cover.add((0., 100.))
        self.assertAlmostEqual(float(cover.remaining[0]), 0.125)
        cover.add((-100., 0.))
        self.assertAlmostEqual(float(cover.remaining[0]), 0.)

    def test_late_survey_ranks_multiple_complete_receivers_by_travel(self):
        cover = DirectionalCover(size=1)
        cover.x[0] = cover.y[0] = 0.
        cover.add((-100., 300.))
        cover.add((-100., -300.))
        near, far = (100., 0.), (600., 0.)
        self.assertAlmostEqual(cover.gain(near), float(cover.remaining[0]))
        self.assertAlmostEqual(cover.gain(far), float(cover.remaining[0]))
        for stations in ((near, far), (far, near)):
            self.assertEqual(cover.choose_late_survey((0., 100.), stations, 60.), near)

    def test_outward_beacon_on_the_arena_boundary_is_collected(self):
        scenario = Scenario(4, 5, (Flatbread(1, (1800., 0.), 1000., 0.),
                                    Flatbread(9, (-500., 100.), 1000.)))
        simulation = Simulator(scenario)
        solve(simulation.robot, 4)
        self.assertTrue(simulation.result()["complete"])

    def test_all_directional_cases_still_have_full_coverage(self):
        simulation = Simulator(generate(4, 3444))
        solve(simulation.robot, 4)
        self.assertTrue(simulation.result()["complete"])

    def test_weak_directional_bearings_do_not_trigger_a_long_optical_sweep(self):
        simulation = Simulator(generate(4, 49657297535207), log=True)
        solve(simulation.robot, 4)
        result = simulation.result()
        attempts = [action for action in result["actions"]
                    if action["action"] == "identify" and action["channel"] == 6]
        self.assertTrue(result["complete"])
        self.assertLessEqual(len(attempts), 3)

    def test_extra_localization_preserves_the_historical_times_on_regression_cases(self):
        for seed in (24367, 24477):
            with self.subTest(seed=seed):
                simulation = Simulator(generate(4, seed))
                solve(simulation.robot, 4)
                result = simulation.result()
                self.assertTrue(result["complete"])
                self.assertLessEqual(result["seconds_per_flatbread_to_last_bite"], 300)

    def test_directional_pair_needs_two_negative_observations_to_exclude_far_points(self):
        origin, positive, negative = (0., 0.), (800., -150.0001), (800., 150.0001)
        polygon = [(700., -10.), (900., -10.), (900., 10.), (700., 10.)]
        track = Track(polygon=polygon.copy(), axis=(1., 0.), first_station=origin,
                      positive=[origin, positive], negative=[negative], observed={origin, positive, negative})
        simulation = Simulator(Scenario(4, 0, (Flatbread(1, (850., 0.), 1000., 180.),)))
        Search(simulation.robot, 4).directional_pair(1, track)
        self.assertEqual(track.polygon, polygon)

    def test_confirmation_route_uses_the_best_open_first_stop(self):
        stations = [(2., 0.), (-3., 0.), (6., 0.)]
        route, proved = plan_confirmation_route((0., 0.), stations)
        self.assertTrue(proved)
        self.assertEqual(route, [(-3., 0.), (2., 0.), (6., 0.)])

    def test_long_directional_confirmation_does_not_change_collection_time(self):
        simulation = Simulator(generate(4, 259434475436419), log=True)
        solve(simulation.robot, 4)
        result = simulation.result()
        self.assertEqual(result["eaten"], result["total"])
        self.assertEqual(result["total"], 10)
        last_bite = max(action["elapsed_s"] for action in result["actions"]
                        if action["action"] == "eat" and action["result"])
        self.assertEqual(result["collection_time_s"], last_bite)
        self.assertLessEqual(last_bite, 2642.649025809641)
        confirmation_time = result["time_until_strategy_stops_s"] - result["collection_time_s"]
        self.assertLess(confirmation_time, 7500.)

    def test_blind_strategies_collect_all_flatbreads_in_sample_cases(self):
        for question in (3, 4):
            for seed in (1, 3, 12):
                with self.subTest(question=question, seed=seed):
                    simulation = Simulator(generate(question, seed))
                    solve(simulation.robot, question)
                    result = simulation.result()
                    self.assertTrue(result["complete"])
                    self.assertAlmostEqual(sum(result["action_seconds"].values()), result["collection_time_s"])


if __name__ == "__main__":
    unittest.main()
