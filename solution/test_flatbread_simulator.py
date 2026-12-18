import math
import unittest

from flatbread_simulator import ARENA_RADIUS, SPEED, TIME_LIMITS, Flatbread, Scenario, Simulator, generate


class SimulatorTests(unittest.TestCase):
    def test_interrupted_game_keeps_the_last_successful_bite_separate(self):
        scenario = Scenario(4, 0, (Flatbread(1, (0., 0.), 1000.), Flatbread(2, (100., 0.), 1000.)))
        simulation = Simulator(scenario)
        robot = simulation.robot
        robot.listen(1)
        self.assertIsNone(simulation.result()["collection_time_s"])
        self.assertIsNone(simulation.result()["seconds_per_flatbread_to_last_bite"])
        robot.identify(1)
        self.assertTrue(robot.eat(1))
        robot.move((200., 0.))
        report = simulation.result()
        self.assertEqual(report["collection_time_s"], 10.)
        self.assertEqual(report["seconds_per_flatbread_to_last_bite"], 5.)
        self.assertEqual(report["time_until_strategy_stops_s"], 50.)
        self.assertFalse(report["passes"])

    def test_acceptance_requires_full_collection_strictly_below_the_limit(self):
        self.assertEqual(TIME_LIMITS, {3: 150, 4: 250})
        for question, limit in TIME_LIMITS.items():
            for seconds in (limit - 0.5, limit, limit + 0.5):
                with self.subTest(question=question, seconds=seconds):
                    simulation = Simulator(Scenario(question, 0, (Flatbread(1, (0., 0.), 1000.),)))
                    robot = simulation.robot
                    robot.move(((seconds - 5) * SPEED / 2, 0.))
                    robot.move((0., 0.))
                    self.assertFalse(simulation.result()["passes"])
                    robot.identify(1)
                    self.assertTrue(robot.eat(1))
                    self.assertEqual(simulation.result()["seconds_per_flatbread"], seconds)
                    self.assertEqual(simulation.result()["passes"], seconds < limit)

    def test_random_cases_are_reproducible_and_uniform_by_area(self):
        fractions = []
        directional_counts = []
        for seed in range(63000, 63080):
            for question in (3, 4):
                scenario = generate(question, seed)
                self.assertEqual(scenario, generate(question, seed))
                self.assertTrue(10 <= len(scenario.flatbreads) <= 16)
                self.assertEqual(len({bread.channel for bread in scenario.flatbreads}), len(scenario.flatbreads))
                directed = sum(bread.direction_deg is not None for bread in scenario.flatbreads)
                if question == 3:
                    self.assertEqual(directed, 0)
                else:
                    directional_counts.append((directed, len(scenario.flatbreads)))
                fractions.extend((math.hypot(*bread.position) / ARENA_RADIUS)**2 for bread in scenario.flatbreads)
        self.assertAlmostEqual(sum(fractions) / len(fractions), 0.5, delta=0.02)
        self.assertTrue(any(abs(2 * directed - total) > 1 for directed, total in directional_counts))
        directional_fraction = sum(n for n, _ in directional_counts) / sum(total for _, total in directional_counts)
        self.assertAlmostEqual(directional_fraction, 0.5, delta=0.05)

    def test_binomial_mix_allows_both_extremes(self):
        self.assertTrue(all(bread.direction_deg is not None for bread in generate(4, 66823).flatbreads))
        self.assertTrue(all(bread.direction_deg is None for bread in generate(4, 76736).flatbreads))

    def test_counts_every_action_until_contact_and_keeps_verification_separate(self):
        sim = Simulator(Scenario(3, 10, (Flatbread(2, (3, 4), 1000),)), log=True)
        robot = sim.robot
        self.assertEqual(robot.listen(2).kind, "strong")
        self.assertEqual(robot.listen(2).kind, "strong")
        point = robot.identify(2)
        self.assertEqual(point, (3, 4))
        self.assertFalse(robot.eat(2))
        robot.move(point)
        self.assertTrue(robot.eat(2))
        self.assertEqual(robot.listen(2).kind, "absent")
        report = sim.result()
        self.assertEqual(report["collection_time_s"], 19)
        self.assertEqual(report["time_until_strategy_stops_s"], 24)
        self.assertEqual(report["seconds_per_flatbread"], 24)
        self.assertEqual(report["seconds_per_flatbread_to_last_bite"], 19)
        self.assertEqual(report["seconds_per_flatbread_until_stop"], 24)
        self.assertEqual(sum(report["action_seconds"].values()), 19)
        self.assertEqual(report["fraction_eaten"], 1)

    def test_direction_range_boundary_and_fixed_errors(self):
        robot = Simulator(Scenario(4, 17, (Flatbread(1, (900, 0), 1000, 0),))).robot
        self.assertEqual(robot.listen(1).kind, "absent")
        robot.move((900, 1000))
        first = robot.listen(1)
        self.assertEqual(first.kind, "bearing")
        self.assertTrue(269 <= first.bearing_deg <= 271)
        self.assertEqual(first, robot.listen(1))
        robot.move((1920, 0))
        self.assertEqual(robot.listen(1).kind, "absent")
        robot.move((880, 0))
        self.assertEqual(robot.listen(1).kind, "absent")
        robot.move((897, 0))
        self.assertEqual(robot.listen(1).kind, "absent")
        self.assertEqual(robot.identify(1), (900, 0))


if __name__ == "__main__":
    unittest.main()
