import math
import unittest

from flatbread_simulator import ARENA_RADIUS, Flatbread, Scenario, Simulator, generate


class SimulatorTests(unittest.TestCase):
    def test_random_cases_are_reproducible_and_uniform_by_area(self):
        fractions = []
        for seed in range(80):
            for question in (3, 4):
                scenario = generate(question, seed)
                self.assertEqual(scenario, generate(question, seed))
                self.assertTrue(10 <= len(scenario.flatbreads) <= 16)
                self.assertEqual(len({bread.channel for bread in scenario.flatbreads}), len(scenario.flatbreads))
                directed = sum(bread.direction_deg is not None for bread in scenario.flatbreads)
                if question == 3:
                    self.assertEqual(directed, 0)
                else:
                    self.assertTrue(0 < directed < len(scenario.flatbreads))
                fractions.extend((math.hypot(*bread.position) / ARENA_RADIUS)**2 for bread in scenario.flatbreads)
        self.assertAlmostEqual(sum(fractions) / len(fractions), 0.5, delta=0.02)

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
        self.assertEqual(robot.identify(1), (900, 0))


if __name__ == "__main__":
    unittest.main()
