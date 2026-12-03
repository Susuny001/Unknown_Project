import math
import unittest

from flatbread_q3 import solve_q3
from flatbread_simulator import ARENA_RADIUS, MIN_RECEPTION, Flatbread, Scenario, Simulator


class Question3Tests(unittest.TestCase):
    def test_blind_survey_finds_every_channel_at_minimum_range(self):
        # Obstinate edge targets, a saturated contact reading at the start,
        # and ten unused channels exercise discovery and termination.
        breads = [Flatbread(20, (0., 0.), MIN_RECEPTION)]
        for channel in range(1, 10):
            angle = math.tau * (channel - 0.5) / 9
            radius = ARENA_RADIUS - 1e-6
            point = (radius * math.cos(angle), radius * math.sin(angle))
            breads.append(Flatbread(channel, point, MIN_RECEPTION))
        simulation = Simulator(Scenario(3, 0, tuple(breads)))

        solve_q3(simulation.robot)
        result = simulation.result()

        self.assertTrue(result["complete"])
        self.assertEqual(result["eaten"], 10)
        self.assertEqual(result["uneaten_channels"], [])


if __name__ == "__main__":
    unittest.main()
