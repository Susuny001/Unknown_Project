import math
import unittest
from cmath import rect

from flatbread_game import play_game
from flatbread_search import Contact, Pilot, dot
from flatbread_simulator import Flatbread, Scenario, Simulator


class MixedViewTests(unittest.TestCase):
    def test_bracket_straddles_both_extreme_bearings(self):
        for angle in (-1, 0, 1):
            for sign in (-1, 1):
                with self.subTest(angle=angle, side=sign):
                    z = rect(1190., math.radians(angle))
                    # The emitting half-plane ends on the source-to-origin ray.
                    facing = (angle - 90 * sign) % 360
                    bread = Flatbread(1, (z.real, z.imag), 1200., facing)
                    sim = Simulator(Scenario(4, 1, (bread,)))
                    pilot = Pilot(sim.robot, 4)
                    c = Contact(1, 0j, 1+0j, [], 4)
                    first = complex(700, sign * 24)
                    pilot.move(first)
                    self.assertFalse(pilot.probe(c))
                    opposite, cap = pilot.reverse_view(c, first)
                    self.assertLess(cap, z.real)
                    self.assertLess(opposite.imag * sign, 0)
                    pilot.move(opposite)
                    self.assertTrue(pilot.probe(c))

    def test_two_misses_keep_a_near_source(self):
        bread = Flatbread(1, (350., 0.), 1100., 180.)
        pilot = Pilot(Simulator(Scenario(4, 0, (bread,))).robot, 4)
        c = Contact(1, 0j, 1 + 0j, [], 4)
        first = 700 + 24j
        pilot.move(first)
        self.assertFalse(pilot.probe(c))
        opposite, cap = pilot.reverse_view(c, first)
        pilot.move(opposite)
        self.assertFalse(pilot.probe(c))
        self.assertGreater(cap, 350.)
        self.assertLess(cap, 700.)

    def test_refuse_a_miss_with_no_safe_range_or_side(self):
        pilot = Pilot(Simulator(Scenario(4, 0, (Flatbread(1, (800., 0.), 1000.),))).robot, 4)
        c = Contact(1, 0j, 1+0j, [], 4)
        self.assertIsNone(pilot.reverse_view(c, 600 + 1j))
        self.assertIsNone(pilot.reverse_view(c, 800 + 1400j))

    def test_scoring_a_view_does_not_cut_the_polygon(self):
        pilot = Pilot(Simulator(Scenario(4, 0, (Flatbread(1, (800., 0.), 1000.),))).robot, 4)
        c = Contact(1, 0j, 1+0j, [], 4)
        c.update(140j, math.degrees(math.atan2(-140, 800)))
        before = c.poly[:], c.positive[:], c.absent[:], c.aim
        target = pilot.mixed_view(c, 670 + 28j)
        self.assertTrue(math.isfinite(abs(target)))
        self.assertEqual(before, (c.poly, c.positive, c.absent, c.aim))
        self.assertLess(min(dot(z, c.axis) for z in c.poly), 800)

    def test_directional_shadow_regression(self):
        result = play_game(4, 10090)["result"]
        self.assertTrue(result["complete"])
        tries = [a for a in result["actions"] if a["action"] == "identify" and a["channel"] == 18]
        self.assertLessEqual(len(tries), 5)
        self.assertLess(result["time_until_strategy_stops_s"], 5400)
