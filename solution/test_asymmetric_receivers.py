"""Functional regression tests for two paid receivers in a first-bearing wedge."""
import math
import unittest

from flatbread_search import _FIRST_BEARING_SLOPE, _opposed_receiver_depth
from flatbread_simulator import Flatbread, Scenario, Simulator


class OpposedReceivers(unittest.TestCase):
    def setUp(self):
        self.a = 310.0 + 38.0j
        self.b = 425.0 - 29.0j
        self.slopes = (-_FIRST_BEARING_SLOPE, _FIRST_BEARING_SLOPE)

    def test_skew_pair_crosses_all_source_rays_before_bound(self):
        limit = _opposed_receiver_depth(self.a, self.b, self.slopes)
        self.assertIsNotNone(limit)
        for i in range(65):
            k = self.slopes[0] + (self.slopes[1]-self.slopes[0])*i/64.
            source = complex(limit, k*limit)
            da = self.a.imag-k*self.a.real
            db = self.b.imag-k*self.b.real
            mid = self.a+(self.b-self.a)*(da/(da-db))
            self.assertAlmostEqual(mid.imag, k*mid.real, places=9)
            self.assertGreater(mid.real, 0)
            self.assertLess(mid.real, source.real)
            self.assertLess(abs(self.a-source), abs(source))
            self.assertLess(abs(self.b-source), abs(source))

    def test_same_side_near_tangent_and_backward_go_to_fallback(self):
        for b in (380.+22j, 380.+1.j*380.*self.slopes[0], -9.-50j):
            self.assertIsNone(_opposed_receiver_depth(self.a,b,self.slopes))

    def query_game(self, source, direction, radius):
        bread = Flatbread(1, (source.real,source.imag), radius, direction)
        robot = Simulator(Scenario(4,1,(bread,))).robot
        result = [robot.listen(1).kind]
        for z in (self.a,self.b):
            robot.move((z.real,z.imag))
            result.append(robot.listen(1).kind)
        return result

    def test_real_double_silence_is_possible_before_bound(self):
        z = 205.+1.7j
        self.assertLess(z.real, _opposed_receiver_depth(self.a,self.b,self.slopes))
        self.assertEqual(self.query_game(z,180.,1000.), ['bearing','absent','absent'])

    def test_full_engine_never_twice_silent_for_far_source_after_hit(self):
        cut = _opposed_receiver_depth(self.a,self.b,self.slopes)
        checked = 0
        for distance in (cut,cut+100.,1050.):
            for slope in (-.017,0.,.017):
                source = distance*complex(1.,slope)
                for heading in [None,*range(0,360,5)]:
                    start, a, b = self.query_game(source,heading,max(1000.,abs(source)+.01))
                    if start == 'absent':
                        continue
                    checked += 1
                    self.assertNotEqual((a,b), ('absent','absent'))
        self.assertGreater(checked, 250)


if __name__ == '__main__':
    unittest.main()
