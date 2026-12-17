"""Independent geometric checks on the offline switch certificate."""

import math
import unittest
from cmath import rect
from random import Random

from w_bounds.switches import (
    BANDS, BLIND, OVERHEAD, PER_KM, STEP, TOTAL, WEIGHTS, arcs, mass, pair_bound,
)


class SwitchTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.bands = [tuple(arcs(i, r, u) for r, u, w in WEIGHTS) for i in range(BANDS)]
        cls.sizes = list(map(mass, cls.bands))

    def test_envelopes_contain_direct_hits(self):
        random = Random(953347)
        for i, band in enumerate(self.bands):
            for (r, u, _), intervals in zip(WEIGHTS, band):
                heading = rect(1, -math.radians(u))
                for k in (0., .25, .5, .75, 1.):
                    rho = (i + k) * STEP
                    angle = random.uniform(-math.pi, math.pi)
                    p = rect(rho, -angle) - r
                    if abs(p) <= 1 and (p * heading.conjugate()).real >= -1e-12 * abs(p):
                        self.assertTrue(any(a <= angle <= b for a, b in intervals))

    def test_costs_have_slack(self):
        self.assertGreater(sum(w for _, _, w in WEIGHTS), TOTAL)
        self.assertLess(max(self.sizes), 1 + OVERHEAD)
        self.assertLess(sum(w*math.asin(.02 / r)/math.pi for r, _, w in WEIGHTS), BLIND)
        self.assertGreaterEqual((5 - OVERHEAD)*18 + (3 - .041*200/5 - BLIND)*4,
                                (5 - OVERHEAD)*19)

    def test_intersection_sweep_bounds_direct_circular_overlap(self):
        for i, j in [(0, 0), (2, 7), (3, 45), (12, 17), (64, 64), (93, 96), (108, 111)]:
            upper = pair_bound(i, j, self.bands, self.sizes)
            self.assertLess(upper, OVERHEAD)
            for k in range(51):
                theta = math.pi * k / 50
                total = (self.sizes[i] + self.sizes[j]) / 2
                for first, second, (_, _, w) in zip(self.bands[i], self.bands[j], WEIGHTS):
                    for a, b in first:
                        for c, d in second:
                            for shift in (theta, -theta, theta - math.tau, math.tau - theta):
                                overlap = max(0., min(b, d+shift) - max(a, c+shift))
                                total -= w * overlap / (2 * math.tau)
                gap = STEP * math.hypot(max(0, j-i-1), 2*math.sqrt(i*j)*math.sin(theta/2))
                self.assertLessEqual(total - PER_KM * gap, upper + 1e-8)
