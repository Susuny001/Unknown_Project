"""Q3 free-station geometry; no official evaluation seeds are used here."""
import cmath
import math
import random
import unittest

from flatbread_search import _Q3_REACH, _q3_boundary_ray, _q3_farthest, _q3_residual_boundary


class ResidualSiteTests(unittest.TestCase):
    def test_uncovered_whole_field_and_covered_field(self):
        boundary = _q3_residual_boundary([])
        self.assertGreaterEqual(len(boundary), 4)
        self.assertGreater(_q3_farthest(boundary, 0j), _Q3_REACH)
        layout = [0j] + [cmath.rect(1230, math.tau*j/6) for j in range(6)]
        self.assertEqual(_q3_residual_boundary(layout), [])

    def test_replacing_any_original_site(self):
        rng = random.Random(941733)
        sites = [0j] + [cmath.rect(1230, math.tau*j/6) for j in range(6)]
        for i, site in enumerate(sites):
            others = sites[:i]+sites[i+1:]
            boundary = _q3_residual_boundary(others)
            self.assertTrue(boundary)
            self.assertLessEqual(_q3_farthest(boundary, site), _Q3_REACH)
            for _ in range(24):
                target = site+cmath.rect(rng.uniform(20, 910), rng.random()*math.tau)
                replacement = _q3_boundary_ray(boundary, site, target)
                self.assertLessEqual(_q3_farthest(boundary, replacement), _Q3_REACH+1.e-6)
                self.assertFalse(_q3_residual_boundary(others+[replacement]))


if __name__ == "__main__":
    unittest.main()
