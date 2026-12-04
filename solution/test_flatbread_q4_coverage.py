import unittest

import numpy as np

from flatbread_q4_coverage import SweepCoverage, certifies_arena
from flatbread_search import survey_anchors


class DirectionalCoverageTests(unittest.TestCase):
    def test_opposite_sides_of_one_cut_can_leave_a_heading_unheard(self):
        coverage = SweepCoverage(np.array([[0., 0.]]))
        coverage.add((-100., -700.))
        coverage.add((100., -700.))
        sectors = np.unpackbits(coverage.swept, axis=1)[0]
        self.assertEqual(sectors[89], 0)  # Almost straight north, slightly east.
        self.assertEqual(sectors[269], 1)
        coverage.add((0., 800.))
        self.assertTrue(np.unpackbits(coverage.swept).all())

    def test_minimum_range_and_closed_sectors(self):
        coverage = SweepCoverage(np.array([[0., 0.]]))
        self.assertFalse(coverage.footprint((1000.01, 0.)).any())
        self.assertTrue(np.unpackbits(coverage.footprint((0., 0.))).all())
        self.assertFalse(coverage.swept.any())

    def test_certifies_the_field_with_a_rotated_mesh(self):
        for rotation in (0., 0.319):
            anchors = survey_anchors(4, rotation)
            self.assertTrue(certifies_arena(((0., 0.), *anchors)))
            self.assertFalse(certifies_arena(((0., 0.), *anchors[1:])))
