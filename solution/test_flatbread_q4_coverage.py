import unittest

import numpy as np

from flatbread_q4_coverage import SweepCoverage, certifies_arena, certifies_arena_exact
from flatbread_q4_forecast import SweepForecast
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
            self.assertTrue(certifies_arena_exact(((0., 0.), *anchors)))
            self.assertFalse(certifies_arena(((0., 0.), *anchors[1:])))

    def test_replacement_must_cover_the_continuous_field(self):
        anchors = survey_anchors(4, 0.)
        swept = {(0., 0.), anchors[0]}
        pending = anchors[1:]
        forecast = SweepForecast()
        for point in swept:
            forecast.add(point)
        near = tuple(value * 0.96 for value in anchors[-1])
        far = tuple(value * 0.60 for value in anchors[-1])
        replacement = forecast.replacement(swept, pending, (near,), near, [])
        self.assertIsNotNone(replacement)
        self.assertIn(near, replacement)
        self.assertNotIn(anchors[-1], replacement)
        self.assertTrue(certifies_arena(swept | set(replacement)))
        self.assertIsNone(forecast.replacement(swept, pending, (far,), far, []))

    def test_independent_movement_of_two_receivers_preserves_coverage(self):
        anchors = survey_anchors(4, 0.)
        moving = tuple((point, tuple(value * 0.99 for value in point)) for point in (anchors[-1], anchors[-7]))
        fixed = set(((0., 0.), *anchors)) - {start for start, _ in moving}
        self.assertTrue(certifies_arena_exact(fixed, moving=moving))
        start, _ = moving[0]
        far = tuple(value * 0.60 for value in start)
        self.assertFalse(certifies_arena_exact(fixed, moving=((start, far), moving[1])))
