import math
import unittest

from flatbread_q4_bands import bearing_bands, elementary_intervals


class JointBearingBandTests(unittest.TestCase):
    def test_complete_depth_coverage_includes_both_ends(self):
        polygon = [(140., -26.), (1490., -26.), (1490., 26.), (140., 26.)]
        region = bearing_bands((0., 0.), (1., 0.), polygon)
        self.assertIsNotNone(region)
        intervals = elementary_intervals(region)
        self.assertEqual((intervals[0][0], intervals[-1][1]), (140, 1490))
        for low, high in intervals:
            self.assertTrue(any(band.low <= low and band.high >= high for band in region.bands))
        self.assertTrue(all(band.max_radius_squared < 160**2 for band in region.bands))

    def test_each_band_can_receive_with_either_oblique_facing(self):
        heading = 0.43
        ax, ay = math.cos(heading), math.sin(heading)
        first = (190., 320.)

        def world(depth, cross):
            return first[0] + ax * depth + ay * cross, first[1] + ay * depth - ax * cross

        polygon = [world(depth, cross) for depth, cross in ((200., -20.), (900., -20.),
                                                            (900., 20.), (200., 20.))]
        region = bearing_bands(first, (ax, ay), polygon)
        for band in region.bands:
            depth = float((band.low + band.high) / 2)
            target = world(depth, 15.)
            for angle in range(0, 360, 3):
                direction = math.cos(math.radians(angle)), math.sin(math.radians(angle))

                def forward(point):
                    return sum((a - b) * u for a, b, u in zip(point, target, direction)) >= -1e-9

                if forward(first):
                    self.assertTrue(any(forward(point) and math.dist(point, target) <= 1000.
                                        for point in band.stops))

    def test_shared_sweeps_can_cover_a_band_at_different_depths(self):
        first = (0., 0.)
        near, far = (470., 260.), (490., -310.)
        polygon = [(500., -12.), (850., -12.), (850., 12.), (500., 12.)]
        region = bearing_bands(first, (1., 0.), polygon, shared_stops=(near, far))
        band = next(band for band in region.bands if band.stops == (near, far))
        self.assertEqual((band.low, band.high), (500, 850))
        self.assertLess(band.max_radius_squared, 160**2)

        for x, y in polygon:
            for angle in range(0, 360):
                direction = math.cos(math.radians(angle)), math.sin(math.radians(angle))

                def forward(point):
                    dx, dy = point[0] - x, point[1] - y
                    return dx * direction[0] + dy * direction[1] >= -1e-9

                if forward(first):
                    self.assertTrue(any(forward(point) and math.dist(point, (x, y)) <= 1000.
                                        for point in band.stops))
