import unittest

from solution.question1_polygon import analyze_halfplanes


class PolygonTests(unittest.TestCase):
    def test_triangle_requires_larger_disk(self):
        result = analyze_halfplanes([(0, -1, 0), (-3, 2, 3), (3, 2, 3)])
        self.assertEqual(result["diameter_squared"], "4")
        self.assertEqual(result["diameter_disk_center"], ["0", "0"])
        self.assertFalse(result["diameter_disk_covers"])
        self.assertEqual(result["outside_vertices"], [["0", "3/2"]])

    def test_rectangle_fits_diameter_disk(self):
        result = analyze_halfplanes([(1, 0, 2), (-1, 0, 0), (0, 1, 1), (0, -1, 0)])
        self.assertEqual(result["diameter_squared"], "5")
        self.assertTrue(result["diameter_disk_covers"])

    def test_segment_and_point(self):
        segment = [(1, 0, "1/3"), (-1, 0, "-1/3"), (0, 1, "1/2"), (0, -1, 0)]
        result = analyze_halfplanes(segment)
        self.assertEqual(result["vertices"], [["1/3", "0"], ["1/3", "1/2"]])
        self.assertEqual(result["diameter_squared"], "1/4")
        point = analyze_halfplanes([*segment, (0, 1, 0)])
        self.assertEqual(point["vertices"], [["1/3", "0"]])
        self.assertEqual(point["diameter_squared"], "0")

    def test_empty_parallel_and_constant_constraints(self):
        self.assertEqual(analyze_halfplanes([(1, 0, 0), (-1, 0, -1)]), {"status": "empty"})
        self.assertEqual(analyze_halfplanes([(0, 0, -1)]), {"status": "empty"})

    def test_unbounded_intersection_with_and_without_vertices(self):
        cases = [
            [],
            [(1, 0, -1)],
            [(1, 0, 2), (-1, 0, -1)],
            [(1, 0, 2), (-1, 0, -2)],
            [(1, 0, -2), (0, 1, -1)],
        ]
        for constraints in cases:
            with self.subTest(constraints=constraints):
                self.assertEqual(analyze_halfplanes(constraints), {"status": "unbounded"})


if __name__ == "__main__":
    unittest.main()
