import unittest
from itertools import combinations
from unittest.mock import patch
from fractions import Fraction

from solution.minimum_disk import minimum_disk


class MinimumDiskTests(unittest.TestCase):
    def test_grid_prunes_non_extreme_points_exactly(self):
        points = [(x, y) for x in range(-5, 6) for y in range(-5, 6)]
        with patch('solution.minimum_disk.combinations', wraps=combinations) as enum:
            self.assertEqual(minimum_disk(reversed(points)), ((0, 0), 50))
        self.assertEqual([(len(c.args[0]), c.args[1]) for c in enum.call_args_list], [(4, 2), (4, 3)])

    def test_concave_cloud_does_not_change_rational_support(self):
        cloud = [(-1, 0), (1, 0), (0, '3/2'), ('1/4', '1/4'), (0, 1), (0, '1/2'), (1, 0)]
        self.assertEqual(minimum_disk(cloud), ((0, Fraction(5, 12)), Fraction(169, 144)))

    def test_empty_and_repeated_point(self):
        self.assertIsNone(minimum_disk([]))
        self.assertEqual(minimum_disk([(2, 3), (2, 3)]), ((2, 3), 0))

    def test_collinear_rational_points(self):
        self.assertEqual(
            minimum_disk([(1, "1/3"), (0, "1/3"), (3, "1/3")]),
            ((Fraction(3, 2), Fraction(1, 3)), Fraction(9, 4)),
        )

    def test_acute_triangle_needs_three_boundary_points(self):
        self.assertEqual(
            minimum_disk([(-1, 0), (1, 0), (0, "3/2")]),
            ((0, Fraction(5, 12)), Fraction(169, 144)),
        )

    def test_obtuse_triangle_uses_diameter_pair(self):
        self.assertEqual(
            minimum_disk([(-2, 0), (2, 0), (0, 1)]),
            ((0, 0), 4),
        )

    def test_every_input_must_be_covered(self):
        self.assertEqual(
            minimum_disk([(-1, -1), (-1, 1), (1, -1), (1, 1), (0, 0), (5, 0)]),
            ((Fraction(23, 12), 0), Fraction(1369, 144)),
        )


if __name__ == "__main__":
    unittest.main()
