import unittest
from fractions import Fraction

from question2_certify import StationBox, certify_box


class StationBoxTests(unittest.TestCase):
    def test_threshold_for_every_point_and_its_mirror(self):
        box = StationBox(548, 549, 833, 834)
        options = {"segments": 16, "threshold": Fraction(57)}
        right = certify_box(1500, box, Fraction(1, 100), **options)
        left = certify_box(1500, box.reflected(), Fraction(1, 100), **options)

        self.assertLessEqual(right.upper_squared, 57**2)
        self.assertGreater(right.lower_squared, 55**2)
        self.assertEqual((right.lower_squared, right.upper_squared),
                         (left.lower_squared, left.upper_squared))
        self.assertEqual((-right.witness_station[0], right.witness_station[1]), left.witness_station)

    def test_rejects_a_box_with_an_invalid_corner(self):
        with self.assertRaisesRegex(ValueError, "reception guarantee"):
            certify_box(1500, StationBox(520, 700, 805, 825), Fraction(1, 100))

    def test_refutes_a_threshold_using_a_feasible_reading(self):
        result = certify_box(1500, StationBox(548, 549, 833, 834), Fraction(1, 100),
                             segments=16, threshold=Fraction(50))
        self.assertGreater(result.lower_squared, 50**2)
        self.assertLessEqual(result.lower_squared, result.upper_squared)


if __name__ == "__main__":
    unittest.main()
