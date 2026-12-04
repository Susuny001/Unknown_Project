import unittest
from fractions import Fraction

from flatbread_q4_probability import detection_mass_bounds, shorter_discovery_wait_after


class DirectionalProbabilityTests(unittest.TestCase):
    def test_center_probability_contains_closed_form_mixed_prior(self):
        report = detection_mass_bounds((), ((0., 0.),), depth=5)
        low, high = report.conditional()[0]
        expected = Fraction(1000**2 + 1000*1500 + 1500**2, 4 * 1800**2)
        self.assertLess(low, expected)
        self.assertLess(expected, high)

    def test_previous_station_and_station_out_of_range_add_no_mass(self):
        prior = ((0., 0.),)
        report = detection_mass_bounds(prior, ((0., 0.), (10000., 0.)), depth=4)
        self.assertEqual(report.new_hits, ((0, 0), (0, 0)))

    def test_longer_approach_has_a_provable_discovery_deadline(self):
        deadline = shorter_discovery_wait_after(Fraction(10), Fraction(5),
                                                Fraction(1, 2), Fraction(1, 4), range(1, 2))
        self.assertEqual(deadline, 15)
