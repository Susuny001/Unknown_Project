"""The paired report must include every game and use the official denominator."""

import unittest

from flatbread_compare import summarize


class ComparisonTests(unittest.TestCase):
    def setUp(self):
        self.rows = [(q, 1, int(i == 1), 0, int(i != 1), score)
                     for q in (3, 4) for i, score in enumerate((301., 0., 303.))]
        self.before = dict(first=19000, rounds=3, rows=self.rows)

    def test_pairing(self):
        rows = self.rows[:]
        rows[2] = (3, 1, 0, 0, 1, 299.)
        result = summarize(rows, 19000, 3, self.before)
        self.assertEqual(result['Q3']['seconds_per_flatbread'], '300.00')
        self.assertEqual(result['Q3']['delta'], -2.)
        self.assertEqual(result['Q3']['paired_se'], 2.)
        self.assertEqual(result['Q3']['faster'], 1)
        self.assertEqual(result['Q4']['delta'], 0.)

    def test_incomplete_maximum_case_and_mispairing(self):
        for bad in ((3, 1, 1, 1, 0, 0.), (3, 1, 0, 0, 1, 255.)):
            rows = self.rows[:]
            rows[1] = bad
            with self.assertRaises(ValueError):
                summarize(rows, 19000, 3, self.before)
        with self.assertRaises(ValueError):
            summarize(self.rows, 19001, 3, self.before)
        with self.assertRaises(ValueError):
            summarize(self.rows[:-1], 19000, 3)
