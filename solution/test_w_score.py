import unittest

from w_score import score, summary


class ScoringTests(unittest.TestCase):
    def test_stop_and_equal_game_weight(self):
        rows = [score((4, seed)) for seed in range(10)]
        report = summary(rows)
        self.assertEqual(report["non16"], 7)
        self.assertEqual(report["missed_seeds"], [])
        expected = sum(r["stop"] / r["total"] for r in rows if r["total"] < 16) / 7
        self.assertAlmostEqual(report["mean"], expected)
        self.assertAlmostEqual(sum(report["seconds_per_item"].values()), expected)

    def test_missed_maximum_invalidates_entire_batch(self):
        regular = score((3, 1))
        maximum = score((3, 0))
        self.assertEqual(maximum["total"], 16)
        self.assertIsNone(summary([maximum])["mean"])
        maximum["eaten"] -= 1
        report = summary([regular, maximum])
        self.assertIsNone(report["mean"])
        self.assertEqual(report["missed_seeds"], [0])
