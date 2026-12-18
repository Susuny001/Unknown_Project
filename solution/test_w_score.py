import unittest

from flatbread_official import FIRST_SEED, LAST_SEED, aggregate
from w_score import score, summary


class ScoringTests(unittest.TestCase):
    def test_stop_and_equal_game_weight(self):
        rows = [score((4, seed)) for seed in range(61110, 61120)]
        report = summary(rows)
        self.assertEqual(report["non16"], 7)
        self.assertEqual(report["missed_seeds"], [])
        expected = sum(r["stop"] / r["total"] for r in rows if r["total"] < 16) / 7
        self.assertAlmostEqual(report["mean"], expected)
        self.assertAlmostEqual(sum(report["seconds_per_item"].values()), expected)

    def test_missed_maximum_invalidates_entire_batch(self):
        regular = score((3, 61000))
        maximum = score((3, 0))
        self.assertEqual(maximum["total"], 16)
        self.assertIsNone(summary([maximum])["mean"])
        maximum["eaten"] -= 1
        report = summary([regular, maximum])
        self.assertIsNone(report["mean"])
        self.assertEqual(report["missed_seeds"], [0])


class OfficialTests(unittest.TestCase):
    def test_official_seed_window(self):
        self.assertEqual((FIRST_SEED, LAST_SEED), (1, 15000))

    def test_official_merge_uses_equal_game_weights(self):
        # One scored game in the first block and three in the second.
        result = aggregate([(3, 3, 2, 0, 1, 200.), (3, 3, 0, 0, 3, 900.)], 6)
        self.assertEqual(result["Q3"]["seconds_per_flatbread"], "275.00")
        self.assertEqual(result["Q3"]["max_rounds"], 2)
        self.assertTrue(result["Q3"]["valid"])
        self.assertFalse(result["Q4"]["valid"])

    def test_official_incomplete_or_failed_batches_have_no_score(self):
        for row in [(4, 3, 1, 1, 2, 100.), (4, 3, 3, 0, 0, 0.),
                    (4, 2, 1, 0, 1, 500.), (4, 3, 0, 0, 2, 500.)]:
            result = aggregate([row], 3)["Q4"]
            self.assertFalse(result["valid"])
            self.assertIsNone(result["seconds_per_flatbread"])
