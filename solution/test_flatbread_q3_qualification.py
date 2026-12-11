"""Synthetic Q3 acceptance tests: no real or private seed is required."""
import unittest

from flatbread_game import play_scenario
from flatbread_q3_qualification import qualify
from flatbread_simulator import Flatbread, Scenario


class Q3QualificationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # All 16 are heard at the first stop; channels 17–20 remain unknown throughout.
        m = Scenario(3, 42000, tuple(Flatbread(i, (i/4., 2.), 1300.) for i in range(1, 17)))
        cls.r = play_scenario(m)["result"]

    def test_stop_requires_full_field_after_sixteen(self):
        r = self.r
        self.assertEqual((r["eaten"], r["total"]), (16, 16))
        self.assertTrue(r["course_strategy"]["count_cap_reached"])
        self.assertFalse(r["course_strategy"]["count_cap_unruled_out"])
        self.assertTrue(r["course_strategy"]["coverage_certificate"])
        self.assertEqual(r["q3_eligibility"]["eligible"], True)
        self.assertGreater(r["time_until_strategy_stops_s"], r["collection_time_s"])
        initial = {a["channel"] for a in r["actions"] if a["action"] == "listen" and a["position_m"] == (0., 0.)}
        self.assertEqual(initial, set(range(1, 21)))

    def test_rejects_a_fast_capped_trace_even_if_strategy_claims_coverage(self):
        r = dict(self.r)
        r["actions"] = [a for a in r["actions"] if a["action"] != "listen" or a["position_m"] == (0., 0.)]
        self.assertTrue(r["complete"] and r["course_strategy"]["coverage_certificate"])
        self.assertFalse(qualify(r)["eligible"])
        # One remaining channel not actually swept must keep the whole game ineligible.
        r["actions"] = [a for a in self.r["actions"] if a["action"] != "listen" or a["channel"] != 19 or a["position_m"] == (0., 0.)]
        self.assertFalse(qualify(r)["full_field"])

    def test_qualification_requires_collection_and_real_records(self):
        r = dict(self.r, complete=False)
        self.assertTrue(qualify(r)["full_field"])
        self.assertFalse(qualify(r)["eligible"])
        self.assertFalse(qualify({})["eligible"])


if __name__ == "__main__":
    unittest.main()
