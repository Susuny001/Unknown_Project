"""Public invariants of the full-itinerary candidate and the independent replay proof."""
import copy
import math
import unittest
from flatbread_game import play_game, play_custom
from flatbread_q4_coverage import certifies_arena_exact
from flatbread_q4_qualification import qualify
from flatbread_q4_skeleton_tour import anchors_for, complete_path, ID, solve_course_q4

class SkeletonTests(unittest.TestCase):
    def test_certificate_for_plain_and_rotated_board(self):
        for theta in (0,.031,.235,0.9,2.17,4.7):
            sites=anchors_for(theta)
            self.assertEqual(len(set(sites)),20)
            self.assertTrue(certifies_arena_exact({(0.,0.),*sites}))

    def test_route_includes_every_mandatory_location_once(self):
        bag=[(1.,2.),(2.,5.),(1.,2.),(-3.,7.)]
        r=complete_path((0.,0.),bag)
        self.assertEqual(len(r),3)
        self.assertEqual(set(r),set(bag))
        self.assertEqual(r,complete_path((0.,0.),reversed(bag)))

    def test_independent_geometry_and_clock(self):
        r=play_game(4,64122)["result"]
        self.assertEqual(r["course_strategy"]["id"],ID)
        q=qualify(r)
        self.assertTrue(q["eligible"] and q["clock_valid"] and q["full_field"])
        self.assertEqual(q["common_full_scan_stations"],21)
        counter=copy.deepcopy(r); counter["time_until_strategy_stops_s"]-=1
        self.assertFalse(qualify(counter)["clock_valid"])
        forged=copy.deepcopy(r); shift=0.
        for step in forged["actions"]:
            if not shift and step["action"]=="listen":
                step["duration_s"]-=1.; shift=1.
            step["elapsed_s"]-=shift
        forged["time_until_strategy_stops_s"]-=1.
        forged["seconds_per_flatbread"]=forged["time_until_strategy_stops_s"]/forged["total"]
        self.assertFalse(qualify(forged)["clock_valid"])
        # An untouched strategy receipt cannot make a missing negative read
        # valid. Remove all real reads of one never-collected channel at all but
        # the first site, preserving the entire simulated timing in the log.
        pending=set(range(1,21))-{a["channel"] for a in r["actions"] if a["action"]=="eat" and a["result"]}
        incomplete=copy.deepcopy(r); ch=min(pending)
        for a in incomplete["actions"]:
            if a["action"]=="listen" and a["channel"]==ch and a["position_m"]!=(0.,0.):
                a["result"]="unavailable"
        self.assertFalse(qualify(incomplete)["full_field"])
        self.assertFalse(qualify(incomplete)["eligible"])
        self.assertFalse(qualify({"actions":[]})["eligible"])

    def test_no_live_device_and_independent_v2_entry_still_exists(self):
        with self.assertRaises((ValueError,AttributeError)): solve_course_q4(None)
        from flatbread_q4_final_station import CANDIDATE_ID as old
        self.assertEqual(old,"q4.certified-final-station.v2")

if __name__=="__main__":unittest.main()
