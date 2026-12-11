"""Small invariants; browser CI separately checks the full public 64122 replay."""
import math
import unittest
from unittest.mock import patch
import flatbread_q4_final_station as target
from flatbread_q4_tail_candidate import CANDIDATE_ID as C1_ID

class FinalStationTests(unittest.TestCase):
    def test_preserves_standalone_c1(self):
        self.assertEqual(C1_ID, "q4.certified-tail-consolidation.v1")
        self.assertNotEqual(C1_ID, target.CANDIDATE_ID)

    def test_unprovable_network_stays_unchanged(self):
        self.assertEqual(target.last_confirmation_station((0.,0.),(130.,60.),set()),(130.,60.))

    def test_no_displacement(self):
        self.assertEqual(target.last_confirmation_station((2.,3.),(2.,3.),set()),(2.,3.))

    def test_sampling_cannot_authorize_a_move(self):
        start,end=(0.,0.),(500.,0.)
        # Even if every fast test passes, reject if any new site lacks exact proof.
        with patch.object(target,'certifies_arena',return_value=True), patch.object(
            target,'certifies_arena_exact',side_effect=lambda stations: stations=={end}):
            self.assertEqual(target.last_confirmation_station(start,end,set()),end)

    def test_accepts_strictly_shorter_exact_site(self):
        start,end=(0.,0.),(500.,0.)
        def feasible(stations):
            x,y=next(iter(stations))
            return x>=300 and abs(y)<0.001
        with patch.object(target,'certifies_arena',return_value=True), patch.object(
            target,'certifies_arena_exact',side_effect=feasible):
            selected=target.last_confirmation_station(start,end,set())
        self.assertLess(math.dist(start,selected),math.dist(start,end))
        self.assertTrue(feasible({selected}))

if __name__=='__main__':
    unittest.main()
