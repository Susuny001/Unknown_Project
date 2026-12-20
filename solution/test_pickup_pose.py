"""Geometry and paid fallback of the directional camera approach."""
import unittest
from unittest.mock import patch

from flatbread_search import Contact, Pilot, _pickup_pose, _remaining_polygon
from flatbread_simulator import Flatbread, Scenario, Simulator


class PickupPoseTests(unittest.TestCase):
    def test_miss_keeps_extremes_and_new_crossings(self):
        box = [0-4j, 45-4j, 45+4j, 0+4j]
        left = _remaining_polygon(box, [0j])
        self.assertEqual(len(left), 4)
        self.assertIn(45+4j, left)
        self.assertIn(45-4j, left)
        self.assertLess(min(p.real for p in left), (20**2 - 4**2)**.5)
        self.assertGreater(min(p.real for p in left), 19.)
        self.assertEqual(box[0], -4j)

    def test_camera_covers_entire_box(self):
        c = Contact(1, 0j, 1+0j, [], 4)
        c.poly = [490-3j, 510-3j, 510+3j, 490+3j]
        stop = 500+0j
        chosen = _pickup_pose(c, 0j, stop, [])
        self.assertLess(abs(chosen), 499.)
        self.assertTrue(all(abs(chosen-z) < 20. for z in c.poly))
        self.assertEqual(_pickup_pose(c, 0j, 450+0j, []), 450+0j)

    def test_unexpected_miss_restores_paid_original_look(self):
        s = Simulator(Scenario(4, 85523001, (Flatbread(1, (500., 0.), 1100.),)), log=True)
        p = Pilot(s.robot, 4)
        c = p.contacts[1] = Contact(1, 0j, 1+0j, [], 4)
        c.poly = [490-3j, 510-3j, 510+3j, 490+3j]
        p.move(500+0j)
        with patch("flatbread_search._pickup_pose", return_value=450+0j):
            self.assertTrue(p._identify_here(1))
        result = s.result()
        photos = [a["position_m"] for a in result["actions"] if a["action"] == "identify"]
        self.assertEqual(photos, [(450., 0.), (500., 0.)])
        self.assertTrue(result["complete"])
        self.assertNotIn(1, p.contacts)
