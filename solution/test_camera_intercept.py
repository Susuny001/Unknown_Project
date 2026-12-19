import unittest
from unittest.mock import patch

import flatbread_search as se
from flatbread_simulator import Flatbread, Scenario, Simulator


def case():
    e = Simulator(Scenario(3, 163540001, (Flatbread(1, (100., 0.), 1000.),)), log=True)
    p = se.Pilot(e.robot, 3)
    c = se.Contact(1, 0j, 1+0j, [], 3)
    p.contacts = {1: c}
    return e, p, c


class CrossSensorTest(unittest.TestCase):
    def test_unsuccessful_extra_camera_still_identifies_at_original(self):
        e, p, _ = case()
        p.move(100+0j)
        with patch.object(se, "_camera_intercept", return_value=50+0j):
            self.assertTrue(p.identify(1))
        looks = [r for r in e._actions if r["action"] == "identify"]
        self.assertEqual([r["position_m"] for r in looks], [(50.,0.), (100.,0.)])
        self.assertIsNone(looks[0]["result"])
        self.assertTrue(e.result()["complete"])

    def test_only_real_camera_success_replaces_radio(self):
        e, p, c = case()
        p.move(130+0j)
        with patch.object(se, "_camera_intercept", return_value=95+0j):
            self.assertTrue(p.probe(c))
        self.assertFalse(any(r["action"] == "listen" for r in e._actions))
        self.assertEqual(e.robot.position(), (100.,0.))
        self.assertTrue(e.result()["complete"])

    def test_failed_extra_camera_retains_frequency_and_read_location(self):
        e, p, c = case()
        p.move(125+0j)
        with patch.object(se, "_camera_intercept", return_value=5+0j):
            self.assertTrue(p.probe(c))
        records = [r for r in e._actions if r["action"] in ("identify","listen")]
        self.assertEqual([(r["action"],r["position_m"]) for r in records],
                         [("identify",(5.,0.)),("listen",(125.,0.))])
        self.assertEqual(records[1]["result"], "bearing")
        self.assertEqual(records[1]["channel"], 1)
        self.assertIn(5+0j, p._camera_misses[1])

    def test_active_survey_queue_never_diverts_to_camera(self):
        e, p, c = case()
        p.move(125+0j)
        with patch.object(se, "_camera_intercept", side_effect=AssertionError("moved off station")):
            self.assertTrue(p.probe(c, ([], [])))
        self.assertEqual(e.robot.position(), (125.,0.))
        self.assertFalse(any(r["action"] == "identify" for r in e._actions))


if __name__ == "__main__":
    unittest.main()

