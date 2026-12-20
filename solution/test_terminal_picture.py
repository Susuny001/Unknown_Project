import unittest
from types import SimpleNamespace
from flatbread_search import Pilot, _terminal_picture
from flatbread_simulator import Flatbread, Scenario, Simulator


class TerminalPictureTests(unittest.TestCase):
    poly = [-1j, 55-1j, 55+1j, 1j]

    def pilot(self, x):
        s = Scenario(3, 76001001, (Flatbread(7,(x,0.),1000.),))
        sim = Simulator(s, log=True)
        p = Pilot(sim.robot,3)
        c = SimpleNamespace(channel=7,measurements=2,seen=set(),absent=[],
                            poly=self.poly,question=3)
        p.contacts[7] = c
        return sim,p,c

    def test_two_true_misses_leave_a_single_covering_picture(self):
        z = _terminal_picture(self.poly,[0j,20+0j],20+0j)
        self.assertIsNotNone(z)
        for k in range(551):
            for side in (-1.,0.,1.):
                x = complex(k*.1,side)
                if abs(x)>20. and abs(x-20)>20.:
                    self.assertLessEqual(abs(x-z),20.)

    def test_separated_possible_components_still_need_the_radio(self):
        poly = [-38-1j,30-1j,30+1j,-38+1j]
        self.assertIsNone(_terminal_picture(poly,[-16+0j,5+0j],5+0j))

    def test_only_actual_camera_returns_qualify(self):
        sim,p,c = self.pilot(48.)
        p.move(20+0j); p._arrive()
        p._camera_misses[7] = [0j,20+0j]
        self.assertFalse(p._picture_before_bearing(c))
        self.assertFalse(any(v["action"]=="identify" for v in sim.result()["actions"]))

    def test_certified_real_image_eats_the_actual_returned_location(self):
        sim,p,c = self.pilot(48.)
        for a in (0j,20+0j):
            p.move(a); p._arrive()
            self.assertIsNone(p._paid_picture(7))
        self.assertTrue(p._picture_before_bearing(c))
        r = sim.result()
        self.assertTrue(r["complete"])
        self.assertEqual([x["result"] for x in r["actions"] if x["action"]=="identify"],
                         [None,None,(48.,0.)])
        self.assertFalse(any(x["action"]=="listen" for x in r["actions"]))

    def test_unexpected_miss_restores_pose_and_does_not_mark_collection(self):
        # Inconsistent synthetic contact metadata exercises the conservative fallback.
        sim,p,c = self.pilot(400.)
        for a in (0j,20+0j):
            p.move(a); p._arrive()
            self.assertIsNone(p._paid_picture(7))
        self.assertFalse(p._picture_before_bearing(c))
        self.assertEqual(p.bot.position(), (20.,0.))
        self.assertIn(7,p.contacts)
        self.assertFalse(sim.result()["complete"])

if __name__ == "__main__":
    unittest.main()
