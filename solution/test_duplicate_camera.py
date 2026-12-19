import unittest
from flatbread_search import Contact, Pilot, _proved_camera_miss
from flatbread_simulator import Flatbread, Scenario, Simulator


class DuplicateCameraTests(unittest.TestCase):
    def game(self):
        return Simulator(Scenario(3, 166060001, (
            Flatbread(3, (400., 0.), 1000.),
            Flatbread(4, (0., 20.), 1000.),
        )), log=True)

    def test_exact_same_negative_is_not_bought_twice(self):
        game = self.game()
        pilot = Pilot(game.robot, 3)
        self.assertFalse(pilot.identify(3))
        self.assertFalse(pilot.identify(3))
        self.assertEqual(game._times['identify'], 3.)
        self.assertEqual(game._times['move'], 0.)
        self.assertTrue(pilot.identify(4))  # other channel; 20 m inclusive
        self.assertEqual(game.result()['eaten'], 1)

    def test_skipped_bend_preserves_next_bearing_at_the_requested_site(self):
        game = self.game()
        p = Pilot(game.robot, 3)
        p.move(100j)
        self.assertFalse(p.identify(3))
        p.move(100+0j)
        p._read(3)
        old = game._times['move']
        p.move(100j)
        self.assertFalse(p.identify(3))
        self.assertEqual(game.robot.position(), (100., 0.))
        p.move(200+0j)
        self.assertEqual(p._read(3).kind, 'bearing')
        self.assertEqual(game.robot.position(), (200., 0.))
        self.assertAlmostEqual(game._times['move'] - old, 20.)

    def test_different_physical_action_at_same_lazy_pose_still_arrives(self):
        game = self.game()
        p = Pilot(game.robot, 3)
        p.move(50j)
        self.assertFalse(p.identify(3))
        p.move(100+0j)
        p._read(3)
        p.move(50j)
        self.assertFalse(p.identify(3))
        self.assertEqual(game.robot.position(), (100., 0.))
        p._read(4)
        self.assertEqual(game.robot.position(), (0., 50.))
        self.assertFalse(p._unpaid_camera_leg)

    def test_close_but_not_identical_must_pay_and_can_succeed(self):
        game = self.game()
        p = Pilot(game.robot, 3)
        p.move(-0.00001j)
        self.assertFalse(p.identify(4))
        p.move(0j)
        self.assertTrue(p.identify(4))
        self.assertEqual(game._times['identify'], 6.)


def contact(q,vertices,positive,negative,aim):
    c=Contact.__new__(Contact)
    c.question=q
    c.poly=vertices
    c.origin=positive[0]
    c.positive=positive
    c.absent=negative
    c.aim=aim
    return c


class CameraDomainTests(unittest.TestCase):
    def test_same_range_infers_omni_not_directional_miss(self):
        polygon=[-5-4j,60-4j,60+4j,-5+4j]
        omni=contact(3,polygon,[600+0j],[-985+0j],45+0j)
        self.assertTrue(_proved_camera_miss(omni,-7+0j,[]))
        directional=contact(4,polygon,[600+0j],[-985+0j],45+0j)
        self.assertFalse(_proved_camera_miss(directional,-7+0j,[]))
        # The otherwise identical directional source below is a real
        # counterexample to treating every in-range silence as an omni miss.
        game=Simulator(Scenario(4,166100001,(Flatbread(1,(0.,0.),1000.,0.),)))
        for pos,kind in [((600.,0.),'bearing'),((-985.,0.),'absent')]:
            game.robot.move(pos)
            self.assertEqual(game.robot.listen(1).kind,kind)
        game.robot.move((-7.,0.))
        self.assertEqual(game.robot.identify(1),(0.,0.))

    def test_previous_picture_covers_only_intersection(self):
        c=contact(4,[-13-1j,20-1j,20+1j,-13+1j],[500+0j],[],-12+0j)
        self.assertTrue(_proved_camera_miss(c,37+0j,[17+0j]))
        self.assertFalse(_proved_camera_miss(c,-12+0j,[17+0j]))

    def test_disk_touch_must_not_omit_boundary_hit(self):
        c=contact(3,[0j,5+0j,5+5j,5j],[500+0j],[],5+0j)
        self.assertFalse(_proved_camera_miss(c,25+0j,[]))
        self.assertTrue(_proved_camera_miss(c,28+0j,[]))

    def test_positive_and_negative_share_a_heading(self):
        # Every possible source near the proposed camera puts the silent
        # receiver strictly inside the triangle of positive receivers.
        c=contact(4,[-30-10j,40-10j,40+10j,-30+10j],
                  [100+0j,-50+86j,-50-86j],[0j],28+0j)
        self.assertTrue(_proved_camera_miss(c,0j,[]))


if __name__ == '__main__':
    unittest.main()
