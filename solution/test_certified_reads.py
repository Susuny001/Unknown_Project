"""Regression checks for certified silence and travel between real actions."""
import unittest
from types import SimpleNamespace

from flatbread_search import Pilot, _known_silent
from flatbread_simulator import Simulator, Scenario, Flatbread


def contact(q,poly,positive,absent):
    center = sum(poly)/len(poly)
    return SimpleNamespace(question=q, poly=poly, aim=center,
                           positive=positive, absent=absent, channel=7,
                           location_mass=lambda *_: 0., seen=set(), measurements=2)


class SilentAndMovement(unittest.TestCase):
    def test_q3_dominance_of_earlier_silence(self):
        c = contact(3,[498-1j,502-1j,502+1j,498+1j],[0j],[1550+0j])
        self.assertTrue(_known_silent(c,1700+0j,1))
        self.assertFalse(_known_silent(c,800+0j,1))
        game = Simulator(Scenario(3,163210123,(Flatbread(7,(500.,0.),1000.,None),)))
        pilot = Pilot(game.robot,3)
        pilot.move(1700+0j)
        self.assertFalse(pilot.probe(c))
        self.assertEqual(game.robot.position(), (0.,0.))
        self.assertEqual(game.robot.channel(), 1)
        self.assertEqual(pilot._order_channel, 7)
        self.assertEqual(game.robot.elapsed_seconds(), 0.)
        pilot.move(1300+0j)
        pilot._read(6)
        self.assertEqual(game.robot.position(), (1300.,0.))
        self.assertAlmostEqual(game._times['move'],260.)

    def test_q4_common_heading(self):
        z = -10-100j
        c = contact(4,[z-1-1j,z+1-1j,z+1+1j,z-1+1j],
                    [-300-125j,-300+125j],[0j])
        self.assertTrue(_known_silent(c,300+0j,7))
        self.assertFalse(_known_silent(c,-280+0j,7))
        g = Simulator(Scenario(4,163210124,(Flatbread(7,(-10.,-100.),1000.,180.),)))
        for p,expected in [(-300-125j,'bearing'),(-300+125j,'bearing'),
                           (0j,'absent'),(300+0j,'absent'),(-280+0j,'bearing')]:
            g.robot.move((p.real,p.imag))
            self.assertEqual(g.robot.listen(7).kind, expected)

    def test_no_physical_bend_before_a_sensor_action(self):
        g = Simulator(Scenario(3,163210125,(Flatbread(1,(400.,10.),1000.,None),)))
        p = Pilot(g.robot,3)
        p.move(100+100j)
        p.move(20j)
        self.assertEqual(g.robot.position(), (0.,0.))
        self.assertEqual(p._read(1).kind, 'bearing')
        self.assertEqual(g.robot.position(), (0.,20.))
        self.assertAlmostEqual(g._times['move'],4.)


if __name__ == '__main__':
    unittest.main()
