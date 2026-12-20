"""Boundary and real-sensor regression checks for Q4 query shortcuts."""
import unittest
from types import SimpleNamespace
from flatbread_search import _proved_first_fix_silence, _proved_picture_union
from flatbread_simulator import Flatbread, Scenario, Simulator


def contact(poly, positive, absent):
    return SimpleNamespace(question=4, measurements=1, positive=positive, absent=absent,
                           poly=poly, aim=sum(poly)/len(poly), location_mass=lambda *args: 0.)


class PhysicalQueryProofs(unittest.TestCase):
    def test_inside_known_and_hypothetical_receivers(self):
        near = [-1-1j, 1-1j, 1+1j, -1+1j]
        heard, quiet, next_pos = 100-200j, 120+10j, 100+200j
        c = contact(near, [heard], [quiet])
        self.assertTrue(_proved_first_fix_silence(c, next_pos))
        game = Simulator(Scenario(4, 173900501, (Flatbread(7, (0., 0.), 1000., 270.),)))
        for pos, result in ((heard, 'bearing'), (quiet, 'absent'), (next_pos, 'absent')):
            game.robot.move((pos.real, pos.imag))
            self.assertEqual(game.robot.listen(7).kind, result)

    def test_unknown_range_and_boundary_cannot_be_excluded(self):
        near = [-1-1j, 1-1j, 1+1j, -1+1j]
        c = contact(near, [100-200j], [1200+10j])
        self.assertFalse(_proved_first_fix_silence(c, 100+200j))
        c.absent = [100-200j]
        self.assertFalse(_proved_first_fix_silence(c, 100+200j))

    def test_multiple_camera_exclusions_and_clear_gap(self):
        c = contact([-18-4j, 18-4j, 18+4j, -18+4j], [300+0j], [])
        self.assertTrue(_proved_picture_union(c, 0j, [-10+0j, 10+0j, 11+0j]))
        c.poly = [-18-4j, 18-4j, 0+19.9j]
        self.assertFalse(_proved_picture_union(c, 0j, [-10+0j, 10+0j, 11+0j]))
