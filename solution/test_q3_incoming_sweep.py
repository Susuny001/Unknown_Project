import unittest

from flatbread_search import Pilot, _q3_after_quiet, _q3_first_cells, _q3_transfers_first
from flatbread_simulator import Flatbread, Scenario, Simulator


class IncomingSweepTests(unittest.TestCase):
    def test_a_long_reception_still_has_to_be_preserved(self):
        old, new, x = 1000+0j, 900+0j, 1050+1300j
        self.assertGreater(abs(x-old), 1000)
        self.assertLess(abs(x-old), 1303)
        self.assertGreater(abs(x-new), 1303)
        self.assertGreater(abs(x), 1303)
        self.assertFalse(_q3_transfers_first(_q3_first_cells(old, [0j]), old, new))

    def test_rim_station_can_move_inward_without_losing_an_old_hit(self):
        old, new = 1700+0j, 1600+0j
        self.assertTrue(_q3_transfers_first(_q3_first_cells(old, [0j]), old, new))

    def test_positive_triggers_a_second_real_read_at_the_nominal_site(self):
        sc = Scenario(3, 41, (Flatbread(6, (1788., 0.), 1000.),))
        nominal, earlier = 1700+0j, 1600+0j
        e = Simulator(sc, log=True)
        pilot = Pilot(e.robot, 3)
        pilot._q3_incoming_sweep = [nominal, earlier, False]
        pilot.move(nominal)
        got = pilot._read(6)
        pilot._read(7)
        ref = Simulator(sc)
        ref.robot.move((nominal.real, nominal.imag))
        self.assertEqual(got, ref.robot.listen(6))
        reads = [(a['channel'], a['position_m']) for a in e.result()['actions']
                 if a['action'] == 'listen']
        self.assertEqual(reads, [(6, (1600., 0.)), (6, (1700., 0.)), (7, (1700., 0.))])
        self.assertEqual(e.robot.channel(), 7)

    def test_a_dry_alternative_does_not_visit_the_old_corner(self):
        sc = Scenario(3, 41, (Flatbread(6, (1788., 0.), 1000.),))
        e = Simulator(sc, log=True)
        p = Pilot(e.robot, 3)
        p.move(1700+0j)
        p._q3_incoming_sweep = [p.at, 1600+0j, False]
        self.assertEqual(p._read(7).kind, 'absent')
        p._q3_incoming_sweep = None
        p.move(1400+700j)
        p._read(8)
        places = [a['position_m'] for a in e.result()['actions'] if a['action'] == 'listen']
        self.assertEqual(places, [(1600., 0.), (1400., 700.)])

    def test_preview_never_moves_or_reads_the_physical_robot(self):
        e = Simulator(Scenario(3, 41, (Flatbread(6, (1788., 0.), 1000.),)), log=True)
        pilot = Pilot(e.robot, 3)
        pilot.scans.append(0j)
        self.assertEqual(_q3_after_quiet(pilot, 1700+0j, []), (True, None))
        self.assertEqual(e.result()['actions'], [])
        self.assertFalse(pilot.contacts)
        self.assertEqual(pilot.scans, [0j])


if __name__ == '__main__':
    unittest.main()
