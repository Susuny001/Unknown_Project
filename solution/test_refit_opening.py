"""Opening choices must preserve the reachable annulus and all contacts."""
import unittest
from cmath import rect
from math import tau
from unittest.mock import patch

from flatbread_search import Contact, Pilot, covers_ring, pattern, route_choices
from flatbread_simulator import Flatbread, Scenario, Simulator


class RefitOpeningTests(unittest.TestCase):
    def setUp(self):
        self.sim = Simulator(Scenario(3, 83004010, (Flatbread(1, (890., 0.), 1100.),)))
        self.pilot = Pilot(self.sim.robot, 3)
        self.pilot.scans = [0j]
        self.pilot.at = -970+15j

    def test_constrained_first_leg_and_rigid_cache(self):
        pilot = self.pilot
        for i in range(3):
            pilot.contacts[i+1] = Contact(i+1, 0j, rect(1, tau*i/3), [], 3)
        initial = pattern(3)
        ring = initial.copy()
        template = tuple(tuple(z for z in w) for w in route_choices(3))
        tour = pilot.refit_opening(ring, ring + list(pilot.contacts.values()))
        self.assertLess(abs(ring[0]-pilot.at), abs(initial[0]-pilot.at))
        self.assertEqual(tour[0], ring[0])
        self.assertEqual(ring, [x for x in tour if isinstance(x, complex)])
        self.assertCountEqual([x for x in tour if isinstance(x, Contact)], pilot.contacts.values())
        self.assertTrue(covers_ring(ring))
        self.assertEqual(route_choices(3), template)
        self.assertEqual(pilot.scans, [0j])
        self.assertEqual(self.sim.robot.elapsed_seconds(), 0.)

    def test_no_rotation_after_first_off_center_observation(self):
        self.pilot.scans.append(pattern(3)[0])
        sites = pattern(3)[1:]
        with patch.object(self.pilot, "refit_opening", side_effect=AssertionError):
            self.pilot.next_station(sites, sites)
        self.assertEqual(len(self.pilot.scans), 3)
