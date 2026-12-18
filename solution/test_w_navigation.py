import math
import unittest
from cmath import phase, rect
from itertools import product
from unittest.mock import patch

from flatbread_game import play_game
from test_flatbread_search import covers_directions
from flatbread_search import (
    Contact, Pilot, branch_strip, covers_ring, dot, plan_strip, resize_ring,
    RING_SHIFTS, pattern, row_covered, strip_centers,
)
from flatbread_simulator import Flatbread, Scenario, Simulator, generate


class MixedViewTests(unittest.TestCase):
    def test_bracket_straddles_both_extreme_bearings(self):
        for angle in (-1, 0, 1):
            for sign in (-1, 1):
                with self.subTest(angle=angle, side=sign):
                    z = rect(1190., math.radians(angle))
                    # The emitting half-plane ends on the source-to-origin ray.
                    facing = (angle - 90 * sign) % 360
                    bread = Flatbread(1, (z.real, z.imag), 1200., facing)
                    sim = Simulator(Scenario(4, 1, (bread,)))
                    pilot = Pilot(sim.robot, 4)
                    c = Contact(1, 0j, 1+0j, [], 4)
                    first = complex(700, sign * 24)
                    pilot.move(first)
                    self.assertFalse(pilot.probe(c))
                    opposite, cap = pilot.reverse_view(c, first)
                    self.assertLess(cap, z.real)
                    self.assertLess(opposite.imag * sign, 0)
                    pilot.move(opposite)
                    self.assertTrue(pilot.probe(c))

    def test_two_misses_keep_a_near_source(self):
        bread = Flatbread(1, (350., 0.), 1100., 180.)
        pilot = Pilot(Simulator(Scenario(4, 0, (bread,))).robot, 4)
        c = Contact(1, 0j, 1 + 0j, [], 4)
        first = 700 + 24j
        pilot.move(first)
        self.assertFalse(pilot.probe(c))
        opposite, cap = pilot.reverse_view(c, first)
        pilot.move(opposite)
        self.assertFalse(pilot.probe(c))
        self.assertGreater(cap, 350.)
        self.assertLess(cap, 700.)

    def test_refuse_a_miss_with_no_safe_range_or_side(self):
        pilot = Pilot(Simulator(Scenario(4, 0, (Flatbread(1, (800., 0.), 1000.),))).robot, 4)
        c = Contact(1, 0j, 1+0j, [], 4)
        self.assertIsNone(pilot.reverse_view(c, 600 + 1j))
        self.assertIsNone(pilot.reverse_view(c, 800 + 1400j))

    def test_scoring_a_view_does_not_cut_the_polygon(self):
        pilot = Pilot(Simulator(Scenario(4, 0, (Flatbread(1, (800., 0.), 1000.),))).robot, 4)
        c = Contact(1, 0j, 1+0j, [], 4)
        c.update(140j, math.degrees(math.atan2(-140, 800)))
        before = c.poly[:], c.positive[:], c.absent[:], c.aim
        target = pilot.mixed_view(c, 670 + 28j)
        self.assertTrue(math.isfinite(abs(target)))
        self.assertEqual(before, (c.poly, c.positive, c.absent, c.aim))
        self.assertLess(min(dot(z, c.axis) for z in c.poly), 800)

    def test_directional_shadow_regression(self):
        result = play_game(4, 62037)["result"]
        self.assertTrue(result["complete"])
        tries = [a for a in result["actions"] if a["action"] == "identify" and a["channel"] == 18]
        self.assertLessEqual(len(tries), 5)
        self.assertLess(result["time_until_strategy_stops_s"], 5400)


class StationAndStripTests(unittest.TestCase):
    def test_defer_strong_known_signal_until_every_unknown_is_checked(self):
        # The dog learned channel 2 at a previous station, then came close
        # enough during a scan to hear a strong signal on that same channel.
        known = Contact(2, 0j, 1+0j, [], 3)
        x = known.aim.real
        foods = (Flatbread(2, (x, 0.), 1100.),
                 Flatbread(6, (x + 2, 1.), 1000.))
        sim = Simulator(Scenario(3, 1, foods), log=True)
        pilot = Pilot(sim.robot, 3)
        pilot.contacts[2] = known
        pilot.unknown.remove(2)
        at = (x, 3.)
        pilot.move(complex(*at))
        sim.robot.listen(2)
        pilot.station()
        result = sim.result()
        self.assertTrue(result["complete"])
        reads = [a for a in result["actions"] if a["action"] == "listen"]
        self.assertEqual(reads[1]["channel"], 2)
        self.assertEqual(len(reads), 21)
        self.assertEqual(set(a["channel"] for a in reads[1:]), set(range(1, 21)))
        self.assertTrue(all(a["position_m"] == at for a in reads))
        self.assertEqual(pilot.scans, [complex(*at)])

    def test_shifted_first_disk_leaves_no_hole_in_row(self):
        for height in (2, 7, 15):
            poly = [0j, 30 - height * 1j, 92 + 0j, 70 + 1j * height]
            centers = strip_centers(poly, 9)
            for at in (-150-300j, -200+100j):
                path = plan_strip(poly, centers, at, 92.)
                self.assertTrue(row_covered(poly, path))
                for a, b in zip(poly, poly[1:] + poly[:1]):
                    for k in range(101):
                        target = a + (b - a) * k / 100
                        self.assertLess(min(abs(p-target) for p in path), 20.)

    def test_row_covered_rejects_an_interior_gap(self):
        shape = [-20-20j, 20-20j, 20+20j, -20+20j]
        self.assertFalse(row_covered(shape, shape))
        self.assertTrue(row_covered(shape, [z/2 for z in shape]))


class FlexibleSweepTests(unittest.TestCase):
    def test_extra_stop_preserves_every_prefix_cover(self):
        # Near a cluster the saved walking distance can pay for a seventh sweep.
        class CheckPrefix(Pilot):
            def next_station(pilot, stations, tour):
                before = pilot.scans[:]
                super().next_station(stations, tour)
                self.assertEqual(pilot.scans[:len(before)], before)
                self.assertTrue(covers_ring(pilot.scans[1:] + stations))

        for seed in (61250, 61267, 61296):
            with self.subTest(seed=seed):
                sim = Simulator(generate(3, seed), log=True)
                pilot = CheckPrefix(sim.robot, 3)
                pilot.run()
                result = sim.result()
                self.assertTrue(result["complete"])
                self.assertEqual(len(pilot.scans), 8)
                reads = {(a["position_m"], a["channel"]) for a in result["actions"]
                         if a["action"] == "listen"}
                for z in pilot.scans:
                    for channel in pilot.unknown:
                        self.assertIn(((z.real, z.imag), channel), reads)

    def test_fully_covered_ring_needs_no_redundant_seventh_scan(self):
        fixed = [rect(1230, j * math.tau / 6) for j in range(6)]
        pending = [1100 + 20j]
        off = resize_ring(pending, [0j, *fixed], pending[:], fixed[-1], 10)
        self.assertTrue(covers_ring(fixed))
        self.assertEqual((pending, off), ([], []))

    def test_strip_order_preserves_all_original_fallback_positions(self):
        for length in (53., 74., 116., 149.):
            poly = [0j, .2 * length - 6j, length + 0j, .85 * length + 6j]
            for at in (complex(.5 * length, 280), complex(.7 * length, -280)):
                initial = plan_strip(poly, strip_centers(poly, 6), at, length)
                order = branch_strip(poly, initial[:], at, length * .55 + 1j)
                self.assertTrue(set(initial).issubset(order))
                self.assertTrue(row_covered(poly, order))
                if length == 53:
                    self.assertNotIn(order[0], initial)

    def test_degenerate_strip_keeps_its_order(self):
        fallback = [12+0j, 40+0j]
        self.assertEqual(branch_strip([0j, 50+0j], fallback, 20+300j, 25+0j), fallback)


class InnerShiftTests(unittest.TestCase):
    def test_every_compatible_endpoint_combination_covers_the_continuous_arena(self):
        # For any fixed source and orientation, the set of receivers that
        # hear it is convex (a disk intersected with a half-plane). With all
        # but one receiver fixed, any source missed by the other receivers
        # must be heard at both endpoints, hence along the entire segment.
        # Induction then covers independent interpolation of each receiver.
        checked = 0
        for changes in product(*[(0j, *row) for row in RING_SHIFTS]):
            if any(a and b for a, b in zip(changes, changes[1:])):
                continue
            stations = pattern(4)
            for i, change in enumerate(changes):
                stations[i] += change
            self.assertTrue(covers_directions([0j] + stations), changes)
            checked += 1
        self.assertEqual(checked, 97)

    def test_shift_and_mirror_keep_the_previous_scans_fixed(self):
        seen = set()
        for turn in (1, rect(1, .612)):
            for reflected in (False, True):
                sites = [turn * (s.conjugate() if reflected else s) for s in pattern(4)]
                pilot = Pilot(Simulator(generate(4, 72150)).robot, 4)
                pilot.scans = [0j]
                for i, row in enumerate(RING_SHIFTS):
                    prior = pilot.scans[:]
                    # Contacts on opposite sides of the insert force a gain
                    # at each unlocked site. Mirror about the *moved* site.
                    before = sites[0]
                    direction = phase(sites[1] / before) * phase(pattern(4)[i+1] / pattern(4)[i])
                    frame = before / (pattern(4)[i].conjugate() if direction < 0 else pattern(4)[i])
                    target = before + frame * (row[0].conjugate() if direction < 0 else row[0])
                    c = Contact(1, 0j, 1+0j, [], 4)
                    c.aim = target
                    pilot.at = target
                    pilot.shift_ring(sites, [before, c, *sites[1:]])
                    self.assertEqual(prior, pilot.scans)
                    if i % 2:
                        self.assertEqual(before, sites[0])
                    else:
                        self.assertAlmostEqual(abs(sites[0] - target), 0.)
                        seen.add(i)
                    pilot.scans.append(sites.pop(0))
                    if i == 0:
                        with patch.object(pilot, 'survey_cost', side_effect=[0., 1.]):
                            pilot.orient_second(sites)
                    self.assertTrue(covers_directions(pilot.scans + sites))
        self.assertEqual(seen, {0, 2, 4})
