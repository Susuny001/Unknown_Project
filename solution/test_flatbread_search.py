"""Independent certificates for coverage and the public game contract."""
import math
from itertools import permutations, product
from types import SimpleNamespace
import unittest
from cmath import phase, rect
from unittest.mock import patch

from flatbread_benchmark import evaluate
from flatbread_game import play_scenario
from flatbread_search import (
    Contact, Pilot, covers_ring, early_identification, interleave, pattern, solve,
    DIRECTION_STEPS, annulus_samples, forecast_stop, pending_sectors, final_options,
    inner_vertices, price_row_order, refine_look, strip_bands, distance_integral,
    route_choices, shorten_tail, strip_centers, plan_strip, row_covered, branch_strip,
)
from flatbread_simulator import (
    ARENA_RADIUS, MAX_FLATBREADS, MIN_RECEPTION, Flatbread, Scenario, Simulator,
)


def hull(points):
    points = sorted(points, key=lambda z: (z.real, z.imag))

    def half(seq):
        line = []
        for p in seq:
            while len(line) > 1:
                cross = ((line[-1] - line[-2]).conjugate() * (p - line[-1])).imag
                if cross > 1e-9:
                    break
                line.pop()
            line.append(p)
        return line[:-1]

    return half(points) + half(reversed(points))


def covers_directions(stations):
    """Check the entire continuous arena, not a mesh of chosen bearings.

    In an open cell of the disk arrangement, the reachable stations are
    constant. The cell is covered in every direction iff it lies in their
    hull. Check all boundary arcs; their convex hull contains the cell.
    Tangencies/endpoints inherit an adjacent closed cover. Roundoff margin:
    expand the arena and shrink the reception disks before constructing them.
    """
    arena = ARENA_RADIUS + 0.1
    reach = MIN_RECEPTION - 0.5
    rings = [(z, reach) for z in stations] + [(0j, arena)]
    for i, (p, r) in enumerate(rings):
        events = [0.0, math.tau]
        for j, (z, s) in enumerate(rings):
            d = abs(p - z)
            if i == j or d >= r + s or d <= abs(r - s):
                continue
            half = math.acos((r*r + d*d - s*s) / (2*r*d))
            angle = phase(z - p)
            events.extend(((angle - half) % math.tau, (angle + half) % math.tau))
        events.sort()
        for a, b in zip(events, events[1:]):
            if b <= a:
                continue
            mid = p + rect(r, (a + b) / 2)
            if i < len(stations) and abs(mid) > arena:
                continue
            # Omit the current station. This tests the sparser of the two
            # incident cells; the inside cell also has the current station.
            visible = [z for j, z in enumerate(stations) if j != i and abs(z - mid) < reach]
            boundary = hull(visible)
            if len(boundary) < 3:
                return False
            for u, v in zip(boundary, boundary[1:] + boundary[:1]):
                normal = -1j * (v - u) / abs(v - u)
                angle = phase(normal) % math.tau
                # The maximum support on a circular arc occurs at an endpoint
                # or where the arc's radial direction equals the outer normal.
                support = (1.0 if a <= angle <= b else
                           max(math.cos(a - angle), math.cos(b - angle)))
                if ((p - u) * normal.conjugate()).real + r * support > -0.01:
                    return False
    return True


class FlatbreadSearchTests(unittest.TestCase):
    def test_benchmark_acceptance_defaults_to_strategy_stop(self):
        scenario = Scenario(4, 0, (Flatbread(1, (0., 0.), 1000.),))

        def collect_and_confirm(robot, question):
            robot.identify(1)
            robot.eat(1)
            robot.move((1300., 0.))

        with patch("flatbread_benchmark.generate", return_value=scenario), patch(
            "flatbread_benchmark.solve", side_effect=collect_and_confirm
        ):
            formal = evaluate(4, 0, 1)["cases"][0]
            comparison = evaluate(4, 0, 1, clock="last-bite")["cases"][0]
        self.assertTrue(formal["complete"])
        self.assertEqual((formal["acceptance_clock"], formal["seconds_per_flatbread"]), ("stop", 265.))
        self.assertFalse(formal["passes"])
        self.assertEqual(comparison["seconds_per_flatbread"], 5.)
        self.assertTrue(comparison["passes"])

    def test_interleave_matches_exhaustive_chain_insertion(self):
        start = 30 + 50j
        aims = [100j, 70 + 8j, -40j, -32 + 80j]
        stations = [-75j, 180j, -160 + 80j]

        def length(path):
            p = [start] + [getattr(x, "aim", x) for x in path]
            return sum(abs(a - b) for a, b in zip(p, p[1:]))

        for m in range(len(stations) + 1):
            for n in range(len(aims) + 1):
                stops = stations[:m]
                visits = [SimpleNamespace(aim=z) for z in aims[:n]]
                tour = interleave(start, stops, visits)
                self.assertEqual([x for x in tour if isinstance(x, complex)], stops)
                self.assertCountEqual([x for x in tour if not isinstance(x, complex)], visits)
                optimum = min(
                    length(path) for path in permutations(stops + visits)
                    if [x for x in path if isinstance(x, complex)] == stops
                )
                self.assertAlmostEqual(length(tour), optimum, places=8)

    def test_interleave_coincident_and_overflow_contacts(self):
        visits = [SimpleNamespace(aim=0j, key=i) for i in range(5)]
        self.assertEqual(interleave(0j, [0j], visits), [0j] + visits[:4])
        self.assertEqual(interleave(0j, [], visits[4:]), visits[4:])

    def test_earliest_identification_covers_polygon_and_shortens_detour(self):
        for angle in (0.0, 0.35, 2.98):
            u = rect(1, angle)
            start, goal = 2j, 2j + 130 * u
            poly = [goal + v * u for v in (-10 - 4j, 5 - 6j, 7 + 3j, 4 + 7j)]
            stop = early_identification(start, goal, poly)
            self.assertLess(abs(stop - start), 129)
            for v in poly:
                self.assertLess(abs(v - stop), 20)
                self.assertLessEqual(abs(stop - start) + abs(v - stop),
                                     abs(goal - start) + abs(v - goal) + 1e-8)
            self.assertGreater(max(abs(v - (stop - 0.01 * u)) for v in poly), 20)

    def test_no_shortcut_if_identification_cannot_be_certified(self):
        for poly in ([70 + 0j, 111 + 0j], [90 + 20.1j], [128 + 0j]):
            self.assertEqual(early_identification(0j, 100 + 0j, poly), 100 + 0j)
        self.assertEqual(early_identification(0j, 2 + 0j, [2 + 2j]), 0j)

    def test_q4_inner_cells_cover_all_vertices(self):
        base = pattern(4)
        cells = [(base[i], *inner_vertices(i, base)) for i in range(5)]
        checked = 0
        for indices in product(range(3), repeat=5):
            if any(a and b for a, b in zip(indices, indices[1:])):
                continue
            first = [cell[k] for cell, k in zip(cells, indices)]
            self.assertTrue(covers_directions([0j, *first, *base[5:]]), indices)
            checked += 1
        self.assertEqual(checked, 43)

    def test_q4_adjusted_first_retains_reflection_and_blocks_neighbor(self):
        base = pattern(4)
        for sense in (1, -1):
            factor = rect(1, .92)
            def rotate(p):
                return factor * (p if sense == 1 else p.conjugate())

            sim = Simulator(Scenario(4, 1, (Flatbread(1, (800., 50.), 1000.),)))
            pilot = Pilot(sim.robot, 4)
            pilot.scans = [0j]
            stations = [rotate(p) for p in base]
            goal = rotate(inner_vertices(0, base)[0])
            pilot.move(goal)
            target = Contact(1, 0j, 1+0j, [], 4)
            target.aim = goal
            pilot.fit_inner(stations, [stations[0], target, *stations[1:]])
            self.assertLess(abs(stations[0] - goal), 1e-8)
            self.assertEqual(pilot.moved_inner, 0)
            pilot.scans.append(stations.pop(0))
            with patch.object(pilot, "survey_cost", side_effect=[0., 1.]):
                pilot.orient_second(stations)
            saved = stations[:]
            mirrored = goal / goal.conjugate()
            second = mirrored * rotate(inner_vertices(1, base)[0]).conjugate()
            target.aim = second
            pilot.move(second)
            pilot.fit_inner(stations, [stations[0], target, *stations[1:]])
            self.assertEqual(stations, saved)
            pilot.scans.append(stations.pop(0))
            third = mirrored * rotate(inner_vertices(2, base)[1]).conjugate()
            target.aim = third
            pilot.move(third)
            pilot.fit_inner(stations, [stations[0], target, *stations[1:]])
            self.assertLess(abs(stations[0] - third), 1e-8)
            self.assertTrue(covers_directions(pilot.scans + stations))

    def test_directional_cover_and_missing_station(self):
        sites = [0j] + pattern(4)
        self.assertTrue(covers_directions(sites))
        self.assertFalse(covers_directions(sites[:-1]))
        self.assertFalse(covers_directions(sites[1:]))

    def test_annulus_seam_is_closed(self):
        sites = pattern(3)
        self.assertTrue(covers_ring(sites))
        self.assertFalse(covers_ring(sites[:-1]))
        self.assertFalse(covers_ring([sites[0]] * 6))

    def test_boundary_contacts_with_minimum_range(self):
        for q in (3, 4):
            for shift in (0.0, 0.07, math.pi / 12):
                breads = []
                for i in range(12):
                    angle = shift + i * math.tau / 12
                    z = rect(ARENA_RADIUS - 1e-6, angle)
                    facing = math.degrees(angle) % 360 if q == 4 else None
                    breads.append(Flatbread(i + 1, (z.real, z.imag), MIN_RECEPTION, facing))
                sim = Simulator(Scenario(q, 0, tuple(breads)))
                pilot = Pilot(sim.robot, q)
                pilot.run()
                self.assertTrue(sim.result()["complete"])
                if q == 3:
                    self.assertTrue(covers_ring(pilot.scans[1:]))
                else:
                    self.assertTrue(covers_directions(pilot.scans))

    def test_fallback_covers_both_sides_of_a_wide_wedge(self):
        for angle in (-1, 0, 1):
            for d in (6, 889, 1499.99):
                z = rect(d, math.radians(angle))
                case = Scenario(4, 0, (Flatbread(1, (z.real, z.imag), 1500, 180),))
                sim = Simulator(case)
                pilot = Pilot(sim.robot, 4)
                contact = Contact(1, 0j, 1 + 0j, [], 4)
                pilot.contacts[1] = contact
                pilot.guarantee(contact)
                self.assertTrue(sim.result()["complete"])

    def test_sector_forecast_conditioning_and_near_completion(self):
        # With 15 discoveries, the two admissible totals have relative
        # weights 1 and 16q. The latter always occupies exactly one sector.
        for remaining in (1, 3, 6):
            for q in (0., 1e-35, 0.4, 1.):
                expected = 16*q / (1 + 16*q)
                self.assertAlmostEqual(pending_sectors(15, q, remaining), expected)
                self.assertEqual(pending_sectors(16, q, remaining), 0.)
                self.assertAlmostEqual(pending_sectors(0, q, 1), 1.)
                self.assertLessEqual(pending_sectors(8, q, remaining), remaining)

    def test_forecast_may_move_a_stop_but_cannot_open_a_seam(self):
        self.assertTrue(all(MIN_RECEPTION < abs(p) < ARENA_RADIUS
                            for p in annulus_samples()))
        for sign in (-1, 1):
            ring = [rect(1130, sign * i * math.tau / 6) for i in range(6)]
            for i in range(6):
                prior = [0j] + ring[:i]
                rest = ring[i:]
                before = rest[:]
                trial = forecast_stop(rest, prior, rest, prior[-1], 7 + i)
                self.assertEqual(rest, before)
                self.assertTrue(covers_ring(prior[1:] + [trial] + rest[1:]))

    def test_forecast_charges_only_for_future_station_reads(self):
        stations = pattern(3)
        duplicate = Contact(1, 0j, 1+0j, [], 3)
        duplicate.aim = stations[3]
        tour = stations[:2] + [duplicate] + stations[2:]
        trial = forecast_stop(stations, [0j], tour, 200j, 5)
        self.assertTrue(covers_ring([trial] + stations[1:]))
        self.assertIs(tour[2], duplicate)
        self.assertEqual(duplicate.aim, stations[3])
        self.assertEqual(duplicate.measurements, 1)

    def test_reverse_after_one_annulus_station_keeps_coverage(self):
        sim = Simulator(Scenario(3, 17, (Flatbread(1, (1400., 0.), 1000.),)))
        pilot = Pilot(sim.robot, 3)
        seen = []

        def force_first_reverse(stations):
            seen.append(stations[:])
            return 0. if len(seen) == 1 else 1.

        with patch.object(pilot, "survey_cost", side_effect=force_first_reverse):
            pilot.run()
        self.assertEqual(seen[0], seen[1][::-1])
        self.assertEqual(len(seen[0]), 5)
        self.assertTrue(sim.result()["complete"])
        self.assertTrue(covers_ring(pilot.scans[1:]))

    def test_tail_uncrosses_open_end_and_keeps_colocated_contacts(self):
        self.assertEqual(shorten_tail(0j, [10+0j, 1+0j], []), [1+0j, 10+0j])
        stations = pattern(4)
        contacts = [Contact(i, 0j, 1+0j, [], 4) for i in range(1, 8)]
        for item, point in zip(contacts, stations[7:]):
            item.aim = point
        source = interleave(stations[6], stations[7:], contacts)
        original = source[:]
        self.assertEqual(len(source), 13 + 4)
        tour = shorten_tail(stations[6], source, contacts)
        self.assertEqual(original, source)
        self.assertCountEqual([p for p in tour if isinstance(p, Contact)], contacts)
        tail = [p for p in tour if not isinstance(p, Contact)]
        self.assertCountEqual(tail, stations[7:])
        self.assertTrue(covers_directions([0j] + stations[:7] + tail))

    def test_shortening_never_lengthens_an_already_complete_tour(self):
        points = [0j, 100j, 300 + 1j, -90j, -250 + 44j]

        def length(route):
            return sum(abs(a-b) for a, b in zip([0j] + list(route), route))

        for route in permutations(points):
            shortened = shorten_tail(0j, route, [])
            self.assertCountEqual(route, shortened)
            self.assertLessEqual(length(shortened), length(route) + 1e-8)

    def test_half_step_and_second_station_mirror_keep_entire_cover(self):
        sim = Simulator(Scenario(4, 0, (Flatbread(1, (200., 0.), 1000.),)))
        pilot = Pilot(sim.robot, 4)
        half = rect(1, math.pi / DIRECTION_STEPS)
        for route in route_choices(4):
            for turn in (1, half):
                first = route[0] * turn
                future = [z * turn for z in route[1:]]
                pilot.scans = [0j, first]
                self.assertTrue(covers_directions(pilot.scans + future))
                saved = future[:]
                with patch.object(pilot, "survey_cost", side_effect=[0., 1.] * 2):
                    pilot.orient_second(future)
                    self.assertNotEqual(saved, future)
                    self.assertTrue(covers_directions(pilot.scans + future))
                    pilot.orient_second(future)
                self.assertEqual(pilot.scans, [0j, first])
                self.assertLess(max(abs(a - b) for a, b in zip(saved, future)), 1e-8)

    def test_priced_early_identification_keeps_the_actual_polygon(self):
        for x, count in ((183., 1), (217., 2)):
            sim = Simulator(Scenario(4, 1, (Flatbread(1, (x, 0.), 1000.),)), log=True)
            pilot = Pilot(sim.robot, 4)
            c = pilot.contacts[1] = Contact(1, 0j, 1+0j, [], 4)
            c.measurements = 2
            c.poly = [182-1j, 218-1j, 218+1j, 182+1j]
            c.center()
            original = c.poly[:]
            stop = early_identification(0j, c.aim, c.poly)
            pilot.collect(c)
            result = sim.result()
            tests = [a for a in result["actions"] if a["action"] == "identify"]
            self.assertEqual(len(tests), count)
            self.assertAlmostEqual(tests[0]["position_m"][0], 188.)
            if count == 2:
                self.assertEqual(tests[1]["position_m"], (stop.real, stop.imag))
            self.assertEqual(c.poly, original)
            self.assertTrue(result["complete"])

    def test_short_identification_restores_certified_stop_on_miss(self):
        for q in (3, 4):
            for x, expected in ((185., 1), (215., 2)):
                food = Flatbread(1, (x, 0.), 1000.)
                sim = Simulator(Scenario(q, 0, (food,)), log=True)
                pilot = Pilot(sim.robot, q)
                c = pilot.contacts[1] = Contact(1, 0j, 1 + 0j, [], q)
                c.measurements = 2
                c.poly = [185 + 0j, 215 + 0j]
                c.center()
                pilot.collect(c)
                result = sim.result()
                reads = [a for a in result["actions"] if a["action"] == "identify"]
                self.assertEqual(len(reads), expected)
                self.assertEqual(reads[0]["position_m"], (192., 0.))
                self.assertTrue(result["complete"])
                self.assertNotIn(1, pilot.contacts)

    def test_outer_replanning_preserves_the_directional_certificate(self):
        sites = pattern(4)
        for angle in (0.0, 0.37, -1.9):
            for reflect in (False, True):
                rotated = [z * rect(1, angle) for z in sites]
                if reflect:
                    rotated = [z.conjugate() for z in rotated]
                inner, outer = rotated[:7], rotated[7:]
                case = Scenario(4, 0, (Flatbread(1, (0., 0.), 1000.),))
                pilot = Pilot(Simulator(case).robot, 4)
                pilot.at = inner[-1]
                pilot.orient_outer(outer)
                self.assertCountEqual(outer, rotated[7:])
                self.assertTrue(covers_directions([0j] + inner + outer))

    def test_descending_bracket_keeps_tangent_bearings(self):
        for error in (-1, 1):
            for tangent in (-90, 0, 90):
                for distance in (55., 210., 790., 1450.):
                    z = rect(distance, math.radians(error))
                    heading = (error + 180 + tangent) % 360
                    food = Flatbread(1, (z.real, z.imag), max(distance + 1, 1000), heading)
                    sim = Simulator(Scenario(4, 0, (food,)))
                    pilot = Pilot(sim.robot, 4)
                    c = pilot.contacts[1] = Contact(1, 0j, 1 + 0j, [], 4)
                    pilot.move(1670 + 30j)
                    pilot.paired_view(c)
                    if pilot.contacts:
                        pilot.collect(c)
                    self.assertTrue(sim.result()["complete"])

    def test_descending_forecast_keeps_opposite_side_and_does_not_clip(self):
        sim = Simulator(Scenario(4, 3, (Flatbread(1, (810., 0.), 1300.),)))
        pilot = Pilot(sim.robot, 4)
        for axis in (1+0j, rect(1., -.62)):
            c = Contact(1, 0j, axis, [axis*(1300. + 600j)], 4)
            old = (c.poly[:], c.positive[:], c.absent[:], c.seen.copy(), c.aim)
            for last, direction in product((None, 880., 215.), (-1, 1)):
                step = 930. if last is None else .88*last
                offset = direction * max(20., .024*step)
                a, b = pilot.directional_depth(c, 1620.-80j, step, offset, 1500.,
                                               descending=True, previous=last)
                self.assertGreater(a, 0.)
                self.assertLess(a, 1500.)
                self.assertGreaterEqual(abs(b), .024*a)
                self.assertLessEqual(abs(b), .22*a)
                if last is not None:
                    self.assertLess(a, last)
                    self.assertGreater(b * direction, 0.)
            self.assertEqual(old, (c.poly, c.positive, c.absent, c.seen, c.aim))
            self.assertEqual(sim.robot.elapsed_seconds(), 0.)

    def test_descending_forecast_falls_back_on_empty_posterior(self):
        sim = Simulator(Scenario(4, 3, (Flatbread(1, (810., 0.), 1300.),)))
        pilot = Pilot(sim.robot, 4)
        c = Contact(1, 0j, 1+0j, [], 4)
        with patch.object(c, "location_mass", return_value=0.):
            chosen = pilot.directional_depth(c, 760.+3j, 430., -19., 1000.,
                                             descending=True, previous=540.)
        self.assertEqual(chosen, (430., -19.))

    def test_descending_misses_change_sides_and_reduce_depth(self):
        food = Flatbread(1, (190., 0.), 1000., 180.)
        pilot = Pilot(Simulator(Scenario(4, 0, (food,))).robot, 4)
        c = pilot.contacts[1] = Contact(1, 0j, 1 + 0j, [], 4)
        pilot.move(1650 + 0j)
        pilot.descending_view(c)
        first, second = c.absent[:2]
        self.assertGreater(first.real, second.real)
        self.assertLess(first.imag * second.imag, 0)
        self.assertLessEqual(max(z.real for z in c.poly), first.real + 1e-4)
        self.assertLessEqual(min(z.real for z in c.poly), 190.0001)
        self.assertGreaterEqual(max(z.real for z in c.poly), 189.9999)

    def test_last_sector_alternatives_remain_a_full_cover(self):
        for sign in (1, -1):
            ring = [rect(1230., sign * i * math.tau / 6) for i in range(6)]
            scans = [0j] + ring[:-1]
            proposals = [ring[-1]]
            final_options(ring[-1], scans, proposals)
            self.assertGreater(len(proposals), 4)
            self.assertTrue(any(abs(p) < 1100 for p in proposals))
            self.assertTrue(any(abs(p) > 1600 for p in proposals))
            self.assertTrue(all(covers_ring(scans[1:] + [p]) for p in proposals))

    def test_directional_row_view_returns_or_keeps_the_entire_row(self):
        for force_miss in (False, True):
            bread = Flatbread(1, (925., 0.), 1000., 180.)
            sim = Simulator(Scenario(4, 901, (bread,)), log=True)
            pilot = Pilot(sim.robot, 4)
            c = pilot.contacts[1] = Contact(1, 0j, 1+0j, [], 4)
            c.positive.append(100+12j)
            c.seen.add(100+12j)
            c.measurements = 2
            c.poly = [800-5j, 1050-5j, 1050+5j, 800+5j]
            c.center()
            pilot.move(200+125j)
            local = [z - 800 for z in c.poly]
            centers = strip_centers(local, 8)
            before = (c.poly[:], c.seen.copy(), c.positive[:], c.absent[:])
            view = pilot.row_or_view(c, centers, local, 800+0j, 1+0j, 250)
            self.assertIsNotNone(view)
            self.assertEqual(before, (c.poly, c.seen, c.positive, c.absent))
            if force_miss:
                with patch.object(pilot, "row_or_view", return_value=1200+0j):
                    self.assertTrue(pilot.identify_strip(c))
            else:
                self.assertTrue(pilot.identify_strip(c))
            self.assertTrue(sim.result()["complete"])
            reads = [a["result"] for a in sim.result()["actions"] if a["action"] == "listen"]
            self.assertEqual(reads, ["absent"] if force_miss else ["bearing"])

    def test_extra_positive_is_only_a_forecast(self):
        c = Contact(1, 0j, 1+0j, [], 4)
        before = (list(c.positive), list(c.absent), set(c.seen), list(c.poly), c.aim, c.error)
        # A source at x=500 with two stations on opposite sides can be
        # heard by both only in the omnidirectional half of the prior.
        self.assertAlmostEqual(c.location_mass(500+0j), 750.)
        self.assertAlmostEqual(c.location_mass(500+0j, 1000+0j), 500.)
        self.assertAlmostEqual(c.side_probability(0j), 1.)
        self.assertAlmostEqual(c.side_probability(4000+0j), 0.)
        self.assertEqual(before, (c.positive, c.absent, c.seen, c.poly, c.aim, c.error))
        miss = Contact(2, 0j, 1+0j, [1000+300j], 4)
        self.assertAlmostEqual(miss.side_probability(1000+300j), 0.)

    def test_q3_existing_strip_can_defer_a_low_gain_third_view(self):
        sim = Simulator(Scenario(3, 0, (Flatbread(1, (900., 0.), 1000.),)), log=True)
        pilot = Pilot(sim.robot, 3)
        pilot.scans = [0j]
        c = pilot.contacts[1] = Contact(1, 0j, 1+0j, [], 3)
        c.poly = [810-13j, 990-16j, 990+16j, 810+13j]
        c.positive.append(50+30j)
        c.seen.add(50+30j)
        c.measurements = 2
        c.center()
        original = (c.poly[:], c.seen.copy(), c.positive[:], c.absent[:])
        pilot.move(135+455j)
        self.assertGreater(c.error, 83)
        self.assertLess(abs(pilot.at - c.aim), 900)
        self.assertGreater(455, .48 * abs(pilot.at - c.aim))
        pilot.opportunistic()
        self.assertEqual(original, (c.poly, c.seen, c.positive, c.absent))
        pilot.move(900+250j)
        pilot.opportunistic()
        self.assertEqual(c.measurements, 3)
        pilot.collect(c)
        self.assertTrue(sim.result()["complete"])

    def test_q4_side_reads_leave_broad_contact_tuned(self):
        breads = (Flatbread(2, (700., 0.), 1000.), Flatbread(3, (850., 0.), 1000.))
        sim = Simulator(Scenario(4, 0, breads), log=True)
        pilot = Pilot(sim.robot, 4)
        pilot.scans = [0j]
        pilot.contacts[2] = Contact(2, 0j, 1+0j, [], 4)
        c = pilot.contacts[3] = Contact(3, 0j, 1+0j, [], 4)
        c.poly = [780-10j, 920-10j, 920+10j, 780+10j]
        c.center()
        pilot.move(300j)
        pilot.opportunistic()
        reads = [a["channel"] for a in sim.result()["actions"] if a["action"] == "listen"]
        self.assertEqual(reads, [3, 2])
        self.assertEqual(sim.robot.channel(), 2)

    def test_deferred_view_does_not_cut_the_true_contact_region(self):
        sim = Simulator(Scenario(3, 0, (Flatbread(1, (900., 0.), 1000.),)), log=True)
        pilot = Pilot(sim.robot, 3)
        pilot.scans = [-1500j, 0j]
        c = pilot.contacts[1] = Contact(1, 0j, 1+0j, [-1500j], 3)
        c.poly = [810-13j, 990-16j, 990+16j, 810+13j]
        c.center()
        before = (c.poly[:], c.seen.copy(), c.positive[:], c.absent[:])
        pilot.move(65j)
        pilot.opportunistic()
        self.assertEqual(c.measurements, 1)
        self.assertEqual(before, (c.poly, c.seen, c.positive, c.absent))
        self.assertNotIn("listen", [x["action"] for x in sim.result()["actions"]])
        # A later crossing is still eligible and must use the real reading.
        pilot.move(900+300j)
        pilot.opportunistic()
        self.assertEqual(c.measurements, 2)
        self.assertIn(900+300j, c.positive)
        pilot.collect(c)
        self.assertTrue(sim.result()["complete"])

    def test_directional_site_pricing_uses_likelihood_without_pruning(self):
        sim = Simulator(Scenario(4, 0, (Flatbread(1, (930., 0.), 1000., 180.),)))
        pilot = Pilot(sim.robot, 4)
        c = Contact(1, 0j, 1+0j, [], 4)
        c.poly = [720-12j, 1140-12j, 1140+12j, 720+12j]
        c.center()
        saved = c.poly[:], c.positive[:], c.absent[:], c.seen.copy()
        pilot.move(0+300j)
        with patch.object(c, "location_mass", return_value=0.) as likelihood:
            p = pilot.correction(c, 840+30j, 90., 30.)
            self.assertEqual(likelihood.call_count, 5)
            self.assertTrue(math.isfinite(abs(p)))
        self.assertEqual(saved, (c.poly, c.positive, c.absent, c.seen))
        with patch.object(c, "location_mass", side_effect=lambda x: 1. if x.real > 930 else 0.):
            p = pilot.correction(c, 840+30j, 90., 30.)
            self.assertTrue(math.isfinite(abs(p)))
        self.assertEqual(saved, (c.poly, c.positive, c.absent, c.seen))

    def test_correction_preserves_polygon_and_observations(self):
        sim = Simulator(Scenario(4, 0, (Flatbread(1, (600., 0.), 1000., 240.),)))
        pilot = Pilot(sim.robot, 4)
        c = pilot.contacts[1] = Contact(1, 0j, 1 + 0j, [], 4)
        c.aim = 600 + 0j
        c.absent.append(c.aim + 200j)
        before = list(c.poly), list(c.positive), list(c.absent), set(c.seen)
        self.assertEqual(pilot.choose_offset(c, 500, 30), -30)
        point = pilot.correction(c, 500 + 35j, 100, 35)
        self.assertTrue(math.isfinite(abs(point)))
        self.assertEqual((c.poly, c.positive, c.absent, c.seen), before)
        self.assertIn(1, pilot.contacts)

    def test_positive_with_numerical_mismatch_uses_identification(self):
        sim = Simulator(Scenario(4, 0, (Flatbread(1, (330., 0.), 1000., 180.),)))
        pilot = Pilot(sim.robot, 4)
        c = pilot.contacts[1] = Contact(1, 0j, 1 + 0j, [], 4)
        pilot.move(80 + 15j)
        with patch.object(c, "update", return_value=None):
            self.assertTrue(pilot.probe(c))
        self.assertNotIn(1, pilot.contacts)
        self.assertTrue(sim.result()["complete"])

    def test_two_bracketing_misses_exclude_only_the_far_end(self):
        misses = [320 - 65j, 320 + 65j]
        for angle in (0., 0.23, math.pi - 1e-8, -math.pi + 1e-8):
            axis = rect(1, angle)
            c = Contact(1, 0j, axis, [z * axis for z in misses], 4)
            positions = [(z / axis).real for z in c.poly]
            self.assertLess(min(positions), 1.)
            self.assertLess(max(positions), 330.)
            self.assertGreater(max(positions), 319.)
            # A single miss can result from a direction just outside one
            # side of the emitting half-plane; do not eliminate the far end.
            single = Contact(1, 0j, axis, [misses[0] * axis], 4)
            self.assertGreater(max((z / axis).real for z in single.poly), 1000.)

    def test_far_miss_does_not_exclude_a_valid_omni_source(self):
        contact = Contact(1, 0j, 1 + 0j, [1600 + 0j, -1600 + 0j], 4)
        self.assertTrue(contact.possible_heading([100 + 0j, 120 + 2j, 120 - 2j]))
        self.assertLess(min(z.real for z in contact.poly), 100.)
        self.assertGreater(max(z.real for z in contact.poly), 120.)

    def test_heading_estimate_never_discards_a_possible_position(self):
        c = Contact(1, 0j, 1 + 0j, [], 4)
        c.aim = 600 + 0j
        c.absent.append(c.aim + 200j)
        before = list(c.poly)
        self.assertAlmostEqual(c.visibility(c.aim + 300j), 0)
        self.assertAlmostEqual(c.visibility(c.aim - 300j), 1)
        self.assertEqual(c.poly, before)

    def test_side_step_resolves_an_aligned_bearing(self):
        sim = Simulator(Scenario(4, 0, (Flatbread(1, (800., 0.), 1000., 180.),)))
        pilot = Pilot(sim.robot, 4)
        pilot.scans.append(0j)
        c = pilot.contacts[1] = Contact(1, 0j, 1 + 0j, [], 4)
        self.assertFalse(pilot.leave(c.aim))
        self.assertTrue(pilot.leave(950 + 0j))
        self.assertGreater(abs(pilot.at.imag), 60)
        self.assertLess(abs(pilot.at.imag), 90)
        self.assertLess(pilot.at.real, .30 * 950)
        self.assertGreater(c.measurements, 1)
        pilot.collect(c)
        self.assertTrue(sim.result()["complete"])

    def test_shallow_crossing_needs_only_the_short_side_step(self):
        aim = rect(800., math.radians(8))
        case = Scenario(4, 0, (Flatbread(1, (aim.real, aim.imag), 1000., 180.),))
        sim = Simulator(case)
        p = Pilot(sim.robot, 4)
        p.scans.append(0j)
        c = p.contacts[1] = Contact(1, 0j, aim / abs(aim), [], 4)
        self.assertTrue(p.leave(950 + 0j))
        self.assertAlmostEqual(p.at.imag, -40.)
        self.assertGreater(c.measurements, 1)
        p.collect(c)
        self.assertTrue(sim.result()["complete"])

    def test_directional_depth_preserves_bracket_and_observations(self):
        sim = Simulator(Scenario(4, 1, (Flatbread(1, (900., 40.), 1200.),)))
        pilot = Pilot(sim.robot, 4)
        for direction in (1+0j, rect(1, .85)):
            c = Contact(1, 0j, direction, [direction*(600 + 600j)], 4)
            original = (c.poly[:], c.seen.copy(), c.positive[:], c.absent[:])
            far = max((z/direction).real for z in c.poly)
            for here in (0j, 450 - 60j, 380 + 270j):
                a, b = pilot.directional_depth(c, here, 240., 46., far)
                self.assertGreater(a, 0.)
                self.assertLess(a, far)
                self.assertGreaterEqual(abs(b), .025*a)
                self.assertLessEqual(abs(b), .30*a)
            self.assertEqual(original, (c.poly, c.seen, c.positive, c.absent))
            self.assertEqual(c.measurements, 1)
            self.assertEqual(sim.robot.elapsed_seconds(), 0.)

    def test_directional_depth_keeps_original_on_zero_mass(self):
        sim = Simulator(Scenario(4, 1, (Flatbread(2, (200., 30.), 1000.),)))
        pilot = Pilot(sim.robot, 4)
        c = Contact(2, 0j, 1+0j, [], 4)
        with patch.object(c, "location_mass", return_value=0.):
            self.assertEqual(pilot.directional_depth(c, 0j, 260., -36., 900.),
                             (260., -36.))

    def test_omni_second_view_preserves_wedge_and_bracket(self):
        p = Pilot(Simulator(Scenario(3, 0, (Flatbread(1, (1300., 0.), 1400.),))).robot, 3)
        c = Contact(1, 600+0j, 1+0j, [0j], 3)
        before = (c.poly[:], c.aim, c.seen.copy(), c.absent[:], c.positive[:])
        far = max((z-c.origin).real for z in c.poly)
        for sign in (-1, 1):
            step, offset = p.omni_depth(c, 0j, 550., sign * 33., far)
            self.assertTrue(0 < step <= min(far, 975))
            self.assertTrue(.025 * step <= sign * offset <= .30 * step)
            for angle in (-1., 1.):
                for radius in (6., 1000., 1200., 1500.):
                    goal = rect(radius, math.radians(angle))
                    self.assertLessEqual(abs(goal-complex(step, offset)), max(1000., radius))
        self.assertEqual((c.poly, c.aim, c.seen, c.absent, c.positive), before)
        with patch.object(c, "location_mass", return_value=0.):
            self.assertEqual(p.omni_depth(c, 0j, 550., 33., far), (550., 33.))

    def test_side_distance_is_only_a_forecast_and_rotates_with_the_leg(self):
        for q, nominal, expected in ((3, 350., .48), (4, 330., .28)):
            case = Scenario(q, 12, (Flatbread(1, (0., 800.), 1000.),))
            for u in (1+0j, 1j, rect(1., .71)):
                sim = Simulator(case, log=True)
                pilot = Pilot(sim.robot, q)
                pilot.scans.append(0j)
                c = Contact(1, 0j, 1j*u, [], q)
                before = c.poly[:], c.seen.copy(), c.positive[:], c.absent[:]
                along = pilot.side_distance(1500*u, [c], u, 1500., nominal)
                self.assertAlmostEqual(along, nominal * expected)
                self.assertEqual(before, (c.poly, c.seen, c.positive, c.absent))
                self.assertEqual(sim.robot.elapsed_seconds(), 0.)
                self.assertEqual(sim.result()["actions"], [])

    def test_side_distance_with_no_weight_keeps_the_original_step(self):
        case = Scenario(4, 21, (Flatbread(1, (0., 800.), 1000., 270.),))
        sim = Simulator(case)
        pilot = Pilot(sim.robot, 4)
        pilot.scans.append(0j)
        c = pilot.contacts[1] = Contact(1, 0j, 1j, [], 4)
        with patch.object(c, "location_mass", return_value=0.):
            self.assertTrue(pilot.leave(1500 + 0j))
            self.assertEqual(pilot.at, 330 + 0j)
            self.assertEqual(c.measurements, 2)
        pilot.collect(c)
        self.assertTrue(sim.result()["complete"])

    def test_clear_crossing_view_stays_on_the_planned_leg(self):
        for question, heading in ((3, None), (4, 270.)):
            case = Scenario(question, 7, (Flatbread(1, (0., 800.), 1000., heading),))
            sim = Simulator(case)
            pilot = Pilot(sim.robot, question)
            pilot.scans.append(0j)
            c = pilot.contacts[1] = Contact(1, 0j, 1j, [], question)
            self.assertTrue(pilot.leave(1500 + 0j))
            self.assertEqual(pilot.at.imag, 0.)
            self.assertTrue(0 < pilot.at.real <= 350.)
            self.assertEqual(c.measurements, 2)
            self.assertFalse(pilot.leave(1500 + 0j))
            pilot.collect(c)
            self.assertTrue(sim.result()["complete"])

    def test_replanning_keeps_the_same_contact_until_eaten(self):
        case = Scenario(4, 0, (Flatbread(1, (800., 0.), 1000., 180.),))
        sim = Simulator(case)
        pilot = Pilot(sim.robot, 4)
        c = pilot.contacts[1] = Contact(1, 0j, 1 + 0j, [], 4)
        pilot.move(200j)
        pilot.collect(c, after=1000j, replan=True)
        self.assertIs(pilot.contacts[1], c)
        self.assertGreater(c.measurements, 1)
        self.assertFalse(sim.result()["complete"])
        pilot.collect(c)
        self.assertNotIn(1, pilot.contacts)
        self.assertTrue(sim.result()["complete"])

    def test_omni_miss_can_trim_but_directional_miss_cannot(self):
        # A previous miss at the origin excludes x < 1000 only in Q3.
        before = [0j]
        omni = Contact(1, 950 + 0j, 1 + 0j, before, 3)
        half = Contact(1, 950 + 0j, 1 + 0j, before, 4)
        self.assertGreater(min(z.real for z in omni.poly), 999.0)
        self.assertLess(min(z.real for z in half.poly), 951.0)

    def test_omni_misses_retain_edge_of_feasible_wedge(self):
        for angle in (-1, 1):
            for r in (20.01, 500, 999.99, 1499.99):
                p = rect(r, math.radians(angle))
                report = Contact(1, 0j, 1 + 0j, [p + v * (max(r, 1000) + 0.01)
                                               for v in (1, -1, 1j, -1j)], 3)
                for j in range(36):
                    u = rect(1, j * math.tau / 36)
                    support = max((u.conjugate() * w).real for w in report.poly)
                    self.assertGreaterEqual(support + 1e-5, (u.conjugate() * p).real)

    def test_two_misses_shrink_depth_instead_of_discarding_the_channel(self):
        case = Scenario(4, 0, (Flatbread(1, (35., 0.), 1000., 180.),))
        sim = Simulator(case, log=True)
        pilot = Pilot(sim.robot, 4)
        contact = Contact(1, 0j, 1 + 0j, [], 4)
        pilot.contacts[1] = contact
        pilot.paired_view(contact)
        if pilot.contacts:
            pilot.collect(contact)
        result = sim.result()
        reads = [a["result"] for a in result["actions"] if a["action"] == "listen"]
        self.assertEqual(reads[:2], ["absent", "absent"])
        self.assertTrue(result["complete"])

    def test_paired_view_at_both_angular_error_limits(self):
        for angle in (-1, 1):
            for tangent in (-90, 90):
                for distance in (320., 999., 1499.):
                    z = rect(distance, math.radians(angle))
                    facing = (angle + 180 + tangent) % 360
                    food = Flatbread(1, (z.real, z.imag), max(1000., distance + 1), facing)
                    sim = Simulator(Scenario(4, 0, (food,)))
                    pilot = Pilot(sim.robot, 4)
                    contact = Contact(1, 0j, 1 + 0j, [], 4)
                    pilot.contacts[1] = contact
                    pilot.paired_view(contact)
                    if pilot.contacts:
                        self.assertGreater(contact.measurements, 1)
                        pilot.collect(contact)
                    self.assertTrue(sim.result()["complete"])


    def test_pending_sweep_reuses_active_channel_and_keeps_the_last_unknown(self):
        for question in (3, 4):
            for active, first in ((1, [1, 2, 3]), (2, [2, 1, 3])):
                with self.subTest(question=question, active=active):
                    sim = Simulator(Scenario(question, 1, (
                        Flatbread(1, (700., 0.), 1000.),)), log=True)
                    p = Pilot(sim.robot, question)
                    p.station()
                    sim.robot.listen(active)
                    p.move(200j)
                    previous = len(sim.result()["actions"])
                    p.station()
                    events = sim.result()["actions"][previous:]
                    reads = [a["channel"] for a in events if a["action"] == "listen"]
                    self.assertEqual(reads, first + list(range(4, 21)))
                    # The move to this station is charged lazily at the
                    # first observation, with no intervening switch.
                    self.assertEqual([a["action"] for a in events[:2]], ["move", "listen"])
                    self.assertEqual(events[0]["position_m"], (0., 200.))
                    self.assertEqual(events[1]["channel"], active)
                    self.assertEqual(sum(a["action"] == "switch" for a in events), 19)
                    self.assertIn(sim.robot.channel(), p.unknown)
                    self.assertEqual(p.contacts[1].measurements, 2)
                    p.opportunistic()
                    self.assertEqual(len(sim.result()["actions"]), previous + len(events))

    def test_known_strong_hit_cannot_move_the_sweep(self):
        # A noisy direction can put a prior contact off the reported axis.
        # Make the second sight eligible, then touch its strong disk.
        sim = Simulator(Scenario(3, 123, (
            Flatbread(1, (700., 0.), 1000.), Flatbread(2, (704., 0.), 1000.),
        )), log=True)
        p = Pilot(sim.robot, 3)
        p.station()
        p.move(700 + 2j)
        for c in p.contacts.values():
            c.aim = p.at
        previous = len(sim.result()["actions"])
        p.station()
        events = sim.result()["actions"][previous:]
        reads = [a for a in events if a["action"] == "listen"]
        self.assertEqual({a["channel"] for a in reads}, set(range(1, 21)))
        self.assertTrue(all(a["position_m"] == (700., 2.) for a in reads))
        self.assertTrue(sim.result()["complete"])

    def test_deferred_numerical_fallback_finishes_sweep_first(self):
        sim = Simulator(Scenario(3, 3, (Flatbread(1, (700., 0.), 1000.),)), log=True)
        p = Pilot(sim.robot, 3)
        p.station()
        p.move(200j)
        previous = len(sim.result()["actions"])
        with patch.object(p.contacts[1], "update", return_value=None):
            p.station()
        events = sim.result()["actions"][previous:]
        reads = [a for a in events if a["action"] == "listen"]
        self.assertEqual({a["channel"] for a in reads}, set(range(1, 21)))
        self.assertTrue(all(a["position_m"] == (0., 200.) for a in reads))
        self.assertTrue(sim.result()["complete"])

    def test_strong_signals_at_one_station(self):
        breads = tuple(Flatbread(ch, ((-1)**ch * 4., 0.), 1000.) for ch in range(1, 5))
        for q in (3, 4):
            game = play_scenario(Scenario(q, 0, breads))
            result = game["result"]
            self.assertTrue(result["complete"])
            self.assertGreater(result["time_until_strategy_stops_s"], result["collection_time_s"])
            self.assertEqual(result["seconds_per_flatbread"], result["actions"][-1]["elapsed_s"] / 4)

    def test_identification_strip_reaches_both_extremes(self):
        for far_side in (False, True):
            for sign in (-1, 1):
                z = complex(340 if far_side else 200, sign * 4)
                sim = Simulator(Scenario(4, 0, (Flatbread(1, (z.real, z.imag), 1000., 0.),)),
                                log=True)
                pilot = Pilot(sim.robot, 4)
                c = pilot.contacts[1] = Contact(1, 0j, 1+0j, [], 4)
                c.poly = [200-4j, 340-4j, 340+4j, 200+4j]
                c.center()
                if not far_side:
                    pilot.move(400 + 0j)
                self.assertTrue(pilot.identify_strip(c))
                self.assertNotIn(1, pilot.contacts)
                result = sim.result()
                self.assertTrue(result["complete"])
                actions = [x["action"] for x in result["actions"]]
                self.assertEqual(actions.count("identify"), 4)
                self.assertNotIn("listen", actions)

    def test_polygon_strip_covers_edges_not_just_vertices(self):
        # The bounding rectangle would require three disks. The diamond fits
        # in two. Distances to the nearest center attain their maxima at the
        # vertices and the cuts between consecutive nearest-center cells.
        diamond = [0j, 36 + 10j, 72 + 0j, 36 - 10j]
        self.assertEqual(strip_centers(diamond, 1), [])
        self.assertEqual(len(strip_centers(diamond, 2)), 2)
        for poly in (diamond, [0j, 44 + 17j, 89 + 3j, 98 - 2j, 37 - 12j],
                     [0j, 80 + 0j], [-0.1j, 0j, 0.1j]):
            centers = strip_centers(poly, 9)
            self.assertNotEqual(centers, [])
            self.assertEqual(centers, sorted(centers))
            points = list(poly)
            for a, b in zip(centers, centers[1:]):
                cut = (a + b) / 2
                for i, z in enumerate(poly):
                    w = poly[i-1]
                    if (z.real - cut) * (w.real - cut) < 0:
                        points.append(z + (w-z) * ((cut-z.real)/(w.real-z.real)))
            for z in points:
                self.assertLess(min(abs(z - x) for x in centers), 20)

    def test_repriced_strip_has_no_hole_between_covered_vertices(self):
        poly = [-1j, 1j, 72+1j, 72-1j]
        self.assertFalse(row_covered(poly, []))
        # Every vertex is in range, but a central area is not. A polygon
        # vertex-only test would incorrectly accept this off-axis layout.
        self.assertFalse(row_covered(poly, [12+4j, 60-4j]))
        self.assertTrue(row_covered(poly, [18+4j, 54-4j]))
        original = poly[:]
        with patch("flatbread_search.row_covered", return_value=False):
            centers = strip_centers(poly, 5)
            self.assertEqual(plan_strip(poly, centers, -500+300j, 72), centers)
        self.assertEqual(poly, original)

    def test_strip_prices_turning_back_and_failed_identification(self):
        poly = [-2j, 2j, 55+2j, 55-2j]
        greedy = strip_centers(poly, 5)
        start = -500 + 300j
        route = plan_strip(poly, greedy, start, 55)
        self.assertEqual(len(route), len(greedy))
        self.assertLess(route[0].real, greedy[0])
        self.assertGreater(route[0].imag, 0)
        self.assertTrue(row_covered(poly, route))

        def finish(sites, x):
            last, cost = start, 0.
            for p in sites:
                cost += abs(last - p) + 15
                if abs(x - p) <= 20:
                    return cost + abs(x - p)
                last = p
            self.fail("uncovered point")

        points = [complex(x, y) for x in range(56) for y in (-2, 0, 2)]
        self.assertLess(sum(finish(route, x) for x in points),
                        sum(finish(greedy, x) for x in points))

    def test_strip_repricing_in_both_directions_and_degenerate_cases(self):
        for poly in ([0j, 87+0j], [0j, 36+10j, 72+0j, 36-10j],
                     [-10j, 12+10j, 118+2j, 108-8j]):
            span = max(z.real for z in poly)
            for points in (poly, [span - z for z in poly]):
                baseline = strip_centers(points, 9)
                for start in (-300+500j, -400-100j, 0j):
                    trial = plan_strip(points, baseline, start, span)
                    self.assertEqual(len(trial), len(baseline))
                    self.assertTrue(row_covered(points, trial))
                    for i, a in enumerate(points):
                        for j in range(101):
                            p = a + (points[i-1] - a) * (j / 100)
                            self.assertLess(min(abs(z - p) for z in trial), 20)
        self.assertEqual(plan_strip([0j], [], 0j, 0), [])
        self.assertEqual(plan_strip([0j], [0.], 0j, 0), [0.])

    def test_wide_region_keeps_contact_for_fallback(self):
        sim = Simulator(Scenario(4, 0, (Flatbread(1, (200., 0.), 1000., 0.),)))
        pilot = Pilot(sim.robot, 4)
        c = pilot.contacts[1] = Contact(1, 0j, 1+0j, [], 4)
        c.poly = [170-26j, 230-26j, 230+26j, 170+26j]
        c.center()
        self.assertFalse(pilot.identify_strip(c))
        self.assertIn(1, pilot.contacts)
        pilot.guarantee(c)
        self.assertTrue(sim.result()["complete"])

    def test_location_mass_integrates_range_and_heading(self):
        for q in (3, 4):
            c = Contact(1, 0j, 1 + 0j, [], q)
            point = 600 + 0j
            # Two perpendicular positives leave a quarter-turn of headings.
            c.positive.append(point + 800j)
            c.absent.append(point + 1100)
            self.assertAlmostEqual(c.location_mass(point), 225 if q == 4 else 100)
            c.absent.append(point - 1200)
            self.assertAlmostEqual(c.location_mass(point), 150 if q == 4 else 100)
            # Equal-distance misses must never try to order complex points.
            c.absent.append(point - 1100)
            self.assertAlmostEqual(c.location_mass(point), 125 if q == 4 else 100)
            self.assertEqual(c.location_mass(1900 + 0j), 0)

    def test_likelihood_moves_aim_not_certificate(self):
        c = Contact(1, 0j, 1 + 0j, [], 3)
        c.positive.append(10j)
        c.measurements = 2
        c.poly = [820 - 4j, 1280 - 4j, 1280 + 4j, 820 + 4j]
        before = c.poly[:]
        c.center()
        self.assertLess(c.aim.real, 1050)
        self.assertEqual(c.poly, before)
        self.assertEqual(c.error, max(abs(p - c.aim) for p in before))
        c.absent.append(1000 + 0j)  # no feasible samples: retain the full box
        c.center()
        self.assertEqual(c.poly, before)
        self.assertAlmostEqual(c.aim.real, 1050)

    def test_route_replanning_cannot_mutate_shared_templates(self):
        for q in (3, 4):
            sim = Simulator(Scenario(q, 0, (Flatbread(1, (600., 0.), 1000.),)))
            pilot = Pilot(sim.robot, q)
            pilot.station()
            original = pilot.route()
            walk = pilot.route()
            walk.clear()
            self.assertEqual(pilot.route(), original)
            if q == 3:
                self.assertTrue(covers_ring(original))
            else:
                self.assertTrue(covers_directions([0j] + original))

    def test_fifth_candidate_is_explicit_and_keeps_station_order(self):
        contacts = [SimpleNamespace(aim=p) for p in (80j, 200j, -30j, 30j, 20j)]
        stations = [90 + 0j, 110 + 0j]
        route = interleave(0j, stations, contacts, limit=5)
        self.assertEqual([p for p in route if isinstance(p, complex)], stations)
        self.assertCountEqual([p for p in route if not isinstance(p, complex)], contacts)


    def test_row_order_matches_all_permutations_on_a_small_row(self):
        poly = [-4j, 72-4j, 72+4j, 4j]
        row = [13., 38., 62.]
        at, aim = -60+50j, 36+0j
        u = (at-aim)/abs(at-aim)
        extra = [aim+6*u, aim-11+4*u, aim+11+2*u]
        best = price_row_order(poly, row, at, aim)
        self.assertTrue(row_covered(poly, best))
        self.assertTrue(all(best.count(p) == 1 for p in row))

        # Independently integrate the union of previously missed intervals.
        def fee(order):
            left = strip_bands(poly, 5)
            total = distance = 0.
            prev = at
            for p in order:
                distance += abs(p-prev) + 15.
                prev = p
                tail = []
                for lo, hi, y in left:
                    dy = abs(p.imag-y)
                    width = math.sqrt(max(0., 20.**2 - dy**2))
                    a, b = max(lo, p.real-width), min(hi, p.real+width)
                    if a >= b:
                        tail.append((lo, hi, y))
                        continue
                    total += distance*(b-a)
                    total += distance_integral(b-p.real, dy) - distance_integral(a-p.real, dy)
                    if a > lo:
                        tail.append((lo, a, y))
                    if b < hi:
                        tail.append((b, hi, y))
                left = tail
            self.assertFalse(left)
            return total

        self.assertAlmostEqual(fee(best), min(map(fee, permutations(row + extra))), places=6)

    def test_row_order_preserves_degenerate_and_long_rows(self):
        for n in (1, 2, 4, 6, 9):
            sites = [12. + 24.*j for j in range(n)]
            self.assertEqual(price_row_order([0j, 24*n+0j], sites, -40j, 12.), sites)

    def test_refined_look_keeps_coverage_and_reduces_a_separate_grid_cost(self):
        poly = [-4j, 96-4j, 96+4j, 4j]
        row = [14., 48., 82.]
        at = -50-200j

        def fee(order, density):
            # Direct midpoint sum; do not reuse the slice/backup integrals.
            total = 0.
            for i in range(400):
                for j in range(11):
                    z = (i + .5) * .24 + 1j * (-4 + 8 * (j + .5) / 11)
                    traveled = 0.
                    previous = at
                    for p in order:
                        traveled += abs(p - previous) + 15.
                        previous = p
                        if abs(z - p) <= 20.:
                            total += density(z) * (traveled + abs(z - p))
                            break
                    else:
                        self.fail("uncovered point, even if assigned zero density")
            return total / 4400

        for density in (lambda z: 1., lambda z: float(z.real > 20)):
            plan = refine_look(poly, row, at, density)
            self.assertEqual(row, [14., 48., 82.])
            self.assertTrue(row_covered(poly, plan))
            self.assertTrue(all(p in plan for p in row))
            self.assertLess(fee(plan, density), fee(row, density) - 2.)

    def test_refined_look_preserves_unknown_or_degenerate_rows(self):
        poly = [-4j, 96-4j, 96+4j, 4j]
        row = [14., 48., 82.]
        self.assertEqual(refine_look(poly, row, -100j, lambda z: 0.), row)
        self.assertEqual(refine_look([0j, 96+0j], row, -100j, lambda z: 1.), row)
        for n in (0, 1, 8):
            sites = [12. + 24*i for i in range(n)]
            self.assertEqual(refine_look(poly, sites, -100j, lambda z: 1.), sites)

    def test_omni_early_identification_can_miss_without_losing_the_old_stop(self):
        for x, count in ((183., 1), (217., 2)):
            sim = Simulator(Scenario(3, 1, (Flatbread(1, (x, 0.), 1000.),)), log=True)
            pilot = Pilot(sim.robot, 3)
            c = pilot.contacts[1] = Contact(1, 0j, 1+0j, [], 3)
            c.measurements = 2
            c.poly = [182-1j, 218-1j, 218+1j, 182+1j]
            c.center()
            original = c.poly[:]
            stop = early_identification(0j, c.aim, c.poly)
            pilot.collect(c)
            result = sim.result()
            looks = [a["position_m"] for a in result["actions"] if a["action"] == "identify"]
            self.assertEqual(len(looks), count)
            self.assertAlmostEqual(looks[0][0], 188.)
            if count == 2:
                self.assertEqual(looks[1], (stop.real, stop.imag))
            self.assertEqual(c.poly, original)
            self.assertTrue(result["complete"])

    def test_omni_row_extra_view_is_only_a_price(self):
        sim = Simulator(Scenario(3, 1, (Flatbread(1, (890., 0.), 1300.),)))
        pilot = Pilot(sim.robot, 3)
        c = pilot.contacts[1] = Contact(1, 0j, 1+0j, [], 3)
        c.measurements = 2
        c.positive.append(100+12j)
        c.seen.add(100+12j)
        c.poly = [800-5j, 980-5j, 980+5j, 800+5j]
        c.center()
        local = [z-800 for z in c.poly]
        sites = strip_centers(local, 6)
        original = c.poly[:], c.seen.copy(), c.positive[:], c.absent[:]
        for at, take in ((200+125j, False), (240+390j, True)):
            pilot.move(at)
            when = sim.robot.elapsed_seconds()
            view = pilot.row_or_view(c, sites, local, 800+0j, 1+0j, 180.)
            self.assertEqual(view is not None, take)
            self.assertEqual(original, (c.poly, c.seen, c.positive, c.absent))
            self.assertEqual(when, sim.robot.elapsed_seconds())

    def test_branch_strip_preserves_full_fallback_after_interior_start(self):
        poly = [-3j, 79-3j, 79+3j, 3j]
        at = 39.5 + 600j
        row = plan_strip(poly, strip_centers(poly, 5), at, 79)
        chosen = branch_strip(poly, row, at, 39.5)
        self.assertNotIn(chosen[0], row)
        self.assertTrue(all(p in chosen for p in row))
        self.assertTrue(row_covered(poly, chosen))
        # Both tails must be recoverable if the middle attempt failed.
        self.assertGreater(abs(poly[0] - chosen[0]), 20)
        self.assertGreater(abs(poly[1] - chosen[0]), 20)

    def test_branch_strip_keeps_nearby_sites_and_flat_fallback(self):
        row = [18., 18.5, 51., 78.]
        self.assertEqual(branch_strip([0j, 90+0j], row, 35j, 44.), row)
        for sign in (-1, 1):
            poly = [-4j, 90-4j, 90+4j, 4j]
            trial = branch_strip(poly, row, 32 + sign * 400j, 40 + 2j)
            self.assertTrue(all(p in trial for p in row))
            self.assertTrue(row_covered(poly, trial))

    def test_broadside_central_attempt_does_not_abandon_strip_ends(self):
        for end in (200., 280.):
            sim = Simulator(Scenario(4, 0, (Flatbread(1, (end, 0.), 1000., 90.),)))
            pilot = Pilot(sim.robot, 4)
            c = pilot.contacts[1] = Contact(1, 0j, 1 + 0j, [], 4)
            c.poly = [200 - 2j, 280 - 2j, 280 + 2j, 200 + 2j]
            c.center()
            pilot.move(240 + 600j)
            self.assertTrue(pilot.identify_strip(c))
            self.assertTrue(sim.result()["complete"])
            self.assertNotIn(1, pilot.contacts)

    def test_omni_correction_uses_the_updated_strip_without_shrinking_it(self):
        food = Flatbread(1, (840., 0.), 1000.)
        sim = Simulator(Scenario(3, 0, (food,)))
        pilot = Pilot(sim.robot, 3)
        pilot.station()
        c = pilot.contacts[1]
        pilot.move(65 + 95j)
        self.assertTrue(pilot.probe(c))
        saved = c.poly[:], c.positive[:], c.absent[:], c.seen.copy()
        goal = c.aim - 85 * c.axis + 20j * c.axis
        point = pilot.correction(c, goal, 85., 20.)
        self.assertTrue(math.isfinite(abs(point)))
        self.assertNotIn(point, c.seen)
        self.assertEqual(saved, (c.poly, c.positive, c.absent, c.seen))
        pilot.collect(c)
        self.assertTrue(sim.result()["complete"])

    def test_strip_approach_direction_keeps_the_endpoints_recoverable(self):
        for q in (3, 4):
            for at in (0j, 700 + 0j, 300 + 450j):
                for endpoint in (200., 370.):
                    food = Flatbread(1, (endpoint, 0.), 1000., 180. if q == 4 else None)
                    sim = Simulator(Scenario(q, 0, (food,)))
                    pilot = Pilot(sim.robot, q)
                    c = pilot.contacts[1] = Contact(1, 0j, 1 + 0j, [], q)
                    c.poly = [200 - 2j, 370 - 2j, 370 + 2j, 200 + 2j]
                    c.measurements = 2
                    c.center()
                    pilot.move(at)
                    if at.imag:
                        # A long sideways sweep is declined, not discarded.
                        self.assertFalse(pilot.identify_strip(c))
                        self.assertIn(1, pilot.contacts)
                        pilot.collect(c)
                    else:
                        self.assertTrue(pilot.identify_strip(c))
                    self.assertTrue(sim.result()["complete"])

    def test_maximum_count_still_requires_collection(self):
        breads = tuple(Flatbread(i + 1, (30. * (i + 1), 0.), 1000.)
                       for i in range(MAX_FLATBREADS))
        for q in (3, 4):
            sim = Simulator(Scenario(q, 0, breads))
            solve(sim.robot, q)
            self.assertEqual(sim.result()["eaten"], MAX_FLATBREADS)

    def test_maximum_is_not_part_of_the_reported_average(self):
        one = Scenario(3, 0, (Flatbread(1, (0., 0.), 1000.),))
        full = Scenario(3, 0, tuple(Flatbread(i + 1, (0., 0.), 1000.)
                                    for i in range(MAX_FLATBREADS)))
        with patch("flatbread_benchmark.generate", side_effect=[one, full]):
            result = evaluate(3, 0, 2)
        self.assertTrue(result["all_complete"])
        self.assertEqual((result["max_rounds"], result["non_max_rounds"]), (1, 1))
        self.assertEqual(result["mean_stop_seconds_per_flatbread_non_max"],
                         result["cases"][0]["time_until_strategy_stops_s"])
        with patch("flatbread_benchmark.generate", return_value=full):
            self.assertIsNone(evaluate(3, 0, 1)["mean_stop_seconds_per_flatbread_non_max"])

    def test_incomplete_game_cannot_earn_a_mean(self):
        one = Scenario(3, 0, (Flatbread(1, (0., 0.), 1000.),))
        with patch("flatbread_benchmark.generate", return_value=one), patch("flatbread_benchmark.solve"):
            result = evaluate(3, 0, 1)
        self.assertFalse(result["all_complete"])
        self.assertIsNone(result["mean_stop_seconds_per_flatbread_non_max"])


if __name__ == "__main__":
    unittest.main()
