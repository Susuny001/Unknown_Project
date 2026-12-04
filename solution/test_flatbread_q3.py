import math
import unittest
from dataclasses import asdict
from itertools import permutations

import numpy as np

from flatbread_q3 import (
    JointOmniSearch, OmniSearch, RangeIntegratedCover, SweepGap, Visit, field_covered,
    guaranteed_bearing_radius, shared_second_bearings, short_confirmation,
)
from flatbread_q3_bound import minimum_travel_floor_mm, replay_deadline
from flatbread_q3_heuristic import HeuristicOmniSearch, RouteEstimate
from flatbread_route import precedence_route
from flatbread_search import Track, covered_omni, ring
from flatbread_simulator import ARENA_RADIUS, MIN_RECEPTION, Flatbread, Reading, Scenario, Simulator


class Question3Tests(unittest.TestCase):
    def test_joint_cost_order_matches_exhaustive_search(self):
        origin = (0., 0.)
        scenario = Scenario(3, 1, (Flatbread(2, (650., 30.), MIN_RECEPTION),
                                   Flatbread(3, (120., 340.), MIN_RECEPTION),
                                   Flatbread(4, (-400., 99.), MIN_RECEPTION)))
        search = JointOmniSearch(Simulator(scenario).robot)
        search.scout(origin)
        radii = {2: 540., 3: 630., 4: 300.}
        first_survey, second_survey, bearing = (980., -540.), (740., 830.), (-180., 40.)
        visits = [Visit((680., 30.), pickup=2), Visit((90., 420.), pickup=3),
                  Visit((-400., 85.), pickup=4), Visit(first_survey, survey=True),
                  Visit(second_survey, survey=True), Visit(bearing, bearings=(2,))]
        effects = {first_survey: {3: 100., 4: 120.}, second_survey: {3: 50.}, bearing: {2: 40.}}

        def opening_penalty(first):
            return 6. if first.survey else 0.

        feasible = [list(order) for order in permutations(visits) if order.index(visits[5]) < order.index(visits[0])]
        for integrate_range in (False, True):
            def forecast(order):
                return (search.forecast(origin, order, radii, effects, integrate_range=integrate_range)
                        + opening_penalty(order[0]))

            score, order = search.exact_forecast_route(
                origin, visits, radii, effects, opening_penalty, integrate_range=integrate_range,
            )
            self.assertIn(order, feasible)
            self.assertAlmostEqual(score, forecast(order))
            self.assertAlmostEqual(score, min(map(forecast, feasible)))

    def test_reception_radius_is_shared_by_negative_readings_at_different_stations(self):
        cover = RangeIntegratedCover()
        cover.x[0] = cover.y[0] = 0.
        cover.add((1250., 0.))
        self.assertAlmostEqual(cover.remaining[0], .50)
        cover.add((0., 1100.))
        self.assertAlmostEqual(cover.remaining[0], .20)
        cover.add((-1450., 0.))
        self.assertAlmostEqual(cover.remaining[0], .20)

    def test_joint_route_respects_only_required_precedence(self):
        start = (0., 0.)
        points = [(1., 0.), (3., 0.), (-2., 1.), (1., 2.), (-2., -1.)]
        requirements = [1 << 3, 0, 1 << 3, 0, 0]
        order = precedence_route(start, points, requirements)

        def cost(route):
            path = [start, *(points[index] for index in route)]
            return sum(math.dist(a, b) for a, b in zip(path, path[1:]))

        feasible = [candidate for candidate in permutations(range(len(points)))
                    if candidate.index(3) < min(candidate.index(0), candidate.index(2))]
        self.assertIn(tuple(order), feasible)
        self.assertAlmostEqual(cost(order), min(map(cost, feasible)))
        self.assertIsNone(precedence_route(start, points[:2], [2, 1]))

    def test_heuristic_charges_a_shared_bearing_and_respects_its_dependencies(self):
        origin, station = (0., 0.), (300., 300.)
        position = (640., 100.)
        scenario = Scenario(3, 0, (Flatbread(3, position, MIN_RECEPTION),))
        search = HeuristicOmniSearch(Simulator(scenario).robot)
        search.scout(origin)
        visits = [Visit(station, bearings=(3,)), Visit(position, pickup=3)]
        places = {3: np.broadcast_to(position, (9, 2))}
        estimate = RouteEstimate(search, origin, visits, places, {3: 450.}, {station: {3: 80.}})
        self.assertEqual(estimate.cost((1, 0)), math.inf)
        cost = (math.dist(origin, station) + math.dist(station, position)) / 5 + 6 + search.service(80.)
        self.assertAlmostEqual(estimate.cost((0, 1)), cost)

    def test_heuristic_skips_an_unneeded_bearing_with_multiple_pending_targets(self):
        origin = (0., 0.)
        scenario = Scenario(3, 0, (Flatbread(3, (550., 25.), MIN_RECEPTION),
                                   Flatbread(5, (600., 310.), MIN_RECEPTION)))
        simulation = Simulator(scenario)
        search = HeuristicOmniSearch(simulation.robot)
        search.scout(origin)
        simulation.robot.move((340., 260.))
        search.observe(3)
        track = search.tracks[3]
        self.assertEqual(len(search.tracks), 2)
        center, radius = track.location()
        self.assertLess(radius, 20.)
        self.assertFalse(search.worth_refining_after_survey(track, center, radius))

    def test_shifted_survey_can_cover_using_two_disks_on_a_ray(self):
        regular = ring(6, 1150.)
        shifted = ring(6, 1780.)[-1]
        stations = {(0., 0.), *regular[:-1], shifted}
        self.assertFalse(covered_omni(stations))
        self.assertTrue(field_covered(stations))
        self.assertFalse(field_covered(stations - {shifted}))

    def test_perimeter_coverage_can_leave_an_interior_hole(self):
        stations = set(ring(6, 1500.))
        self.assertFalse(field_covered(stations))
        self.assertTrue(field_covered(stations | {(0., 0.)}))

    def test_collection_stop_can_replace_a_survey_with_one_neighbor_shift(self):
        origin = (0., 0.)
        search = JointOmniSearch(Simulator(Scenario(3, 0, (Flatbread(1, origin, MIN_RECEPTION),))).robot)
        search.scout(origin)
        planned = set(ring(6, 1130.))
        position = ring(6, 1130., math.radians(4))[0]
        self.assertFalse(field_covered({origin, position} | (planned - {(1130., 0.)})))
        candidates = list(search.survey_here(position, [Visit(point, survey=True) for point in sorted(planned)]))
        self.assertEqual(len(candidates), 1)
        stations = {visit.point for visit in candidates[0]}
        self.assertEqual(len(stations), len(planned))
        self.assertEqual(len(stations & planned), 4)
        self.assertIn(position, stations)
        self.assertTrue(field_covered({origin} | stations))
        self.assertFalse(field_covered({origin} | (stations - {position})))
        self.assertEqual(search.scouted, {origin})

    def test_sector_scan_uses_a_station_on_the_direct_route_if_possible(self):
        gap = SweepGap(-math.pi / 6, math.pi / 6)
        start, end = (1000., 0.), (1300., 0.)
        station = gap.closest_on_route(start, end)
        self.assertIsNotNone(station)
        self.assertAlmostEqual(math.dist(start, station) + math.dist(station, end), math.dist(start, end))
        for radius in (MIN_RECEPTION, ARENA_RADIUS):
            for index in range(-15, 16):
                angle = index * math.pi / 90
                point = (radius * math.cos(angle), radius * math.sin(angle))
                self.assertLess(math.dist(station, point), MIN_RECEPTION)

    def test_two_new_scans_close_the_remaining_sector(self):
        scanned = {(0., 0.), *ring(6, 1130.)[2:]}
        route = short_confirmation((850., 30.), scanned)
        self.assertEqual(len(route), 2)
        self.assertTrue(field_covered(scanned | set(route)))
        self.assertFalse(field_covered(scanned | {route[0]}))
        self.assertFalse(field_covered(scanned | {route[1]}))

    def test_one_station_certifies_second_bearings_for_two_channels(self):
        origin = (0., 0.)
        station = (700., 500.)
        tracks = {channel: Track(omnidirectional=True) for channel in (3, 6)}
        for channel, track in tracks.items():
            track.add(origin, Reading("bearing", {3: 0., 6: 10.}[channel]))
        options = shared_second_bearings(tracks, [origin, station, station, (-2000., 0.)])
        self.assertEqual(list(options), [station])
        self.assertEqual(set(options[station]), set(tracks))
        for channel, angle in ((3, 0.), (6, 10.)):
            for radius in (300., 1500.):
                for error in (-1., 1.):
                    track = Track(omnidirectional=True)
                    track.add(origin, Reading("bearing", angle))
                    target = (radius * math.cos(math.radians(angle + error)),
                              radius * math.sin(math.radians(angle + error)))
                    bearing = math.degrees(math.atan2(target[1] - station[1], target[0] - station[0]))
                    bound = guaranteed_bearing_radius(track, station)
                    self.assertIsNotNone(bound)
                    track.add(station, Reading("bearing", (bearing + error) % 360))
                    self.assertLessEqual(track.location()[1], bound)

    def test_good_region_figure_sites(self):
        track = Track(omnidirectional=True)
        track.add((0., 0.), Reading("bearing", 90.))
        good = guaranteed_bearing_radius(track, (450., 750.))
        bad = guaranteed_bearing_radius(track, (0., 750.))
        self.assertIsNotNone(good)
        self.assertIsNotNone(bad)
        self.assertLess(good, 160.)
        self.assertGreater(bad, 160.)

    def test_shared_station_skips_previously_observed_channels(self):
        origin, station = (0., 0.), (700., 500.)
        scenario = Scenario(3, 1, (Flatbread(3, (600., 0.), MIN_RECEPTION),
                                   Flatbread(6, (700., 120.), MIN_RECEPTION)))
        simulation = Simulator(scenario, log=True)
        search = OmniSearch(simulation.robot, 3)
        search.observe(3)
        search.observe(6)
        offers = shared_second_bearings(search.tracks, [station])
        self.assertEqual(set(offers[station]), {3, 6})
        simulation.robot.move(station)
        search.observe(3)
        self.assertEqual(search.measure_shared_station(station, (3, 6, 6, 8)), (6,))
        self.assertEqual(search.measure_shared_station(station, (3, 6)), ())
        listens = [action["channel"] for action in simulation.result()["actions"]
                   if action["action"] == "listen" and action["position_m"] == station]
        self.assertEqual(listens, [3, 6])
        self.assertNotIn(station, search.scouted)
        self.assertEqual(origin, search.tracks[3].first_station)

    def test_search_discovers_all_sixteen_at_origin_without_extra_unknown_sweeps(self):
        breads = tuple(Flatbread(channel, (400. * math.cos(channel), 400. * math.sin(channel)), MIN_RECEPTION)
                       for channel in range(1, 17))
        simulation = Simulator(Scenario(3, 2, breads), log=True)
        search = OmniSearch(simulation.robot, 3)
        search.run()
        self.assertTrue(simulation.result()["complete"])
        self.assertFalse(field_covered(search.scouted))
        self.assertEqual(search.scouted, {(0., 0.)})
        self.assertTrue(all(action.get("channel", 0) <= 16 for action in simulation.result()["actions"]))

    def test_blind_survey_finds_every_channel_at_minimum_range(self):
        # Obstinate edge targets, a saturated contact reading at the start,
        # and ten unused channels exercise discovery and termination.
        breads = [Flatbread(20, (0., 0.), MIN_RECEPTION)]
        for channel in range(1, 10):
            angle = math.tau * (channel - 0.5) / 9
            radius = ARENA_RADIUS - 1e-6
            point = (radius * math.cos(angle), radius * math.sin(angle))
            breads.append(Flatbread(channel, point, MIN_RECEPTION))
        simulation = Simulator(Scenario(3, 0, tuple(breads)))

        search = OmniSearch(simulation.robot, 3)
        search.run()
        result = simulation.result()

        self.assertTrue(result["complete"])
        self.assertEqual(result["eaten"], 10)
        self.assertEqual(result["uneaten_channels"], [])
        self.assertTrue(field_covered(search.scouted))

    def test_open_route_bound_has_free_endpoint(self):
        self.assertEqual(minimum_travel_floor_mm(((0., 4.), (3., 4.), (3., 0.))), 10000)

    def test_replay_deadline_is_inclusive_and_stops_at_last_bite(self):
        for question, boundary in ((3, 487.5), (4, 737.5)):
            scenario = Scenario(question, 0, (Flatbread(1, (0., 0.), MIN_RECEPTION),))
            for distance in (boundary, boundary + 0.5):
                with self.subTest(question=question, distance=distance):
                    sim = Simulator(scenario, log=True)
                    sim.robot.move((distance, 0.))
                    sim.robot.move((0., 0.))
                    sim.robot.identify(1)
                    sim.robot.eat(1)
                    sim.robot.listen(2)
                    report = replay_deadline({"scenario": asdict(scenario), "result": sim.result()})
                    if distance == boundary:
                        self.assertIsNone(report["first_miss"])
                    else:
                        self.assertEqual(report["first_miss"]["action_index"], 0)
                        self.assertEqual(report["before_first_miss"], report["initial"])


if __name__ == "__main__":
    unittest.main()
