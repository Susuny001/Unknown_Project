import math
import unittest
from dataclasses import asdict
from itertools import permutations

from flatbread_q3 import field_covered, guaranteed_bearing_radius, shared_second_bearings, solve_q3
from flatbread_q3_bound import minimum_travel_floor_mm, replay_deadline
from flatbread_route import precedence_route
from flatbread_search import Track, covered_omni, ring
from flatbread_simulator import ARENA_RADIUS, MIN_RECEPTION, Flatbread, Reading, Scenario, Simulator


class Question3Tests(unittest.TestCase):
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

        solve_q3(simulation.robot)
        result = simulation.result()

        self.assertTrue(result["complete"])
        self.assertEqual(result["eaten"], 10)
        self.assertEqual(result["uneaten_channels"], [])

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
