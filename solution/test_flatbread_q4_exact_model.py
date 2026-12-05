import unittest

from flatbread_q4_certified import CertifiedDirectionalSearch
from flatbread_q4_exact import plan_exact_route
from flatbread_q4_exact_model import _localized, build_exact_snapshot
from flatbread_search import Track, survey_anchors
from flatbread_simulator import Flatbread, Scenario, Simulator


class ExactSnapshotTests(unittest.TestCase):
    def test_handoff_uses_the_proved_three_read_radius(self):
        inside = Track(polygon=[(-159.92, -.01), (159.92, -.01), (159.92, .01), (-159.92, .01)])
        outside = Track(polygon=[(-159.95, -.01), (159.95, -.01), (159.95, .01), (-159.95, .01)])
        self.assertTrue(_localized(inside))
        self.assertFalse(_localized(outside))

    def test_full_route_proves_coverage_and_joint_bearings_from_observations(self):
        position = (650., 10.)
        origin = (0., 0.)
        anchors = survey_anchors(4, 0.)
        swept = {origin, *anchors[1:]}
        track = Track(polygon=[(600., -15.), (950., -15.), (950., 15.), (600., 15.)],
                      first_station=origin, axis=(1., 0.), positive=[origin], observed={origin})
        snapshot = build_exact_snapshot(position, 1, {5: track}, (3, 7), swept,
                                        (anchors[0], (1880., 0.)), require_survey=True)
        proof = snapshot.solve()
        self.assertTrue(proof.field_covered)
        self.assertTrue(proof.route.optimal)
        route = [snapshot.waypoints[operation.index] for operation in proof.route.actions]
        bearings = [index for index, step in enumerate(route) if step.kind == "bearing"]
        pickup = next(index for index, step in enumerate(route) if step.kind == "pickup")
        self.assertGreaterEqual(len(bearings), 2)
        self.assertTrue(all(index < pickup for index in bearings))
        self.assertEqual([step.point for step in route if step.kind == "sweep"], [anchors[0]])

    def test_required_sweep_and_an_old_read_complete_a_bearing_pair(self):
        origin, first = (0., 0.), (1450., -270.)
        anchors = survey_anchors(4, 0.)
        station, old_read = anchors[0], anchors[12]
        swept = {origin, *anchors} - {station}
        track = Track(polygon=[(1438., 265.), (1462., 265.), (1462., 600.), (1438., 600.)],
                      first_station=first, axis=(0., 1.), positive=[first], negative=[old_read],
                      observed={first, old_read})
        snapshot = build_exact_snapshot(station, 1, {5: track}, (3, 7), swept, (station,), require_survey=True)
        proof = snapshot.solve()
        self.assertTrue(proof.field_covered and proof.route.optimal)
        steps = [snapshot.waypoints[action.index] for action in proof.route.actions]
        self.assertEqual([step.point for step in steps if step.kind == "bearing"], [station])
        self.assertEqual([step.point for step in steps if step.kind == "sweep"], [station])
        self.assertEqual(steps[-1].kind, "pickup")

    def test_proved_routes_execute_through_the_simulator(self):
        breads = tuple(Flatbread(channel, (channel / 5, 0.), 1000.) for channel in range(1, 17))
        simulation = Simulator(Scenario(4, 0, breads), log=True)
        certificates = []
        search = CertifiedDirectionalSearch(simulation.robot, trace=certificates.append)
        search.scout((0., 0.))
        search.run()
        self.assertTrue(simulation.result()["complete"])
        self.assertEqual(len(certificates), 16)
        self.assertTrue(all(decision["route"][0]["kind"] == "pickup" for decision in certificates))
        self.assertIsNone(certificates[-1]["pickup_through_next"])
        identifications = [step for step in simulation.result()["actions"] if step["action"] == "identify"]
        self.assertEqual(len(identifications), 16)
        for decision, action in zip(certificates[:-1], identifications):
            pair = decision["optical_pickup_pair"]
            if pair is not None:
                self.assertEqual(action["channel"], pair["order"][0])
                self.assertEqual(action["position_m"], pair["identification_position"])
            else:
                pickup = decision["pickup_through_next"]
                self.assertIsNotNone(pickup)
                self.assertEqual(pickup["onward_position"], decision["route"][1]["position"])
                self.assertEqual(action["position_m"], pickup["identification_position"])

    def test_final_two_pickups_use_a_proved_order_over_the_actual_candidate_regions(self):
        breads = (Flatbread(1, (19., 0.), 1000.), Flatbread(2, (-11., 0.), 1000.),
                  *(Flatbread(channel, (0., 0.), 1000.) for channel in range(3, 17)))
        simulation = Simulator(Scenario(4, 0, breads), log=True)
        certificates = []
        search = CertifiedDirectionalSearch(simulation.robot, trace=certificates.append)
        for channel in range(3, 17):
            search.tracks[channel] = Track(polygon=[(0., 0.)])
            self.assertTrue(search.identify_and_eat(channel, (0., 0.)))
        search.tracks[1] = Track(polygon=[(1., -.01), (19., -.01), (19., .01), (1., .01)])
        search.tracks[2] = Track(polygon=[(-11., 0.)])
        search.unknown.clear()
        search.run()
        decision = certificates[0]
        self.assertEqual([entry["channel"] for entry in decision["route"]], [1, 2])
        self.assertEqual(decision["optical_pickup_pair"]["order"], (2, 1))
        result = simulation.result()
        self.assertTrue(result["complete"])
        self.assertEqual([action["channel"] for action in result["actions"] if action["action"] == "eat"][-2:], [2, 1])
        self.assertAlmostEqual(result["time_until_strategy_stops_s"] - 14 * 5., 18.2)

    def test_final_channel_band_chain_matches_the_general_route_proof(self):
        origin, position = (0., 0.), (650., 10.)
        track = Track(polygon=[(600., -15.), (950., -15.), (950., 15.), (600., 15.)],
                      first_station=origin, axis=(1., 0.), positive=[origin], observed={origin})
        snapshot = build_exact_snapshot(position, 1, {5: track}, (), {origin}, (), require_survey=False)
        specialized = snapshot.solve().route
        general = plan_exact_route(position, snapshot.actions, snapshot.required, current_channel=1,
                                   implications=snapshot.implications, completed=snapshot.completed)
        self.assertTrue(specialized.optimal)
        self.assertEqual(specialized.time.compare(general.time), 0)
        self.assertEqual(snapshot.waypoints[specialized.actions[-1].index].kind, "pickup")

    def test_other_pickups_can_interleave_with_the_single_bearing_chain(self):
        origin, position = (0., 0.), (650., 10.)
        track = Track(polygon=[(600., -15.), (950., -15.), (950., 15.), (600., 15.)],
                      first_station=origin, axis=(1., 0.), positive=[origin], observed={origin})
        nearby = Track(polygon=[(649., 9.), (651., 9.), (651., 11.), (649., 11.)])
        far = Track(polygon=[(969., 39.), (971., 39.), (971., 41.), (969., 41.)])
        snapshot = build_exact_snapshot(position, 1, {2: nearby, 5: track, 7: far}, (), {origin}, (),
                                        require_survey=False)
        specialized = snapshot.solve().route
        general = plan_exact_route(position, snapshot.actions, snapshot.required, current_channel=1,
                                   implications=snapshot.implications, completed=snapshot.completed)
        self.assertTrue(specialized.optimal)
        self.assertEqual(specialized.time.compare(general.time), 0)
        steps = [snapshot.waypoints[action.index] for action in specialized.actions]
        pickup = next(index for index, step in enumerate(steps) if (step.kind, step.channel) == ("pickup", 5))
        self.assertTrue(all(index < pickup for index, step in enumerate(steps) if step.kind == "bearing"))
        self.assertEqual({step.channel for step in steps if step.kind == "pickup"}, {2, 5, 7})
