import math
import unittest

from flatbread_q4 import JointDirectionalSearch
from flatbread_q4_belief import BearingBelief
from flatbread_q4_branch import optimize
from flatbread_q4_coverage import CoverageWitness, certifies_arena_exact
from flatbread_q4_forecast import SweepForecast, UnknownCount
from flatbread_q4_local import plan_bearing_finish
from flatbread_q4_route import JointRoute, Pickup, Stop, Trial
from flatbread_search import Track, ring, survey_anchors
from flatbread_simulator import Flatbread, Scenario, Simulator
from test_flatbread_q4_collection import ONWARD, POLYGON, START


class JointDirectionalRouteTests(unittest.TestCase):
    def test_pickup_requires_its_own_earlier_bearing(self):
        start = (0., 0.)
        measure = (70., 40.)
        targets = {3: Pickup((10., 0.), 5.), 4: Pickup((5., 0.), 5.)}
        trials = {3: (Trial(3, measure, 0.8, 0.9, 0.1, 8., (70., -40.)),)}
        planner = JointRoute(start, targets, trials, (), (), SweepForecast(), UnknownCount(16, 0.), 0)
        route = planner.plan()
        self.assertTrue(planner.proved)
        self.assertEqual(route[0].pickup, 4)
        self.assertEqual(route[1].trials, trials[3])
        self.assertEqual(route[2].pickup, 3)

    def test_sweep_and_bearing_can_use_one_stop(self):
        start = (0., 0.)
        measure = (700., 0.)
        forecast = SweepForecast()
        forecast.add(start)
        targets = {3: Pickup((720., -30.), 5.)}
        trials = {3: (Trial(3, measure, 0.8, 0.9, 0.1, 8., (700., 270.)),)}
        planner = JointRoute(start, targets, trials, (measure,), (), forecast,
                             UnknownCount(1, forecast.remaining(forecast.actual)), 19)
        route = planner.plan()
        self.assertTrue(planner.proved)
        self.assertEqual(route[0].point, measure)
        self.assertTrue(route[0].sweep)
        self.assertEqual(route[0].trials, trials[3])
        self.assertEqual(route[1].pickup, 3)

    def test_proven_route_may_measure_only_some_of_the_channels_at_a_shared_stop(self):
        start, shared, later, sweep = (0., 0.), (100., 0.), (180., 20.), (180., 0.)
        left, right = (20., 0.), (185., 20.)
        first = Trial(1, shared, 1., 1., 1., 0., None)
        early_second = Trial(2, shared, .1, .1, .1, 35., None)
        late_second = Trial(2, later, 1., 1., 1., 0., None)
        forecast = SweepForecast()
        forecast.add(start)
        targets = {1: Pickup(left, 5.), 2: Pickup(right, 5.)}
        trials = {1: (first,), 2: (early_second, late_second)}
        planner = JointRoute(start, targets, trials, (sweep,), (), forecast,
                             UnknownCount(15, forecast.remaining(forecast.actual)), 5)
        route = planner.plan()
        witness = [Stop(shared, trials=(first,)), Stop(left, pickup=1), Stop(later, trials=(late_second,)),
                   Stop(right, pickup=2), Stop(sweep, True)]
        self.assertTrue(planner.proved)
        self.assertLessEqual(planner.score(route), planner.score(witness) + 1e-8)
        self.assertEqual(route[0].trials, (first,))

    def test_a_far_first_candidate_cannot_prune_a_near_second_candidate(self):
        start, near, far, end = (0., 0.), (50., 0.), (1000., 0.), (100., 0.)
        long_leg = Trial(1, far, 1., 1., 1., 0., None)
        short_leg = Trial(1, near, 1., 1., 1., 0., None)
        planner = JointRoute(start, {1: Pickup(end, 5.)}, {1: (long_leg, short_leg)},
                             (), (), SweepForecast(), UnknownCount(16, 0.), 0)
        incumbent = [Stop(far, trials=(long_leg,)), Stop(end, pickup=1)]
        route, proved = optimize(planner, incumbent)
        self.assertTrue(proved)
        self.assertEqual(route[0].trials, (short_leg,))
        self.assertAlmostEqual(planner.score(route), 31.)
        self.assertEqual(optimize(planner, incumbent, state_limit=0), (incumbent, False))

    def test_cover_restored_and_old_four_inner_stops_have_an_exact_witness(self):
        point = (-1250., -1250.)
        witness = CoverageWitness(point, (1., 1.))
        invalid = (0., 0.), *ring(12, 1865), *ring(4, 900)
        self.assertLess(math.hypot(*point), 1800.)
        self.assertFalse(any(witness.receives_at(site) for site in invalid))
        for theta in (0., .53, math.pi / 4):
            certified = ((0., 0.), *survey_anchors(4, theta))
            self.assertTrue(any(witness.receives_at(site) for site in certified))
            self.assertTrue(certifies_arena_exact(certified))

    def test_pickup_route_uses_successor_to_choose_optical_point_but_replans_at_actual_exit(self):
        target = (-3., 0.)
        sim = Simulator(Scenario(4, 556, (Flatbread(9, target, 1000.),)), log=True)
        output = []
        search = JointDirectionalSearch(sim.robot, trace=output.append, experimental_robust_contact=True)
        sim.robot.move(START)
        search.tracks[9] = Track(polygon=list(POLYGON))
        old_site = search.guaranteed_contact(search.tracks[9], START).point
        search._perform(Stop(old_site, pickup=9), ONWARD)
        acts = sim.result()['actions']
        self.assertEqual([a['action'] for a in acts], ['move', 'move', 'identify', 'move', 'eat'])
        self.assertNotEqual(tuple(acts[2]['position_m']), old_site)
        self.assertEqual(sim.robot.position(), target)
        self.assertNotIn(9, search.tracks)
        self.assertEqual(search.eaten, {9})
        self.assertLess(output[0]['new_worst_upper_s'], output[0]['old_worst_s'] - .8)

    def test_default_pickup_rejects_robust_only_improvement(self):
        target = POLYGON[0]  # The robust site costs this actual outlet extra time.
        sim = Simulator(Scenario(4, 557, (Flatbread(9, target, 1000.),)), log=True)
        search = JointDirectionalSearch(sim.robot)
        sim.robot.move(START)
        search.tracks[9] = Track(polygon=list(POLYGON))
        old_site = search.guaranteed_contact(search.tracks[9], START).point
        search._perform(Stop(old_site, pickup=9), ONWARD)
        actual_site = next(a['position_m'] for a in sim.result()['actions'] if a['action'] == 'identify')
        self.assertEqual(tuple(actual_site), old_site)
        self.assertEqual(sim.robot.position(), target)

    def test_pair_controller_waits_for_no_unconfirmed_breads_and_respects_real_exit(self):
        # Invoke the experimental endgame using the actual Simulator,
        # with two saved observation enclosures from a synthetic snapshot.
        most_recently_observed = (6., .002)
        sim = Simulator(Scenario(4, 557, (Flatbread(1, most_recently_observed, 1000.),
                                         Flatbread(2, (-11., 0.), 1000.))), log=True)
        trace = []
        search = JointDirectionalSearch(sim.robot, trace=trace.append, experimental_two_pickups=True)
        search.tracks[1] = Track(polygon=[(1., -.01), (19., -.01), (19., .01), (1., .01)])
        search.tracks[2] = Track(polygon=[(-11., 0.)])
        self.assertFalse(search._try_finish_two())
        self.assertEqual(sim.result()['actions'], [])
        search.eaten.update(range(3, 17))
        self.assertTrue(search._try_finish_two())
        hits = [a['channel'] for a in sim.result()['actions'] if a['action'] == 'eat']
        self.assertEqual(hits, [2, 1])
        self.assertEqual(trace[-1]['first_actual_exit'], (-11., 0.))
        self.assertEqual(sim.robot.position(), most_recently_observed)
        self.assertLessEqual(sim.robot.elapsed_seconds(), trace[-1]['pair_worst_upper_s'])

    def test_certified_wide_bearing_cut_waits_for_both_misses(self):
        robot = Simulator(Scenario(4, 0, (Flatbread(1, (600., 0.), 1000., 180.),))).robot
        search = JointDirectionalSearch(robot)
        polygon = [(400., -12.), (1300., -12.), (1300., 12.), (400., 12.)]
        track = Track(polygon=polygon.copy(), first_station=(0., 0.), axis=(1., 0.),
                      positive=[(0., 0.)], observed={(0., 0.)})
        plan = plan_bearing_finish(robot.position(), polygon, track.positive, track.axis, 275.)
        self.assertIsNotNone(plan)
        first, second = plan.sites
        search.bearing_cuts[1] = plan
        for point in (first, second):
            robot.move(point)
            track.add(point, robot.listen(1))
            search._apply_negative_cut(1, track)
            if point == first:
                self.assertEqual(track.polygon, polygon)
        self.assertLess(max(x for x, _ in track.polygon), 851.)
        self.assertIn((400., -12.), track.polygon)

    def test_stalled_bearings_keep_a_certified_continuation(self):
        robot = Simulator(Scenario(4, 0, (Flatbread(1, (600., 0.), 1000., 180.),))).robot
        search = JointDirectionalSearch(robot)
        polygon = [(400., -12.), (1300., -12.), (1300., 12.), (400., 12.)]
        track = Track(polygon=polygon, first_station=(0., 0.), axis=(1., 0.),
                      positive=[(0., 0.)], observed={(0., 0.)})
        search.stalled_trials[1] = 2
        belief = BearingBelief(track)
        trials = search._bearings(1, track, belief, robot.position(), (), (850., 0.), [])
        self.assertEqual(len(trials), 1)
        self.assertIsNotNone(trials[0].certificate)
        self.assertLess(trials[0].certificate.radius_m, track.location()[1])
