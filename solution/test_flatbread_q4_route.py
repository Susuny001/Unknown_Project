import unittest

from flatbread_q4 import JointDirectionalSearch
from flatbread_q4_belief import BearingBelief
from flatbread_q4_forecast import SweepForecast, UnknownCount
from flatbread_q4_local import plan_bearing_finish
from flatbread_q4_route import JointRoute, Pickup, Stop, Trial
from flatbread_search import Track
from flatbread_simulator import Flatbread, Scenario, Simulator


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

    def test_combined_stop_uses_current_known_channel_before_unknown_sweep(self):
        breads = (Flatbread(12, (150., 0.), 1000.), Flatbread(15, (180., 5.), 1000.))
        new = Simulator(Scenario(4, 64127, breads), log=True)
        old = Simulator(Scenario(4, 64127, breads), log=True)
        point = (10., 0.)
        trials = tuple(Trial(ch, point, 1., 1., 1., 0., None) for ch in (12, 15))
        start = []
        searches = []
        for sim in (old, new):
            search = JointDirectionalSearch(sim.robot)
            search.observe(15)
            search.observe(12)
            start.append(len(sim.result()['actions']))
            searches.append(search)
        published, revised = searches
        published.scout(point)
        for trial in trials:
            published._perform_trial(trial)
        revised._perform(Stop(point, sweep=True, trials=trials))
        old_steps, new_steps = (sim.result()['actions'][index:] for sim, index in zip((old, new), start))
        listen = lambda rows: [(a['channel'], a['result'], a['bearing_deg']) for a in rows if a['action'] == 'listen']
        self.assertEqual(listen(new_steps)[0][0], 12)
        self.assertEqual(sorted(listen(old_steps)), sorted(listen(new_steps)))
        self.assertEqual(old.robot.channel(), new.robot.channel())
        self.assertEqual(new.robot.channel(), 15)
        self.assertEqual(old.robot.elapsed_seconds()-new.robot.elapsed_seconds(), 1.)
        self.assertEqual(revised._station_switch_seconds_saved, 1.)
        self.assertEqual({ch: t.polygon for ch,t in published.tracks.items()},
                         {ch: t.polygon for ch,t in revised.tracks.items()})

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
