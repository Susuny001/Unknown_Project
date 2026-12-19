import unittest
from unittest.mock import patch
from types import SimpleNamespace

import flatbread_search as strategy
from flatbread_simulator import Simulator, Scenario, Flatbread


class FreeLookTest(unittest.TestCase):
    def test_candidates_need_not_lie_on_approach(self):
        pts = [(complex(x, 0), 1.) for x in range(0, 55, 3)]
        centers = strategy._look_center_candidates(pts, -100+0j, [0j, 30+0j])
        self.assertTrue(any(abs(z.imag) > 10 for z in centers))

    def test_empty_posterior_keeps_old_sequence(self):
        c = SimpleNamespace(location_mass=lambda x: 0.)
        self.assertIsNone(strategy._free_look_row(c, 0j, 1+0j, [0j,60+0j,60+9j,9j],
                                                  [14+0j,42+0j], -40+0j, []))

    def test_both_complete_fallback_orders_remain_available(self):
        old = [10+0j, 35+0j, 60+0j]
        c = SimpleNamespace(location_mass=lambda x: 1.)
        for order in (0,1):
            def price(rows, at, sites, new, k=order):
                return [(9.,z,k) for z in new]
            with patch.object(strategy, "_look_center_candidates", return_value=[20+8j]), \
                 patch.object(strategy, "_look_center_prices", side_effect=price):
                row,gain=strategy._free_look_row(c,0j,1+0j,[0j,70+0j,70+10j,10j],
                                                 old,-25+0j,[])
            self.assertEqual(row[0],20+8j)
            self.assertCountEqual(row[1:],old)
            self.assertGreater(gain,0)

    def test_each_miss_is_a_paid_action_before_return_to_old_row(self):
        # The first two sites cannot see this bread. Only the real third
        # identification provides its location and permits collection.
        e = Simulator(Scenario(4, 16000001, (Flatbread(1,(85.,0.),1000.),)),log=True)
        p = strategy.Pilot(e.robot,4)
        c = strategy.Contact(1,0j,1+0j,[],4)
        c.poly=[5-2j,90-2j,90+2j,5+2j]
        c.measurements=2
        p.contacts[c.channel]=c
        orig=[15+0j,85+0j]
        # Convert world sites into the method's local coordinate frame.
        def old_strip(poly, sites, at, density):
            return list(sites)
        def extra(c,poly,sites,origin,axis):
            points=([43+0j]+orig) if not e._actions else []
            return [(z-origin)/axis for z in points] if points else sites
        with patch.object(strategy.Pilot,'row_or_view',return_value=None), \
             patch.object(strategy,'refine_look',side_effect=old_strip), \
             patch.object(p,'_try_free_look',side_effect=extra), \
             patch.object(strategy,'_camera_intercept',return_value=None):
            self.assertTrue(p.identify_strip(c))
        looks=[a for a in e._actions if a['action']=='identify']
        self.assertEqual(len(looks),3)
        for a,z in zip(looks, (43.,15.,85.)):
            self.assertAlmostEqual(a['position_m'][0],z)
        self.assertIsNone(looks[0]['result'])
        self.assertIsNone(looks[1]['result'])
        self.assertTrue(e.result()['complete'])

    def test_short_straight_row_keeps_all_real_looks_without_pricing(self):
        e = Simulator(Scenario(4,16000003,(Flatbread(1,(75.,0.),1000.),)))
        p = strategy.Pilot(e.robot,4)
        c = SimpleNamespace(channel=1,aim=40+1j)
        centers = [18+0j,50+0j]
        with patch.object(strategy, '_free_look_row', side_effect=AssertionError("unneeded price")):
            self.assertEqual(p._try_free_look(c,[],centers,0j,1+0j), centers)

    def test_channel_extra_look_limit(self):
        e=Simulator(Scenario(4,16000002,(Flatbread(1,(85.,0.),1000.),)))
        p=strategy.Pilot(e.robot,4); c=SimpleNamespace(channel=1, aim=10+7j)
        centers=[0j,30+0j]
        with patch.object(strategy,'_free_look_row',return_value=([9+3j]+centers,2.)) as chooser:
            for _ in range(3): results=p._try_free_look(c,[],centers,0j,1+0j)
        self.assertEqual(chooser.call_count,2)
        self.assertEqual(results,centers)


if __name__ == '__main__':
    unittest.main()

