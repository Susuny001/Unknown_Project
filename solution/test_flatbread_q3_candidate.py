import itertools
import math
import random
import unittest
from types import SimpleNamespace
from flatbread_q3_candidate import course_order, solve_course_q3


def cost(start, points, order):
    walk=[start]+[points[i] for i in order]
    return math.fsum(math.dist(a,b) for a,b in zip(walk,walk[1:]))


def full_family(points):
    n=len(points)
    for axis in (0,1):
        v=sorted(range(n),key=lambda i:(points[i][axis],points[i][1-axis],i))
        for a in (v[:n//2],v[:n//2][::-1]):
            for b in (v[n//2:],v[n//2:][::-1]):
                for positions in itertools.combinations(range(n),len(a)):
                    left,right,places=iter(a),iter(b),set(positions)
                    yield tuple(next(left) if i in places else next(right) for i in range(n))


class CandidateTest(unittest.TestCase):
    def test_fixed_lists(self):
        rng=random.Random(314)
        for n in range(8):
            for i in range(4):
                p=tuple((rng.randrange(9),rng.randrange(10)) for _ in range(n))
                order=course_order((0,0),p)
                self.assertEqual(sorted(order),list(range(n)))
                want=min(cost((0,0),p,o) for o in itertools.permutations(range(n)))
                self.assertAlmostEqual(cost((0,0),p,order),want,places=9)
        for n in (8,9,10):
            p=tuple((rng.randrange(11),rng.randrange(10)) for _ in range(n))
            order=course_order((0,0),p)
            self.assertEqual(sorted(order),list(range(n)))
            self.assertAlmostEqual(cost((0,0),p,order),min(cost((0,0),p,o) for o in full_family(p)),places=9)

    def test_simulator_boundary(self):
        with self.assertRaises(ValueError): solve_course_q3(SimpleNamespace(move=lambda:None))

    def test_published_entry_dispatch(self):
        from flatbread_game import play_game
        r=play_game(3,71)['result']
        marker=r['course_strategy']
        self.assertTrue(r['complete'])
        self.assertEqual(marker['id'],'q3.post-miss-certified-finish.v1')
        self.assertGreater(marker['families_compared'],0)
        self.assertGreater(marker['changed_first'],0)
        self.assertIn('splice',marker['change_types'])
        self.assertTrue(marker['coverage_certificate'])
        self.assertFalse(marker['count_cap_unruled_out'])
        self.assertGreater(marker['eligible_lists'],0)
        self.assertGreater(marker['chain_dp_lists'],0)
        self.assertEqual(marker['fixed_order_calls'],marker['eligible_lists']+marker['chain_dp_lists'])
