import itertools
import unittest
from card_board_policy import plan


def walk(start, world, flip_cost, node):
    world = set(world)
    pos, t, checked = start, 0, set()
    while node.action[0] != "stop":
        if node.action[0] == "flip":
            t += abs(pos-start) + flip_cost
            pos = start
            node = node.branches[tuple(sorted(world))]
        else:
            x = node.action[1]
            assert x not in checked
            checked.add(x)
            t += abs(pos-x)
            pos, node = x, node.branches[x in world]
    assert world <= checked
    return t


def pair_oracle(start, w1, w2, flip):
    # Until the first distinguishing observation both worlds must use
    # the same prefix. Afterwards all pending marks are known.
    def distance(pos, seq):
        return sum(abs(a-b) for a,b in zip((pos,)+seq,seq))
    def finish(pos, pending):
        return min(distance(pos,seq) for seq in itertools.permutations(pending))
    if w1 == w2:
        return finish(start,w1)
    common = w1 & w2
    best = float("inf")
    for k in range(len(common)+1):
        for seq in itertools.permutations(common,k):
            pos = seq[-1] if seq else start
            paid, done = distance(start,seq), set(seq)
            best = min(best, paid+abs(pos-start)+flip+
                       max(finish(start,w-done) for w in (w1,w2)))
            for x in w1 ^ w2:
                best = min(best, paid+abs(pos-x)+
                           max(finish(x,w-done-{x}) for w in (w1,w2)))
    return best


class CardBoardTest(unittest.TestCase):
    def test_short_first_step_loses(self):
        worlds=[{0},{4}]
        root=plan(2,worlds,3)
        self.assertEqual(root.action,("flip",))
        self.assertEqual((root.worst,[walk(2,w,3,root) for w in worlds]),(5,[5,5]))
        self.assertEqual(root.branches[(0,)].action,("check",0))
        self.assertEqual(root.branches[(4,)].action,("check",4))
        # Either immediate check costs 2 (<3) but wrong side then costs 4 more.
        self.assertGreater(2+4,root.worst)

    def test_independent_pair_oracle(self):
        squares=(0,3,5)
        layouts=[set(c) for n in range(4) for c in itertools.combinations(squares,n)]
        for a,b in itertools.combinations_with_replacement(range(8),2):
            for fee in (1,3,9):
                w1,w2=layouts[a],layouts[b]
                root=plan(2,[w1,w2],fee)
                with self.subTest(a=a,b=b,fee=fee):
                    self.assertEqual(root.worst,pair_oracle(2,w1,w2,fee))
                    self.assertEqual(root.worst,max(walk(2,w,fee,root) for w in (w1,w2)))

    def test_three_possible_layouts_and_duplicates(self):
        worlds=[{0,3},{0,5},{3,5}]
        root=plan(2,worlds,3)
        self.assertEqual(root.worst,max(walk(2,w,3,root) for w in worlds))
        self.assertEqual(root.worst,plan(2,worlds[::-1]+[worlds[0]],3).worst)
