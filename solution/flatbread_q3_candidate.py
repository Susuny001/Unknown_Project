"""Fixed-stop ordering for the offline Q3 course game; no sensor or I/O code."""
import math
from functools import lru_cache
from flatbread_q3 import JointOmniSearch
from flatbread_simulator import Simulator

POLICY_ID = "q3.fixed-open-dp.v1"
EXACT_MAX = 7


def course_order(start, points):
    """Return every input index once, minimizing path length over the stated family."""
    n = len(points)
    if n < 2:
        return tuple(range(n))
    d = [[math.dist(p,q) for q in points] for p in (*points,start)]
    if n <= EXACT_MAX:
        @lru_cache(None)
        def tail(last,mask):
            if not mask:
                return 0.,()
            best = None
            bits = mask
            while bits:
                bit = bits & -bits
                j = bit.bit_length()-1
                c,r = tail(j,mask^bit)
                choice = (d[last][j]+c,(j,)+r)
                if best is None or choice < best:
                    best = choice
                bits ^= bit
            return best
        return tail(n,(1<<n)-1)[1]

    # For larger lists, consider every interleaving of two complete chains.
    # Choose the best entire ordering, not the cheapest next move.
    def interleave(a,b):
        @lru_cache(None)
        def suffix(i,j,side):
            if i==len(a) and j==len(b):
                return 0.,()
            last = n if side==2 else a[i-1] if side==0 else b[j-1]
            opts = []
            if i<len(a):
                c,r = suffix(i+1,j,0)
                opts.append((d[last][a[i]]+c,(a[i],)+r))
            if j<len(b):
                c,r = suffix(i,j+1,1)
                opts.append((d[last][b[j]]+c,(b[j],)+r))
            return min(opts)
        return suffix(0,0,2)
    options = []
    for axis in (0,1):
        v = sorted(range(n),key=lambda k:(points[k][axis],points[k][1-axis],k))
        a,b = tuple(v[:n//2]),tuple(v[n//2:])
        for left in (a,a[::-1]):
            for right in (b,b[::-1]):
                options.append(interleave(left,right))
    return min(options)[1]


class CourseQ3(JointOmniSearch):
    def __init__(self,robot):
        super().__init__(robot)
        self.fixed_order_calls = self.exact_calls = self.chain_calls = 0
        self.order_cache = lru_cache(maxsize=256)(course_order)

    def ordered(self,position,visits):
        self.fixed_order_calls += 1
        if len(visits) <= EXACT_MAX:
            self.exact_calls += 1
        else:
            self.chain_calls += 1
        indices = self.order_cache(position,tuple(v.point for v in visits))
        return [visits[i] for i in indices]


def solve_course_q3(robot):
    owner = getattr(robot.move,"__self__",None)
    if type(owner) is not Simulator or owner.robot is not robot:
        raise ValueError("this candidate accepts only the in-memory course simulator")
    return _run_and_receipt(CourseQ3(robot))


def _run_and_receipt(policy):
    if type(policy) is not CourseQ3:
        raise ValueError("expected course Q3 policy")
    policy.run()
    return {"id":POLICY_ID,"fixed_order_calls":policy.fixed_order_calls,
            "eligible_lists":policy.exact_calls,"chain_dp_lists":policy.chain_calls}
