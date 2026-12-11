"""Opt-in offline Q3 candidate: splice already-issued, certified whole plans."""
import math
from functools import lru_cache
from flatbread_q3_candidate import CourseQ3 as FixedOrderQ3
from flatbread_q3 import field_covered
from flatbread_simulator import MAX_FLATBREADS,SPEED,Simulator

POLICY_ID="q3.native-v1-family-splice.v7"

def splice_whole(start,plans,published,required,certifies,price,trace=None):
    """Whole virtual plans only; splice across *different* coverage families."""
    def pure(s):return not s.bearings and s.survey!=(s.pickup is not None)
    def footprint(seq):return frozenset(s.point for s in seq if s.survey)
    def keys(seq):return [s.pickup for s in seq if s.pickup is not None]
    def valid(seq):
        k=keys(seq)
        return bool(seq) and all(pure(s) for s in seq) and len(k)==len(required) and set(k)==required
    @lru_cache(None)
    def certified(f):return bool(certifies(f))
    pub=tuple(published)
    if not valid(pub) or not certified(footprint(pub)):return pub,(0,0,0,"protected")
    good={pub:footprint(pub)}
    for seq in plans:
        seq=tuple(seq)
        if seq not in good and valid(seq):
            f=footprint(seq)
            if certified(f):good[seq]=f
    nf=len(set(good.values()))
    if nf<2:return pub,(nf,len(good),0,"one_family")
    p0=price(pub); best=(p0[0],p0[1],len(pub));bestseq=pub;kind="unchanged"; count=0;seen=set()
    def offer(seq,origin):
        nonlocal best,bestseq,kind,count
        if seq in seen:return
        seen.add(seq)
        score=price(seq);key=(*score,len(seq))
        if trace is not None:trace(seq,origin,score)
        # A new family must win both whole-route forecasts. Ties keep the incumbent.
        if score[0]+1e-8>=p0[0] or score[1]>p0[1]+1e-8 or key>=best:return
        if not certified(footprint(seq)):return
        count+=1;best=key;bestseq=seq;kind=origin
    for v in good:offer(v,"whole")
    for a,fa in good.items():
        wa=set();ca=set()
        for i,first in enumerate(a):
            if first.survey:ca.add(first.point)
            else:wa.add(first.pickup);continue
            # Every allowable cut follows an actual issued clearance in A.
            for b,fb in good.items():
                if fa==fb:continue
                for j in range(1,len(b)):
                    tail=b[j:]
                    if not any(s.survey and s.point not in ca for s in tail):continue
                    still=[s for s in tail if (s.point not in ca if s.survey else s.pickup not in wa)]
                    if set(keys(still))!=required-wa:continue
                    seq=a[:i+1]+tuple(still)
                    if footprint(seq)==fa:continue
                    offer(seq,"splice")
    return bestseq,(nf,len(good),count,kind)

class FamilySpliceQ3(FixedOrderQ3):
    def __init__(self,robot):
        super().__init__(robot)
        self._joint_offers=self._visible_prices=None
        self.splice_calls=self.splice_change=0
        self.splice_kind=[]

    def forecast(self,position,visits,radii,effects,*,integrate_range=False):
        if self._joint_offers is not None and self._visible_prices is None and not integrate_range:
            self._visible_prices=(radii,effects)
        return super().forecast(position,visits,radii,effects,integrate_range=integrate_range)

    def choose_visit(self,position,rings,needs_survey):
        self._joint_offers=[];self._visible_prices=self._visible_opening=None
        first=super().choose_visit(position,rings,needs_survey)
        pub=tuple(self.planned_route);plans=tuple(dict.fromkeys(self._joint_offers));self._joint_offers=None
        snap=self._visible_prices;opening=self._visible_opening;self._visible_prices=self._visible_opening=None
        if not(needs_survey and pub and pub[0]==first and snap is not None and len(plans)>1):return first
        radii,effects=snap;actual=frozenset(self.scouted);work=set(self.tracks)
        def quick(seq):
            path=(position,)+tuple(v.point for v in seq)
            return sum(math.dist(a,b)/SPEED for a,b in zip(path,path[1:]))+6.*len(self.unknown)*sum(v.survey for v in seq)
        limit=quick(pub)
        def price(seq):
            travel=quick(seq)
            if travel>limit+1e-8:return math.inf,travel
            return super(FamilySpliceQ3,self).forecast(position,seq,radii,effects)+(opening(seq[0]) if opening is not None else 0.),travel
        best,meta=splice_whole(position,plans,pub,work,lambda f:field_covered(set(actual|f)),price)
        if meta[0]>=2:self.splice_calls+=1
        if best!=pub and best[0]!=first:
            self.splice_change+=1;self.splice_kind.append(meta[3])
            self.planned_route=list(best);self.planned_surveys=tuple(v.point for v in best if v.survey)
            return best[0]
        return first

def _run_and_receipt(policy):
    if type(policy) is not FamilySpliceQ3:raise ValueError("expected Q3 family-splice course policy")
    policy.run()
    covered=bool(field_covered(policy.scouted))
    reached_cap=len(set(policy.eaten)|set(policy.tracks))>=MAX_FLATBREADS
    return {"id":POLICY_ID,"families_compared":policy.splice_calls,"changed_first":policy.splice_change,
            "change_types":policy.splice_kind,
            "coverage_certificate":covered, "count_cap_reached":reached_cap,
            "count_cap_unruled_out":reached_cap and not covered,
            "fixed_order_calls":policy.fixed_order_calls,"eligible_lists":policy.exact_calls,
            "chain_dp_lists":policy.chain_calls}

def solve_course_q3(robot):
    owner=getattr(robot.move,"__self__",None)
    if type(owner) is not Simulator or owner.robot is not robot:
        raise ValueError("course simulator only")
    return _run_and_receipt(FamilySpliceQ3(robot))
