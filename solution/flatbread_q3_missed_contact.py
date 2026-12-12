"""Q3-only post-miss support of an optical feasibility polygon. No map access."""
import math
from itertools import combinations
from flatbread_simulator import IDENTIFY_RADIUS as R
MISS=R-1e-5
HIT=R-1e-4

def supports(poly,misses):
    """All possible extreme points of polygon minus the open missed disks.

    A smooth circle remainder has a feasible tangent in both directions;
    maximizing squared distance along that line cannot occur in its interior.
    Thus polygon corners and all intersections of boundary pieces suffice.
    """
    poly=list(poly)
    if len(poly)<3 or sum(a[0]*b[1]-a[1]*b[0] for a,b in zip(poly,poly[1:]+poly[:1]))<1e-7:return []
    edges=list(zip(poly,poly[1:]+poly[:1]));pts=list(poly)
    for a,b in edges:
        dx,dy=b[0]-a[0],b[1]-a[1];l=math.hypot(dx,dy)
        if not l:continue
        ux,uy=dx/l,dy/l
        for x,y in misses:
            t=(x-a[0])*ux+(y-a[1])*uy
            cross=abs((x-a[0])*uy-(y-a[1])*ux)
            if cross>MISS+1e-9:continue
            reach=math.sqrt(max(0.,(MISS-cross)*(MISS+cross)))
            for v in (t-reach,t+reach):
                if -1e-7<=v<=l+1e-7:pts.append((a[0]+ux*v,a[1]+uy*v))
    for a,b in combinations(misses,2):
        dx,dy=b[0]-a[0],b[1]-a[1];d=math.hypot(dx,dy)
        if not 0<d<=2*MISS+1e-8:continue
        ux,uy=dx/d,dy/d;h=math.sqrt(max(0.,(MISS-d/2)*(MISS+d/2)))
        for v in (h,-h):
            p=((a[0]+b[0])/2-uy*v,(a[1]+b[1])/2+ux*v)
            if all((y[0]-x[0])*(p[1]-x[1])-(y[1]-x[1])*(p[0]-x[0])>=-1e-7*max(1.,math.dist(x,y)) for x,y in edges):pts.append(p)
    return [p for p in pts if all(math.dist(p,m)>=MISS-1e-7 for m in misses)]

def one_stop(start,issued,poly,misses):
    """Earliest site on the already issued next leg that guarantees recognition."""
    if not misses:return None
    witnesses=supports(poly,misses)
    if not witnesses:return None
    L=math.dist(start,issued)
    if L<1e-6:return None
    ux,uy=(issued[0]-start[0])/L,(issued[1]-start[1])/L
    lo,hi=0.,L
    for x,y in witnesses:
        rel=(x-start[0],y-start[1]);t=ux*rel[0]+uy*rel[1];s=abs(uy*rel[0]-ux*rel[1])
        if s>HIT:return None
        h=math.sqrt(max(0.,(HIT-s)*(HIT+s)));lo=max(lo,t-h);hi=min(hi,t+h)
        if lo>hi:return None
    p=start[0]+lo*ux,start[1]+lo*uy
    if max(math.dist(p,w) for w in witnesses)>R-1e-5 or math.dist(p,issued)<1e-4:return None
    if all(math.dist(p,v)<=R for v in poly):return None # already certifiable without this miss
    return p

from flatbread_q3_native_splice import FamilySpliceQ3
from flatbread_q3 import field_covered
from flatbread_simulator import Simulator,MAX_FLATBREADS
POLICY_ID='q3.post-miss-certified-finish.v1'

class MissedContactQ3(FamilySpliceQ3):
    def __init__(self,robot):
        super().__init__(robot);self.missed_sites={};self.shortcuts=[];self.contradictions=0
    def identify_and_eat(self,channel,site):
        current=self.robot.position();misses=self.missed_sites.get(channel,[])
        chosen=one_stop(current,site,self.tracks[channel].polygon,misses)
        if chosen is not None:
            record=dict(ch=channel,at=current,issued=site,chosen=chosen,miss_count=len(misses))
            ok=super().identify_and_eat(channel,chosen)
            record['actual_identified']=ok;self.shortcuts.append(record)
            if ok:
                self.missed_sites.pop(channel,None);return True
            # Fail closed: if an invalid observation ever contradicted the
            # certificate, charge both real actions and run the original probe.
            self.contradictions+=1;self.missed_sites.setdefault(channel,[]).append(chosen)
        ok=super().identify_and_eat(channel,site)
        if ok:self.missed_sites.pop(channel,None)
        else:self.missed_sites.setdefault(channel,[]).append(site)
        return ok

def solve_course_q3(robot):
    owner=getattr(robot.move,'__self__',None)
    if type(owner) is not Simulator or owner.robot is not robot:raise ValueError('offline Q3 course simulator only')
    policy=MissedContactQ3(robot);policy.run()
    covered=field_covered(policy.scouted);cap=len(set(policy.eaten)|set(policy.tracks))>=MAX_FLATBREADS
    return dict(id=POLICY_ID,coverage_certificate=covered,count_cap_reached=cap,count_cap_unruled_out=cap and not covered,
        families_compared=policy.splice_calls,changed_first=policy.splice_change,change_types=policy.splice_kind,
        fixed_order_calls=policy.fixed_order_calls,eligible_lists=policy.exact_calls,chain_dp_lists=policy.chain_calls,
        certified_shortcuts=policy.shortcuts,contradictions=policy.contradictions)
