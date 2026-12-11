"""Offline course-game-only candidate: certified pair consolidation of a whole confirmation tour."""
import math
from flatbread_q4_coverage import certifies_arena,certifies_arena_exact,uncovered_heading
def length(start,route):
 return sum(math.dist(a,b) for a,b in zip((start,*route),route))
def reorder(s,route):
 r=list(route);d=length(s,r)
 # Deterministic 2-opt on the complete open path, not a nearest-neighbour step.
 while True:
  best=None;best_d=d
  for i in range(len(r)):
   for j in range(i+2,len(r)+1):
    cand=r[:i]+list(reversed(r[i:j]))+r[j:];cost=length(s,cand)
    if cost<best_d-1e-6: best,best_d=cand,cost
  if best is None:return tuple(r)
  r,d=best,best_d
def consolidation(start,prior,route):
 route=tuple(route);allpts=set(prior)|set(route)
 # Only a complete no-visible-tasks confirmation route may be changed.
 if len(route)<2 or len(set(route))!=len(route) or not certifies_arena_exact(allpts):return route
 w={}
 for p in route:
  w[p]=uncovered_heading(allpts-{p},max_depth=6)
 best=None;baseline=length(start,route);bestlen=baseline
 for i,a in enumerate(route):
  for j in range(i+1,len(route)):
   b=route[j];dx=b[0]-a[0];dy=b[1]-a[1];d=math.hypot(dx,dy)
   if d>2000:continue
   base=tuple(v for k,v in enumerate(route) if k not in (i,j));fixed=set(prior)|set(base)
   for t,h in ((0,0),(1,0),(.5,0),(.25,0),(.75,0),(.5,.125),(.5,-.125),(.5,.25),(.5,-.25),(.25,.125),(.75,-.125),(.25,-.125),(.75,.125)):
    q=(a[0]+dx*t-dy*h,a[1]+dy*t+dx*h)
    if q in fixed or any(u is not None and not u.receives_at(q) for u in (w[a],w[b])):continue
    # Best insertion into residual order; only a shortlist needs continuum certification.
    vals=[(length(start,base[:k]+(q,)+base[k:]),k) for k in range(len(base)+1)]
    cost,k=min(vals)
    if cost>=baseline-1e-6:continue
    if not certifies_arena(fixed|{q}) or not certifies_arena_exact(fixed|{q}):continue
    candidate=reorder(start,base[:k]+(q,)+base[k:]);dist=length(start,candidate)
    if dist<bestlen-1e-6:best,bestlen=candidate,dist
 return best or route

from flatbread_q4 import JointDirectionalSearch, Stop
from flatbread_search import ring, survey_anchors
from flatbread_simulator import MAX_FLATBREADS, Simulator

CANDIDATE_ID = "q4.certified-tail-consolidation.v1"

class CourseOnly(JointDirectionalSearch):
    """In-memory course adapter; no network, hardware, seed or scenario access."""
    def __init__(self, robot):
        owner = getattr(robot.move, "__self__", None)
        if type(owner) is not Simulator or owner.robot is not robot:
            raise ValueError("in-memory course simulator required")
        super().__init__(robot)
        self.confirmation_calls_examined = 0
        self.accepted_routes = []
        self.sweep_calls = 0
        self.post_count_cap_sweeps = 0

    def scout(self, station):
        # Never infer a negative read or mark an incompletely scanned site.
        self.robot.move(station)
        before = len(self.tracks)
        channels = sorted(self.unknown, key=lambda c: (c != self.robot.channel(), c))
        for c in channels:
            self.observe(c)
        self.sweep_calls += 1
        if len(self.eaten) + before >= MAX_FLATBREADS:
            self.post_count_cap_sweeps += 1
        self.scouted.add(station)
        self.cover.add(station)
        self.forecast.add(station)
        if len(self.tracks) > before:
            self.extra_sweeps = 0

    def _confirmation_route(self, anchors):
        base = super()._confirmation_route(anchors)
        if (not base or len(base) < 2 or self.tracks or
                not all(s.sweep and not s.trials and s.pickup is None for s in base)):
            return base
        start = self.robot.position()
        old = tuple(s.point for s in base)
        new = consolidation(start, self.scouted, old)
        self.confirmation_calls_examined += 1
        if len(new) >= len(old):
            return base
        if (len(set(new)) != len(new) or not certifies_arena_exact(self.scouted | set(new))
                or length(start, new) >= length(start, old)):
            raise AssertionError("invalid complete-route replacement")
        self.accepted_routes.append([len(old), len(new)])
        self.required_sweeps = set(new)
        return [Stop(p, sweep=True) for p in new]

    def run(self):
        origin = self.robot.position()
        self.scout(origin)
        rotation = 0.
        if self.tracks:
            first = min(self.tracks.values(), key=lambda t: math.dist(origin, t.location()[0]))
            x, y = first.location()[0]
            rotation = math.atan2(y, x)
        anchors = survey_anchors(4, rotation)
        extras = ring(12, 1200., rotation) + ring(16, 1730., rotation + math.pi / 16)
        confirmation = None
        while True:
            if self.tracks:
                confirmation = None
            elif confirmation is None:
                confirmation = self._confirmation_route(anchors)
            plan = self._plan(anchors, extras) if confirmation is None else confirmation
            if not plan:
                if self.tracks:
                    raise RuntimeError("empty route while collection work remains")
                if certifies_arena_exact(self.scouted):
                    return
                # No early stop on max count or exhausted estimated gain.
                # Complete the known whole-course certificate with actual full scans.
                missing = [p for p in anchors if p not in self.scouted]
                if not missing or not certifies_arena_exact(self.scouted | set(missing)):
                    raise RuntimeError("no certified complete confirmation fallback")
                confirmation = [Stop(p, sweep=True) for p in reorder(self.robot.position(),missing)]
                self.required_sweeps = set(missing)
                plan = confirmation
            self._perform(plan[0])
            if confirmation is not None:
                confirmation = confirmation[1:]

def solve_course_q4(robot):
    s = CourseOnly(robot)
    s.run()
    terminal = bool(certifies_arena_exact(s.scouted))
    if not terminal or s.tracks:
        raise RuntimeError("uncertified termination or collection tasks remain")
    count_cap_seen = len(s.eaten) >= MAX_FLATBREADS
    return {"id": CANDIDATE_ID, "confirmation_calls_examined": s.confirmation_calls_examined,
            "accepted_routes": s.accepted_routes, "actual_sweep_count": len(s.scouted),
            "coverage_certificate": terminal, "count_cap_reached": count_cap_seen,
            "post_count_cap_sweeps": s.post_count_cap_sweeps,
            "count_cap_unruled_out": False, "eligible_for_course_acceptance": not count_cap_seen}
