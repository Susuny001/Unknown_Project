"""Pure course game. Jointly route all remaining compulsory scans and observed pickups."""
import math
from flatbread_q4_coverage import certifies_arena_exact
from flatbread_q4_final_station import FinalStationCourse, last_confirmation_station
from flatbread_q4_tail_candidate import length, reorder
from flatbread_search import ring, survey_anchors
from flatbread_simulator import IDENTIFY_RADIUS, MAX_FLATBREADS, MIN_RECEPTION

ID='q4.compact-whole-board-itinerary.v1'

def anchors_for(rotation):
    return ring(12,1865.,rotation)+ring(8,995.,rotation+math.pi/12)

def complete_path(start,points):
    # Mandatory unlabeled waypoints. Compare complete open paths with no score
    # weights, no region value, no stopping threshold. A single point can have
    # both sweep and pickup operations; the caller keeps the separate labels.
    s=set(points)
    if not s:return ()
    routes=[]
    for first in (min(s,key=lambda p:(math.dist(start,p),p)),max(s,key=lambda p:(math.dist(start,p),p))):
        r=[first];remaining=s-{first}
        while remaining:
            d,q,k=min((math.dist(r[k-1] if k else start,q)+(
                math.dist(r[k],q)-math.dist(r[k-1] if k else start,r[k]) if k<len(r) else 0.),q,k)
                for q in remaining for k in range(len(r)+1))
            r.insert(k,q);remaining.remove(q)
        routes.append(reorder(start,r))
    r=[];remaining=s.copy();here=start
    while remaining:
        here=min(remaining,key=lambda p:(math.dist(here,p),p));r.append(here);remaining.remove(here)
    routes.append(reorder(start,r))
    return min(routes,key=lambda r:(length(start,r),r))

class Skeleton(FinalStationCourse):
    def run(self):
        origin=self.robot.position();self.scout(origin)
        a=0.
        if self.tracks:
            first=min(self.tracks.values(),key=lambda t:math.dist(origin,t.location()[0]))
            x,y=first.location()[0];a=math.atan2(y,x)
        anchors=anchors_for(a)
        self.compact=certifies_arena_exact(self.scouted|set(anchors))
        if not self.compact: anchors=survey_anchors(4,a)
        if not certifies_arena_exact(self.scouted|set(anchors)):raise ArithmeticError('no full-field skeleton')
        self.n_anchor=len(anchors);self.plans=0;self.shared_reads=0;pending=set(anchors)-self.scouted;queue=[]
        while pending or self.tracks:
            if not queue:
                # Only observable geometry is used; a center is an itinerary
                # estimate, never substituted for actual identification/pickup.
                places={ch:t.location()[0] for ch,t in self.tracks.items()}
                q=complete_path(self.robot.position(),pending|set(places.values()))
                queue=[]
                for p in q:
                    if p in pending:queue.append(('sweep',p))
                    queue.extend(('collect',ch) for ch in sorted(places) if places[ch]==p)
                self.plans+=1
                if not queue:raise RuntimeError('work left out of itinerary')
            op,key=queue.pop(0)
            if op=='collect':
                self.collect(key)
                if key not in self.eaten:raise RuntimeError('missing actual pickup')
                queue=[]                    # actual identification disclosed a true contact
                continue
            site=key
            if len(pending)==1 and not self.tracks:
                site=last_confirmation_station(self.robot.position(),site,self.scouted)
            before=set(self.tracks);self.scout(site);pending.remove(key)
            changed=bool(set(self.tracks)-before)
            # A mandatory survey is already a real stop. Offer an additional
            # known-channel observation only while it can geometrically help:
            # unresolved region, non-repeat site, center in minimum radio range,
            # angular aperture greater than the two-sided bearing error.
            for ch in sorted(before):
                tr=self.tracks[ch];center,r=tr.location()
                if site in tr.observed or r<=IDENTIFY_RADIUS or math.dist(site,center)>MIN_RECEPTION:continue
                if tr.angular_span(site,center)<=math.radians(2.):continue
                old_polygon=tuple(tr.polygon)
                self.observe(ch);self.shared_reads+=1
                # A missed read with no change in estimated pickup geometry
                # cannot alone discard the remaining itinerary.
                if tuple(tr.polygon)!=old_polygon:changed=True
            if changed:queue=[]
            if not pending and not certifies_arena_exact(self.scouted):
                raise RuntimeError('not all required work is certified')
        if self.tracks or not certifies_arena_exact(self.scouted):raise RuntimeError('invalid stop')

def solve_course_q4(robot):
    c=Skeleton(robot);c.run();cap=len(c.eaten)>=MAX_FLATBREADS
    return dict(id=ID,selected_compact=c.compact,skeleton_sites=c.n_anchor,planned_full_tours=c.plans,
                shared_known_reads=c.shared_reads,actual_sweep_count=len(c.scouted),
                coverage_certificate=True,count_cap_reached=cap,post_count_cap_sweeps=c.post_count_cap_sweeps,
                count_cap_unruled_out=False,eligible_for_course_acceptance=not cap)
