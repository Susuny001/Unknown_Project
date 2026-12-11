"""Q4 game-only candidate; preserves C1 and all hard coverage and eligibility rules."""
import math
from flatbread_q4_coverage import certifies_arena, certifies_arena_exact
from flatbread_q4_route import Stop
from flatbread_q4_tail_candidate import CourseOnly as C1
from flatbread_simulator import MAX_FLATBREADS

CANDIDATE_ID = "q4.certified-final-station.v2"


def last_confirmation_station(start, end, prior):
    """Shorten the sole remaining scan using actual full scans, never forecast coverage.

    The original end remains available. Candidate generation need not be complete:
    every changed endpoint must independently pass exact full-disk certification.
    All unknown channels are still listened to, including when one is discovered.
    """
    if start == end or not certifies_arena_exact(prior | {end}):
        return end
    best = end
    best_distance = math.dist(start, end)
    if best_distance < 1.:
        return end
    # Search toward the current pose and either side. Some arc endpoints
    # cannot move directly back but can move along the boundary of feasibility.
    for _ in range(5):
        origin = best
        d = math.dist(start, origin)
        theta = math.atan2(start[1] - origin[1], start[0] - origin[0])
        offered = []
        for angle in (0., math.pi/6, -math.pi/6, math.pi/3, -math.pi/3):
            for fraction in (1., .5, .25, .125, .0625, .03125, .015625, .0078125):
                step = d * math.cos(angle) * fraction
                q = (origin[0]+step*math.cos(theta+angle), origin[1]+step*math.sin(theta+angle))
                cost = math.dist(start,q)
                if cost < best_distance - .1 and q not in prior:
                    offered.append((cost,q))
        for cost, q in sorted(offered):
            if certifies_arena(prior | {q}) and certifies_arena_exact(prior | {q}):
                best, best_distance = q, cost
                break
        else:
            break
    return best

class FinalStationCourse(C1):
    def __init__(self, robot):
        super().__init__(robot)
        self.final_stop = None
        self.final_changes = []

    def _confirmation_route(self, anchors):
        route = super()._confirmation_route(anchors)
        # Tag the exact final Stop of this confirmation episode. Replanning
        # creates different Stop objects, even if a coordinate is reused.
        self.final_stop = route[-1] if route else None
        return route

    def _perform(self, stop):
        if (stop is not self.final_stop or self.tracks or not stop.sweep
                or stop.trials or stop.pickup is not None):
            return super()._perform(stop)
        self.final_stop = None
        start, original = self.robot.position(), stop.point
        chosen = last_confirmation_station(start, original, self.scouted)
        if chosen == original:
            return super()._perform(stop)
        expected = len(self.unknown)
        self.required_sweeps.discard(original)
        self.required_sweeps.add(chosen)
        super()._perform(Stop(chosen, sweep=True))
        # C1.scout listens to every unknown channel before recording the site.
        if (chosen not in self.scouted or self.robot.position() != chosen
                or not certifies_arena_exact(self.scouted)):
            raise RuntimeError("changed station did not complete actual scan coverage")
        self.final_changes.append({"start": start, "original": original,
                                   "scanned": chosen, "unknown_channels": expected})


def solve_course_q4(robot):
    course = FinalStationCourse(robot)
    course.run()
    terminal = bool(certifies_arena_exact(course.scouted))
    if not terminal or course.tracks:
        raise RuntimeError("uncertified termination or collection tasks remain")
    cap = len(course.eaten) >= MAX_FLATBREADS
    return {"id": CANDIDATE_ID, "confirmation_calls_examined": course.confirmation_calls_examined,
            "accepted_routes": course.accepted_routes, "actual_sweep_count": len(course.scouted),
            "terminal_changes": course.final_changes, "coverage_certificate": terminal,
            "count_cap_reached": cap, "post_count_cap_sweeps": course.post_count_cap_sweeps,
            "count_cap_unruled_out": False, "eligible_for_course_acceptance": not cap}
