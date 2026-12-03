"""Blind survey and collection strategy for the omnidirectional arena."""

from __future__ import annotations

import math

from flatbread_search import ERROR, Search, Track, covered_omni, offset, ring, route_order
from flatbread_simulator import MAX_FLATBREADS, MAX_RECEPTION, MIN_RECEPTION, SPEED, Point, Robot


class OmniSearch(Search):
    def local_station(self, track: Track, center: Point, radius: float) -> Point | None:
        position = self.robot.position()
        candidates = [super().local_station(track, center, radius)]
        # Look for a short sideways move from the direct approach, as in question 2.
        for fraction in (0.45, 0.72, 0.9):
            approach = offset(position, (center[0] - position[0], center[1] - position[1]), fraction)
            for distance in (-90, -40, 40, 90):
                candidates.append(offset(approach, track.cross_axis, distance))

        def cost(station: Point) -> float:
            span = track.angular_span(station, center)
            detour = math.dist(position, station) + math.dist(station, center) - math.dist(position, center)
            return detour / SPEED + 45 * (2 * ERROR / span)

        valid = [station for station in candidates if station is not None and station not in track.observed
                 and math.dist(station, center) < MAX_RECEPTION - radius
                 and track.angular_span(station, center) > 3 * ERROR]
        return min(valid, key=cost) if valid else super().local_station(track, center, radius)

    def run(self) -> None:
        self.scout(self.robot.position())
        # Both lattices cover the arena with the origin at the minimum beacon range.
        rings = [ring(count, radius, math.tau * step / (8 * count))
                 for count, radius in ((7, MIN_RECEPTION), (6, 1280.)) for step in range(8)]

        while len(self.eaten) < MAX_FLATBREADS:
            position = self.robot.position()
            channels = list(self.tracks)
            estimates = [track.route_estimate(*track.location()) for track in self.tracks.values()]
            found = len(channels) + len(self.eaten)
            survey_needed = found < MAX_FLATBREADS and not covered_omni(self.scouted)
            if not survey_needed and not channels:
                return

            stops = estimates
            if survey_needed:
                # Reuse the route's known destinations for coverage where possible,
                # then retain enough ring stops to certify any remaining gaps.
                prospective = self.scouted | set(estimates)
                best_ring = min(rings, key=lambda anchors: self.survey_cost(position, anchors, prospective))
                anchors = list(best_ring)
                for point in sorted(anchors, key=lambda p: math.dist(position, p), reverse=True):
                    others = set(anchors) - {point}
                    if covered_omni(prospective | others):
                        anchors.remove(point)
                stops = estimates + anchors

            visit_order = route_order(position, stops)
            next_index = visit_order[0]
            if next_index < len(channels):
                self.collect(channels[next_index])
            else:
                self.scout(stops[next_index])

    def survey_cost(self, position: Point, anchors: tuple[Point, ...], prospective: set[Point]) -> float:
        # Prefer a lattice aligned with the current route and the stops already made.
        return sum(min(math.dist(anchor, point) for point in prospective | {position}) for anchor in anchors)


def solve_q3(robot: Robot) -> None:
    """Run question 3 using only the robot's observations and actions."""
    OmniSearch(robot, 3).run()
