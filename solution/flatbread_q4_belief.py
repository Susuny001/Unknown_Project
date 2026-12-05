"""Position, range and heading states consistent with a Q4 track."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from flatbread_search import ERROR, THREE_LOCAL_READS_RADIUS, Track, intersect_half_circle
from flatbread_simulator import MAX_RECEPTION, MIN_RECEPTION, SPEED, STRONG_RADIUS, Point

LOCALIZED_RADIUS = THREE_LOCAL_READS_RADIUS


@dataclass(frozen=True)
class BearingSite:
    point: Point
    distance: np.ndarray
    facing: np.ndarray
    radius_after: np.ndarray
    hearing_mass: np.ndarray


class BearingBelief:
    """Integrate radius and heading over uniformly weighted track positions.

    Within each position, split the range variable wherever the reception
    status of an observed station can change. Each band has a single
    compatible heading arc and a separate weight for an omnidirectional
    beacon. The direction distribution varies with both position and range.
    """

    def __init__(self, track: Track, *, position_grid: tuple[int, int] = (5, 27),
                 position_samples: np.ndarray | None = None) -> None:
        self.track = track
        self.points = (np.column_stack(track.position_grid(*position_grid)) if position_samples is None
                       else position_samples.reshape(-1, 2))
        stations = np.asarray([*track.positive, *track.negative]).reshape(-1, 2)
        relative = stations - self.points[:, None, :]
        distances = np.linalg.norm(relative, axis=-1)
        edges = np.column_stack((np.full(len(self.points), MIN_RECEPTION),
                                 np.clip(distances, MIN_RECEPTION, MAX_RECEPTION),
                                 np.full(len(self.points), MAX_RECEPTION)))
        edges.sort(axis=1)
        self.lower_range, self.upper_range = edges[:, :-1], edges[:, 1:]
        bands = (self.lower_range + self.upper_range) / 2
        shape = bands.shape
        self.omni = np.ones(shape, dtype=bool)
        self.directional = np.ones(shape, dtype=bool)
        self.low, self.high = np.zeros(shape), np.zeros(shape)
        unconstrained = np.ones(shape, dtype=bool)
        for index, (distance, (dx, dy)) in enumerate(zip(distances.T, relative.transpose(1, 2, 0))):
            in_range = distance[:, None] <= bands
            coincident = (distance == 0.)[:, None]
            received = index < len(track.positive)
            if received:
                self.omni &= in_range
                self.directional &= in_range
            else:
                self.omni &= ~in_range
                self.directional &= ~coincident
            facing = (np.arctan2(dy, dx) + (0. if received else math.pi))[:, None]
            low, high = intersect_half_circle(self.low, self.high, unconstrained, facing)
            informative = in_range & ~coincident
            self.low = np.where(informative, low, self.low)
            self.high = np.where(informative, high, self.high)
            unconstrained &= ~informative

        self.unconstrained = unconstrained
        arc = np.where(unconstrained, math.tau, np.maximum(0., self.high - self.low))
        self.direction_mass = self.directional * arc / math.tau
        self.weights = ((self.omni + self.direction_mass) * (self.upper_range - self.lower_range)).sum(axis=1)
        self.total = float(self.weights.sum())
        self.first = track.first_station
        self.radius = track.location()[1]
        self._vertices = np.asarray(track.polygon)
        self._sites: dict[Point, BearingSite] = {}

    def mean_position(self, fallback: Point) -> Point:
        if self.total <= 0.:
            return fallback
        x, y = np.average(self.points, axis=0, weights=self.weights)
        return float(x), float(y)

    def _radius_bound(self, station: Point, distance: np.ndarray) -> np.ndarray:
        if self.first is None:
            return np.full_like(distance, self.radius)
        u, v = self.points - self.first, self.points - station
        first_length = np.linalg.norm(u, axis=1)
        denominator = np.maximum(1e-12, first_length * distance)
        sine = abs(u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0]) / denominator
        cosine = np.minimum(1., abs((u * v).sum(axis=1)) / denominator)
        # A candidate satisfying an observed bearing differs from the true
        # ray by at most two degrees. Intersect those two perpendicular
        # bands in the basis of the first true ray.
        first_width, second_width = (
            min(MAX_RECEPTION, float(np.linalg.norm(self._vertices - receiver, axis=1).max())) * math.sin(2 * ERROR)
            for receiver in (self.first, station)
        )
        longitudinal = (second_width + cosine * first_width) / np.maximum(1e-12, sine)
        bound = np.minimum(self.radius, np.hypot(first_width, longitudinal))
        return np.where(distance <= STRONG_RADIUS, np.minimum(bound, STRONG_RADIUS / math.cos(math.pi / 16)), bound)

    def _visible_mass(self, distance: np.ndarray, facing: np.ndarray) -> np.ndarray:
        low, high = intersect_half_circle(self.low, self.high, self.unconstrained, facing)
        arc = np.maximum(0., high - low) / math.tau
        headings = np.where((distance == 0.)[:, None], self.direction_mass, self.directional * arc)
        bands = np.maximum(0., self.upper_range - np.maximum(self.lower_range, distance[:, None]))
        return ((self.omni + headings) * bands).sum(axis=1)

    def site(self, station: Point) -> BearingSite:
        if station not in self._sites:
            dx, dy = (np.asarray(station) - self.points).T
            distances = np.hypot(dx, dy)
            facing = np.arctan2(dy, dx)[:, None]
            self._sites[station] = BearingSite(station, distances, facing, self._radius_bound(station, distances),
                                               self._visible_mass(distances, facing))
        return self._sites[station]

    def good_union(self, first: BearingSite, second: BearingSite | None = None) -> float:
        """Probability mass located by at least one of the two stations."""
        if self.total <= 0.:
            return 0.
        first_good = first.radius_after < LOCALIZED_RADIUS
        mass = float(first.hearing_mass[first_good].sum())
        if second is not None:
            second_good = second.radius_after < LOCALIZED_RADIUS
            both = first_good & second_good
            mass += float(second.hearing_mass[second_good].sum())
            if both.any():
                low, high = intersect_half_circle(self.low, self.high, self.unconstrained, first.facing)
                low, high = intersect_half_circle(low, high, np.zeros_like(self.unconstrained), second.facing)
                arc = np.maximum(0., high - low) / math.tau
                bands = np.maximum(0., self.upper_range - np.maximum(self.lower_range,
                                   np.maximum(first.distance, second.distance)[:, None]))
                common = ((self.omni + self.directional * arc) * bands).sum(axis=1)
                common = np.where(first.distance == 0., second.hearing_mass, common)
                common = np.where(second.distance == 0., first.hearing_mass, common)
                mass -= float(common[both].sum())
        return min(1., max(0., mass / self.total))

    def expected_reduction(self, site: BearingSite) -> float:
        if self.total <= 0. or self.radius <= 0.:
            return 0.
        fractional = np.log(np.maximum(LOCALIZED_RADIUS, self.radius) /
                            np.maximum(LOCALIZED_RADIUS, site.radius_after))
        return float(site.hearing_mass @ fractional / self.total)

    def expected_switch(self, first: BearingSite, second: BearingSite) -> float:
        """Charge the second stop in the worlds where the first leaves work."""
        if self.total <= 0.:
            return 0.
        solved = np.where(first.radius_after < LOCALIZED_RADIUS, first.hearing_mass, 0.)
        remaining = np.maximum(0., self.weights - solved)
        detour = math.dist(first.point, second.point) + second.distance - first.distance
        return float(remaining @ (6. + np.maximum(0., detour) / SPEED) / self.total)
