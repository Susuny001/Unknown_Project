"""Certified joint second-bearing candidates for a first-bearing polygon."""

from __future__ import annotations

from dataclasses import dataclass
from fractions import Fraction

from flatbread_simulator import MIN_RECEPTION, Point


# sin(x) <= x, cos(x) >= 1 - x*x/2, and pi < 22/7 give tan(2 degrees) < 7/200.
TAN_DOUBLE_ERROR_UPPER = Fraction(7, 200)
COORDINATE_MARGIN = Fraction(1, 100000)


@dataclass(frozen=True)
class BearingBand:
    low: Fraction
    high: Fraction
    stops: tuple[Point, Point]
    max_radius_squared: Fraction


@dataclass(frozen=True)
class JointBearingRegion:
    low: Fraction
    high: Fraction
    bands: tuple[BearingBand, ...]


def _radius_square(width: Fraction, offset: Fraction, depth: Fraction) -> Fraction | None:
    slope = depth / offset
    tangent = TAN_DOUBLE_ERROR_UPPER
    if slope * tangent >= 1:
        return None
    # Two compatible positions can be at different distances from the
    # transect's side. Account for both the angular and the distance change.
    variation = tangent * (1 + slope**2) / (1 - slope * tangent)
    length = slope * width + (offset + width) * variation
    return width**2 + length**2


def bearing_bands(first: Point, axis: Point, polygon: list[Point],
                  radius: Fraction = Fraction(160)) -> JointBearingRegion | None:
    """Return overlapping probe-pair options covering the first-bearing depth.

    For each position in a band's depth interval, either the left or the
    right stop receives. A positive reading at either stop bounds the
    remaining polygon's enclosing radius by the stated radius.
    """
    if not polygon or radius <= 6:
        return None
    ax, ay = map(Fraction, axis)
    ox, oy = map(Fraction, first)
    norm = ax**2 + ay**2
    if not Fraction(1, 4) <= norm <= 4:
        raise ValueError("the first-bearing axis must be approximately a unit vector")

    def frame(point: Point) -> tuple[Fraction, Fraction]:
        x, y = Fraction(point[0]) - ox, Fraction(point[1]) - oy
        return ay * x - ax * y, ax * x + ay * y

    def world(cross: Fraction, depth: Fraction) -> Point:
        return (float(ox + (ay * cross + ax * depth) / norm),
                float(oy + (-ax * cross + ay * depth) / norm))

    coordinates = tuple(map(frame, polygon))
    cross, depths = zip(*coordinates)
    left, right = min(*cross, Fraction(0)), max(*cross, Fraction(0))
    # A first bearing was a non-strong observation at more than 5 m.
    # Its forward projection is greater than 1 m in this frame.
    bottom, top = max(Fraction(1), min(depths)), max(depths)
    if top < bottom:
        return None
    width = right - left
    reach_square = norm * Fraction(MIN_RECEPTION)**2
    radius_square = norm * radius**2
    bands = []

    for offset in map(Fraction, (90, 155, 260, 420)):
        def admissible(height: int) -> bool:
            vertical = Fraction(height) + 2 * COORDINATE_MARGIN
            bound = _radius_square(width, offset - COORDINATE_MARGIN, vertical)
            return (bound is not None and bound < radius_square and
                    (offset + width + COORDINATE_MARGIN)**2 + vertical**2 <= reach_square)

        low, high = 0, 2000
        while low + 1 < high:
            middle = (low + high) // 2
            if admissible(middle):
                low = middle
            else:
                high = middle
        if low < 2:
            continue
        height = Fraction(low)
        # The overlapping bands let routing choose between neighbouring
        # transects. The union of the elementary depth intervals is exact.
        step = height / 2
        starts = [bottom]
        while starts[-1] + height < top:
            starts.append(min(starts[-1] + step, top - height))
        for start in starts:
            end = min(top, start + height)
            plane = start - COORDINATE_MARGIN
            stations = world(left - offset, plane), world(right + offset, plane)
            side_frames = tuple(map(frame, stations))
            actual_left, actual_right = side_frames[0][0], side_frames[1][0]
            if not actual_left < left or not actual_right > right:
                continue
            if not all(0 <= depth <= start for _, depth in side_frames):
                continue
            bounds = []
            for signed_lateral, depth in side_frames:
                gap = min(abs(signed_lateral - left), abs(signed_lateral - right))
                vertical = end - depth
                bound = _radius_square(width, gap, vertical)
                if (bound is None or bound >= radius_square or
                        (gap + width)**2 + vertical**2 > reach_square):
                    break
                bounds.append(bound / norm)
            if len(bounds) == 2:
                bands.append(BearingBand(start, end, stations, max(bounds)))
    return JointBearingRegion(bottom, top, tuple(bands)) if bands else None


def elementary_intervals(region: JointBearingRegion) -> tuple[tuple[Fraction, Fraction], ...]:
    """Partition the full depth using every candidate band's endpoints."""
    endpoints = sorted({region.low, region.high, *(e for band in region.bands for e in (band.low, band.high))})
    if len(endpoints) == 1:
        return ((endpoints[0], endpoints[0]),)
    return tuple(zip(endpoints, endpoints[1:]))
