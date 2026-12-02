"""Certify the worst two-bearing localization radius in a circular sector.

The first station is at the center of the survey disk and its bearing is
+y. A second station must lie to one side of the sector, where the entire
reading range can be parameterized by slope. All certification arithmetic
uses fractions. Angles and square roots are bounded outward.
"""

from __future__ import annotations

import argparse
import heapq
import json
from dataclasses import dataclass
from fractions import Fraction
from math import factorial, isqrt
from random import Random

Point = tuple[Fraction, Fraction]


def outward(value: Fraction, *, upper: bool, scale: int = 10**24) -> Fraction:
    integer, remainder = divmod(value.numerator * scale, value.denominator)
    return Fraction(integer + (upper and bool(remainder)), scale)


def alternating_bounds(term, terms: int) -> tuple[Fraction, Fraction]:
    partial = sum((-1) ** i * term(i) for i in range(terms))
    next_partial = partial + (-1) ** terms * term(terms)
    return min(partial, next_partial), max(partial, next_partial)


def arctan_reciprocal(denominator: int, terms: int) -> tuple[Fraction, Fraction]:
    return alternating_bounds(
        lambda i: Fraction(1, (2 * i + 1) * denominator ** (2 * i + 1)), terms
    )


def angle_bounds() -> tuple[Fraction, Fraction, Fraction, Fraction, Fraction, Fraction]:
    # Machin's identity: pi = 16 atan(1/5) - 4 atan(1/239).
    a, b = arctan_reciprocal(5, 22)
    c, d = arctan_reciprocal(239, 8)
    half_low = outward((16 * a - 4 * d) / 360, upper=False)
    half_high = outward((16 * b - 4 * c) / 360, upper=True)
    sin_low, _ = alternating_bounds(lambda i: half_low ** (2 * i + 1) / factorial(2 * i + 1), 6)
    _, sin_high = alternating_bounds(lambda i: half_high ** (2 * i + 1) / factorial(2 * i + 1), 6)
    cos_low, _ = alternating_bounds(lambda i: half_high ** (2 * i) / factorial(2 * i), 6)
    _, cos_high = alternating_bounds(lambda i: half_low ** (2 * i) / factorial(2 * i), 6)
    half_tan_low = outward(sin_low / cos_high, upper=False)
    half_tan_high = outward(sin_high / cos_low, upper=True)
    return (
        half_tan_low,
        half_tan_high,
        outward(2 * half_tan_low / (1 - half_tan_low**2), upper=False),
        outward(2 * half_tan_high / (1 - half_tan_high**2), upper=True),
        outward(2 * half_tan_high / (1 + half_tan_high**2), upper=True),
        outward((1 - half_tan_high**2) / (1 + half_tan_high**2), upper=False),
    )


HALF_TAN_LOW, HALF_TAN_HIGH, TAN_LOW, TAN_HIGH, SIN_HIGH, COS_LOW = angle_bounds()


def squared_distance(p: Point, q: Point) -> Fraction:
    return (p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2


def clip(polygon: list[Point], nx: Fraction, ny: Fraction, cutoff: Fraction) -> list[Point]:
    """Clip a convex polygon by nx*x + ny*y >= cutoff."""
    if not polygon:
        return []
    result = []
    previous = polygon[-1]
    previous_score = nx * previous[0] + ny * previous[1] - cutoff
    for current in polygon:
        score = nx * current[0] + ny * current[1] - cutoff
        if (previous_score < 0 < score) or (score < 0 < previous_score):
            weight = previous_score / (previous_score - score)
            result.append((
                previous[0] + weight * (current[0] - previous[0]),
                previous[1] + weight * (current[1] - previous[1]),
            ))
        if score >= 0:
            result.append(current)
        previous, previous_score = current, score
    return result


def sector_bounds(length: Fraction, segments: int) -> tuple[list[Point], list[Point]]:
    """Inner chords and outer tangents with exact rational vertices."""
    rays = []
    for index in range(segments + 1):
        parameter = HALF_TAN_LOW * Fraction(2 * index - segments, segments)
        rays.append((
            2 * parameter / (1 + parameter**2),
            (1 - parameter**2) / (1 + parameter**2),
        ))
    origin = (Fraction(0), Fraction(0))
    inner = [origin] + [(length * x, length * y) for x, y in rays]
    inner = clip(inner, 0, 1, 5 + Fraction(1, 10**18))

    left_height = length / (rays[0][1] - TAN_HIGH * rays[0][0])
    outer = [origin, (-TAN_HIGH * left_height, left_height)]
    for (ax, ay), (bx, by) in zip(rays, rays[1:]):
        determinant = ax * by - ay * bx
        outer.append((length * (by - ay) / determinant, length * (ax - bx) / determinant))
    outer.append((TAN_HIGH * left_height, left_height))
    outer = clip(outer, 0, 1, 5 * COS_LOW)
    return inner, outer


@dataclass(frozen=True)
class Disk:
    center: Point
    radius_squared: Fraction

    def contains(self, point: Point) -> bool:
        return squared_distance(point, self.center) <= self.radius_squared


def disk_with_pair(points: list[Point], a: Point, b: Point) -> Disk:
    """Minimize the radius on the perpendicular bisector of two supports."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
    low = high = None
    for x, y in points:
        coefficient = 2 * (dx * (y - a[1]) - dy * (x - a[0]))
        offset = (x - a[0]) * (x - b[0]) + (y - a[1]) * (y - b[1])
        if coefficient > 0:
            bound = offset / coefficient
            low = bound if low is None else max(low, bound)
        elif coefficient < 0:
            bound = offset / coefficient
            high = bound if high is None else min(high, bound)
        elif offset > 0:
            raise ArithmeticError("infeasible pair on disk boundary")
    if low is not None and high is not None and low > high:
        raise ArithmeticError("empty perpendicular-bisector interval")
    parameter = Fraction(0)
    if low is not None:
        parameter = max(parameter, low)
    if high is not None:
        parameter = min(parameter, high)
    center = (mx - parameter * dy, my + parameter * dx)
    return Disk(center, squared_distance(center, a))


def enclosing_disk(polygon: list[Point]) -> Disk:
    """Incremental minimum disk with exact one- and two-support subproblems."""
    if not polygon:
        return Disk((Fraction(0), Fraction(0)), Fraction(0))
    points = polygon.copy()
    Random(42).shuffle(points)
    disk = Disk(points[0], Fraction(0))
    for i, a in enumerate(points[1:], start=1):
        if disk.contains(a):
            continue
        disk = Disk(a, Fraction(0))
        for j, b in enumerate(points[:i]):
            if not disk.contains(b):
                disk = disk_with_pair(points[:j], a, b)
    return disk


def lower_slope(reading: Fraction, half_width: Fraction) -> Fraction:
    return (reading - half_width) / (1 + reading * half_width)


def upper_slope(reading: Fraction, half_width: Fraction) -> Fraction:
    return (reading + half_width) / (1 - reading * half_width)


def posterior(polygon: list[Point], station: Point, low: Fraction, high: Fraction) -> list[Point]:
    x, y = station
    polygon = clip(polygon, low, 1, y + low * x)
    return clip(polygon, -high, -1, -y - high * x)


def reading_extent(length: Fraction, station: Point) -> Fraction:
    x, y = station
    width = length * SIN_HIGH
    if x <= width + 5 or y < 0:
        raise ValueError("need |x| > L sin(1 degree) + 5 m and y >= 0")
    projection = y * COS_LOW - x * SIN_HIGH
    for radius in (Fraction(5), min(length, Fraction(1000))):
        if x**2 + y**2 + radius**2 - 2 * radius * projection > 1000**2:
            raise ValueError("station does not have a certified reception guarantee")
    vertical_span = max(abs(y - 5 * COS_LOW), abs(length - y))
    extreme = vertical_span / (x - width)
    if extreme * TAN_HIGH >= 1:
        raise ValueError("feasible readings extend beyond the slope coordinate chart")
    limit = outward(upper_slope(extreme, TAN_HIGH), upper=True, scale=10**6)
    if limit * TAN_HIGH >= 1:
        raise ValueError("bearing panels extend beyond the slope coordinate chart")
    return limit


def within_tolerance(lower: Fraction, upper: Fraction, tolerance: Fraction) -> bool:
    # Compare sqrt(upper) with sqrt(lower) + tolerance without taking roots.
    excess = upper - lower - tolerance**2
    return excess <= 0 or excess**2 <= 4 * tolerance**2 * lower


@dataclass(frozen=True)
class Certificate:
    lower_squared: Fraction
    upper_squared: Fraction
    witness_reading_slope: Fraction
    bearing_panels: int


def certify(
    length: Fraction,
    station: Point,
    tolerance: Fraction,
    *,
    segments: int = 128,
    panel_limit: int = 12000,
) -> Certificate:
    length = Fraction(length)
    # Reflect left-side stations into the right-side chart. The sector is
    # symmetric about the y-axis, so reflection preserves enclosing radii.
    station = (abs(Fraction(station[0])), Fraction(station[1]))
    tolerance = Fraction(tolerance)
    if not 5 < length <= 1500 or tolerance <= 0 or segments < 1:
        raise ValueError("need 5 < length <= 1500, positive tolerance and at least one arc segment")
    limit = reading_extent(length, station)
    inner, outer = sector_bounds(length, segments)
    lower_squared = witness_slope = Fraction(0)
    panels = 0
    queue = []

    def add_panel(left: Fraction, right: Fraction) -> None:
        nonlocal lower_squared, witness_slope, panels
        middle = (left + right) / 2
        inside = posterior(inner, station, lower_slope(middle, TAN_LOW), upper_slope(middle, TAN_LOW))
        value = enclosing_disk(inside).radius_squared
        if value > lower_squared:
            lower_squared, witness_slope = value, middle
        outside = posterior(outer, station, lower_slope(left, TAN_HIGH), upper_slope(right, TAN_HIGH))
        bound = enclosing_disk(outside).radius_squared
        if bound > lower_squared:
            heapq.heappush(queue, (-bound, left, right))
        panels += 1

    add_panel(-limit, limit)
    while queue and not within_tolerance(lower_squared, -queue[0][0], tolerance):
        if panels + 2 > panel_limit:
            raise RuntimeError("tolerance not reached; increase arc segments or the panel budget")
        _, left, right = heapq.heappop(queue)
        middle = (left + right) / 2
        add_panel(left, middle)
        add_panel(middle, right)
    upper_squared = max(lower_squared, -queue[0][0]) if queue else lower_squared
    return Certificate(lower_squared, upper_squared, witness_slope, panels)


def decimal_root_bound(value: Fraction, *, upper: bool, digits: int = 9) -> str:
    scale = 10**digits
    root = isqrt(value.numerator * scale**2 // value.denominator)
    if upper and Fraction(root**2, scale**2) < value:
        root += 1
    return f"{root // scale}.{root % scale:0{digits}d}"


EXAMPLES = {
    "near": (500, (400, 250)),
    "core": (1000, (790, 510)),
    "full": (1500, (550, 835)),
}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--case", choices=["all", *EXAMPLES])
    selection.add_argument("--station", nargs=2, type=Fraction, metavar=("X", "Y"),
                           help="Verify a user-specified station in local coordinates.")
    parser.add_argument("--length", type=Fraction, metavar="L",
                        help="Prior range upper bound in metres. Used with --station.")
    parser.add_argument("--tolerance", type=Fraction, default=Fraction("0.0001"))
    parser.add_argument("--segments", type=int, default=128)
    arguments = parser.parse_args()
    if (arguments.station is None) != (arguments.length is None):
        parser.error("--station and --length must be supplied together")
    if arguments.station is not None:
        cases = {"custom": (arguments.length, tuple(arguments.station))}
    elif arguments.case in (None, "all"):
        cases = EXAMPLES
    else:
        cases = {arguments.case: EXAMPLES[arguments.case]}
    summaries = []
    for label, (length, station) in cases.items():
        try:
            result = certify(length, station, arguments.tolerance, segments=arguments.segments)
        except (ValueError, RuntimeError) as error:
            parser.error(str(error))
        summaries.append({
            "case": label,
            "prior_max_range_m": str(length) if label == "custom" else length,
            "second_station_m": [str(x) for x in station] if label == "custom" else list(station),
            "worst_radius_lower_m": decimal_root_bound(result.lower_squared, upper=False),
            "worst_radius_upper_m": decimal_root_bound(result.upper_squared, upper=True),
            "witness_reading_slope": str(result.witness_reading_slope),
            "bearing_panels": result.bearing_panels,
            "arc_segments": arguments.segments,
        })
    print(json.dumps(summaries, indent=2))


if __name__ == "__main__":
    main()
