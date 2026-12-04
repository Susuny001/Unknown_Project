"""Certify the worst two-bearing localization radius in a circular sector.

The first station is at the center of the survey disk and its bearing is
+y. Certify a fixed station or a rectangle to one side of the sector,
where the entire reading range can be parameterized by slope. All
certification arithmetic uses fractions with outward bounds on angles
and square roots.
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
    witness_station: Point


@dataclass(frozen=True, order=True)
class StationBox:
    x_min: Fraction
    x_max: Fraction
    y_min: Fraction
    y_max: Fraction

    @property
    def center(self) -> Point:
        return (self.x_min + self.x_max) / 2, (self.y_min + self.y_max) / 2

    def reflected(self) -> StationBox:
        return StationBox(-self.x_max, -self.x_min, self.y_min, self.y_max)

    def outer_posterior(self, polygon: list[Point], low: Fraction, high: Fraction) -> list[Point]:
        """Contain every posterior in the box for the given range of slopes."""
        lower_offset = self.y_min + min(low * self.x_min, low * self.x_max)
        upper_offset = self.y_max + max(high * self.x_min, high * self.x_max)
        return clip(clip(polygon, low, 1, lower_offset), -high, -1, -upper_offset)

    def split(self, axis: str) -> tuple[StationBox, StationBox]:
        x, y = self.center
        if axis == "x":
            return (StationBox(self.x_min, x, self.y_min, self.y_max),
                    StationBox(x, self.x_max, self.y_min, self.y_max))
        return (StationBox(self.x_min, self.x_max, self.y_min, y),
                StationBox(self.x_min, self.x_max, y, self.y_max))


def certify(
    length: Fraction,
    station: Point,
    tolerance: Fraction,
    *,
    segments: int = 128,
    panel_limit: int = 12000,
) -> Certificate:
    x, y = map(Fraction, station)
    return certify_box(length, StationBox(x, x, y, y), tolerance,
                       segments=segments, panel_limit=panel_limit)


def certify_box(
    length: Fraction,
    box: StationBox,
    tolerance: Fraction,
    *,
    segments: int = 128,
    panel_limit: int = 12000,
    threshold: Fraction | None = None,
) -> Certificate:
    """Enclose the supremum of the worst localization radius over a closed box."""
    length = Fraction(length)
    tolerance = Fraction(tolerance)
    box = StationBox(*(Fraction(value) for value in
                       (box.x_min, box.x_max, box.y_min, box.y_max)))
    if not 5 < length <= 1500 or tolerance <= 0 or segments < 1 or panel_limit < 1:
        raise ValueError("need 5 < length <= 1500 and positive tolerance, segment and panel counts")
    if threshold is not None and threshold <= 0:
        raise ValueError("radius threshold must be positive")
    threshold_squared = Fraction(threshold)**2 if threshold is not None else None
    if box.x_min > box.x_max or box.y_min > box.y_max:
        raise ValueError("station box bounds must be in increasing order on each axis")
    # A full box can be reflected into the right-side chart. Its corners
    # also bound the reading extent, which decreases with x and whose
    # numerator is convex in y.
    reflected = box.x_max < 0
    if reflected:
        box = box.reflected()
    limit = max(reading_extent(length, (x, y))
                for x in {box.x_min, box.x_max} for y in {box.y_min, box.y_max})
    inner, outer = sector_bounds(length, segments)
    lower_squared = witness_slope = Fraction(0)
    witness_station = box.center
    panels = 0
    queue = []

    def add_panel(stations: StationBox, left: Fraction, right: Fraction) -> None:
        nonlocal lower_squared, witness_slope, witness_station, panels
        middle = (left + right) / 2
        station = stations.center
        inside = posterior(inner, station, lower_slope(middle, TAN_LOW), upper_slope(middle, TAN_LOW))
        value = enclosing_disk(inside).radius_squared
        if value > lower_squared:
            lower_squared, witness_slope, witness_station = value, middle, station
        outside = stations.outer_posterior(outer, lower_slope(left, TAN_HIGH), upper_slope(right, TAN_HIGH))
        bound = enclosing_disk(outside).radius_squared
        if bound > lower_squared:
            heapq.heappush(queue, (-bound, left, right, stations))
        panels += 1

    add_panel(box, -limit, limit)
    while queue:
        upper_squared = -queue[0][0]
        if threshold_squared is not None and (upper_squared <= threshold_squared or lower_squared > threshold_squared):
            break
        if within_tolerance(lower_squared, upper_squared, tolerance):
            break
        if panels + 2 > panel_limit:
            lower = decimal_root_bound(lower_squared, upper=False)
            upper = decimal_root_bound(upper_squared, upper=True)
            raise RuntimeError(f"panel budget reached with radius in [{lower}, {upper}] m; "
                               "increase arc segments or the panel budget")
        _, left, right, stations = heapq.heappop(queue)
        low_left, low_right = lower_slope(left, TAN_HIGH), lower_slope(right, TAN_HIGH)
        high_left, high_right = upper_slope(left, TAN_HIGH), upper_slope(right, TAN_HIGH)
        # Bisect the dimension contributing the most to the line offset.
        # The scaling only affects priority, so it need not be a tight bound.
        variation = {
            "bearing": (stations.x_max + length * SIN_HIGH) * max(low_right - low_left, high_right - high_left),
            "x": (stations.x_max - stations.x_min) * max(abs(low_left), abs(high_right)),
            "y": stations.y_max - stations.y_min,
        }
        axis = max(variation, key=variation.__getitem__)
        if axis == "bearing":
            middle = (left + right) / 2
            add_panel(stations, left, middle)
            add_panel(stations, middle, right)
        else:
            for child in stations.split(axis):
                add_panel(child, left, right)
    upper_squared = max(lower_squared, -queue[0][0]) if queue else lower_squared
    if reflected:
        witness_station = (-witness_station[0], witness_station[1])
    return Certificate(lower_squared, upper_squared, witness_slope, panels, witness_station)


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
    selection.add_argument("--station-box", nargs=4, type=Fraction, metavar=("XMIN", "XMAX", "YMIN", "YMAX"),
                           help="Verify every station in a closed rectangle in local coordinates.")
    parser.add_argument("--length", type=Fraction, metavar="L",
                        help="Prior range upper bound in metres for a custom station or box.")
    parser.add_argument("--tolerance", type=Fraction, default=Fraction("0.0001"))
    parser.add_argument("--segments", type=int, default=128)
    parser.add_argument("--panel-limit", type=int, default=12000)
    parser.add_argument("--radius-threshold", type=Fraction, metavar="TAU",
                        help="With --station-box, stop early when the box passes or fails this threshold.")
    arguments = parser.parse_args()
    custom_geometry = arguments.station is not None or arguments.station_box is not None
    if custom_geometry != (arguments.length is not None):
        parser.error("--length is required with --station or --station-box")
    if arguments.radius_threshold is not None and arguments.station_box is None:
        parser.error("--radius-threshold requires --station-box")
    if arguments.station_box is not None:
        box = StationBox(*arguments.station_box)
        try:
            result = certify_box(arguments.length, box, arguments.tolerance,
                                 segments=arguments.segments, panel_limit=arguments.panel_limit,
                                 threshold=arguments.radius_threshold)
        except (ValueError, RuntimeError) as error:
            parser.error(str(error))
        report = {
            "case": "station_box",
            "prior_max_range_m": str(arguments.length),
            "second_station_box_m": {"x": [str(box.x_min), str(box.x_max)],
                                     "y": [str(box.y_min), str(box.y_max)]},
            "worst_radius_lower_m": decimal_root_bound(result.lower_squared, upper=False),
            "worst_radius_upper_m": decimal_root_bound(result.upper_squared, upper=True),
            "witness_station_m": [str(x) for x in result.witness_station],
            "witness_reading_slope": str(result.witness_reading_slope),
            "station_reading_panels": result.bearing_panels,
            "arc_segments": arguments.segments,
        }
        if arguments.radius_threshold is not None:
            threshold_squared = arguments.radius_threshold**2
            if result.upper_squared <= threshold_squared:
                classification = "within"
            elif result.lower_squared > threshold_squared:
                classification = "exceeds"
            else:
                classification = "undetermined"
            report.update(radius_threshold_m=str(arguments.radius_threshold),
                          threshold_classification=classification)
        print(json.dumps(report, indent=2))
        return
    if arguments.station is not None:
        cases = {"custom": (arguments.length, tuple(arguments.station))}
    elif arguments.case in (None, "all"):
        cases = EXAMPLES
    else:
        cases = {arguments.case: EXAMPLES[arguments.case]}
    summaries = []
    for label, (length, station) in cases.items():
        try:
            result = certify(length, station, arguments.tolerance, segments=arguments.segments,
                             panel_limit=arguments.panel_limit)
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
