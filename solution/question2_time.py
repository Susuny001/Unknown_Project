"""Bound the worst time to eat one flatbread after a prescribed second stop.

The local first-bearing sector is complete, and the second stop lies in the
chart of question2_certify. When one identification is guaranteed, the
interval bounds the minimax time from the first stop to contact and eating.
"""

from __future__ import annotations

import argparse
import json
from fractions import Fraction

from question2_certify import (
    COS_LOW, HALF_TAN_LOW, SIN_HIGH, certify, decimal_root_bound, outward,
)


def time_bounds(
    length, station, *, speed=5, recognition_radius=20, detection_seconds=5,
    identification_seconds=3, eating_seconds=2, switching_seconds=0,
    tolerance=Fraction(1, 10**6), segments=1024,
):
    """Use exact input and outward rational bounds on all reported quantities."""
    length, speed, recognition_radius = map(Fraction, (length, speed, recognition_radius))
    x, y = map(Fraction, station)
    charges = tuple(map(Fraction, (
        detection_seconds, identification_seconds, eating_seconds, switching_seconds,
    )))
    if speed <= 0 or recognition_radius <= 0 or min(charges) < 0:
        raise ValueError("speed and recognition radius must be positive and action times nonnegative")

    certificate = certify(length, (x, y), tolerance, segments=segments)
    radius_low = decimal_root_bound(certificate.lower_squared, upper=False)
    radius_high = decimal_root_bound(certificate.upper_squared, upper=True)
    report = {"worst_localization_radius_m": [radius_low, radius_high]}
    if certificate.lower_squared > recognition_radius**2:
        return dict(report, one_identification="impossible")
    if certificate.upper_squared > recognition_radius**2:
        return dict(report, one_identification="undetermined")

    x = abs(x)
    norm_squared = x**2 + y**2
    sin_low = 2 * HALF_TAN_LOW / (1 + HALF_TAN_LOW**2)
    cos_high = (1 - HALF_TAN_LOW**2) / (1 + HALF_TAN_LOW**2)
    projection_low = y * COS_LOW - x * SIN_HIGH
    projection_high = y * cos_high - x * sin_low

    def far_distance_squared(projection):
        return norm_squared + max(radius**2 - 2 * radius * projection for radius in (5, length))

    def root(value, upper):
        return Fraction(decimal_root_bound(value, upper=upper, digits=14))

    lower_distance = root(norm_squared, False) + root(far_distance_squared(projection_high), False)
    upper_distance = (
        root(norm_squared, True) + root(far_distance_squared(projection_low), True)
        + Fraction(radius_high)
    )

    def elapsed_text(distance, *, upper):
        elapsed = outward(distance / speed + sum(charges), upper=upper, scale=10**9)
        whole, ticks = divmod(int(elapsed * 10**9), 10**9)
        return f"{whole}.{ticks:09d}"

    return dict(report, one_identification="guaranteed", worst_time_seconds=[
        elapsed_text(lower_distance, upper=False),
        elapsed_text(upper_distance, upper=True),
    ])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--length", type=Fraction, required=True)
    parser.add_argument("--station", nargs=2, type=Fraction, required=True, metavar=("X", "Y"))
    parser.add_argument("--speed", type=Fraction, default=Fraction(5))
    parser.add_argument("--recognition-radius", type=Fraction, default=Fraction(20))
    parser.add_argument("--detection-seconds", type=Fraction, default=Fraction(5))
    parser.add_argument("--identification-seconds", type=Fraction, default=Fraction(3))
    parser.add_argument("--eating-seconds", type=Fraction, default=Fraction(2))
    parser.add_argument("--switching-seconds", type=Fraction, default=Fraction(0))
    parser.add_argument("--tolerance", type=Fraction, default=Fraction(1, 10**6))
    parser.add_argument("--segments", type=int, default=1024)
    args = parser.parse_args()
    try:
        report = time_bounds(**vars(args))
    except (ValueError, RuntimeError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
