"""Exact diameter and disk coverage for rational planar half-plane intersections."""

import argparse
import json
import sys
from fractions import Fraction
from itertools import combinations


def analyze_halfplanes(halfplanes):
    """Analyze the intersection of closed half-planes a*x + b*y <= c."""
    constraints = []
    inconsistent = False
    for row in halfplanes:
        if not isinstance(row, (list, tuple)) or len(row) != 3:
            raise ValueError("each half-plane must be an array [a, b, c]")
        if any(isinstance(value, (bool, float)) for value in row):
            raise ValueError("use exact integers or rational strings")
        a, b, c = map(Fraction, row)
        if a or b:
            constraints.append((a, b, c))
        elif c < 0:
            inconsistent = True
    if inconsistent:
        return {"status": "empty"}

    def feasible(point):
        x, y = point
        return all(a * x + b * y <= c for a, b, c in constraints)

    vertices = set()
    for (a, b, c), (d, e, f) in combinations(constraints, 2):
        determinant = a * e - b * d
        if determinant:
            point = ((c * e - b * f) / determinant, (a * f - c * d) / determinant)
            if feasible(point):
                vertices.add(point)

    if not vertices and not feasible((0, 0)):
        # The closest feasible point to the origin is a vertex or an
        # orthogonal projection onto an active boundary.
        for a, b, c in constraints:
            scale = c / (a * a + b * b)
            if feasible((a * scale, b * scale)):
                break
        else:
            return {"status": "empty"}

    if not constraints:
        return {"status": "unbounded"}
    # A nonzero proper planar recession cone has a direction on the
    # boundary line of at least one of its defining homogeneous constraints.
    for a, b, _ in constraints:
        for x, y in ((b, -a), (-b, a)):
            if all(d * x + e * y <= 0 for d, e, _ in constraints):
                return {"status": "unbounded"}

    ordered_vertices = sorted(vertices)
    first = second = ordered_vertices[0]
    diameter_squared = Fraction(0)
    for p, q in combinations(ordered_vertices, 2):
        distance_squared = (p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2
        if distance_squared > diameter_squared:
            first, second, diameter_squared = p, q, distance_squared

    def point_as_strings(point):
        return [str(coordinate) for coordinate in point]

    center = ((first[0] + second[0]) / 2, (first[1] + second[1]) / 2)
    radius_squared = diameter_squared / 4
    outside = [
        point_as_strings((x, y))
        for x, y in ordered_vertices
        if (x - center[0]) ** 2 + (y - center[1]) ** 2 > radius_squared
    ]
    return {
        "status": "bounded",
        "vertices": [point_as_strings(point) for point in ordered_vertices],
        "diameter_squared": str(diameter_squared),
        "diameter_endpoints": [point_as_strings(point) for point in (first, second)],
        "diameter_disk_center": point_as_strings(center),
        "diameter_disk_covers": not outside,
        "outside_vertices": outside,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", nargs="?", type=argparse.FileType("r"), default=sys.stdin)
    args = parser.parse_args()
    try:
        rows = json.load(args.input, parse_float=Fraction)
        if not isinstance(rows, list):
            raise ValueError("input must be an array of half-planes")
        result = analyze_halfplanes(rows)
    except (TypeError, ValueError, ZeroDivisionError) as error:
        parser.error(str(error))
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
