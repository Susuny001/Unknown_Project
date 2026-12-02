"""Exact minimum enclosing disk for a finite set of rational points."""

from fractions import Fraction
from itertools import combinations


def _distance_squared(a, b):
    return (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2


def minimum_disk(points):
    """Return (center, radius_squared) as Fractions, or None for an empty set."""
    unique = set()
    for x, y in points:
        if isinstance(x, float) or isinstance(y, float):
            raise ValueError("use integers, Fractions or rational strings")
        unique.add((Fraction(x), Fraction(y)))
    vertices = sorted(unique)
    if not vertices:
        return None
    if len(vertices) == 1:
        return vertices[0], Fraction(0)

    # The minimum disk contains either a diameter pair or a noncollinear
    # triple on its boundary. Check coverage against the full input set.
    best = None

    def consider(center, boundary):
        nonlocal best
        radius_squared = _distance_squared(center, boundary)
        if best is not None and radius_squared >= best[1]:
            return
        if all(_distance_squared(center, point) <= radius_squared for point in vertices):
            best = center, radius_squared

    for a, b in combinations(vertices, 2):
        center = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
        consider(center, a)

    for a, b, c in combinations(vertices, 3):
        bx, by = b[0] - a[0], b[1] - a[1]
        cx, cy = c[0] - a[0], c[1] - a[1]
        determinant = 2 * (bx * cy - by * cx)
        if determinant == 0:
            continue
        b_squared = bx * bx + by * by
        c_squared = cx * cx + cy * cy
        center = (
            a[0] + (b_squared * cy - by * c_squared) / determinant,
            a[1] + (bx * c_squared - b_squared * cx) / determinant,
        )
        consider(center, a)

    assert best is not None
    return best
