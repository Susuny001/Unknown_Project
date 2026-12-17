"""Reproduce the Q3 six-listen impossibility certificate (standard library).

This is offline geometry, not a strategy. See optimization.md for the
Voronoi argument, the three dual graphs and the pricing interpretation.
All branch decisions and trigonometric bounds below use integers or exact
fractions. We use kilometres; the vertices are angular gaps in radians.
"""

from fractions import Fraction
from functools import lru_cache
from itertools import combinations
from math import factorial


# The first 12 integers are weights on the two edges from each boundary
# switch i to its nearest stations i and i+1. A triple carries the weights
# on the three spokes from the common Voronoi junction to those stations.
# An ear with zero weights has no effect on the bound and is omitted.
CASES = (
    ("fan", (91084, 39108, 39108, 50875, 54026, 76882,
             76882, 54026, 50875, 39108, 39108, 91084),
     (((0, 2, 3), (68083, 33352, 47484)), ((0, 3, 4), (68083, 47484, 33352)))),
    ("central", (77802, 41288, 41288, 77802, 77802, 41288,
                 41288, 77802, 77802, 41288, 41288, 77802),
     (((0, 2, 4), (95154, 95154, 95154)),)),
    ("zigzag", (78863, 38350, 38350, 51046, 56303, 86985,
                78863, 38350, 38350, 51046, 56303, 86985),
     (((0, 2, 3), (69248, 36701, 44153)), ((0, 3, 5), (44153, 69248, 36701)))),
)

DEPTH = 28
S = 10**12 * 2**DEPTH
TAU_LO = 6_283_185_307_179 * 2**DEPTH
CAP = 1_178_062 * (S // 10**6)
# Normalize the coefficients to units of S and round downward.
R = Fraction(1_799_999_999, 10**9)


def conductance(rim, junctions):
    """Eliminate each free vertex by taking its weighted barycenter."""
    edges = {}

    def add(i, j, w):
        a, b = min(i, j), max(i, j)
        edges[a, b] = edges.get((a, b), 0) + Fraction(w)

    for i in range(6):
        for j in range(2):
            add(i, 6 + (i+j) % 6, rim[2*i+j])
    for i, (triangle, weights) in enumerate(junctions):
        for site, w in zip(triangle, weights):
            add(12+i, 6+site, w)
    total = sum(edges.values())
    for k in reversed(range(6, 12 + len(junctions))):
        near = []
        for i, j in list(edges):
            if k in (i, j):
                near.append((i+j-k, edges.pop((i, j))))
        mass = sum(w for i, w in near)
        for (i, w), (j, v) in combinations(near, 2):
            add(i, j, w*v/mass)
    assert sum(edges.values()) <= total
    terms = []
    for (i, j), w in edges.items():
        arc = tuple(range(i, j))
        if len(arc) > 3:
            arc = tuple(k for k in range(6) if k not in arc)
        weight = int(2 * R**2 * S * w / total)
        terms.append((arc, weight))
    return terms


@lru_cache(None)
def versine(x):
    """Lower bound in units of S on 1-cos(x/S), 0 <= x/S <= 4."""
    assert 0 <= x <= 4*S
    # Stop at a negative term. Every signed integer division rounds down.
    return sum((-1)**(j+1) * x**(2*j) // (factorial(2*j)*S**(2*j-1))
               for j in range(1, 13))


@lru_cache(None)
def sine(x):
    """Lower and upper bounds in units of S on sin(x/S), x/S <= 1.18."""
    assert 0 <= x <= CAP
    terms = [(-1)**j * x**(2*j+1) for j in range(9)]
    divisors = [factorial(2*j+1) * S**(2*j) for j in range(9)]
    lo = sum(terms[j] // divisors[j] for j in range(8))
    hi = -sum(-terms[j] // divisors[j] for j in range(9))
    return lo, hi


def check_constants():
    """Check the angular relaxations and a matching six-plus-one cover."""
    def arctan_bounds(d):
        # Alternating series for arctan(1/d), last term negative.
        value = sum(Fraction((-1)**j, (2*j+1)*d**(2*j+1)) for j in range(16))
        return value, value + Fraction(1, 33*d**33)

    a, b = arctan_bounds(5)
    c, d = arctan_bounds(239)
    # Machin's identity for 2*pi.
    lower, upper = 32*a - 8*d, 32*b - 8*c
    assert Fraction(TAU_LO, S) < lower < upper < Fraction(TAU_LO, S) + Fraction(1, 10**12)
    cap = Fraction(CAP, S)
    assert cap < lower / 4 and upper / 4 < Fraction(TAU_LO-4*CAP, S)
    assert 3*cap < 3*lower / 4 and 5*cap + 10*Fraction(23, 1000) < lower
    assert R * sine(CAP//2)[0] > S * (1 + Fraction(1, 10**9))
    assert R * sine(23*S//2000)[0] > S * Fraction(1, 50)
    assert Fraction(100001, 100000) - Fraction(7, 10**12) > (1 + Fraction(1, 10**9))**2

    # One optical check at the origin and six listens on alternating
    # radii, at angular increments of pi/3. This time use the whole disk.
    x, y = Fraction(2019, 2000), Fraction(3, 2)
    inner, cut, outer = Fraction(1, 50), Fraction(39, 40), Fraction(9, 5)

    def cosine(r, s):
        return (r*r + s*s - 1)/(2*r*s)

    assert max(cosine(r, x) for r in (inner, cut)) < Fraction(1, 2)
    p, q = [max(cosine(r, s) for r in (cut, outer)) for s in (x, y)]
    assert 0 < p < 1 and 0 < q < 1
    assert p*p + q*q - p*q < Fraction(3, 4)


def minimum(vertices, terms):
    """Tangent on one-gap terms; the remaining terms are concave."""
    costs = [0] * 6
    for arc, w in terms:
        if len(arc) == 1:
            xs = [v[arc[0]] for v in vertices]
            c = sum(xs) // 6
            intercept = versine(c)
            lo, hi = sine(c)
            for i, x in enumerate(xs):
                slope = lo if x >= c else hi
                costs[i] += w * (intercept + slope * (x-c) // S)
        else:
            for i, v in enumerate(vertices):
                x = sum(v[j] for j in arc)
                costs[i] += w * versine(x)
    return min(costs)


def certify(rim, junctions):
    terms = conductance(rim, junctions)
    simplex = [[TAU_LO - 5*CAP if j == i else CAP for j in range(6)]
               for i in range(6)]
    count, deepest, low = 0, 0, 10*S*S
    stack = [(simplex, 0)]
    while stack:
        v, depth = stack.pop()
        count += 1
        deepest = max(depth, deepest)
        bound = minimum(v, terms)
        if 100_000 * bound > 100_001*S*S:
            low = min(low, bound)
            continue
        if depth >= DEPTH:
            raise ArithmeticError("unresolved angular simplex")
        i, j = max(combinations(range(6), 2),
                   key=lambda pair: sum((x-y)**2 for x, y in zip(v[pair[0]], v[pair[1]])))
        mid = [(x+y)//2 for x, y in zip(v[i], v[j])]
        assert all(x+y == 2*z for x, y, z in zip(v[i], v[j], mid))
        for k in (i, j):
            child = v[:]
            child[k] = mid
            stack.append((child, depth+1))
    return count, deepest, low * 10**9 // S**2


if __name__ == "__main__":
    check_constants()
    for name, rim, junctions in CASES:
        count, depth, units = certify(rim, junctions)
        print(f"{name}: {count} simplexes, depth {depth}, energy >= {units}/10^9")
