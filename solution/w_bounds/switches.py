"""Finite certificate for the cost of changing radio channels in Q4.

Each row is a radius (km), tilt from the outward normal (degrees), and
a weight shared by both signs of the tilt. No random maps enter this test.
See the accompanying proof for the relation to the robot's stop clock.
"""

import math

WEIGHTS = (
    (.15,   0, .063004), (.45,   0, .378957), (.45, 130, .161280),
    (.65,  65, .171569), (.65, 130, .249553), (.80,   0, .313918),
    (.80, 180, .240899), (.95,   0, .221587), (.95, 180, .441212),
    (1.2, 140, .622756), (1.2, 180, .381629), (1.5, 180, .713773),
    (1.6, 180, .104473), (1.8,   0, .700274), (1.8,  30, 2.357685),
    (1.8,  40, .336008), (1.8,  50, 2.360338), (1.8,  60, 2.367374),
    (1.8,  70, 2.544698), (1.8, 180, .495382),
)
TOTAL = 15.22
OVERHEAD = .10
PER_KM = 1.15
BLIND = .072
STEP = .025
BANDS = 112


def acos(z):
    return math.acos(max(-1., min(1., z)))


def arcs(index, r, tilt):
    """Cover all angles heard at any radius in one band, for one tilt sign."""
    lo = index * STEP
    hi = (index + 1) * STEP
    if hi < r - 1 - 1e-9 or lo > r + 1 + 1e-9:
        return ()
    if r < 1 and lo <= 1 - r + 1e-9:
        reach = math.pi
    else:
        rho = min(hi, max(lo, math.sqrt(max(0., r*r - 1))))
        reach = acos((r*r + rho*rho - 1) / (2*r*rho) - 1e-10)

    u = math.radians(tilt)
    v = r * math.cos(u) - 1e-9
    if v > 0:
        side = acos(v / hi)
    else:
        side = math.pi if not lo else acos(v / lo)
    # The second piece handles wraparound at -pi. Reflected intervals
    # describe the other sign of the tilt.
    pieces = ((max(-reach, u-side), min(reach, u+side)),
              (-reach, min(reach, u+side-math.tau)))
    return tuple((a, b) for a, b in pieces if b > a)


def mass(band):
    return math.fsum(w * (b-a) / math.tau
                     for pieces, (_, _, w) in zip(band, WEIGHTS) for a, b in pieces)


def changes(first, second):
    """Slope changes in half the symmetric difference as angle d increases.

    For an interval [a,b] and a translated [c+d,e+d], their overlap is
    (b-c-d)+ - (a-c-d)+ - (b-e-d)+ + (a-e-d)+, with positive parts.
    The overlap is subtracted. Exchanging bands accounts for the opposite
    tilt, so both signs contribute equally to the measure.
    """
    for left, right, (_, _, w) in zip(first, second, WEIGHTS):
        weight = w / (2 * math.tau)
        for x, y in ((left, right), (right, left)):
            for a, b in x:
                for lo, hi in y:
                    for shift in (0., -math.tau):
                        c, e = lo + shift, hi + shift
                        if c <= b and a-e <= math.pi:
                            yield b-c, -weight
                            yield a-c, weight
                            yield b-e, weight
                            yield a-e, -weight


def pair_bound(i, j, bands, sizes):
    """Upper bound half the difference minus PER_KM times travel distance."""
    gap = max(0, j-i-1) * STEP
    scale = 2 * math.sqrt(i*j) * STEP
    value = .5 * (sizes[i] + sizes[j])
    if value - PER_KM * gap < OVERHEAD - .001:
        return value - PER_KM * gap
    slope = 0.
    events = [(math.pi, 0.)]
    for angle, increment in changes(bands[i], bands[j]):
        if angle >= 0:
            value += increment * angle
            slope -= increment
            if angle < math.pi:
                events.append((angle, increment))
    start, upper = 0., 0.
    for end, change in sorted(events):
        # On each interval the symmetric difference is affine. Project
        # (gap, scale*sin(d/2)) onto a fixed unit vector at the midpoint.
        # The projection is concave, so test the two ends of the interval.
        while start < end:
            stop = min(end, start + .015)
            mid = scale * math.sin((start + stop) / 4)
            factor = PER_KM / max(1e-50, math.hypot(gap, mid))
            for angle in (start, stop):
                projection = gap*gap + mid * scale * math.sin(angle/2)
                upper = max(upper, value + slope * (angle-start) - factor * projection)
            value += slope * (stop-start)
            start = stop
        slope += change
    return upper


def verify_switches():
    total = math.fsum(w for r, _, w in WEIGHTS)
    blind = math.fsum(w * math.asin(.02 / r) / math.pi for r, _, w in WEIGHTS)
    bands = [tuple(arcs(i, r, u) for r, u, _ in WEIGHTS) for i in range(BANDS)]
    sizes = list(map(mass, bands))
    change = max(pair_bound(i, j, bands, sizes)
                 for j in range(BANDS) for i in range(j + 1))
    if not (total > TOTAL and blind < BLIND and max(sizes) < 1 + OVERHEAD - 1e-5
            and change < OVERHEAD - 1e-5):
        raise ArithmeticError((total, blind, max(sizes), change))
    print(f"test mass {total:.7f}, identify ≤ {blind:.7f}, one station ≤ {max(sizes):.7f}, "
          f"change residual ≤ {change:.7f}")


if __name__ == "__main__":
    verify_switches()
