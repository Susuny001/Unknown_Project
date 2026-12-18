"""Coverage and local navigation for the two game modes.

Only the public Robot operations enter the strategy. Positions are represented
as complex numbers internally; phase and all geometry use radians.
"""

from __future__ import annotations

from cmath import phase, rect
from functools import lru_cache
from math import acos, asinh, ceil, comb, cos, exp, pi, radians, sin, sqrt, tan, tau

from flatbread_simulator import (
    ARENA_RADIUS, CHANNELS, IDENTIFY_RADIUS, MAX_FLATBREADS, MAX_RECEPTION,
    MIN_RECEPTION, Robot,
)


ANGLE = tan(radians(1))
RANGE = MIN_RECEPTION - 0.005  # leave 5 mm slack on the flexible ring
WINDOW = 4
DIRECTION_STEPS = 20


def dot(x, y):
    return (x.conjugate() * y).real


def clip(poly, origin, normal, limit):
    """Closed half-plane clip, including the point/segment degeneracies."""
    if not poly:
        return []
    a = poly[-1]
    va = dot(a - origin, normal) - limit
    out = []
    for b in poly:
        vb = dot(b - origin, normal) - limit
        if (va > 0) != (vb > 0):
            out.append(a + (b - a) * (va / (va - vb)))
        if vb <= 0:
            out.append(b)
        a, va = b, vb
    return out


def rays(poly, p, u):
    # The true point is in both half-planes of the +/-1 degree wedge.
    for normal in (u * (1j - ANGLE), u * (-1j - ANGLE)):
        poly = clip(poly, p, normal, 1e-7)
    return clip(poly, p, u, MAX_RECEPTION + 1e-7)


def starting_region(p, u):
    poly = [
        p, p + MAX_RECEPTION * u * (1 - ANGLE * 1j),
        p + MAX_RECEPTION * u * (1 + ANGLE * 1j),
    ]
    # Circumscribe the field, rather than approximating it from inside.
    for i in range(32):
        poly = clip(poly, 0j, rect(1, i * tau / 32), ARENA_RADIUS + 1e-6)
    return poly


def likely_distance(p, u, absent, question):
    """Conditional mean for routing. This is not a coverage or stopping test."""
    mass = first_moment = 0.0
    for k in range(50):
        d = 15 + 30 * k
        z = p + d * u
        if abs(z) > ARENA_RADIUS:
            continue
        lower = max(d, MIN_RECEPTION)
        upper = MAX_RECEPTION
        events = []
        for h in absent:
            distance = abs(z - h)
            if distance < upper:
                upper = distance
            if question == 4 and distance < MAX_RECEPTION:
                events.append((distance, phase((z - h) / u)))
        # With uniform reception radius, absences truncate the range directly.
        width = max(0.0, upper - lower)
        if question == 4:
            # Integrate the remaining half-circle of orientations separately
            # between every pair of radius breakpoints.
            left, right = -pi / 2, pi / 2
            for dist, angle in sorted(events):
                if dist > lower:
                    width += (dist - lower) * (right - left) / tau
                    lower = dist
                if angle > 0:
                    right = min(right, angle - pi / 2)
                else:
                    left = max(left, angle + pi / 2)
                if right <= left:
                    break
            else:
                width += (MAX_RECEPTION - lower) * (right - left) / tau
        mass += d * width
        first_moment += d * d * width
    return first_moment / mass if mass else None


class Contact:
    """One channel's certified polygon and tentative visit position."""

    def __init__(self, channel, p, u, absent, question):
        self.channel = channel
        self.origin = p
        self.axis = u
        self.poly = starting_region(p, u)
        self.seen = {p}
        self.measurements = 1
        self.center()
        self.absent = list(absent)
        self.question = question
        self.positive = [p]
        self.revise()

    def exclude_omni(self, absent):
        """Only omni misses exclude the source's entire minimum-range disk."""
        for h in absent:
            for p in self.positive:
                # The source is closer to every positive station than to h.
                clipped = clip(self.poly, (h + p) / 2, h - p, 1e-5)
                if clipped:
                    self.poly = clipped
            # An axial interval can be removed if even its greatest possible
            # transverse offset stays inside the disk. Never cut a hole through
            # the middle of a polygon: trim one end or keep the whole set.
            local = (h - self.origin) / self.axis
            vertices = [(z - self.origin) / self.axis for z in self.poly]
            side = max(abs(v.imag - local.imag) for v in vertices) + 1e-5
            if side >= MIN_RECEPTION:
                continue
            gap = sqrt(MIN_RECEPTION**2 - side**2)
            lo, hi = local.real - gap, local.real + gap
            if min(v.real for v in vertices) > lo:
                clipped = clip(self.poly, self.origin, -self.axis, -hi + 1e-6)
            elif max(v.real for v in vertices) < hi:
                clipped = clip(self.poly, self.origin, self.axis, lo + 1e-6)
            else:
                continue
            if clipped:
                self.poly = clipped

    def heading_window(self, at):
        """Plausible heading interval for route estimates at one candidate point."""
        u = self.origin - at
        if abs(u) < 1:
            return None
        radius = max(MIN_RECEPTION, *(abs(s - at) for s in self.positive))
        inside = [s for s in self.absent if abs(s - at) < radius - 5]
        if not inside:
            return None  # an omnidirectional source is still plausible
        lo, hi = -pi / 2, pi / 2
        for s in self.positive:
            angle = phase((s - at) / u)
            lo, hi = max(lo, angle - pi / 2), min(hi, angle + pi / 2)
        for s in inside:
            angle = phase((s - at) / u)
            if angle >= 0:
                hi = min(hi, angle - pi / 2)
            else:
                lo = max(lo, angle + pi / 2)
        if hi <= lo:
            return None  # the estimate, not the observations, may be wrong
        return u, lo, hi

    @staticmethod
    def overlap(at, site, window):
        if window is None or abs(site - at) < 1:
            return 1.0
        u, lo, hi = window
        angle = phase((site - at) / u)
        overlap = min(hi, angle + pi / 2) - max(lo, angle - pi / 2)
        return max(0.0, overlap) / (hi - lo)

    def visibility(self, site):
        """Schedule side views only. Never discard a region with this estimate."""
        return self.overlap(self.aim, site, self.heading_window(self.aim))

    def possible_heading(self, part):
        """Conservative heading test on a whole convex slice, not its center.

        A miss only constrains orientation if its station must be in range
        throughout the slice. The first positive defines the angular frame.
        Each later observation can only remove headings that fail everywhere.
        """
        required = []
        for h in self.absent:
            inside = all(abs(z - h) < MIN_RECEPTION - 1e-5 for z in part)
            if not inside:
                # Squared-distance differences are affine: testing the
                # vertices suffices for the entire slice.
                inside = any(all(abs(z - h) < abs(z - p) - 1e-5 for z in part)
                             for p in self.positive)
            if inside:
                required.append(h)
        if not required:
            return True  # an omni source may simply be out of range

        # Relative to the negative bearing axis, positive readings constrain
        # (z - station) / axis. Reverse that vector for an in-range miss.
        intervals = [(-pi / 2 - 0.018, pi / 2 + 0.018)]
        readings = [(s, 1) for s in self.positive[1:]] + [(s, -1) for s in required]
        for s, sign in readings:
            vectors = [sign * (z - s) / self.axis for z in part]
            ref = sum(vectors) / len(vectors)
            if abs(ref) < 1e-7 or min(abs(v) for v in vectors) < 1e-7:
                continue
            angles = [phase(v / ref) for v in vectors]
            lo, hi = min(angles), max(angles)
            if hi - lo >= pi - 1e-9:
                continue  # no safe single cone; keep the larger set
            a = phase(ref) + lo - pi / 2 - 1e-8
            b = phase(ref) + hi + pi / 2 + 1e-8
            intervals = [
                (max(x, a + d), min(y, b + d))
                for x, y in intervals for d in (-tau, 0, tau)
                if x <= b + d and a + d <= y
            ]
            if not intervals:
                return False
        return True

    def trim_directional(self):
        """Only cut an end slice when every possible heading is excluded."""
        # A single positive and a single miss always leave at least one
        # common heading in these closed, outward-rounded semicircles.
        if self.question != 4 or not self.absent or len(self.absent) + self.measurements < 3:
            return
        for u in (self.axis, -self.axis):
            limits = [dot(z - self.origin, u) for z in self.poly]
            lo, hi = min(limits), max(limits)
            # Every tested prefix contains this extremal vertex. If one
            # heading survives there, no prefix can fail the envelope test.
            if hi - lo < 28 or self.possible_heading([self.poly[limits.index(lo)]]):
                continue
            step = (hi - lo) / 2
            for _ in range(8):
                trial = lo + step
                part = clip(self.poly, self.origin, u, trial + 1e-6)
                if part and not self.possible_heading(part):
                    lo = trial
                step *= 0.5
            if lo > min(limits):
                clipped = clip(self.poly, self.origin, -u, -lo + 1e-5)
                if clipped:
                    self.poly = clipped

    def revise(self):
        p, u, question, absent = self.origin, self.axis, self.question, self.absent
        if question == 3:
            self.exclude_omni(absent)
            self.center()
            if self.error < 72:
                return
        else:
            self.trim_directional()
            self.center()
        d = likely_distance(p, u, absent, question)
        if d is not None:
            if question == 4:
                values = [dot(z - p, u) for z in self.poly]
                d = max(min(d, max(values)), min(values))
            self.aim = p + d * u
            self.error = max(abs(z - self.aim) for z in self.poly)

    def update(self, p, angle):
        poly = rays(self.poly, p, rect(1, radians(angle)))
        if poly:
            self.poly = poly
            self.positive.append(p)
            if self.question == 3:
                self.exclude_omni(self.absent)
            self.measurements += 1
            self.trim_directional()
            self.center()

    def location_mass(self, x, extra=None):
        """Relative likelihood at a point in the bearing polygon, for routing only.

        Marginalize the unknown radius over [1000, 1500]. For Q4 the two
        beacon types have equal prior probability. The common normalization
        factor cancels between points, so add their unnormalized masses.
        """
        if abs(x) > ARENA_RADIUS:
            return 0.0
        positive = self.positive if extra is None else [*self.positive, extra]
        low = max(MIN_RECEPTION, max(abs(p - x) for p in positive))
        if low >= MAX_RECEPTION:
            return 0.0
        upper = MAX_RECEPTION
        misses = []
        for h in self.absent:
            d = abs(h - x)
            if d < MAX_RECEPTION:
                upper = min(upper, d)
                misses.append((d, h))
        mass = max(0.0, upper - low)
        if self.question == 3:
            return mass

        # Relative to the initial positive, the allowed heading is initially
        # one semicircle. Each additional positive intersects it. A negative
        # only matters once its station falls *inside* the unknown range.
        axis = self.origin - x
        if abs(axis) < 1e-8:
            return mass
        left, right = -pi / 2, pi / 2
        for p in positive[1:]:
            theta = phase((p - x) / axis)
            left = max(left, theta - pi / 2)
            right = min(right, theta + pi / 2)
        if left >= right:
            return mass
        for d, h in sorted(misses, key=lambda item: item[0]):
            if d > low:
                mass += (d - low) * (right - left) / tau
                low = d
            theta = phase((h - x) / axis)
            if theta > 0:
                right = min(right, theta - pi / 2)
            else:
                left = max(left, theta + pi / 2)
            if left >= right:
                return mass
        return mass + (MAX_RECEPTION - low) * (right - left) / tau

    def side_probability(self, site):
        """First-bearing forecast only; a low estimate never excludes a site."""
        depths = [dot(z - self.origin, self.axis) for z in self.poly]
        lo, hi = min(depths), max(depths)
        total = hit = 0.
        for i in range(7):
            depth = lo + (hi - lo) * (i + .5) / 7
            if depth <= 0:
                continue
            z = self.origin + depth * self.axis
            total += depth * self.location_mass(z)
            hit += depth * self.location_mass(z, site)
        return hit / total if total > 1e-8 else 1.

    def center(self):
        """Use triangle quadrature to steer to the likely part of a broad fix.

        Never shrink the certificate on a low or zero mass estimate. The
        identification and fallback routines still cover the full polygon.
        """
        a = sum(self.poly) / len(self.poly)
        self.aim = a
        self.error = max(abs(z - a) for z in self.poly)
        if self.measurements < 2 or self.error < 35:
            return
        total = 0.0
        moment = 0j
        for i, b in enumerate(self.poly):
            c = self.poly[i - 1]
            twice_area = abs(((b - a).conjugate() * (c - a)).imag)
            centroid = (a + b + c) / 3
            mass = twice_area * self.location_mass(centroid)
            moment += mass * centroid
            total += mass
        if total > 1e-7:
            self.aim = moment / total
            self.error = max(abs(z - self.aim) for z in self.poly)


def early_identification(at, goal, poly):
    """First point on the approach leg that can identify the whole polygon.

    For each vertex v, intersect the segment with the 20 m disk centered
    at v. A common point covers the whole polygon by convexity. Even if
    the previous aim would have succeeded, stopping earlier on that same
    segment cannot lengthen the trip to the actual food position.
    """
    distance = abs(at - goal)
    if distance < 1e-7:
        return goal
    u = (at - goal) / distance
    lo, hi = 0.0, distance
    radius2 = (IDENTIFY_RADIUS - 1e-5)**2
    for z in poly:
        v = (z - goal) / u
        if v.imag**2 > radius2:
            return goal
        side = sqrt(radius2 - v.imag**2)
        lo = max(lo, v.real - side)
        hi = min(hi, v.real + side)
        if lo > hi:
            return goal
    return at if hi == distance else goal + u * hi


def strip_centers(points, limit, *, full_stride=False):
    """Hit every admissible center interval on the local real axis.

    At fixed x it suffices to cover the greatest |y|. On a polygon edge the
    upper interval endpoint is concave, so minima occur at vertices or at
    right-hand intersections with the preceding identification circle.
    """
    rr = (IDENTIFY_RADIUS - 1e-5)**2
    bounds = []
    for p in points:
        dx = sqrt(rr - p.imag**2)
        bounds.append((p.real - dx, p.real + dx))
    end = max(left for left, right in bounds)
    head = min(right for left, right in bounds)
    centers = []
    while head < end - 1e-8:
        if len(centers) + 1 >= limit:
            return []
        centers.append(head)
        next_head = min(right for left, right in bounds if left > head)
        for i, q in enumerate(points):
            if max(bounds[i-1][0], bounds[i][0]) <= head + 1e-8:
                continue
            a = points[i-1]
            edge = q - a
            length = abs(edge)
            if length < 1e-10:
                continue
            u = edge / length
            h = (head - a) / u
            if h.imag**2 > rr:
                continue
            side = sqrt(rr - h.imag**2)
            for t in (h.real - side, h.real + side):
                if 0 <= t <= length:
                    x = (a + u * t).real
                    if x > head:
                        next_head = min(next_head, 2 * x - head)
        head = next_head
    centers.append(head if full_stride else (end if centers else (end + head) / 2))
    return centers


def row_covered(poly, sites):
    """Check the whole polygon, even with a first site off the row axis.

    Clip a copy to each site's closed nearest-site cell. The maximum distance
    to that site on the resulting polygon is attained at a vertex. Expand the
    cells and shrink the identification radius slightly for roundoff.
    """
    if not sites:
        return False
    for p in sites:
        part = poly
        for q in sites:
            if p != q:
                part = clip(part, (p + q) / 2, q - p, 1e-6)
        if any(abs(z - p) > IDENTIFY_RADIUS - 1e-6 for z in part):
            return False
    return True


def row_link(poly, a, b):
    """Prune a gap between successive centers; row_covered is the final test."""
    if b.real < a.real or abs(b - a) >= 2 * IDENTIFY_RADIUS:
        return False
    normal, mid = b - a, (a + b) / 2
    last = poly[-1]
    prev = dot(last - mid, normal)
    for p in poly:
        if a.real <= p.real <= b.real and min(abs(p-a), abs(p-b)) >= IDENTIFY_RADIUS:
            return False
        value = dot(p - mid, normal)
        if (value > 0) != (prev > 0):
            z = p + (last - p) * (value / (value - prev))
            if a.real <= z.real <= b.real and abs(z - a) >= IDENTIFY_RADIUS:
                return False
        last, prev = p, value
    return True


def strip_bands(poly, count):
    """Horizontal cross sections of the convex region, for pricing only."""
    low, high = min(z.imag for z in poly), max(z.imag for z in poly)
    if high - low < 1e-5:
        return []
    bands = []
    for i in range(count):
        y = low + (high - low) * (i + 0.5) / count
        xs = []
        for j, p in enumerate(poly):
            q = poly[j - 1]
            if min(p.imag, q.imag) <= y < max(p.imag, q.imag):
                xs.append(p.real + (q.real - p.real) * ((y - p.imag) / (q.imag - p.imag)))
        if len(xs) >= 2:
            bands.append((min(xs), max(xs), y))
    return bands


def distance_integral(x, y):
    """Integral of hypot(x, y) with respect to x, for y >= 0."""
    if y < 1e-7:
        return 0.5 * x * abs(x)
    return 0.5 * (x * sqrt(x*x + y*y) + y*y * asinh(x/y))


def advance_identification(at, aim, stop, poly):
    """Offer a single early look, never removing the planned stop on a miss.

    The cheap extra identification competes with a possible return
    trip. Price its hit disk on cross sections along the longest axis of
    the feasible polygon. Section weights estimate travel only, not cover.
    """
    distance = abs(at - aim)
    base = abs(stop - aim)
    default = stop
    if distance > 8. and base < 8.:
        default = aim + (at - aim) * (8 / distance)
    if distance < 2. or base >= min(distance - 1.e-6, 17.):
        return stop
    axis = max((x - y for x in poly for y in poly), key=abs)
    if abs(axis) < 1.e-6:
        return default
    axis /= abs(axis)
    bands = strip_bands([(x - aim) / axis for x in poly], 5)
    total = sum(hi - lo for lo, hi, _ in bands)
    if total < 1.e-5:
        return default
    approach = (at - aim) / (axis * distance)
    end = base * approach
    best = 0.
    target = stop
    for t in range(2, 19, 2):
        if t <= base or t > distance:
            continue
        for side in (0., 2., -2.):
            p = complex(t, side) * approach
            # Initially count every early test as a miss (3 s = 15 m).
            via = abs(p - end) + 15.
            saving = (distance - base - abs(distance*approach - p) - via) * total
            for lo, hi, y in bands:
                dy = abs(y - p.imag)
                if dy >= IDENTIFY_RADIUS:
                    continue
                dx = sqrt(IDENTIFY_RADIUS**2 - dy**2)
                a = max(lo, p.real - dx)
                b = min(hi, p.real + dx)
                if a >= b:
                    continue
                # On this chord the early look succeeds. Replace the
                # return leg and the old approach by direct collection.
                ey = abs(y - end.imag)
                saving += (b - a) * via
                saving += distance_integral(b-end.real, ey) - distance_integral(a-end.real, ey)
                saving -= distance_integral(b-p.real, dy) - distance_integral(a-p.real, dy)
            if saving > best:
                best = saving
                target = aim + axis*p
    return target


def price_row_order(poly, sites, at, aim):
    """Plan early identifications without losing the original cover.

    Every possible success stops the search for this contact. A sequence
    of misses leaves exactly the area outside all disks in its mask, so
    the order of those misses is irrelevant after reaching the same site.
    """
    if not 2 <= len(sites) <= 5:
        return sites
    points = list(sites)
    toward = (at - aim) / max(1., abs(at - aim))
    for along, side in ((0., 6.), (-11., 4.), (11., 2.)):
        p = aim + along + side*toward
        if all(abs(p-q) > 2. for q in points):
            points.append(p)
    n = len(points)

    # Partition each section at every disk boundary. Each subinterval has
    # one hit mask. Integrate its mass and the distance from each hit site.
    bins = {}
    for lo, hi, y in strip_bands(poly, 5):
        cuts = [lo, hi]
        for p in points:
            dy = abs(y - p.imag)
            if dy < IDENTIFY_RADIUS:
                dx = sqrt(IDENTIFY_RADIUS**2 - dy**2)
                cuts.extend(x for x in (p.real - dx, p.real + dx) if lo < x < hi)
        cuts.sort()
        for a, b in zip(cuts, cuts[1:]):
            if b - a < 1.e-7:
                continue
            mid = complex((a+b)*.5, y)
            ids = [j for j, p in enumerate(points) if abs(p-mid) <= IDENTIFY_RADIUS]
            if not ids:
                return sites
            mask = sum(1 << j for j in ids)
            if mask not in bins:
                bins[mask] = [0.] * (n+1)
            bucket = bins[mask]
            bucket[n] += b-a
            for j in ids:
                p = points[j]
                dy = abs(y - p.imag)
                bucket[j] += (distance_integral(b-p.real, dy)
                              - distance_integral(a-p.real, dy))
    if not bins:
        return sites

    # State = attempted subset and last position. Charge the walk and
    # identification to all surviving points, then collection only to the
    # hits. Site n is the approach position. There are at most eight disks.
    cost = [[abs(x-y) + 15. for x in points] for y in points + [at]]
    paths = {0: {n: (0., ())}}
    best, chosen = float("inf"), None
    for used in range(1 << n):
        if used not in paths:
            continue
        remaining = 0.
        pickup = [0.] * n
        for mask, bucket in bins.items():
            if mask & used:
                continue
            remaining += bucket[n]
            for j in range(n):
                pickup[j] += bucket[j]
        for last, (value, path) in paths[used].items():
            if value >= best:
                continue
            if remaining < 1.e-9:
                best, chosen = value, path
                continue
            for j, leg in enumerate(pickup):
                if leg <= 0.:
                    continue
                trial = value + remaining * cost[last][j] + leg
                if trial >= best:
                    continue
                nxt = paths.setdefault(used | (1 << j), {})
                if j not in nxt or trial < nxt[j][0]:
                    nxt[j] = trial, path + (j,)

    if not chosen:
        return sites
    # The bands were for pricing only. A miss on every priced point
    # must still be followed by every untried site in the certified row.
    return [points[j] for j in chosen] + [p for j, p in enumerate(sites) if j not in chosen]


def refine_look(poly, sites, at, density):
    """Choose where to make an early close-range test on a short approach."""
    if not 2 <= len(sites) <= 7:
        return sites
    radius2 = IDENTIFY_RADIUS**2
    # Keep the current order as a fall-back. Bins record which pickup
    # in that order would be the first to hit each still possible point.
    live = strip_bands(poly, 7)
    path = list(sites)
    for index in range(min(len(sites) - 1, 2)):
        first = path[index]
        fallback = path[index + 1:] + [first]
        start = fallback[0]
        extra = weight = 0.
        parts = live
        previous = start
        bins = []
        for p in fallback:
            extra += abs(p - previous) + 15.
            previous = p
            unmet = []
            for lo, hi, y in parts:
                h = abs(y - p.imag)
                side = radius2 - h*h
                if side <= 0.:
                    unmet.append((lo, hi, y))
                    continue
                dx = sqrt(side)
                a, b = max(p.real - dx, lo), min(p.real + dx, hi)
                if a >= b:
                    unmet.append((lo, hi, y))
                    continue
                if lo < a:
                    unmet.append((lo, a, y))
                if hi > b:
                    unmet.append((b, hi, y))
                w = density(complex(.5 * (a+b), y))
                if w > 0.:
                    weight += (b-a) * w
                    bins.append((a,b,y,p.real,h,extra,w,
                                 distance_integral(a-p.real,h),distance_integral(b-p.real,h)))
            parts = unmet
            if not parts:
                break
        if parts or weight < 1e-7:
            break

        def cost(point):
            # Each chord intercepted here avoids its entire detour in the
            # fallback. Only its two endpoints can change from one proposal.
            via = abs(start - point)
            value = (abs(point - at) + via) * weight
            x, py = point.real, point.imag
            for lo, hi, y, old, h, extra, w, base_lo, base_hi in bins:
                dy = abs(y - py)
                side = radius2 - dy*dy
                if side <= 0.:
                    continue
                dx = sqrt(side)
                a, b = x-dx, x+dx
                if a >= hi or b <= lo:
                    continue
                if a <= lo:
                    a = lo
                else:
                    base_lo = distance_integral(a-old,h)
                if b >= hi:
                    b = hi
                else:
                    base_hi = distance_integral(b-old,h)
                value -= w * ((b-a)*(via + extra) + base_hi - base_lo
                              + distance_integral(a-x,dy) - distance_integral(b-x,dy))
            return value

        chosen, best = first, cost(first)
        for step in (5.0, 2.0, 1.0):
            center = chosen
            for d in (step, -step):
                z = center + d
                val = cost(z)
                if val < best:
                    chosen, best = z, val
            center = chosen
            for d in (step*1j, -step*1j):
                z = center + d
                val = cost(z)
                if val < best:
                    chosen, best = z, val
        if chosen != first:
            path[index] = chosen
            path.append(first)
        if index + 1 < min(len(sites) - 1, 2):
            remain = []
            for lo, hi, y in live:
                side = radius2 - (y-chosen.imag)**2
                if side <= 0.:
                    remain.append((lo,hi,y))
                    continue
                dx = sqrt(side)
                a, b = chosen.real-dx, chosen.real+dx
                if a >= hi or b <= lo:
                    remain.append((lo,hi,y))
                else:
                    if lo < a:
                        remain.append((lo,a,y))
                    if b < hi:
                        remain.append((b,hi,y))
            if not remain:
                break
            live = remain
        at = chosen
    return path


def branch_strip(poly, centers, at, aim):
    """Compare the two tails after a central first identification.

    Any tested order retains all original sites. A first try near the aim
    can split the unknown part of a strip in two. Price only still-unseen
    intervals on each band, including the walk from first hit to food.
    Band approximations affect the order, never the coverage guarantee.
    """
    bands = strip_bands(poly, 3)
    if not bands:
        return centers
    rows = [centers]

    def add(start):
        left = [p for p in centers if p.real < start.real and abs(p-start) > 1]
        right = [p for p in centers if p.real >= start.real and abs(p-start) > 1]
        # Defer near-duplicates rather than dropping any original disk.
        tail = [p for p in centers if p != start and abs(p-start) <= 1]
        rows.append([start, *reversed(left), *right, *tail])
        if left and right:
            rows.append([start, *right, *reversed(left), *tail])

    for p in centers[1:]:
        add(p)
    direction = (at - aim) / max(1., abs(at - aim))
    for dx in (-9., 0., 9.):
        for off in (2., 8.):
            add(aim + dx + direction * off)

    best = float("inf")
    chosen = centers
    for row in rows:
        previous = at
        cost = distance = 0.
        remaining = bands
        for p in row:
            unseen = []
            distance += abs(p - previous) + 15  # three seconds per try
            previous = p
            for lo, hi, y in remaining:
                d = abs(y - p.imag)
                h = sqrt(max(0., IDENTIFY_RADIUS**2 - d*d))
                a, b = max(lo, p.real - h), min(hi, p.real + h)
                if a >= b:
                    unseen.append((lo, hi, y))
                    continue
                cost += (distance * (b-a) + distance_integral(b-p.real, d)
                         - distance_integral(a-p.real, d))
                if lo < a:
                    unseen.append((lo, a, y))
                if hi > b:
                    unseen.append((b, hi, y))
            remaining = unseen
            if not remaining or cost >= best:
                break
        if not remaining and cost < best:
            best, chosen = cost, row
    return chosen


def plan_strip(poly, centers, at, length):
    """Price earlier identification stops without weakening the row cover.

    A left-to-right greedy row minimizes the number of disks, but can pass
    a likely food and then have to turn back. Use the reverse greedy bound
    to generate alternatives, including a short first step off the axis.
    Dynamic programming compares travel, failed identification and the
    final leg to the actual point. All distances here are in metres.
    """
    if len(centers) < 2:
        return centers
    reverse = strip_centers([length - z for z in poly], len(centers), full_stride=True)
    left = [length - t for t in reversed(reverse)]
    if len(left) != len(centers) or abs(left[0] - centers[0]) < 0.5:
        return centers

    # Uniform area is a scheduling approximation. Within each horizontal
    # slice integrate the cost exactly, including the final walk after a hit.
    low, high = min(z.imag for z in poly), max(z.imag for z in poly)
    bands = strip_bands(poly, 5)
    if not bands:
        return centers

    # Each state stores total cost weighted by area, chosen sites, and
    # the still-unidentified mass and first uncovered x of each slice.
    mass = sum(hi - lo for lo, hi, y in bands)
    previous = [(0., [at], mass, [lo for lo, hi, y in bands])]
    for i, (a, b) in enumerate(zip(left, centers)):
        xs = [b]
        if i + 1 < len(centers) and b - a >= 0.5:
            xs.extend(b + (a - b) * j / 4 for j in range(1, 5))
        offsets = [0.]
        if i == 0:
            side = 1 if at.imag > 0 else -1
            offsets.extend([4 * side, 8 * side])
        choices = [complex(x, y) for y in offsets for x in xs
                   if max(high - y, y - low) < IDENTIFY_RADIUS - 0.01]
        level = []
        for t in choices:
            if not i and any(z.real <= t.real and abs(z-t) >= IDENTIFY_RADIUS for z in poly):
                continue
            cuts = [max(lo, min(hi, t.real + sqrt(IDENTIFY_RADIUS**2 - (y-t.imag)**2)))
                    for lo, hi, y in bands]
            tail = sum(hi - r for (lo, hi, y), r in zip(bands, cuts))
            best = float("inf")
            chosen = None
            for value, path, remaining, heads in previous:
                if i and not row_link(poly, path[-1], t):
                    continue
                # A 3-second identification costs the same as a 15 m walk.
                cost = value + (abs(path[-1] - t) + 15) * remaining
                if cost >= best:
                    continue
                for (lo, hi, y), l, r in zip(bands, heads, cuts):
                    if l > r + 1e-6:
                        break
                    if r > l:
                        d = abs(y - t.imag)
                        cost += distance_integral(r - t.real, d) - distance_integral(l - t.real, d)
                else:
                    if cost < best:
                        best, chosen = cost, path + [t]
            if chosen:
                level.append((best, chosen, tail, cuts))
        if not level:
            return centers
        previous = level
    candidate = min(previous, key=lambda state: state[0])[1][1:]
    return candidate if row_covered(poly, candidate) else centers


@lru_cache(maxsize=256)
def span(p, radius=RANGE):
    """Half-angle over which a station sees *both* annulus endpoints."""
    r = abs(p)
    if r == 0:
        return 0
    c = max((r*r + s*s - radius*radius) / (2*r*s)
            for s in (MIN_RECEPTION, ARENA_RADIUS))
    return acos(min(1, max(-1, c)))


def covers_ring(ring):
    """Check the complete angular union, including the wraparound gap."""
    stations = sorted((phase(p), span(p, MIN_RECEPTION - 0.001)) for p in ring)
    if not stations:
        return False
    stations.append((stations[0][0] + tau, stations[0][1]))
    return all(b - a <= left + right
               for (a, left), (b, right) in zip(stations, stations[1:]))


@lru_cache(maxsize=128)
def best_stop(lo, hi, a, b, p):
    """Shorten the route inside a four-disk feasible lens."""
    corners = tuple(rect(r, t) for t in (lo, hi)
                    for r in (MIN_RECEPTION, ARENA_RADIUS))
    end = a if b is None else b
    delta = end - a
    length = abs(delta)
    if length > 1e-6:
        u = delta / length
        left, right = 0.0, length
        for c in corners:
            z = (c - a) / u
            if abs(z.imag) > RANGE:
                break
            side = sqrt(max(0, RANGE**2 - z.imag**2))
            left, right = max(left, z.real - side), min(right, z.real + side)
            if left > right:
                break
        else:
            # The existing straight leg meets the lens at zero extra cost.
            return a + u * (left + right) * 0.5

    candidates = [a, end]
    for i, c in enumerate(corners):
        for other in corners[:i]:
            z = other - c
            if 0 < abs(z) < 2 * RANGE:
                h = sqrt(max(0, RANGE**2 / abs(z)**2 - 0.25))
                candidates.extend((c + z*(0.5 + 1j*h), c + z*(0.5 - 1j*h)))
        for x in (a, end, (a + end) * 0.5):
            if abs(c - x) > RANGE:
                candidates.append(c + (x - c) * (RANGE / abs(x - c)))

    def cost(z):
        return abs(z - a) + (abs(z - b) if b is not None else 0.0)

    feasible = [z for z in candidates if all(abs(z - c) <= RANGE + 1e-6 for c in corners)]
    return min([p] + feasible, key=cost)


@lru_cache(maxsize=512)
def dimensions(start, half, direct):
    # Feasible radial segment on a sector's bisector.
    x = ARENA_RADIUS * cos(half)
    y = sqrt(max(0, RANGE**2 - (ARENA_RADIUS * sin(half))**2))
    w = MIN_RECEPTION
    upper = w * cos(half) + sqrt(max(0, RANGE**2 - (w * sin(half))**2))
    return rect(1, start + direct * half), x - y, min(x + y, upper)


def pair_relax(ring, direct, first, nodes, ids):
    """Move a shared sector boundary as well as its two future stations."""
    limit = 2 * acos(sqrt(1 - (RANGE / ARENA_RADIUS)**2)) - 1e-7

    def optimum(segment, a, b):
        # Unfold a same-side detour by reflecting one endpoint across the
        # bisector; then clamp the intersection to the feasible segment.
        u, lo, hi = segment
        a /= u
        if b is None:
            t = a.real
        else:
            b /= u
            t = ((abs(b.imag) * a.real + abs(a.imag) * b.real)
                 / (abs(a.imag) + abs(b.imag) + 1e-12))
        return u * max(lo, min(hi, t))

    pairs = range(len(ids) - 1)
    for seq in (reversed(pairs), pairs):
        for j in seq:
            t, k = ids[j], ids[j + 1]
            i = j + first
            a, b = ring[i - 1], ring[(i + 2) % len(ring)]
            lo = phase(a) + direct * span(a)
            hi = phase(b) - direct * span(b)
            width = (direct * (hi - lo)) % tau
            if not 0.50 <= width <= 2 * limit:
                continue
            before = nodes[t - 1]
            after = nodes[k + 1] if k + 1 < len(nodes) else None
            adjacent = t + 1 == k

            def cost(x, y):
                middle = abs(x - y) if adjacent else abs(x - nodes[t + 1]) + abs(y - nodes[k - 1])
                return abs(before - x) + middle + (abs(y - after) if after is not None else 0)

            best = cost(nodes[t], nodes[k])
            start, end = max(width - limit, 0.25), min(width - 0.25, limit)
            for step in range(7):
                angle = start + (end - start) * step / 6
                d = dimensions(lo, angle * 0.5, direct)
                e = dimensions(lo + direct * angle, (width - angle) * 0.5, direct)
                x = optimum(d, before, nodes[t + 1])
                y = optimum(e, x if adjacent else nodes[k - 1], after)
                if adjacent:
                    x = optimum(d, before, y)
                trial = cost(x, y)
                if trial < best:
                    nodes[t] = ring[i] = x
                    nodes[k] = ring[i + 1] = y
                    best = trial


def flex(stations, scans, tour, at):
    """Relax future Q3 stations only. The origin and all past reads are fixed."""
    ring = scans[1:] + stations
    direct = 1 if phase(ring[1] / ring[0]) > 0 else -1
    first = len(scans) - 1
    nodes = [at] + [x.aim if isinstance(x, Contact) else x for x in tour]
    ids = [i + 1 for i, x in enumerate(tour) if not isinstance(x, Contact)]
    order = range(len(ids))
    for indices in (order, reversed(order), order):
        for j in indices:
            t, i = ids[j], j + first
            a, b = ring[i - 1], ring[(i + 1) % len(ring)]
            lo = phase(a) + direct * span(a)
            hi = phase(b) - direct * span(b)
            hi = lo + (hi - lo + pi) % tau - pi
            if direct * (hi - lo) < 0:
                continue
            dest = nodes[t + 1] if t + 1 < len(nodes) else None
            ring[i] = nodes[t] = best_stop(lo, hi, nodes[t - 1], dest, ring[i])
    pair_relax(ring, direct, first, nodes, ids)
    if covers_ring(ring):
        stations[:] = ring[first:]


@lru_cache(None)
def annulus_samples():
    """Equal-area cells outside the first omni scan; pricing only."""
    inner, outer = MIN_RECEPTION**2, ARENA_RADIUS**2
    return tuple(
        rect(sqrt(inner + (i + 0.5) / 3 * (outer - inner)),
             tau * (j + i * 0.381966) / 24)
        for i in range(3) for j in range(24)
    )


def pending_sectors(found, miss, sectors):
    """Estimate occupied sectors, allowing new targets to share one detour.

    Under uniform total count and unique random channels, the relative
    probability of n after k discoveries is C(n,k) * miss**(n-k).
    Cancel the common smallest power to avoid underflow near completion.
    """
    lower = max(10, found)
    weights = [(n - found, comb(n, found) * miss**(n - lower))
               for n in range(lower, MAX_FLATBREADS + 1)]
    occupied = sum(w * sectors * (1 - (1 - 1/sectors)**left)
                   for left, w in weights)
    return occupied / sum(w for _, w in weights)


def final_options(first, scans, proposals):
    """Try the full radial interval for the final uncovered sector.

    Order the two neighboring stations in a frame centered on the current
    proposal. A candidate ray has to span both angular ends of the gap.
    The complete ring is checked separately before accepting each option.
    """
    if len(scans) < 3 or abs(first) < 1:
        return
    axis = first / abs(first)
    left, right = sorted((scans[1], scans[-1]), key=lambda p: phase(p / axis))
    low = phase(left / axis) + span(left)
    high = phase(right / axis) - span(right)
    if high <= low:
        return
    limit = acos(sqrt(1 - ((RANGE - .001) / ARENA_RADIUS)**2))
    width = (low + limit) - (high - limit)
    if not 0 < width < 1.4:
        return
    for k in range(5):
        theta = high - limit + width * k / 4
        half = max(theta - low, high - theta)
        _, near, far = dimensions(0., half, 1)
        ray = axis * rect(1, theta)
        for radius in (near, min(far, max(near, abs(first))), (near + far) * .5, far):
            site = radius * ray
            if any(abs(site - p) < 6. for p in proposals):
                continue
            if covers_ring(scans[1:] + [site]):
                proposals.append(site)


def forecast_stop(stations, scans, tour, at, found):
    """Choose a certified Q3 stop with the cost of future discoveries in mind.

    The fixed-contact path alone can pull a station too far inward. Test
    nearby alternatives against the exact ring certificate first, then
    integrate the cost of the first future sighting over the unknown range.
    No numerical prediction certifies an absence or suppresses a scan.
    """
    first = stations[0]
    axis = first / abs(first)
    proposals = [first]
    for increase in (0, 100, 200, 330):
        radius = max(880, min(1580, abs(first) + increase))
        for angle in (-0.065, 0., 0.065):
            site = axis * radius * rect(1, angle)
            if abs(site - first) > 1e-7 and covers_ring(scans[1:] + [site] + stations[1:]):
                proposals.append(site)
    if len(stations) == 1:
        final_options(first, scans, proposals)
    if len(proposals) == 1:
        return first

    # The previous relaxation moved some stations; use their current coordinates.
    future = iter(stations[1:])
    path = [x.aim if isinstance(x, Contact) else next(future) for x in tour[1:]]
    ids = [i for i, x in enumerate(tour[1:]) if not isinstance(x, Contact)]
    legs = [abs(a - b) for a, b in zip(path, path[1:])]
    samples = [axis * z for z in annulus_samples()]
    limits = [min(MAX_RECEPTION, min(abs(p - x) for p in scans)) for x in samples]
    mass = sum(max(0., upper - MIN_RECEPTION) for upper in limits)
    if not mass:
        return first
    annulus = 1 - MIN_RECEPTION**2 / ARENA_RADIUS**2
    miss = annulus * mass / ((MAX_RECEPTION - MIN_RECEPTION) * len(samples))
    scale = pending_sectors(found, miss, len(stations)) / mass
    costs = [abs(p - at) + (abs(p - path[0]) if path else 0.) for p in proposals]
    for x, upper in zip(samples, limits):
        if upper <= MIN_RECEPTION:
            continue
        dist = [abs(p - x) for p in path]
        # Cheapest insertion on a leg reachable after each future station.
        detour = dist[-1] if path else float("inf")
        suffix = [detour] * len(path)
        for i in reversed(range(len(legs))):
            detour = min(detour, dist[i] + dist[i+1] - legs[i])
            suffix[i] = detour

        # Each successive record-low distance exposes another interval of
        # reception radii. Six seconds for a switched read is 30 m of travel.
        bands = []
        ceiling = upper
        for count, i in enumerate(ids, 1):
            threshold = max(MIN_RECEPTION, dist[i])
            if threshold < ceiling:
                bands.append((threshold, suffix[i] + 30 * count))
                ceiling = threshold
                if ceiling <= MIN_RECEPTION:
                    break

        for j, p in enumerate(proposals):
            d = abs(p - x)
            now = min(detour, d + dist[0] - abs(p - path[0])) if path else d
            left = min(upper, max(MIN_RECEPTION, d))
            extra = (upper - left) * now
            for threshold, cost in bands:
                if threshold < left:
                    extra += (left - threshold) * cost
                    left = threshold
            costs[j] += scale * extra
    return proposals[costs.index(min(costs))]


def price_tail(at, stations, tour, samples, fixed_cost, expected, occupied):
    """Price travel, extra sweeps, and first sightings in the unseen annulus."""
    sites = iter(stations)
    points = [p.aim if isinstance(p, Contact) else next(sites) for p in tour]
    ids = [i for i, p in enumerate(tour) if not isinstance(p, Contact)]
    legs = [abs(a - b) for a, b in zip(points, points[1:])]
    cost = abs(points[0] - at) + sum(legs) + len(stations) * fixed_cost
    extra = delay = mass = 0.
    for x, upper in samples:
        mass += upper - MIN_RECEPTION
        dist = [abs(x - p) for p in points]
        suffix = [dist[-1]] * len(points)
        for i in reversed(range(len(legs))):
            suffix[i] = min(suffix[i+1], dist[i] + dist[i+1] - legs[i])
        for count, j in enumerate(ids):
            threshold = max(MIN_RECEPTION, dist[j])
            if threshold < upper:
                extra += (upper - threshold) * suffix[j]
                delay += (upper - threshold) * 30 * count
                upper = threshold
                if upper <= MIN_RECEPTION:
                    break
    if mass:
        cost += (extra * occupied + delay * expected) / mass
    return cost


def resize_ring(stations, scans, tour, at, found):
    """Trade an extra sweep against a shorter walk through known contacts.

    Only the uncovered sector can change. Align its bisectors, redistribute
    the visits, then relax the new sites. Both before and after relaxation
    an independent full-ring test guards the seam with the frozen prefix.
    """
    fixed = scans[1:]
    k = len(stations)
    if not fixed or not k:
        return tour
    if len(fixed) >= 6 and covers_ring(fixed):
        stations.clear()
        return []

    sense = 1 if phase(stations[0] / fixed[-1]) > 0 else -1
    start = phase(fixed[-1]) + sense * span(fixed[-1])
    width = ((phase(fixed[0]) - start) * sense - span(fixed[0])) % tau
    limit = 2 * acos(sqrt(1 - (RANGE / ARENA_RADIUS)**2)) - 1e-5
    options = [m for m in (k - 1, k + 1)
               if 1 <= m <= 7 - len(fixed) and width < m * limit]
    if not options:
        return tour

    axis = stations[0] / abs(stations[0])
    samples = []
    for p in annulus_samples():
        x = p * axis
        upper = min(MAX_RECEPTION, min(abs(x - s) for s in scans))
        if upper > MIN_RECEPTION:
            samples.append((x, upper))
    mass = sum(u - MIN_RECEPTION for _, u in samples)
    fraction = 1 - MIN_RECEPTION**2 / ARENA_RADIUS**2
    miss = fraction * mass / (len(annulus_samples()) * (MAX_RECEPTION - MIN_RECEPTION))

    # Estimate extra passes on empty channels in scored games. Unseen
    # contacts still need a visit even when the sixteenth signal appears.
    lower = max(10, found)
    weights = [(n - found, comb(n, found) * miss**(n - lower))
               for n in range(lower, MAX_FLATBREADS)]
    if not weights:
        return tour
    expected = sum(n * w for n, w in weights) / sum(w for _, w in weights)
    occupied = pending_sectors(found, miss, k)
    fixed_cost = 30 * (len(CHANNELS) - found - expected - .5)
    args = samples, fixed_cost, expected, occupied
    best = price_tail(at, stations, tour, *args)
    targets = [t for t in tour if isinstance(t, Contact)]
    for m in options:
        half = width / (2 * m)
        unit, lo, hi = dimensions(start, half, sense)
        if lo >= hi:
            continue
        radius = min(hi, max(lo, 1150.))
        locs = [unit * rect(radius, sense * i * 2 * half) for i in range(m)]
        if not covers_ring(fixed + locs):
            continue
        path = [locs[0]] + interleave(locs[0], locs[1:], targets, limit=5)
        flex(locs, scans, path, at)
        if not covers_ring(fixed + locs):
            continue
        cost = price_tail(at, locs, path, *args)
        if cost + 20 < best:
            best = cost
            stations[:] = locs
            tour = path
    return tour


def pattern(question):
    if question == 3:
        return [rect(1230, i * tau / 6) for i in range(6)]
    if question == 4:
        # The origin plus these two rings is certified for every direction.
        # The first five stations can also use the certified shifts below.
        return [
            complex(-247.8942, 909.524), complex(631.4188, 770.115),
            complex(976.6564, -90.2481), complex(508.571, -847.4302),
            complex(-417.813, -879.7042), complex(-823.3153, -373.2566),
            complex(-1024.7432, 423.4008), complex(-1769.6476, 614.0614),
            complex(-1822.5543, -362.7139), complex(-1440.8385, -1158.9184),
            complex(-738.7327, -1707.3383), complex(79.2233, -1833.9621),
            complex(912.6001, -1630.1059), complex(1565.3062, -983.3056),
            complex(1856.326, -138.7497), complex(1699.628, 709.6538),
            complex(1178.3379, 1458.0752), complex(361.6461, 1800.4282),
            complex(-374.1664, 1800.0713), complex(-1180.3357, 1450.2531),
        ]
    raise ValueError("expected question 3 or 4")


def interleave(at, stations, contacts, limit=WINDOW):
    """Shortest interleaving of a station chain and a bounded contact set.

    State: next required station, bitmask of unvisited contacts, current node.
    Unselected contacts stay pending and are reconsidered after the next event.
    """
    candidates = list(contacts)
    if len(candidates) > limit:
        candidates.sort(key=lambda c: abs(c.aim - at))
        candidates = candidates[:limit]
    n = len(candidates)
    if not n:
        return stations[:]
    nodes = [c.aim for c in candidates] + [at] + stations
    table = transitions(n)
    # Distances along the station chain are only needed for adjacent pairs.
    dist = [[abs(z - y) for y in nodes[:n]] for z in nodes]
    size = 1 << n
    # At layer i, column n denotes station i (or the initial position).
    # A transition either advances a layer with the same mask, or takes
    # one contact and reuses a smaller mask in this layer. Keep only one
    # future layer's costs, but retain the choices for reconstruction.
    traces = []
    tail = None
    for i in range(len(nodes) - 1, n - 1, -1):
        rows = dist[:n] + [dist[i]]
        if tail is None:
            onward = None
        else:
            onward = dist[i + 1] + [abs(nodes[i + 1] - nodes[i])]
        choice = [[n] * (n + 1) for _ in range(size)]
        cost = [[0.0] * (n + 1) for _ in range(size)]
        for mask, (origins, edges) in enumerate(table):
            if onward is None and mask == 0:
                continue
            options = [(k, cost[r][k]) for k, r in edges]
            after = tail[mask][n] if onward is not None else float("inf")
            for origin in origins:
                row = rows[origin]
                best = onward[origin] + after if onward is not None else after
                for k, follow in options:
                    value = row[k] + follow
                    if value < best:
                        best = value
                        choice[mask][origin] = k
                cost[mask][origin] = best
        tail = cost
        traces.append(choice)
    mask, last = size - 1, n
    tour = []
    for i, trace in enumerate(reversed(traces)):
        while mask:
            k = trace[mask][last]
            if k == n:
                break
            tour.append(candidates[k])
            last = k
            mask ^= 1 << k
        if i < len(stations):
            tour.append(stations[i])
            last = n
    return tour


@lru_cache(None)
def transitions(n):
    """Available origins and (next contact, residual mask) per state."""
    return [
        ([k for k in range(n + 1) if not mask & (1 << k)],
         [(k, mask ^ (1 << k)) for k in range(n) if mask & (1 << k)])
        for mask in range(1 << n)
    ]


@lru_cache(None)
def route_choices(question):
    """Cache only immutable rigid transforms; each round gets a fresh list."""
    count = 36 if question == 3 else DIRECTION_STEPS
    base = pattern(question)
    options = []
    for i in range(count):
        rotation = rect(1, i * tau / count)
        walk = tuple(rotation * p for p in base)
        options.extend((walk, tuple(p.conjugate() for p in walk)))
    return tuple(options)


@lru_cache(maxsize=256)
def walk_lengths(walk):
    """Adjacent walk distances for immutable survey plans."""
    return tuple(abs(a-b) for a,b in zip(walk,walk[1:]))


def shorten_tail(at, tour, contacts):
    """Insert any excluded targets, then uncross the remaining open path.

    Only used near the outer sweep. Reversing a subpath preserves every
    station and pending target. An open end has only one incident edge.
    """
    path = list(tour)
    points = [at] + [p.aim if isinstance(p, Contact) else p for p in path]
    for item in contacts:
        if item in path:
            continue
        p = item.aim
        extra = [abs(p - a) + abs(p - b) - abs(a - b)
                 for a, b in zip(points, points[1:])]
        extra.append(abs(p - points[-1]))
        k = extra.index(min(extra))
        path.insert(k, item)
        points.insert(k + 1, p)

    for _ in range(5):
        best = 1e-5
        swap = None
        for i in range(1, len(points) - 1):
            a, b = points[i-1], points[i]
            old = abs(a - b)
            for j in range(i + 1, len(points)):
                c = points[j]
                saved = old - abs(a - c)
                if j + 1 < len(points):
                    d = points[j+1]
                    saved += abs(c - d) - abs(b - d)
                if saved > best:
                    best, swap = saved, (i, j)
        if swap is None:
            break
        i, j = swap
        points[i:j+1] = reversed(points[i:j+1])
        path[i-1:j] = reversed(path[i-1:j])
    return path


# Certified displacements in pattern(4)'s frame. Each station uses the
# segment from its original position to one listed endpoint. Moving two
# neighbors together is disallowed. All 97 allowed endpoint combinations
# are verified on the full disk arrangement by test_w_navigation.py.
RING_SHIFTS = (
    (-21 + 12.1j, -12.1 + 13.1j, -5.6 + 2.7j),
    (38.8 + 2.9j, 16.7 + 18j, 29.4 + 14.2j),
    (36.8 + 21.3j, 17.4 + 25.5j, 35.8 + 11j),
    (-43.5j, 20.7 - 26j, -13.4 - 23.2j),
    (88.4 - 110.9j, 6.4 - 84.9j, -12.5 - 40.7j),
)


class Pilot:
    def __init__(self, robot, question):
        self.bot = robot
        self.q = question
        self.at = complex(*robot.position())
        self.unknown = set(CHANNELS)
        self.contacts = {}
        self.scans = []
        self.departed = -1
        self.last_change = -2

    def move(self, z):
        self.bot.move((z.real, z.imag))
        self.at = z

    def identify(self, ch):
        loc = self.bot.identify(ch)
        if loc is None:
            return False
        self.move(complex(*loc))
        if not self.bot.eat(ch):
            raise RuntimeError("identification did not lead to collection")
        self.contacts.pop(ch, None)
        return True

    def probe(self, c, station_queue=None):
        if self.at in c.seen:
            return False
        c.seen.add(self.at)
        r = self.bot.listen(c.channel)
        if r.kind == "strong":
            if station_queue is not None:
                station_queue[0].append(c.channel)
            elif not self.identify(c.channel):
                raise ArithmeticError("strong hit outside identification range")
        elif r.kind == "bearing":
            before = c.measurements
            c.update(self.at, r.bearing_deg)
            if c.measurements == before:
                # A positive reading that failed to clip numerically must
                # never be reconsidered as an absent endpoint of a bracket.
                if station_queue is None:
                    self.guarantee(c)
                else:
                    station_queue[1].append(c)
        else:
            c.absent.append(self.at)
            if c.measurements == 1:
                c.revise()
            elif self.q == 4:
                c.trim_directional()
                c.center()
        return r.kind != "absent"

    def opportunistic(self, station_queue=None):
        """Use side views along existing legs rather than making a new trip."""
        active = self.bot.channel()
        # Keep the currently tuned channel first. Of the rest, finish on
        # a broad Q4 fix: it may be due another reading on the next leg.
        for c in sorted(self.contacts.values(),
                        key=lambda x: (x.channel != active, x.error if self.q == 4 else 0.)):
            if len(c.seen) > 3 or self.at in c.seen:
                continue
            if self.q == 4 and c.visibility(self.at) < 0.38:
                continue
            across = (self.at - c.origin) / c.axis
            if c.measurements > 1:
                d = abs(c.aim - self.at)
                if c.error > 83 and abs(across.imag) > d * 0.48 and d <= 900:
                    if self.q == 3 and d > 1.:
                        # A near-parallel reading may not resolve even the
                        # existing strip. This hypothetical wedge only
                        # defers an optional read, never clips c.poly.
                        trial = rays(c.poly, self.at, (c.aim - self.at) / d)
                        if trial and max(abs(z - c.aim) for z in trial) > 0.32 * c.error:
                            continue
                    self.probe(c, station_queue)
                continue
            if abs(across.imag) < min(40 if self.q == 4 else 60, abs(c.aim - self.at) * 0.19):
                continue
            if abs(self.at - c.aim) > 1110 and abs(across) > 370:
                continue
            if self.q == 3:
                # Before a side read, ask how much a sightline through the
                # provisional aim would tighten the range. A poor forecast
                # only defers this optional view. It never clips the real
                # polygon, cancels a station or marks a contact as resolved.
                direction = c.aim - self.at
                if abs(direction) > 1:
                    trial = rays(c.poly, self.at, direction / abs(direction))
                    if trial and max(abs(z - c.aim) for z in trial) > .84 * c.error:
                        continue
            if self.q == 4 and len(self.scans) > 1 and c.side_probability(self.at) < 0.22:
                continue
            self.probe(c, station_queue)

    def beam_step(self, goal, fresh):
        """Pick a short departure leg with useful parallax for several channels.

        Compare the straight leg against two small offsets on each side.
        Give priority to contacts we could pass before reaching the next
        waypoint. Only use the visibility estimate for ranking.
        """
        leg = goal - self.at
        length = abs(leg)
        if length < 300 or not fresh or (len(fresh) == 1 and abs(goal - fresh[0].aim) < 1):
            return False
        direction = leg / length
        priorities = []
        for c in fresh:
            distance = abs(c.aim - self.at)
            ahead = dot(direction, c.axis) > .65 and distance < length + 280
            priority = 3 if ahead and abs(c.aim - goal) >= 1 else 1
            priorities.append((c, distance, priority))

        best = -1e-4
        step = None
        for scale in (.55, 1., 1.42):
            along = min(150 * scale, .29 * length * scale)
            width = min(71, along * .42)
            for offset in (0, width, -width, width * .6, -width * .6):
                site = self.at + direction * complex(along, offset)
                cost = abs(site - self.at) + abs(goal - site) - length
                for c, distance, priority in priorities:
                    lateral = abs(((site - c.origin) / c.axis).imag)
                    remaining = abs(c.aim - site)
                    if lateral < min(60, remaining * .19):
                        continue
                    parallax = min(1., lateral / (.29 * max(120., remaining)))
                    delay = max(0., along - 120) / (distance + 100)
                    reception = max(0., min(1., (1400 - remaining) / 310))
                    cost -= 50 * priority * reception * (.92 + .08 * parallax - .68 * delay)
                if cost < best:
                    best, step = cost, site
        if step is None:
            return False
        self.departed = len(self.scans)
        self.move(step)
        self.opportunistic()
        return True

    def side_distance(self, goal, fresh, direction, leg, along):
        """Trade earlier information against poorer parallax on this leg.

        A plausible close target is costly to pass before the next replan.
        A distant one may instead benefit from the longer baseline. These
        scores pick a position only; opportunistic() checks all real reads.
        """
        samples = []
        for c in fresh:
            depths = [dot(x - c.origin, c.axis) for x in c.poly]
            lo, hi = min(depths), max(depths)
            points = []
            for i in range(5):
                s = lo + (hi - lo) * (i + .5) / 5
                x = c.origin + c.axis * s
                mass = c.location_mass(x)
                weight = s * mass
                if weight < 1.e-7:
                    continue
                direct = abs(x - self.at)
                insert = direct + abs(x - goal) - leg
                points.append((weight, mass, x, direct, s, exp(-insert / 235.)))
            if points:
                samples.append((c, points, sum(row[0] for row in points)))
        if not samples:
            return along

        delay, hold = (.04, .5) if self.q == 3 else (.085, 1.)

        def forecast(t):
            p = self.at + direction * t
            loss = delay * t
            for c, points, total in samples:
                w = (p - c.origin) / c.axis
                side = abs(w.imag)
                d = abs(p - c.aim)
                readable = (side >= min(60., d * .19) and
                            (d <= 1110. or abs(w) <= 370.) and
                            (self.q == 3 or c.visibility(p) >= .38))
                if readable and self.q == 3 and len(self.scans) > 1 and d > 1:
                    trial = rays(c.poly, p, (c.aim - p) / d)
                    if trial and max(abs(x - c.aim) for x in trial) > .78 * c.error:
                        readable = False
                credit = postpone = hit = 0.
                for weight, mass, x, direct, s, insert in points:
                    dist = abs(x - p)
                    postpone += weight * insert * (t + dist - direct)
                    if not readable:
                        continue
                    # Linearized depth error from two independent bearings.
                    # For half-widths a >= b the mean absolute error of the
                    # sum of two centered uniforms is a/2 + b^2/(6a).
                    a, b = s * abs(s - w.real), dist * dist
                    if a < b:
                        a, b = b, a
                    mae = .01746 * (a * .5 + b*b / (6*a + 1.e-7)) / max(1., side)
                    chance = c.location_mass(x, p) / mass
                    credit += weight * chance * (112. - .35 * min(170., mae))
                    hit += weight * chance
                if readable and (self.q == 3 or len(self.scans) <= 1 or hit > .22 * total):
                    loss += 30. - credit / total
                loss += hold * postpone / total
            return loss

        return min((along, .28*along, .48*along, .65*along, .83*along), key=forecast)

    def leave(self, z):
        if self.departed == len(self.scans):
            return False
        fresh = [c for c in self.contacts.values()
                 if c.measurements == 1 and abs(c.origin - self.at) < 150]
        if self.q == 4:
            return self.beam_step(z, fresh)
        if abs(z - self.at) <= 380:
            return False
        direction = (z - self.at) / abs(z - self.at)
        # A straight leg aimed along an unresolved bearing gives almost no
        # parallax. If it could take us past the target, compare two small
        # side steps as well. Direct pursuit already has its own paired view.
        aligned = any(dot(direction, c.axis) > 0.86 and abs(c.aim - z) > 1
                      and abs(c.aim - self.at) < abs(z - self.at) + 250 for c in fresh)
        if not aligned and not any(abs((direction / c.axis).imag) > 0.45 for c in fresh):
            return False
        self.departed = len(self.scans)
        along = min(350, .32 * abs(z - self.at))
        if not aligned:
            along = self.side_distance(z, fresh, direction, abs(z-self.at), along)
        step = self.at + direction * along
        if aligned:
            def parallax(p):
                return sum(min(70, abs(((p - c.origin) / c.axis).imag)) for c in fresh)

            step = max((step, step + 80j * direction, step - 80j * direction), key=parallax)
        self.move(step)
        self.opportunistic()
        return True

    def station(self):
        """Complete every pending channel scan before moving even for a strong hit."""
        active = self.bot.channel()
        order = sorted(self.unknown, key=lambda ch: (ch != active, ch))
        # Retain an active unknown channel first, then take any side views
        # already due HERE, before scanning the other unknowns. This way an
        # active known channel can be re-used, and the last unknown can often
        # remain tuned up to the next station. No coverage read is omitted.
        first = int(active in self.unknown)
        close, fallback = [], []
        for i, ch in enumerate(order):
            if i == first and self.contacts:
                self.opportunistic((close, fallback))
            r = self.bot.listen(ch)
            if r.kind == "absent":
                continue
            self.unknown.remove(ch)
            if r.kind == "strong":
                close.append(ch)
            else:
                u = rect(1, radians(r.bearing_deg))
                self.contacts[ch] = Contact(ch, self.at, u, self.scans, self.q)
        self.scans.append(self.at)
        # All strong hits are within 5 m of this station, hence at most 10 m
        # apart. Collecting one leaves every other one in identification range.
        for ch in close:
            if not self.identify(ch):
                raise ArithmeticError("strong hit outside identification range")
        for c in fallback:
            self.guarantee(c)

    def guarantee(self, c):
        """Tile the cone's box with cells of diagonal strictly below 40 m.

        Even complete radio silence after the first hit cannot lose a contact.
        """
        u = c.axis
        axis = [(z - c.origin) / u for z in c.poly]
        lo, hi = min(z.real for z in axis), max(z.real for z in axis)
        a, b = min(z.imag for z in axis), max(z.imag for z in axis)
        rows = max(1, ceil((b - a) / 30))
        step = 2 * sqrt(IDENTIFY_RADIUS**2 - ((b - a) / (2 * rows))**2) - 1e-5
        cols = max(1, ceil((hi - lo) / step))
        tests = [
            c.origin + u * complex(lo + (j + 0.5) * (hi - lo) / cols,
                                    a + (i + 0.5) * (b - a) / rows)
            for i in range(rows) for j in range(cols)
        ]
        tests.sort(key=lambda p: dot(p - c.origin, u),
                   reverse=dot(self.at - c.aim, u) > 0)
        for p in tests:
            self.move(p)
            if self.identify(c.channel):
                return
        raise ArithmeticError("identification cover exhausted")

    def choose_offset(self, c, depth, offset):
        """Break ties by approach side, but anticipate a missed measurement."""
        def cost(b):
            site = c.origin + c.axis * complex(depth, b)
            # A miss can force both a crossing and a return, plus a repeat.
            detour = 2 * (2 * abs(b) + 25)
            return abs(site - self.at) + (1 - c.visibility(site)) * detour

        return -offset if cost(-offset) + 0.5 < cost(offset) else offset

    def descending_view(self, c):
        """From beyond the aim, alternate sides while advancing down the cone.

        Two consecutive misses on opposite sides at depths h >= t with
        .024 <= lateral/depth <= .22 exclude x >= h. The segment between
        the sites crosses every feasible ray before depth h and both sites
        are closer to a point beyond h than the original positive station.
        """
        axis = c.axis
        z = (self.at - c.origin) / axis
        if self.q != 4 or z.real < abs(c.aim - c.origin):
            return False
        sign = 1 if z.imag >= 0 else -1
        last = None
        for _ in range(10):
            far = max(dot(q - c.origin, axis) for q in c.poly)
            if far <= 36:
                self.guarantee(c)
                return True
            if far <= 360 and self.identify_strip(c):
                return True
            if last is None:
                mean = abs(c.aim - c.origin)
                target = mean + 0.40 * (far - mean)
                depth = min(far * 0.96, max(far * 0.35, min(z.real * 0.99, target)))
            else:
                depth = min(far * 0.97, last * 0.88)
            offset = sign * max(0.024 * depth, min(0.22 * depth, 20))
            if last is None:
                offset = self.choose_offset(c, depth, offset)
            depth, offset = self.directional_depth(
                c, (self.at - c.origin) / axis, depth, offset, far,
                descending=True, previous=last)
            q = c.origin + axis * complex(depth, offset)
            if q in c.seen:
                break
            self.move(q)
            if self.probe(c):
                self.opportunistic()
                return True
            if last is not None:
                trimmed = clip(c.poly, c.origin, axis, last + 1e-5)
                if trimmed:
                    c.poly = trimmed
                    c.center()
            sign = -1 if offset > 0 else 1
            last = depth
        return False  # fall back to equal-depth bracketing

    def omni_depth(self, c, here, step, offset, far):
        """Price Q3 second views on the remaining wedge, never cut it.

        Nine radial samples are enough to compare short detours. The radial
        density includes both the polar area factor and the reception-radius
        mass consistent with earlier silences. A narrow transverse baseline
        can save movement but leave enough depth uncertainty to need a third
        measurement. Keep the original bracketing site as a candidate.
        """
        near = max(0., min(dot(x - c.origin, c.axis) for x in c.poly))
        if far - near < 42:
            return step, offset
        samples = []
        for i in range(9):
            depth = near + (far - near) * (i + 0.5) / 9
            weight = depth * c.location_mass(c.origin + c.axis * depth)
            if weight > 0:
                samples.append((depth, weight))
        if not samples:
            return step, offset
        total = sum(weight for _, weight in samples)
        mean = sum(weight * depth for depth, weight in samples) / total
        original = complex(step, offset)

        def price(p):
            tail = 0.
            for depth, weight in samples:
                reach = abs(depth - p)
                longitudinal = abs(depth - p.real)
                spread = (0.25 * ANGLE * (reach*reach + depth*longitudinal)
                          / max(1., abs(p.imag)))
                extra = 55 * (1. - exp(-max(0., spread - 15.) / 90.))
                tail += weight * (reach + extra)
            return abs(p - here) + tail / total + 0.025 * abs(p - original)

        choices = [original]
        sign = -1 if offset < 0 else 1
        for fraction in (0.25, 0.45, 0.65, 0.8):
            x = max(15., min(975., 0.9*far, near + (mean-near)*fraction))
            for lateral in (18., 34., 60., 90.):
                y = sign * min(0.30*x, max(0.026*x, lateral))
                choices.append(complex(x, y))
        best = min(choices, key=price)
        return best.real, best.imag

    def directional_depth(self, c, here, step, offset, far, *,
                          descending=False, previous=None):
        """Price Q4 second views, including approaches from beyond the aim.

        One-dimensional quadrature is only for choosing a measurement. A
        silent view does not remove those samples or shrink the polygon.
        Keep the original geometry: at equal depth try both sides; on
        the way back down the cone, alternate sides at decreasing depths.
        """
        near = max(0., min(dot(x - c.origin, c.axis) for x in c.poly))
        if far - near < (32. if descending else 45.):
            return step, offset
        samples = []
        count = 13 if descending else 9
        for i in range(count):
            depth = near + (far - near) * (i + .5) / count
            x = c.origin + c.axis * depth
            mass = c.location_mass(x)
            if mass > 1.e-8:
                samples.append((depth, x, mass, depth * mass))
        if not samples:
            return step, offset
        total = sum(w for _, _, _, w in samples)
        original = complex(step, offset)

        def price(p):
            site = c.origin + c.axis * p
            side = abs(p.imag)
            amount = 0.
            for depth, x, mass, weight in samples:
                reach = abs(depth - p)
                along = abs(depth - p.real)
                spread = .25 * ANGLE * (reach*reach + depth*along) / max(1., side)
                extra = 55. * (1. - exp(-max(0., spread - 15.) / 90.))
                hit = min(1., c.location_mass(x, site) / mass)
                if descending:
                    # Inward step, side change and another listen on a
                    # miss. This is a price, not a geometric exclusion.
                    penalty = 135. + .4 * side
                    amount += weight * (reach + hit*extra + (1.-hit)*penalty)
                else:
                    # Cross and retry at the same depth. Nearer points can
                    # be behind both views: allow for a return.
                    penalty = 2*side + 25. + (70. if depth < p.real else 0.)
                    amount += weight * (reach + extra + (1.-hit)*penalty)
            bias = .045 if descending else .12
            return abs(p - here) + amount/total + bias * abs(p - original)

        choices = [original]
        if descending:
            limit = .99*far if previous is None else min(.97*far, .80*previous)
            sign = 1 if offset > 0 else -1
            for a, _, _, _ in samples:
                if not .13*far <= a <= limit:
                    continue
                for lateral in (16., 28., 45.):
                    b = sign * max(.024*a, min(lateral, .22*a))
                    choices.append(complex(a, b))
                    if previous is None:
                        choices.append(complex(a, -b))
        else:
            mean = sum(depth*w for depth, _, _, w in samples) / total
            for fraction in (.23, .43, .66, .82):
                a = max(15., min(.9*far, near + (mean-near)*fraction))
                for lateral in (18., 34., 60., 90.):
                    b = min(.30*a, max(.026*a, lateral))
                    choices.extend((complex(a, b), complex(a, -b)))
        best = min(choices, key=price)
        return best.real, best.imag

    def paired_view(self, c, after=None):
        """Get a second sightline or reduce the depth bound geometrically.

        In the first-bearing frame the hidden point is (x,y), |y| <= x*tan(1°).
        If x >= t, its segment to the origin crosses between (t,+b) and (t,-b)
        when b/t >= .021. One probe must be in the emitting half-plane.
        Both probes are closer to the point than the origin for b/t <= .30.
        Two misses therefore prove x < t; they are never used to drop a target.
        """
        if self.descending_view(c):
            return
        axis = c.axis
        retry = False
        while c.measurements == 1 and c.channel in self.contacts:
            far = max(dot(z - c.origin, axis) for z in c.poly)
            if retry and far > 36 and self.identify_strip(c):
                return
            if far <= 36:
                self.guarantee(c)
                return
            base = min(far, max(0.0, dot(c.aim - c.origin, axis)))
            z = (self.at - c.origin) / axis
            near = min(dot(x - c.origin, axis) for x in c.poly)
            if retry:
                step = 0.67 * far
                offset = max(0.025 * step, min(0.30 * step, 18))
            elif self.q == 3:
                desired = max(base * 0.40, near + (base - near) * 0.35,
                              z.real + (base - z.real) * 0.20)
                step = max(far * 0.10, min(far * 0.90, 975, desired))
                offset = min(0.30 * step, max(0.026 * step, min(33, 0.10 * base)))
            else:
                # Approach a possibly directional source from the near end.
                # Crossing its emitting plane too early can cost a return
                # walk plus two failed probes. Preserve the bracket geometry.
                start = min(base, max(0., near, z.real))
                step = max(.09 * far, min(.92 * far, start + 0.2 * (base - start)))
                offset = min(.30 * step, max(.021 * step, 43))
            sign = z.imag
            if abs(sign) < 3 and after is not None:
                sign = ((after - c.origin) / axis).imag
            if sign < 0:
                offset = -offset
            if self.q == 4:
                offset = self.choose_offset(c, step, offset)
                if not retry:
                    step, offset = self.directional_depth(c, z, step, offset, far)
            elif not retry:
                step, offset = self.omni_depth(c, z, step, offset, far)
            for side in (offset, -offset):
                if step > max(dot(z - c.origin, axis) for z in c.poly):
                    break  # the first miss plus earlier data already suffices
                self.move(c.origin + axis * complex(step, side))
                if self.probe(c):
                    self.opportunistic()
                    return
            reduced = clip(c.poly, c.origin, axis, step + 1e-5)
            if not reduced:
                # Preserve the last certified polygon on a numerical mismatch.
                self.guarantee(c)
                return
            c.poly = reduced
            c.center()
            retry = True

    def row_or_view(self, c, sites, poly, origin, axis, length):
        """Compare an optical sweep with one extra bearing.

        Estimate the cost for each plausible target along three sections.
        After a failed view the same complete row is still available.
        Nothing here changes the recorded observations or the polygon.
        """
        cutoff, count, margin = (33., 3, 4.) if self.q == 3 else (48., 5, 0.)
        if c.measurements != 2 or c.error <= cutoff or len(sites) < count:
            return None
        at = (self.at - origin) / axis
        if at.real > length * .5:
            return None
        draws = []
        for lo, hi, y in strip_bands(poly, 3):
            for i in range(7):
                z = complex(lo + (hi - lo) * (i + .5) / 7, y)
                x = origin + axis * z
                density = c.location_mass(x)
                if density <= 1e-12:
                    continue
                travel = 0.
                previous = at
                for p in sites:
                    travel += abs(previous - p) + 15.  # 3 seconds to identify
                    if abs(p - z) <= IDENTIFY_RADIUS:
                        travel += abs(p - z)
                        break
                    previous = p
                else:
                    return None
                draws.append((z, x, (hi - lo) * density, density, travel))
        if not draws:
            return None
        mass = sum(item[2] for item in draws)
        original = sum(w * t for z, x, w, density, t in draws) / mass
        aim = sum(w * z for z, x, w, density, t in draws) / mass
        read = 25. if self.bot.channel() == c.channel else 30.
        if original < abs(aim - at) + 15. + read + margin:
            return None

        width = (max(z.imag for z in poly) - min(z.imag for z in poly)) * .5
        first = sites[0]
        choices = [at] if self.at not in c.seen else []
        for step in (-.25, -.05, .17, .32):
            for side in (-1., 1.):
                for offset in (24., 44., 70.):
                    choices.append(complex(length * step, side * offset))

        best, pick = original - margin, None
        for p in choices:
            site = origin + axis * p if p != at else self.at
            if site in c.seen:
                continue
            start = abs(p - at) + read
            if start + abs(p - aim) + 15. >= best:
                continue
            # A miss still needs the original row, now starting from p.
            # Include a small margin against risky directional approaches.
            delta = abs(first - p) - abs(first - at) + 10.
            cost = 0.
            for z, x, w, density, old in draws:
                d = abs(z - p)
                hit = min(1., c.location_mass(x, site) / density)
                spread = ((ANGLE * d*d * .8 + width * .7 * abs((p-z).real))
                          / max(1., abs((p-z).imag)))
                extra = min(65., max(0., spread - 16.) * .55)
                cost += w * (hit * (d + 15. + extra) + (1. - hit) * (old + delta))
            value = start + cost / mass
            if value < best:
                best, pick = value, site
        return pick

    def identify_strip(self, c):
        """Cover the feasible polygon along a diameter, starting nearby."""
        a, b = max(((x, y) for x in c.poly for y in c.poly),
                   key=lambda pair: abs(pair[0] - pair[1]))
        length = abs(b - a)
        if length < 25:
            return False
        u = (b - a) / length
        # A sideways approach to a long strip spends travel doubling back.
        # From either end, several tests can instead share the approach leg.
        # Compare against the actual strip, which can rotate after a new fix.
        if c.measurements < 2:
            limit = 9 if dot(self.at - c.aim, c.axis) >= 0 else 4
        else:
            approach = (self.at - c.aim) / (b - a)
            if dot(b - a, c.axis) < 0:
                approach = -approach
            if abs(approach.real) < 0.65 * abs(approach):
                limit = 3
            else:
                # A failed bearing costs more in the directional round.
                forward = 5 if self.q == 3 else 7
                limit = 9 if approach.real >= 0 else forward
        if length > limit * 2 * IDENTIFY_RADIUS:
            return False
        transverse = [((z - a) / u).imag for z in c.poly]
        lo, hi = min(transverse), max(transverse)
        if (hi - lo) / 2 > IDENTIFY_RADIUS - 1:
            return False
        start = a + u * complex(0, (hi + lo) / 2)
        if dot(self.at - start, u) > length / 2:
            start += u * length
            u = -u

        local = [(z - start) / u for z in c.poly]
        centers = strip_centers(local, limit)
        centers = plan_strip(local, centers, (self.at - start) / u, length)
        if 1 < len(centers) <= 5 and length < 165:
            ray = (self.at - c.aim) / u
            if abs(ray.real) < 0.85 * abs(ray):
                centers = branch_strip(local, centers, (self.at-start)/u, (c.aim-start)/u)
        centers = price_row_order(local, centers, (self.at-start)/u, (c.aim-start)/u)
        view = self.row_or_view(c, centers, local, start, u, length)
        if view is not None:
            self.move(view)
            if self.probe(c):
                # A real hit either resolves the contact or increases the
                # measurement count, so this option cannot recurse again.
                if c.channel in self.contacts:
                    self.collect(c)
                return True
            # Even a completely silent view leaves every old site below.
        centers = refine_look(local, centers, (self.at - start) / u,
                              lambda z: c.location_mass(start + u * z))
        for t in centers:
            target = start + u * t
            if len(centers) == 1:
                target = early_identification(self.at, target, c.poly)
            self.move(target)
            if self.identify(c.channel):
                return True
        # An overlong row or numerical mismatch never drops a contact.
        return False

    def omni_correction(self, c, goal, offset):
        """Pick a crossing view from the *remaining* Q3 uncertainty.

        After two views the long direction can differ from the first bearing.
        Price a straight approach as well as lateral views of this narrower
        strip. Only an actual radio reading may trim the certified polygon.
        """
        a, b = max(((x, y) for x in c.poly for y in c.poly),
                   key=lambda pair: abs(pair[0] - pair[1]))
        length = abs(b - a)
        if length < 1:
            return goal
        u = (b - a) / length
        if dot(u, c.axis) < 0:
            u = -u
        local = [(z - c.aim) / u for z in c.poly]
        lo, hi = min(z.real for z in local), max(z.real for z in local)
        half_width = (max(z.imag for z in local) - min(z.imag for z in local)) * 0.5
        width = max(1., min(0.8 * half_width, ANGLE * abs(c.aim - c.origin) * 0.62))
        depths = (lo * 0.69, lo * 0.27, 0., hi * 0.27, hi * 0.69)
        samples = [(c.aim + u * t, w) for t, w in zip(depths, (0.1, 0.2, 0.4, 0.2, 0.1))]

        def cost(p):
            side = abs(((p - c.aim) / u).imag)
            total = abs(p - self.at)
            for x, weight in samples:
                z = (x - p) / u
                reach = abs(z)
                spread = (0.75 * ANGLE * reach * reach + abs(z.real) * width) / max(1, side)
                total += weight * (reach + min(55., max(0., spread - 16.) * 0.45))
            return total

        delta = self.at - c.aim
        distance = abs(delta)
        approach = delta / max(1e-7, distance)
        sign = 1 if dot(approach, u) > 0 else -1
        choices = [goal]
        for fraction in (0.35, 0.58, 0.82, 1.03):
            depth = min(distance * 0.97, c.error * fraction)
            mid = c.aim + depth * approach
            choices.append(mid)
            if abs(((mid - c.aim) / u).imag) < 1.6 * offset:
                for side in (-1, 1):
                    for scale in (0.55, 1.12, 1.9):
                        choices.append(c.aim + u * complex(sign * depth, side * scale * offset))
        return min((p for p in choices if p not in c.seen), key=cost, default=goal)

    def correction(self, c, goal, retreat, offset):
        """Compare optional remeasurement sites across a narrow depth profile.

        Costs use metres of equivalent travel. Neither this five-point estimate
        nor any of its heading windows is used to trim the contact polygon.
        """
        if self.q == 3:
            return self.omni_correction(c, goal, offset)
        axis = c.axis
        d = abs(c.origin - c.aim)
        projection = [dot(z - c.aim, axis) for z in c.poly]
        a, b = min(projection), max(projection)
        samples = [c.aim + axis * x for x in (0.72 * a, 0.35 * a, 0.0, 0.35 * b, 0.72 * b)]
        windows = [c.heading_window(x) for x in samples]

        def cost(p):
            side = abs(((p - c.aim) / axis).imag)
            total = 0.0
            for x, window in zip(samples, windows):
                reach = abs(p - x)
                visible = c.overlap(x, p, window)
                # Linearized longitudinal ambiguity after a crossing view.
                spread = ANGLE * (reach**2 + abs(((p - x) / axis).real) * d) / max(1, side)
                extra = min(60, 0.75 * max(0.0, spread - 18))
                total += reach + (1 - visible) * (125 + side) + visible * extra
            return abs(p - self.at) + total / len(samples)

        beyond = dot(self.at - c.aim, axis) > 0
        depths = (-1.0, -0.45, 0.0, 0.35) if beyond else (-1.35, -1.0, -0.75, -0.45)
        choices = [goal]
        for scale in depths:
            for side in (-1, 1):
                for lateral in (0.65 * offset, offset, 1.45 * offset):
                    q = c.aim + axis * complex(retreat * scale, side * lateral)
                    if q not in c.seen:
                        choices.append(q)
        return min(choices, key=cost)

    def mixed_view(self, c, default):
        """Recompute the long axis after triangulation, including in Q4.

        Price six possible depths and the chance that each side is behind
        the emitter. A recent silence also makes nearby repeat probes costly.
        The existing correction remains a candidate in the new frame.
        """
        a, b = max(((x, y) for x in c.poly for y in c.poly), key=lambda t: abs(t[0] - t[1]))
        if abs(a - b) < 5:
            return default
        u = (b - a) / abs(b - a)
        if dot(u, c.axis) < 0:
            u = -u
        center = c.aim
        here = (self.at - center) / u
        distance = abs(here)
        if distance < 1:
            return default
        corners = [(p - center) / u for p in c.poly]
        half = (max(z.imag for z in corners) - min(z.imag for z in corners)) / 2
        lo = min(z.real for z in corners)
        hi = max(z.real for z in corners)
        samples = []
        for end in (lo, hi):
            for fraction, weight in ((.82, .055), (.46, .25), (.15, .195)):
                t = end * fraction
                x = center + t * u
                samples.append((t, x, weight, c.heading_window(x)))
        # Range and the unknown emitting half-plane reweight the depth
        # estimates. Retain some original weight even at unlikely depths.
        masses = [w * c.location_mass(x) for _, x, w, _ in samples]
        total = sum(masses)
        if total > 1e-8:
            samples = [(t, x, .20 * w + .80 * m / total, window)
                       for (t, x, w, window), m in zip(samples, masses)]
        misses = [(p - center) / u for p in c.absent]

        def cost(y):
            offset = abs(y.imag)
            travel = abs(y - here)
            site = center + y * u
            for t, x, weight, window in samples:
                d = abs(y - t)
                visible = c.overlap(x, site, window)
                spread = (.8 * ANGLE * d * d + .55 * half * abs(y.real - t)) / (offset + 1.)
                extra = min(48., max(0., spread - 18) * .75)
                travel += weight * (d + visible * extra + (1 - visible) * (115 + offset))
            return travel + sum(max(0., 50 - abs(p - y)) for p in misses)

        ray = here / distance
        reach = abs(hi if here.real > 0 else lo)
        side = -1 if here.imag < 0 else 1
        choices = [(default - center) / u]
        for factor in (.35, .6, .85, 1.15, 1.5):
            q = ray * min(reach * factor, distance * .98)
            choices.append(q)
            for off in (16., 31., 55.):
                choices.extend((complex(q.real, side * off), complex(q.real, -side * off)))
        choices.extend(complex(x, off) for x in (lo * .3, lo * .75, 0.)
                       for off in (21, 35, -21, -35))
        best = min((y for y in choices if center + y * u not in c.seen), key=cost, default=None)
        return default if best is None else center + best * u

    def reverse_view(self, c, missed):
        """Bracket an unresolved contact from the other side of the first ray."""
        u = c.axis
        p = c.origin
        h = (missed - p) / u
        if h.real < 15 or abs(h.imag) <= ANGLE * h.real + 1e-5:
            return None
        near = min(dot(z - p, u) for z in c.poly)
        mean = dot(c.aim - p, u)
        depth = min(h.real * 0.94, near + 0.89 * (mean - near))
        if depth < 5:
            return None
        off = min(.25 * depth, max(.021 * depth, 20))
        v = complex(depth, -off if h.imag > 0 else off)
        site = p + u * v
        if site in c.seen:
            return None
        # The segment crosses each ray y = a*x at depth
        # det(h,v) / (v.y - h.y - a*(v.x - h.x)). The denominator
        # cannot change sign in the wedge, so an extreme ray maximizes it.
        area = h.real * v.imag - h.imag * v.real
        cap = max(area / (v.imag - h.imag - a * (v.real - h.real))
                  for a in (-ANGLE, ANGLE)) + 1e-5
        part = clip(c.poly, p, -u, -cap)
        if not part:
            return None
        for station in (missed, site):
            # Use ONE certificate over the entire slice for each station.
            # A disk is convex, and a squared-distance difference is affine.
            if not (all(abs(z - station) < MIN_RECEPTION - 1e-5 for z in part)
                    or all(abs(z - station) < abs(z - p) - 1e-5 for z in part)):
                return None
        return site, cap

    def collect(self, c, after=None, replan=False):
        """A new bearing may move the provisional goal to another leg.

        Replanning can only interrupt collection after progress. In standalone
        mode the same method always continues to identification and collection.
        """
        axis = c.axis
        for _ in range(7):
            if c.channel not in self.contacts:
                return
            d = abs(c.aim - self.at)
            if d < 17 and self.identify(c.channel):
                return
            if c.measurements >= 2 and c.error > 23 and self.identify_strip(c):
                return
            if c.error <= 48 or c.measurements >= 4:
                point = early_identification(self.at, c.aim, c.poly)
                if c.error <= 44 and c.measurements > 1:
                    site = advance_identification(self.at, c.aim, point, c.poly)
                    if site != point:
                        self.move(site)
                        if self.identify(c.channel):
                            return
                self.move(point)
                if self.identify(c.channel):
                    return
                if self.probe(c):
                    continue
                break
            off_axis = abs(((self.at - c.origin) / axis).imag)
            # In Q3 a second sightline already defines a strip. Rather than
            # repeating the reading here, compare positions farther along it.
            if ((self.q == 4 or c.measurements == 1)
                    and self.at not in c.seen and d < 1250 and off_axis > 0.05 * d
                    and (self.q == 3 or c.visibility(self.at) > 0.25) and self.probe(c)):
                if replan:
                    return
                continue
            if c.measurements == 1:
                self.paired_view(c, after)
                if replan and c.channel in self.contacts and c.measurements > 1:
                    return
                continue
            along = (self.at - c.origin) / axis
            base = abs(c.aim - c.origin)
            side = 1 if along.imag >= 0 else -1
            offset = min(35, max(18, c.error * 0.18))
            retreat = min(base * 0.32, c.error * 0.6)
            if self.q == 4 and along.real > base:
                # Approaching from beyond the projected target: use a smaller
                # retreat, on the side of the most recent positive reading.
                prior = (c.positive[-1] - c.aim) / axis
                retreat = min(base, c.error) * 0.25
                offset = 28
                side = 1 if prior.imag > 0 else -1
            target = c.aim + axis * complex(-retreat, side * offset)
            target = self.correction(c, target, retreat, offset)
            if target in c.seen:
                target = c.aim + axis * complex(-retreat, -side * offset)
            if target in c.seen:
                break
            if self.q == 4:
                target = self.mixed_view(c, target)
            bracket = None
            if self.q == 4 and self.at in c.absent and abs(target - self.at) < 40:
                bracket = self.reverse_view(c, self.at)
                if bracket:
                    target, cap = bracket
            self.move(target)
            hit = self.probe(c)
            if bracket and not hit:
                kept = clip(c.poly, c.origin, c.axis, cap)
                # Both endpoints are in range. If the source were beyond
                # the cap, the segment would cross the visible ray from
                # the original station to the source, contradicting silence.
                if kept:
                    c.poly = kept
                    c.center()
            self.opportunistic()
            if replan and hit:
                return
        if c.channel in self.contacts:
            self.guarantee(c)

    def route(self):
        """Rank rigid surveys cheaply, then price interactions between visits.

        When contacts compete for the same leg, independent insertion costs
        can misprice a route. On the shortlist, insert the most isolated
        contact first and recompute the available legs for each new visit.
        """
        targets = [c.aim for c in self.contacts.values()]
        if not targets:
            return pattern(self.q)

        def price(walk):
            first = abs(self.at - walk[0])
            legs = walk_lengths(walk)
            cost = sum((first, *legs))
            for p in targets:
                prev = abs(p - walk[0])
                best = abs(p - self.at) + prev - first
                for i, leg in enumerate(legs, 1):
                    d = abs(p - walk[i])
                    extra = prev + d - leg
                    if extra < best:
                        best = extra
                    prev = d
                cost += min(best, prev)
            return cost

        choices = [(price(walk), walk) for walk in route_choices(self.q)]
        choices.sort(key=lambda pair: pair[0])
        if self.q == 4:
            # Sample the adjacent half steps only near promising headings.
            step = rect(1, pi / DIRECTION_STEPS)
            for _, walk in choices[:4]:
                for turn in (step, step.conjugate()):
                    other = tuple(z * turn for z in walk)
                    choices.append((price(other), other))
            choices.sort(key=lambda pair: pair[0])

        def refine(walk):
            nodes = [self.at, *walk]
            order = sorted(targets, key=lambda p: min(abs(p - q) for q in nodes),
                           reverse=True)
            for p in order:
                costs = [abs(p - a) + abs(p - b) - abs(a - b)
                         for a, b in zip(nodes, nodes[1:])]
                costs.append(abs(nodes[-1] - p))
                nodes.insert(costs.index(min(costs)) + 1, p)
            length = sum(abs(a - b) for a, b in zip(nodes, nodes[1:]))
            return length, abs(nodes[1] - self.at)

        scores = [(refine(walk), estimate, walk) for estimate, walk in choices[:15]]
        best = min(scores, key=lambda record: record[0][0])
        if self.q == 3:
            # A short visit near the origin leaves every sweep orientation
            # open on the next replan. Value that option before committing.
            def value(row):
                (total, first), estimate, _ = row
                return total + 1.95 * first + 0.11 * estimate

            early = min(scores, key=value)
            if value(early) + 240 < value(best):
                best = early
        return list(best[2])

    def initial(self):
        self.station()
        if not self.contacts:
            return
        # Get a parallax baseline before committing to a sweep orientation.
        goals = [c.axis for c in self.contacts.values()]

        def information(u):
            views = [u / axis for axis in goals]
            return sum(abs(v.imag) / abs(1 - 0.25*v) for v in views)

        heading = max((rect(1, i * tau / 24) for i in range(24)), key=information)
        self.move(heading * 133)
        self.opportunistic()

    def survey_cost(self, stations):
        tour = interleave(self.at, stations, self.contacts.values(),
                          limit=5 if self.q == 3 else WINDOW)
        points = [self.at] + [x.aim if isinstance(x, Contact) else x for x in tour]
        return sum(abs(a - b) for a, b in zip(points, points[1:]))

    def orient_second(self, stations):
        # The origin and the first off-centre site lie on the mirror axis.
        # Reflecting every future site across it preserves the full cover.
        first = self.scans[-1]
        factor = first / first.conjugate()
        mirror = [factor * p.conjugate() for p in stations]
        if self.survey_cost(mirror) < self.survey_cost(stations):
            stations[:] = mirror

    def orient_outer(self, stations):
        # An asymmetric pattern may be reordered but not rotated in part.
        options = []
        for j in range(-1, 2):
            for sense in (-1, 1):
                path = [stations[(j + i * sense) % len(stations)] for i in range(len(stations))]
                options.append(path)
        stations[:] = min(options, key=self.survey_cost)

    def shift_ring(self, stations, tour):
        """Price compatible inner-station changes on the current open path.

        Two nonadjacent stops use disjoint legs. Their savings therefore
        add. At each stop compare taking its best displacement and skipping
        the next, or leaving this stop fixed. Re-evaluate after every scan.
        """
        i = len(self.scans) - 1
        if i >= len(RING_SHIFTS) or i == self.last_change + 1 or len(stations) < 2:
            return
        # Only the current stop moves. Its nominal coordinates are still in
        # the same frame as the following station, even after a reflection.
        original = pattern(4)
        reflected = phase(stations[1] / stations[0]) * phase(original[i+1] / original[i]) < 0
        rot = stations[0] / (original[i].conjugate() if reflected else original[i])
        ids = [j+1 for j, p in enumerate(tour) if not isinstance(p, Contact)]
        points = [self.at] + [p.aim if isinstance(p, Contact) else p for p in tour]
        best = skip_next = 0.
        for j in reversed(range(len(RING_SHIFTS) - i)):
            at = ids[j]
            a, p, b = points[at-1:at+2]
            old = abs(p - a) + abs(p - b)
            saved, destination = 0., p
            for delta in RING_SHIFTS[i+j]:
                step = rot * (delta.conjugate() if reflected else delta)
                for fraction in (.25, .5, .75, 1.):
                    trial = p + fraction * step
                    gain = old - abs(trial - a) - abs(trial - b)
                    if gain > saved:
                        saved, destination = gain, trial
            # Small savings disappear with a revised bearing. Require 8 m
            # up front and discount forecasts beyond the immediate stop.
            take = saved - 8. + .76 * skip_next
            skip = .76 * best
            if j == 0 and take > skip:
                stations[0] = destination
                self.last_change = i
            best, skip_next = max(take, skip), skip

    def next_station(self, stations, tour):
        if self.q == 3:
            found = len(CHANNELS) - len(self.unknown)
            tour = resize_ring(stations, self.scans, tour, self.at, found)
            if not stations:
                return
            stations[0] = forecast_stop(stations, self.scans, tour, self.at, found)
        else:
            self.shift_ring(stations,tour)
        self.move(stations.pop(0))
        self.station()

    def run(self):
        self.initial()
        stations = self.route()
        opening = True
        while self.contacts or stations:
            self.opportunistic()
            # Before the first off-centre scan the entire survey is still
            # free to rotate. Reconsider it when an early fix changes.
            if len(self.scans) == 1 and not opening and self.contacts:
                stations = self.route()
            opening = False
            if len(self.unknown) == len(CHANNELS) - MAX_FLATBREADS:
                # All 16 channels are accounted for. Pending contacts still
                # have to be identified and eaten, regardless of their bearings.
                stations.clear()
            if len(self.scans) == 2 and stations and self.contacts:
                if self.q == 4:
                    self.orient_second(stations)
                elif self.survey_cost(stations[::-1]) < self.survey_cost(stations):
                    # Only one off-centre site is fixed. A reversed list of
                    # the other five still visits the same angular sectors.
                    stations.reverse()
            if self.q == 4 and len(stations) == 13 and all(abs(p) > 1600 for p in stations):
                self.orient_outer(stations)
            if not self.contacts:
                if not stations:
                    break
                self.next_station(stations, stations)
                continue
            tour = interleave(self.at, stations, self.contacts.values(),
                              limit=5 if self.q == 3 else WINDOW)
            if self.q == 4 and 1 < len(stations) <= 14:
                tour = shorten_tail(self.at, tour, self.contacts.values())
                stations[:] = [p for p in tour if not isinstance(p, Contact)]
            if self.q == 3 and stations:
                flex(stations, self.scans, tour, self.at)
            c = tour[0] if isinstance(tour[0], Contact) else None
            if self.leave(c.aim if c else stations[0]):
                continue
            if c is not None:
                after = tour[1] if len(tour) > 1 else None
                if isinstance(after, Contact):
                    after = after.aim
                self.collect(c, after, replan=True)
            else:
                self.next_station(stations, tour)


def solve(robot: Robot, question: int) -> None:
    Pilot(robot, question).run()
