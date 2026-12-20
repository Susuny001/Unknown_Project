"""Coverage and local navigation for the two game modes.

Only the public Robot operations enter the strategy. Positions are represented
as complex numbers internally; phase and all geometry use radians.
"""

from __future__ import annotations

from bisect import bisect_left, bisect_right
from cmath import phase, rect
from functools import lru_cache
from itertools import combinations
from math import acos, asinh, ceil, comb, cos, exp, pi, radians, sin, sqrt, tan, tau

from copy import deepcopy

from flatbread_simulator import (
    ARENA_RADIUS, CHANNELS, IDENTIFY_RADIUS, MAX_FLATBREADS, MAX_RECEPTION,
    MIN_RECEPTION, Reading, Robot,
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

    def useful_side_read(self, site):
        """Price an optional Q4 side read using the full probability of a return.

        Integrate over the current position polygon. location_mass marginalizes
        the unknown range and beacon heading; a second positive at site gives
        the numerator. This changes only whether to buy a side read, never
        the geometric certificate, a mandatory scan or the recovery route.
        """
        state = (tuple(self.poly), tuple(self.positive), tuple(self.absent))
        cache = getattr(self, "_side_read_cache", None)
        if cache is None or cache[0] != state:
            poly = self.poly
            axis = max((a-b for a in poly for b in poly), key=abs)
            cells = []
            if abs(axis) > 1.e-6:
                axis /= abs(axis)
                center = sum(poly)/len(poly)
                local = [(p-center)/axis for p in poly]
                lo, hi = min(p.real for p in local), max(p.real for p in local)
                for i in range(12):
                    x = lo+(hi-lo)*(i+.5)/12
                    edges = [a.imag+(b.imag-a.imag)*(x-a.real)/(b.real-a.real)
                             for a,b in zip(local, local[1:]+local[:1])
                             if (a.real<x) != (b.real<x)]
                    if len(edges) < 2:
                        continue
                    low, high = min(edges), max(edges)
                    width = high-low
                    for f in (.28, .72):
                        p = center+axis*complex(x, low+f*width)
                        mass = self.location_mass(p)
                        if mass > 0.:
                            cells.append((p, width, width*mass))
            # Check the largest terms first. Each positive-return term is
            # bounded by its existing mass, so many gates close early.
            cells.sort(key=lambda row: -row[2])
            cache = state, cells, sum(row[2] for row in cells), {}
            self._side_read_cache = cache
        _, cells, total, results = cache
        if site not in results:
            if total < 1.e-9:
                estimate = (self.side_probability(site) if self.measurements == 1
                            else self.visibility(site))
                results[site] = estimate >= .38
            else:
                yes, remaining, keep = 0., total, False
                for p, width, mass in cells:
                    yes += width*self.location_mass(p, site)
                    remaining -= mass
                    if yes >= .38*total:
                        keep = True
                        break
                    if yes+remaining < .38*total-1.e-9:
                        break
                results[site] = keep
        return results[site]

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
    """Move up to 2 early looks, keeping their originals as a fallback.

    On a miss, the rest of the old path followed by the displaced look
    is still a complete plan. Partition each cross section by the first
    hit on that backup. Price a trial point by how much of those segments
    it would collect immediately, including the final walk after success.
    """
    if not 2 <= len(sites) <= 7:
        return sites

    def cut(p, y):
        dy = abs(y - p.imag)
        if dy >= IDENTIFY_RADIUS:
            return 0., 0.
        dx = sqrt(IDENTIFY_RADIUS**2 - dy**2)
        return p.real - dx, p.real + dx

    def split(live, p, hits=None):
        still = []
        for lo, hi, y in live:
            a, b = cut(p, y)
            a, b = max(a, lo), min(b, hi)
            if a >= b:
                still.append((lo, hi, y))
                continue
            if lo < a:
                still.append((lo, a, y))
            if b < hi:
                still.append((b, hi, y))
            if hits is not None:
                hits.append((a, b, y))
        return still

    live = strip_bands(poly, 9)
    path = list(sites)
    for index in range(min(len(sites) - 1, 2)):
        first = path[index]
        backup = path[index + 1:] + [first]
        parts = live
        weight = extra = 0.
        previous = backup[0]
        bins = []
        for p in backup:
            extra += abs(p - previous) + 15.
            previous = p
            hits = []
            parts = split(parts, p, hits)
            for a, b, y in hits:
                w = density(complex(.5 * (a + b), y))
                if w > 0.:
                    bins.append((a, b, y, p.real, abs(y - p.imag), extra, w))
                    weight += (b - a) * w
            if not parts:
                break
        if parts or weight < 1.e-7:
            break

        # Many backup intervals share the same height. Their cutoff and the
        # old interval endpoint integrals stay unchanged across nearby trials.
        heights = list(dict.fromkeys(row[2] for row in bins))
        ids = {v:i for i,v in enumerate(heights)}
        prepared = [(lo,hi,ids[y],x,h,extra,w,
                     distance_integral(lo-x,h),distance_integral(hi-x,h))
                    for lo,hi,y,x,h,extra,w in bins]

        def cost(p):
            via = abs(backup[0]-p)
            value = (abs(p-at)+via)*weight
            limits = []
            for y in heights:
                dy = abs(y-p.imag)
                if dy >= IDENTIFY_RADIUS:
                    limits.append((0.,0.,dy))
                else:
                    dx = sqrt(IDENTIFY_RADIUS**2-dy**2)
                    limits.append((p.real-dx,p.real+dx,dy))
            for lo,hi,idx,x,h,extra,w,flo,fhi in prepared:
                left,right,dy = limits[idx]
                a = lo if lo > left else left
                b = hi if hi < right else right
                if a >= b:
                    continue
                fb = fhi if b == hi else distance_integral(b-x,h)
                fa = flo if a == lo else distance_integral(a-x,h)
                value -= w*((b-a)*(via+extra)+fb-fa-distance_integral(b-p.real,dy)
                            +distance_integral(a-p.real,dy))
            return value

        chosen, best = first, cost(first)
        for step in (4., 2., 1.):
            center = chosen
            for offset in (1., -1., 1j, -1j, 1+1j, 1-1j, -1+1j, -1-1j):
                p = center + step * offset
                value = cost(p)
                if value < best:
                    chosen, best = p, value
        if chosen != first:
            path[index] = chosen
            path.append(first)
        live = split(live, chosen)
        at = chosen
        if not live:
            break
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

    costs, has_mass = _q3_forecast_costs(stations, scans, tour, at, found, proposals)
    return proposals[costs.index(min(costs))] if has_mass else first


def _q3_forecast_costs(stations, scans, tour, at, found, proposals):
    """Expected discovery and movement cost; never used as a coverage proof."""
    first = stations[0]
    axis = first / abs(first)
    # The previous relaxation moved some stations; use their current coordinates.
    future = iter(stations[1:])
    path = [x.aim if isinstance(x, Contact) else next(future) for x in tour[1:]]
    ids = [i for i, x in enumerate(tour[1:]) if not isinstance(x, Contact)]
    legs = [abs(a - b) for a, b in zip(path, path[1:])]
    samples = [axis * z for z in annulus_samples()]
    limits = [min(MAX_RECEPTION, min(abs(p - x) for p in scans)) for x in samples]
    mass = sum(max(0., upper - MIN_RECEPTION) for upper in limits)
    if not mass:
        return [abs(p - at) + (abs(p - path[0]) if path else 0.) for p in proposals], False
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
    return costs, True


_Q3_FIELD = 1800.00001
_Q3_REACH = 999.99965


def _q3_residual_boundary(other):
    """Finite constraints on a new receiver covering the entire residual set.

    Keep the arcs of the field and old reception circles that border the
    uncovered field. A farthest residual point lies on this boundary. Each
    carrier circle has radius at least _Q3_REACH. Its intersection with a
    disk of radius _Q3_REACH is an arc of width at most pi (or the entire
    circle if they coincide). A subarc of width at most pi/2 is therefore
    covered if and only if both endpoints are covered. This does not assign
    angular sectors or presume an order for the collection of old sites.
    """
    rings = [(p, _Q3_REACH) for p in other] + [(0j, _Q3_FIELD)]
    points = []
    for i, (p, r) in enumerate(rings):
        angles = [0., tau]
        for j, (q, s) in enumerate(rings):
            d = abs(p - q)
            if i == j or not abs(r-s) < d < r+s:
                continue
            normal = phase(q-p)
            h = acos(min(1., max(-1., (r*r+d*d-s*s)/(2*r*d))))
            angles.extend(((normal-h) % tau, (normal+h) % tau))
        angles.sort()
        for a, b in zip(angles, angles[1:]):
            if b-a < 1.e-10:
                continue
            mid = p + rect(r, (a+b)*.5)
            if i < len(other) and abs(mid) > _Q3_FIELD:
                continue
            if any(j != i and abs(mid-q) < _Q3_REACH for j, q in enumerate(other)):
                continue
            n = max(1, ceil((b-a)/(pi*.5)))
            points.extend((p+rect(r, a), p+rect(r, b)))
            points.extend(p+rect(r, a+(b-a)*j/n) for j in range(1, n))
    return list(dict.fromkeys(points))


def _q3_farthest(points, z):
    return max((abs(z-p) for p in points), default=0.)


def _q3_boundary_ray(points, z, dest):
    """Stop on the feasible part of z -> dest, intersecting true disks."""
    length = abs(dest-z)
    if length < 1.e-10:
        return dest
    u, limit = (dest-z)/length, length
    for p in points:
        w = (p-z)/u
        if abs(w.imag) > _Q3_REACH + 1.e-8:
            return z
        limit = min(limit, w.real + sqrt(max(0., _Q3_REACH**2-w.imag**2)))
    if limit >= length-1.e-10 and _q3_farthest(points, dest) <= _Q3_REACH:
        return dest
    # Round towards the known feasible start, as did the independent
    # eleven-step arc-bisection implementation used during development.
    fraction = max(0, min(2047, int(2048*limit/length)))/2048.
    end = z + fraction*(dest-z)
    if fraction > 0 and _q3_farthest(points, end) > _Q3_REACH+1.e-8:
        end = z + (fraction-1/2048)*(dest-z)
    return end


def _q3_free_station(pilot, stations, tour):
    """Price legal station moves; retain the original on a weak forecast."""
    found = len(CHANNELS)-len(pilot.unknown)
    base = forecast_stop(stations, pilot.scans, tour, pilot.at, found)
    tail = list(stations[1:])
    boundary = _q3_residual_boundary(pilot.scans+tail)
    if not boundary:
        return None  # the remaining sites already cover the entire field
    if _q3_farthest(boundary, base) > _Q3_REACH+.00002:
        return base
    remaining = iter(tail)
    actual = [v.aim if isinstance(v, Contact) else next(remaining) for v in tour[1:]]
    after = actual[0] if actual else base
    goals = [pilot.at, after, 0j, base*1.4, base*.72, (pilot.at+after)/2]
    goals.extend(c.aim for c in pilot.contacts.values())
    goals.extend(base+rect(720., tau*j/16) for j in range(16))
    points = [base]
    seen = {(round(base.real, 1), round(base.imag, 1))}
    for q in goals:
        end = _q3_boundary_ray(boundary, base, q)
        for f in (.45, 1.):
            z = base+f*(end-base)
            key = (round(z.real, 1), round(z.imag, 1))
            if key not in seen and abs(z-base) >= 1.5:
                points.append(z)
                seen.add(key)
    if len(points) == 1:
        return base
    prices, _ = _q3_forecast_costs(stations, pilot.scans, tour, pilot.at, found, points)
    k = prices.index(min(prices))
    if prices[0]-prices[k] < 12. or _q3_farthest(boundary, points[k]) > _Q3_REACH+1.e-5:
        return base
    return points[k]


def _q3_halfway(poly, closer, farther):
    """Keep a generous superset of {distance to closer <= distance to farther}."""
    delta = farther - closer
    if abs(delta) < 1.e-7:
        return poly
    return clip(poly, (closer + farther) / 2., delta / abs(delta), .00005)


def _q3_first_cells(site, past):
    """Where a formerly silent emitter could first be heard at this site."""
    n = 64
    normals = [rect(1., tau * j / n) for j in range(n)]
    poly = [rect((ARENA_RADIUS+.0001)/cos(pi/n), tau*(j+.5)/n) for j in range(n)]
    for v in normals:
        poly = clip(poly, site, v, MAX_RECEPTION + .0001)
    for old in past:
        poly = _q3_halfway(poly, site, old)
    cells = []
    for p in past:
        cell = poly
        for q in past:
            if p != q:
                cell = _q3_halfway(cell, p, q)
        if cell:
            cells.append((p, cell))
    return cells


def _q3_transfers_first(cells, site, alt):
    """If a true unknown is silent at alt, it must also be silent at site.

    A counterexample x for any reception radius r would be within range
    of site, closer to site than to alt and all past sites, yet farther than
    the minimum range from alt and every past site. Each precomputed cell
    has a nearest past receiver p. Split its polygon by the new bisector;
    in each convex half the farthest distance to the closer of p/alt is
    attained at a vertex. The circumscribed field, enlarged halfplanes and
    smaller acceptance radius only disqualify possible shortcuts.
    """
    reach = MIN_RECEPTION - .0004
    for p, cell in cells:
        zone = _q3_halfway(cell, site, alt)
        if any(abs(v-p) > reach for v in _q3_halfway(zone, p, alt)):
            return False
        if any(abs(v-alt) > reach for v in _q3_halfway(zone, alt, p)):
            return False
    return True


def _q3_after_quiet(pilot, site, tail):
    """Look up to, never beyond, the next real sensor request on the dry branch."""
    class Request(Exception):
        pass
    at = pilot.bot.position()
    tune = pilot.bot.channel()
    during = True
    pending = set(pilot.unknown)
    def move(w):
        nonlocal at
        at = w
    def listen(ch):
        nonlocal tune
        if during and complex(*at) == site and ch in pending:
            pending.remove(ch)
            tune = ch
            return Reading("absent")
        raise Request(complex(*at))
    def other(ch):
        raise Request(complex(*at))
    preview = object.__new__(Pilot)
    public = ("q", "at", "_real_at", "_unpaid_camera_leg", "_order_channel",
              "_camera_misses", "_free_looks", "_pre_optic", "_pre_radio",
              "_paid_quiet", "unknown", "contacts", "scans", "departed", "moved_inner")
    preview.__dict__.update(deepcopy({k:getattr(pilot, k) for k in public}))
    preview._actual_picture_misses = deepcopy(getattr(pilot, "_actual_picture_misses", {}))
    preview._q3_preview = True
    preview.bot = Robot(lambda: at, lambda: tune, move, listen, other, other)
    preview.move(site)
    try:
        preview.station()
    except Request:
        return False, None  # a known operation is really due at this station
    if pending:
        return False, None
    during = False
    try:
        preview._search_from(list(tail), False)
    except Request as stop:
        return True, stop.args[0]
    return True, None


def _q3_incoming_alternative(pilot, site, tail):
    if not pilot.scans:
        return None
    ok, b = _q3_after_quiet(pilot, site, tail)
    if not ok:
        return None
    a = complex(*pilot.bot.position())
    def length(z):
        return abs(a-z) + (abs(z-b) if b is not None else 0.)
    base = length(site)
    if base - (abs(a-b) if b is not None else 0.) <= 2.:
        return None
    targets = [a, 0j]
    if b is not None:
        targets += [b, (a+b)/2.]
        if abs(b-a) > .01:
            targets.append(a+(b-a)*max(0., min(1., ((site-a)/(b-a)).real)))
    directions = [(z-site)/abs(z-site) for z in targets if abs(z-site) > .02]
    directions += [rect(1., j*tau/32) for j in range(32)]
    cells = _q3_first_cells(site, tuple(dict.fromkeys(pilot.scans)))
    chosen, best = None, base - 1.3
    for u in directions:
        if length(site+2.*u) >= base:
            continue
        # Convexity: if a point preserves every first hearing, the whole
        # segment back to the original does too. Vet every chosen endpoint.
        far = min(470., max(42., abs(a-site), abs(b-site) if b is not None else 0.))
        if not _q3_transfers_first(cells, site, site + 1.6*u):
            continue
        if not _q3_transfers_first(cells, site, site + far*u):
            lo, hi = 1.6, far
            for _ in range(11):
                mid = (lo+hi)/2.
                if _q3_transfers_first(cells, site, site+mid*u):
                    lo = mid
                else:
                    hi = mid
            far = lo
        for f in (.32, .72, 1.):
            z = site + f*far*u
            v = length(z)
            if v < best and _q3_transfers_first(cells, site, z):
                chosen, best = z, v
    return chosen



def pattern(question):
    if question == 3:
        return [rect(1230, i * tau / 6) for i in range(6)]
    if question == 4:
        # The origin plus these two rings is certified for every direction.
        # fit_inner may also use the separately certified inner cells.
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


# Endpoint alternatives for the first five Q4 off-centre stations, in
# pattern(4)'s unrotated frame. Only nonadjacent stations may move.
# With 95% of the offset, all 43 allowed vertex combinations pass the
# full continuous coverage check. See test_q4_inner_cells_cover_all_vertices.
INNER_ALTERNATIVES = (
    (-270.149+922.246j, -260.867+923.256j),
    (673.025+774.232j, 645.389+787.154j),
    (1013.629-65.220j, 1014.318-78.575j),
    (506.343-893.305j, 530.657-877.175j),
    (-333.391-993.920j, -430.062-961.371j),
)


def inner_vertices(index, base):
    p = base[index]
    return tuple(p + .95 * (q - p) for q in INNER_ALTERNATIVES[index])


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


@lru_cache(maxsize=512)
def _q4_submasks(bits):
    """Submasks in increasing order, so a smaller Bellman state is ready first."""
    result = []
    mask = bits
    while True:
        result.append(mask)
        if not mask:
            return tuple(reversed(result))
        mask = (mask - 1) & bits


@lru_cache(maxsize=512)
def _q4_bits(bits):
    return tuple(i for i in range(bits.bit_length()) if bits & (1 << i))


def _q4_pruned_interleave(at, stations, contacts):
    """Same optimum and tie order as interleave, using exact geometric exclusions.

    Slot i lies between consecutive mandatory stations; the final slot has no
    prescribed endpoint. For a fixed slot, visiting a contact cannot cost less
    than inserting that point alone. For a pair, either they occupy the same
    slot (price both orders), or the second contact costs at least its cheapest
    insertion in any slot. Only discard a slot when BOTH possibilities exceed
    the surplus of an already feasible whole tour. This is not a beam search.
    """
    n = len(contacts)
    if n <= WINDOW:
        return interleave(at, stations, contacts, limit=max(1, n))
    points = [c.aim for c in contacts]
    anchors = [at] + list(stations)
    m = len(anchors)
    distance = [[abs(a - p) for p in points] for a in anchors]
    legs = [abs(b - a) for a, b in zip(anchors, anchors[1:])]
    baseline = sum(legs)
    pair = [[abs(p - q) for q in points] for p in points]

    def upper_bound(order):
        path = list(anchors)
        for p in order:
            d = [abs(p - a) for a in path]
            extra = [d[i] + d[i + 1] - abs(path[i] - path[i + 1])
                     for i in range(len(path) - 1)] + [d[-1]]
            path.insert(extra.index(min(extra)) + 1, p)
        return sum(abs(a - b) for a, b in zip(path, path[1:])) - baseline

    isolated_first = sorted(points, key=lambda p: min(abs(p - a) for a in anchors),
                            reverse=True)
    # Enlarge the bound, never tighten it for floating-point roundoff.
    bound = min(upper_bound(points), upper_bound(points[::-1]),
                upper_bound(isolated_first)) + 1.e-6 * max(1., baseline * .01)
    single = [[distance[i][p] + distance[i + 1][p] - legs[i] if i + 1 < m
               else distance[i][p] for p in range(n)] for i in range(m)]
    cheapest = [min(row[p] for row in single) for p in range(n)]
    first, last, slots = [m] * n, [-1] * n, []
    for i in range(m):
        possible = 0
        for p in range(n):
            if single[i][p] > bound:
                continue
            for q in range(n):
                if q == p or single[i][p] + cheapest[q] <= bound:
                    continue
                if i + 1 == m:
                    together = min(distance[i][p], distance[i][q]) + pair[p][q]
                else:
                    together = (pair[p][q] - legs[i] +
                                min(distance[i][p] + distance[i + 1][q],
                                    distance[i][q] + distance[i + 1][p]))
                if together > bound:
                    break
            else:
                possible |= 1 << p
                first[p], last[p] = min(first[p], i), i
        slots.append(possible)
    if min(last) < 0:
        return interleave(at, stations, contacts, limit=n)

    after = {0: 0.}
    traces = []
    infinity = float("inf")
    for i in reversed(range(m)):
        required = sum(1 << p for p in range(n) if first[p] > i)
        free = sum(1 << p for p in range(n) if first[p] <= i <= last[p])
        possible = slots[i]
        tail, state, choices = {}, {}, {}
        onward = distance[i + 1] + [legs[i]] if i + 1 < m else [0.] * (n + 1)
        for subset in _q4_submasks(free):
            mask = subset | required
            advance = after.get(mask, infinity)
            # Four low bits identify the origin (there are at most nine).
            options = [(k, state[((mask ^ (1 << k)) << 4) | k])
                       for k in _q4_bits(mask & possible)]
            for origin in _q4_bits(possible & ~mask) + (n,):
                best = onward[origin] + advance
                selected = n  # prefer advancing the station in an exact tie
                row = distance[i] if origin == n else pair[origin]
                for k, follow in options:
                    trial = row[k] + follow
                    if trial < best:
                        best, selected = trial, k
                key = (mask << 4) | origin
                if origin == n:
                    tail[mask] = best
                else:
                    state[key] = best
                if selected != n:
                    choices[key] = selected
        after = tail
        traces.append(choices)

    mask = (1 << n) - 1
    if not after.get(mask, infinity) < infinity:
        return interleave(at, stations, contacts, limit=n)
    tour = []
    for i, choices in enumerate(reversed(traces)):
        origin = n
        while mask:
            k = choices.get((mask << 4) | origin, n)
            if k == n:
                break
            tour.append(contacts[k])
            mask ^= 1 << k
            origin = k
        if i < len(stations):
            tour.append(stations[i])
    return tour if not mask else interleave(at, stations, contacts, limit=n)


def q4_interleave(at, stations, contacts):
    """Price a few known contacts beyond the nearest four on the next survey legs.

    No extra targets are invented and this changes only visit order. When
    there are more than eight, keep the nearest four and the four cheapest to
    insert on the first one or two remaining survey legs. Pending contacts
    outside the window remain in the pilot and are reconsidered normally.
    """
    candidates = list(contacts)
    if not stations or len(candidates) <= WINDOW:
        return interleave(at, stations, candidates, limit=WINDOW)
    candidates.sort(key=lambda c: abs(c.aim - at))
    if len(candidates) > 8:
        prefix = [at] + list(stations[:2])
        legs = [(a, b, abs(a - b)) for a, b in zip(prefix, prefix[1:])]
        others = sorted(candidates[WINDOW:], key=lambda c: min(
            abs(c.aim - a) + abs(c.aim - b) - length for a, b, length in legs))
        candidates = candidates[:WINDOW] + others[:8 - WINDOW]
    return _q4_pruned_interleave(at, stations, candidates)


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


def _common_emission_direction(positive, negative):
    """Necessary for all positive and all in-range negative stations.

    A legal unit heading u has u.(yes-no) >= -1.5e-9 m for every pair:
    the simulator's inclusive radio boundary permits a 1e-12 relative
    tolerance. Use a much looser 0.00001 m, so roundoff can only keep a read.
    """
    intervals = [(-pi, pi)]
    for yes in positive:
        for no in negative:
            d = yes - no
            if abs(d) < .0001:
                continue
            a = phase(d)
            # For 0 <= x <= .1, asin(x) <= 1.01*x.
            half = pi/2 + 1.01e-5/abs(d) + 1.e-10
            intervals = [(max(l, a+k-half), min(h, a+k+half))
                         for l, h in intervals for k in (-tau, 0., tau)
                         if max(l, a+k-half) <= min(h, a+k+half)]
            if not intervals:
                return False
    return True


def _known_silent(c, site, planned_channel):
    """Prove a read silent using only earlier observations; otherwise read."""
    if not c.absent or not c.poly:
        return False
    if c.question == 3:
        # Squared-distance differences are affine. If every possible source
        # is closer to an earlier miss than to this site, its same radio
        # radius cannot cover this site. No probabilistic inference is used.
        for old in c.absent:
            normal = old - site
            mid = .5*(old+site)
            tolerance = .0004*abs(normal)
            # Check the tentative aim first only as a cheap negative gate.
            if dot(c.aim-mid, normal) <= tolerance:
                continue
            if all(dot(x-mid, normal) > tolerance for x in c.poly):
                return True
        return False

    if c.channel != planned_channel or c.location_mass(c.aim, site) > .001:
        # These gates only keep real reads. They never certify absence.
        return False
    positive = [*c.positive, site]

    def excluded(poly, may_split):
        forced = []
        for old in c.absent:
            inside = all(abs(x-old) < MIN_RECEPTION-.001 for x in poly)
            if not inside:
                for yes in positive:
                    d = yes-old
                    if abs(d) < .0001:
                        continue
                    m = .5*(yes+old)
                    if all(dot(x-m, d) < -.0004*abs(d) for x in poly):
                        inside = True
                        break
            if inside:
                forced.append(old)
        # An omnidirectional source cannot have an in-range miss. A directed
        # one needs one common heading for every positive and every such miss.
        if forced and not _common_emission_direction(positive, forced):
            return True
        if not may_split:
            return False
        v = max((x-y for x in poly for y in poly), key=abs)
        if abs(v) < 35:
            return False
        u = v/abs(v)
        t = [dot(x,u) for x in poly]
        m = .5*(min(t)+max(t))*u
        left, right = clip(poly,m,u,.0001), clip(poly,m,-u,.0001)
        return bool(left and right and excluded(left,False) and excluded(right,False))

    return excluded(c.poly, True)


_CAMERA_GUARD_AXES = tuple(rect(1., tau*i/16) for i in range(16))


def _proved_camera_miss(c, site, misses):
    """Return True only if an entire proposed camera disk is impossible."""
    if site in misses:
        return True
    if c is None or len(c.poly) < 3:
        return False
    end = [p for p in misses if abs(p-site) < 40.001]
    # A plausible sample can retain a test, but NEVER proves it empty.
    def plausible(x):
        if x == site:
            sides = [((b-a).conjugate()*(x-a)).imag/(abs(b-a) or 1.)
                     for a,b in zip(c.poly,c.poly[1:]+c.poly[:1])]
            if min(sides) < -.0001 and max(sides) > .0001:
                return False
        return (abs(x-site) <= 20.00001 and all(abs(x-p) >= 19.9999 for p in end)
                and c.location_mass(x) > 0.00001)
    if any(plausible(x) for x in [c.aim, site, *c.poly]):
        return False
    part = c.poly
    for u in _CAMERA_GUARD_AXES:
        # Circumscribed, outward-rounded polygon, not an inscribed disk.
        part = clip(part, site, u, 20.001)
        if not part:
            return True
    if not end and not c.absent:
        return False
    def empty(p, depth):
        if any(all(abs(x-h) < 19.9999 for x in p) for h in end):
            return True
        # If a miss is always within minimum range or always closer than a
        # positive observation, it must have been in range. Squared-distance
        # differences are affine, so the vertex tests hold on the whole cell.
        neg = [h for h in c.absent if all(abs(x-h) < 999.9999 for x in p)
               or any(all(abs(x-h) < abs(x-g)-.00015 for x in p)
                      for g in c.positive)]
        if neg:
            if c.question == 3 or not _common_emission_direction(c.positive, neg):
                return True
            # For the correct heading, project this convex cell onto it.
            # A possible source projects between two extremal vertices. At
            # least one such pair must admit a common separating heading.
            if not any(_common_emission_direction([*c.positive, hi], [*neg, lo])
                       for lo in p for hi in p):
                return True
        if depth == 0 or plausible(sum(p)/len(p)):
            return False
        axis = max((x-y for x in p for y in p), key=abs)
        if abs(axis) < .06:
            return False
        axis /= abs(axis)
        t = [dot(x, axis) for x in p]
        m = axis*(max(t)+min(t))*.5
        a, b = clip(p,m,axis,.00001), clip(p,m,-axis,.00001)
        return bool(a and b and empty(a,depth-1) and empty(b,depth-1))
    return empty(part, 3)


_RECEIPT_NORMALS = tuple(rect(1., tau * i / 20) for i in range(20))


def _must_be_in_range(patch, positives, receiver):
    """Every possible source needs at least the range of its farthest positive."""
    if all(abs(x - receiver) < MIN_RECEPTION - .002 for x in patch):
        return True
    far = patch
    for p in positives:
        d = receiver - p
        if abs(d) < .0002:
            return False
        # Retain the region where receiver could be farther than p.
        far = clip(far, (p + receiver) / 2, d / abs(d), .0007)
        if not far:
            return True
    return all(abs(x - receiver) < MIN_RECEPTION - .002 for x in far)


def _contradictory_receiver_cones(patch, positives, negatives, depth):
    if len(patch) < 3:
        return False
    forced = [n for n in negatives if _must_be_in_range(patch, positives, n)]
    if not forced:
        return False
    sides = {}

    def side(a, b):
        # The sign of cross(a-x,b-x) is affine in candidate source x.
        # Test all polygon vertices and leave both angular/position slack.
        if (a, b) not in sides:
            d = b - a
            if abs(d) < .0002:
                return 0
            u = d / abs(d)
            h = [((x - a) * u.conjugate()).imag for x in patch]
            eps = max(.0006, .0002 / abs(d))
            sign = 1 if min(h) > eps else -1 if max(h) < -eps else 0
            sides[a, b], sides[b, a] = sign, -sign
        return sides[a, b]

    def between(a, n, b):
        sign = side(a, b)
        return sign and side(a, n) == sign and side(n, b) == sign

    # Every actually heard receiver lies in one front half-plane, and
    # every forced in-range miss lies strictly behind its dividing line.
    if any(between(a, n, b) for a, b in combinations(positives, 2) for n in forced):
        return True
    if any(between(a, p, b) for a, b in combinations(forced, 2) for p in positives):
        return True

    def turn(a, b, x):
        d = b - a
        if abs(d) < .0002:
            return 0
        v = ((x - a) * (d / abs(d)).conjugate()).imag
        eps = max(.0006, .0002 / abs(d))
        return 1 if v > eps else -1 if v < -eps else 0

    for a, b in combinations(positives, 2):
        for n, m in combinations(forced, 2):
            if (turn(a, b, n) * turn(a, b, m) == -1
                    and turn(n, m, a) * turn(n, m, b) == -1):
                return True
    if not depth:
        return False
    d = max((x - y for x, y in combinations(patch, 2)), key=abs)
    if abs(d) < 7.:
        return False
    u = d / abs(d)
    projections = [dot(x, u) for x in patch]
    middle = u * (min(projections) + max(projections)) / 2
    left = clip(patch, middle, u, .00033)
    right = clip(patch, middle, -u, .00033)
    return bool(left and right and
                _contradictory_receiver_cones(left, positives, negatives, depth - 1) and
                _contradictory_receiver_cones(right, positives, negatives, depth - 1))


def _proved_first_fix_silence(c, site):
    if (c is None or c.question != 4 or c.measurements != 1 or not c.absent
            or not 3 <= len(c.poly) <= 12):
        return False
    positives = [*c.positive, site]
    if any(abs(p - n) < .00021 for p in positives for n in c.absent):
        return False
    # One plausible witness vetoes the shortcut. A zero numerical
    # likelihood is never, by itself, a reason to skip a real observation.
    if any(c.location_mass(x, site) > 1.e-8 for x in (c.aim, *c.poly)):
        return False
    patch = c.poly
    for center, radius in [(site, MAX_RECEPTION + .002), (0j, ARENA_RADIUS + .002),
                           *((p, MAX_RECEPTION + .002) for p in c.positive)]:
        if all(abs(x - center) < radius for x in patch):
            continue
        for u in _RECEIPT_NORMALS:
            patch = clip(patch, center, u, radius)
            if not patch:
                return False
    return _contradictory_receiver_cones(patch, positives, c.absent, 2)


def _proved_picture_union(c, site, misses):
    """Several strictly empty camera disks can jointly cover a new picture."""
    if c is None or c.question != 4 or len(misses) < 3 or len(c.poly) < 3:
        return False
    neighbors = list(dict.fromkeys(z for z in misses if abs(z - site) < 40.002))
    if len(neighbors) < 2:
        return False
    if (abs(c.aim - site) < 20.001 and all(abs(c.aim - z) > 19.999 for z in neighbors)
            and c.location_mass(c.aim) > .00001):
        return False
    patch = c.poly
    for u in _RECEIPT_NORMALS:
        patch = clip(patch, site, u, IDENTIFY_RADIUS + .001)
        if not patch:
            return True
    for center, radius in [(0j, ARENA_RADIUS + .002),
                           *((p, MAX_RECEPTION + .002) for p in c.positive)]:
        if all(abs(x - center) < radius for x in patch):
            continue
        for u in _RECEIPT_NORMALS[::2]:
            patch = clip(patch, center, u, radius)
            if not patch:
                return True
    radius = IDENTIFY_RADIUS - .0008
    if any(all(abs(x - z) >= radius for z in neighbors) for x in patch):
        return False
    if any(all(abs(x - z) < radius for x in patch) for z in neighbors):
        return True
    # In the cell nearest a particular old camera, its farthest possible
    # point is a polygon vertex. Cells expand and empty disks shrink.
    for a in neighbors:
        cell = patch
        for b in neighbors:
            if b == a:
                continue
            d = b - a
            if abs(d) < .000001:
                return False
            cell = clip(cell, (a + b) / 2, d / abs(d), .0002)
            if not cell:
                break
        if any(abs(x - a) >= radius - .0001 for x in cell):
            return False
    return True


def _camera_samples(c, misses):
    """Quadrature of the public contact polygon. Only prices an optional look."""
    key = (tuple(c.poly), tuple(c.positive), tuple(c.absent))
    cached = getattr(c, "_camera_cache", None)
    if cached is None or cached[0] != key:
        p = c.poly
        axis = max((x-y for x in p for y in p), key=abs)
        if abs(axis) < 8.:
            return []
        axis /= abs(axis)
        center = sum(p)/len(p)
        local = [(x-center)/axis for x in p]
        samples = []
        for lo, hi, y in strip_bands(local, 5):
            n = max(2, min(36, ceil((hi-lo)/6.)))
            for j in range(n):
                x = center+axis*complex(lo+(hi-lo)*(j+.5)/n, y)
                if abs(x) > ARENA_RADIUS+.001:
                    continue
                mass = c.location_mass(x)*(hi-lo)/n
                if mass > 0.:
                    samples.append((x, mass))
        c._camera_cache = key, samples
    else:
        samples = cached[1]
    return [(x, w) for x, w in samples
            if not any(abs(x-z) < IDENTIFY_RADIUS-.000001 for z in misses)]


def _camera_intercept(c, a, p, misses, radio=False, switched=False):
    """Optionally try the camera on the way to a real planned action.

    A failed camera never cancels that action or clips the safety polygon.
    The candidates and the gain estimate below only decide whether to pay
    for the extra look. The simulator supplies every identification itself.
    """
    length = abs(p-a)
    if ((not radio and length < 14.) or
            max(abs(x-p) for x in c.poly) > 300.):
        return None
    if length < 25. and all(abs(x-p) < 20.00001 for x in c.poly):
        return None
    axis = (p-a)/length if length > .00001 else 1.
    samples = _camera_samples(c, misses)
    if not samples:
        return None
    weight = sum(w for x, w in samples)
    offsets = {0.} if radio else set()
    spans = []
    for x, w in samples:
        d = (x-p)/axis
        if abs(d.imag) > IDENTIFY_RADIUS:
            continue
        cap = sqrt(max(0., IDENTIFY_RADIUS**2-d.imag**2))
        lo, hi = -d.real-cap, -d.real+cap
        start, end = max(4., lo), min(length, hi)
        if end >= start:
            offsets.update((min(length, round(end, 5)),
                            min(length, round(start+.15, 5))))
        spans.append((x, w, lo, hi))
    offsets = sorted(offsets)
    if not offsets:
        return None
    places = [p-axis*d for d in offsets]
    gains = [0.]*len(offsets)
    # Each sample can contribute only on a closed interval along the leg.
    # The final metric test uses world coordinates even at grazing incidence.
    from bisect import bisect_left, bisect_right
    for x, w, lo, hi in spans:
        delta = abs(p-x)
        credit = (25.+5.*switched if radio else (15. if delta > 20.00001 else 0.))
        for i in range(bisect_left(offsets, lo-.000001),
                       bisect_right(offsets, hi+.000001)):
            dx = abs(x-places[i])
            if dx <= IDENTIFY_RADIUS-.00001:
                gains[i] += w*(15.+offsets[i]+delta-dx+credit)
    best, chosen = 15.4, None
    for z, gain in zip(places, gains):
        if gain/weight > best and not any(abs(z-old)<.0000001 for old in misses):
            best, chosen = gain/weight, z
    return chosen


def _look_weight_rows(contact, start, axis, polygon, misses, n_bands, offset):
    """Integrate the positional belief over the current uncertainty strip. Real failed camera disks carry no weight."""
    rows = []
    flat = []
    for lo, hi, y in strip_bands(polygon, n_bands):
        count = max(2, min(50, ceil((hi - lo) / 5.0)))
        step = (hi - lo) / count
        xs = []
        weights = []
        for i in range(count):
            z = complex(lo + (hi - lo) * (i + offset) / count, y)
            world = start + axis * z
            if any((abs(world - p) < IDENTIFY_RADIUS - 1e-07 for p in misses)):
                continue
            weight = contact.location_mass(world) * step
            if weight > 0:
                xs.append(z.real)
                weights.append(weight)
                flat.append((z, weight))
        if xs:
            rows.append((y, xs, weights))
    return (rows, flat)


def _look_center_candidates(flat, at, base):
    """Propose independent two-dimensional centers from pairs of weighted points and from the incoming approach."""
    sorted_ids = sorted(range(len(flat)), key=lambda k: flat[k][0].real)
    cumulative = []
    mass = 0.0
    for i in sorted_ids:
        mass += flat[i][1]
        cumulative.append(mass)
    selected = sorted({sorted_ids[min(len(flat) - 1, bisect_left(cumulative, (h + 0.5) * mass / 16))] for h in range(16)})
    representatives = [flat[i][0] for i in selected]
    candidates = list(base) + representatives + [sum((w * z for z, w in flat)) / mass]
    for i, p in enumerate(representatives):
        for q in representatives[:i]:
            d = abs(p - q)
            if 0.5 < d < 39.98:
                m = (p + q) * 0.5
                offset = (p - q) / d * 1j * sqrt(max(0.0, 19.97 ** 2 - 0.25 * d * d))
                candidates.extend((m, m + offset, m - offset))
    for p in representatives:
        incoming = at - p
        d = abs(incoming)
        if d > 1:
            candidates.extend((p + incoming / d * t for t in (8.0, 14.0, 19.7)))
    unique = []
    keys = set()
    for z in candidates:
        key = (round(z.real * 1.5), round(z.imag * 1.5))
        if key not in keys:
            unique.append(z)
            keys.add(key)
    return unique


def _look_center_prices(bands, at, sites, positions):
    """Price one extra real camera attempt with both full fallback orders. The integral estimates cost; it never certifies coverage."""
    tails = (sites, sites[1:] + sites[:1])
    paths = []
    for tail in tails:
        prev = tail[0]
        s = 0.0
        cumulative = []
        for z in tail:
            s += abs(z - prev) + 15.0
            cumulative.append(s)
            prev = z
        paths.append((tail, cumulative))
    mass = 0.0
    old_totals = [0.0, 0.0]
    prepared = []
    for y, xs, weights in bands:
        base_rows = []
        for x, w in zip(xs, weights):
            p = complex(x, y)
            mass += w
            v = []
            for k, (tail, cumulative) in enumerate(paths):
                for i, q in enumerate(tail):
                    d = abs(q - p)
                    if d <= IDENTIFY_RADIUS - 1e-06:
                        cost = cumulative[i] + d
                        break
                else:
                    cost = cumulative[-1] + abs(p - tail[-1]) + 40.0
                v.append(w * cost)
                old_totals[k] += w * cost
            base_rows.append(v)
        prepared.append((y, xs, weights, base_rows))
    base = abs(at - sites[0]) + old_totals[0] / mass
    scored = [[], []]
    for z in positions:
        hits = pickup_distance = covered_first = covered_rotated = 0.0
        for y, xs, w, old_costs in prepared:
            dy = abs(z.imag - y)
            if dy > IDENTIFY_RADIUS - 1e-06:
                continue
            dx = sqrt(max(0.0, (IDENTIFY_RADIUS - 1e-06) ** 2 - dy ** 2))
            lo = bisect_left(xs, z.real - dx - 1e-07)
            hi = bisect_right(xs, z.real + dx + 1e-07)
            for i in range(lo, hi):
                dist = abs(z - complex(xs[i], y))
                if dist <= IDENTIFY_RADIUS - 1e-06:
                    hits += w[i]
                    pickup_distance += w[i] * dist
                    covered_first += old_costs[i][0]
                    covered_rotated += old_costs[i][1]
        first = abs(at - z) + 15.0
        for k, covered in enumerate((covered_first, covered_rotated)):
            w = abs(z - tails[k][0])
            cost = first + w + old_totals[k] / mass - (w * hits + covered - pickup_distance) / mass
            scored[k].append((base - cost, z, k))
    return scored[0] + scored[1]


def _free_look_row(contact, start, axis, polygon, sites, at, misses):
    """Use two independently spaced quadratures; require a positive gain on both before modifying the search order."""
    if not 2 <= len(sites) <= 12:
        return None
    bands, samples = _look_weight_rows(contact, start, axis, polygon, misses, 7, 0.5)
    if len(samples) < 4:
        return None
    candidates = _look_center_candidates(samples, at, sites)
    candidates = [z for z in candidates if abs(z - sites[0]) > 1.3 and all((abs(start + axis * z - p) > 1.3 for p in misses))]
    if not candidates:
        return None
    shortlist = [v for v in sorted(_look_center_prices(bands, at, sites, candidates), key=lambda v: -v[0])[:7] if v[0] > 0.75]
    if not shortlist:
        return None
    fine_bands, fine_samples = _look_weight_rows(contact, start, axis, polygon, misses, 11, 0.37)
    if len(fine_samples) < 4:
        return None
    fine_prices = {(z, order): v for v, z, order in _look_center_prices(fine_bands, at, sites, [z for _, z, order in shortlist])}
    score, z, order = max(shortlist, key=lambda v: min(v[0], fine_prices[v[1], v[2]]))
    gain = min(score, fine_prices[z, order])
    if gain < 0.75:
        return None
    tail = sites if order == 0 else sites[1:] + sites[:1]
    return ([z] + [s for s in tail if s != z], gain)



_FIRST_BEARING_SLOPE = tan(radians(1.0002))  # widen the true 1-degree wedge


def _opposed_receiver_depth(a, b, slopes):
    """After an initial genuine bearing at zero, bound depth after two misses.

    A possible source is x*(1+i*k), where k is in the measured wedge. Beyond
    the returned depth, its segment to zero crosses the segment [a,b] and both
    receivers are closer to it than zero. At least one receiver must then be
    inside both its radio range and its emitting half-plane. This remains true
    with the simulator's relative boundary tolerance by the triangle inequality.
    Refuse tangent or backward configurations instead of relying on equality.
    """
    if min(a.real, b.real) <= 1.:
        return None
    if (a.imag-slopes[0]*a.real) * (a.imag-slopes[1]*a.real) <= 0.:
        return None
    depths = []
    for k in slopes:
        f, g = a.imag-k*a.real, b.imag-k*b.real
        if f*g >= 0. or min(abs(f),abs(g)) < .045:
            return None
        depths.append(a.real + (f/(f-g))*(b.real-a.real))
    # Both intersection depth (fractional-linear in k) and the required
    # squared-distance inequality attain their extremes at wedge endpoints.
    for z in (a,b):
        d = min(z.real+k*z.imag for k in slopes)
        if d <= .1:
            return None
        depths.append(abs(z)**2/(2*d))
    return max(depths) + .013


def _second_after_silence(c, a, original, depth, far):
    """Price only the other side of a pair, after the FIRST real receiver missed.

    The weighted points only decide where the robot will listen. The actual
    signal is always paid and the sole allowed double-miss inference is the
    geometric depth returned by _opposed_receiver_depth.
    """
    if c.measurements != 1 or far < 55.:
        return original, depth
    u, o = c.axis, c.origin
    loc = [(z-o)/u for z in c.poly]
    slopes = (-_FIRST_BEARING_SLOPE, _FIRST_BEARING_SLOPE)
    if min(z.real for z in loc) > 1.:
        lo = max(slopes[0], min(z.imag/z.real for z in loc)-.000005)
        hi = min(slopes[1], max(z.imag/z.real for z in loc)+.000005)
        if lo < hi:
            slopes = lo, hi
    if _opposed_receiver_depth(a,original,slopes) is None:
        return original, depth
    samples = _camera_samples(c, ())
    if len(samples) < 2:
        return original, depth
    total = sum(w for _,w in samples)
    cumulative, accum = [], 0.
    for _,w in samples:
        accum += w
        cumulative.append(accum)
    points = [samples[bisect_left(cumulative,(i+.5)*total/20)][0] for i in range(20)]
    belief = [(z,(z-o)/u,c.location_mass(z)) for z in points]

    def price(b, cut):
        receiving = o+u*b
        value = 0.
        for z, local, mass in belief:
            visible = min(1., c.location_mass(z,receiving)/max(1.e-10,mass))
            distance = abs(z-receiving)
            if distance <= IDENTIFY_RADIUS:
                value += distance+15.
                continue
            side = max(1.,abs((local.conjugate()*b).imag)/max(1.e-8,abs(local)))
            p, q = sorted((abs(local)*abs(local.real-b.real),distance**2),reverse=True)
            error = ANGLE*(p*.5+q*q/max(.001,6*p))/side
            on = .57*min(error,185.)+.42*max(0.,min(error-21.,105.))
            off = 34.+.18*min(cut,700.)+.29*min(distance,380.)
            value += distance + visible*on + (1.-visible)*off
        return abs(b-a)+value/len(belief)

    baseline = price(original,depth)
    best, pick, bound = baseline, original, depth
    sign = 1 if original.imag > 0 else -1
    for fraction in (.63,.77,.89,.96,1.04,1.13,1.26,1.43):
        x = a.real*fraction
        if not 8. < x < far*.96:
            continue
        for width in (.45,.80,1.28,1.85):
            y = max(1.25+_FIRST_BEARING_SLOPE*x, abs(original.imag)*width)
            b = complex(x,sign*y)
            if abs(a-b)>620. or abs(b-original)<4. or o+u*b in c.seen:
                continue
            cut = _opposed_receiver_depth(a,b,slopes)
            if cut is None or cut > min(far*.91,depth*1.23):
                continue
            value = price(b,cut)+.75*max(0.,cut-depth)+.4*(abs(a-b)-abs(a-original))
            if value < best:
                best,pick,bound = value,b,cut
    return (pick,bound) if best < baseline-6. else (original,depth)


def _remaining_polygon(poly, misses):
    """Outer bound on locations left by the unsuccessful camera attempts.

    Cutting an open disk out of a convex polygon leaves extreme points
    only on polygon edges. A point in the polygon interior, even on the
    circle, is bracketed by a short tangent segment outside the open disk.
    Keep surviving vertices and both crossings per edge, in boundary order.
    Convexifying after each cut may retain extra locations, which is safe.
    """
    radius = IDENTIFY_RADIUS - .0002
    for center in misses:
        if len(poly) < 3:
            break
        remaining = []
        for i, b in enumerate(poly):
            a = poly[i-1]
            length = abs(b-a)
            if length > 1.e-7:
                u = (b-a)/length
                local = (center-a)/u
                if abs(local.imag) < radius:
                    gap = sqrt(radius**2-local.imag**2)
                    for t in (local.real-gap, local.real+gap):
                        if 0 < t < length:
                            remaining.append(a+t*u)
            if abs(b-center) >= radius:
                remaining.append(b)
        if not remaining:
            return poly
        poly = remaining
    return poly


def _terminal_picture(poly, misses, at):
    """One more real picture after two real misses, before buying a bearing.

    The remaining polygon encloses all possible food positions. Candidate
    camera centres come from the intersections of the 20 m disks about its
    vertices; each candidate is verified against every vertex. The bound
    also uses that the most recent picture, at the current spot, missed.
    """
    if len(misses) < 2 or abs(misses[-1] - at) > .00001 or len(poly) < 3:
        return None
    left = _remaining_polygon(poly, misses)
    if not left or max(abs(v-w) for v in left for w in left) > 39.992:
        return None
    middle = sum(left) / len(left)
    choices = [middle]
    radius = 19.995
    for v, w in combinations(left, 2):
        line = w-v
        distance = abs(line)
        if distance < .00001 or distance > 2*radius:
            continue
        half = (v+w)/2
        step = (1j*line/distance) * sqrt(max(0.,radius**2-(distance/2)**2))
        choices.extend((half-step,half+step,half))
    feasible = [b for b in choices if all(abs(v-b) < 19.998 for v in left)]
    if not feasible:
        return None
    feasible.extend(early_identification(at,b,left) for b in feasible[:5])
    heading = middle-at
    units = () if abs(heading)<.001 else tuple(
        heading/abs(heading)*rect(1.,a) for a in (0.,-.18,.18,-.39,.39))
    best, stop = 24.96, None  # the next physical radio would cost 5 s = 25 m
    for b in feasible:
        far = max(abs(v-b) for v in left)
        if far >= 19.998 or all(abs(v-b) <= 20.00002 for v in poly):
            continue
        # For any possible x in conv(left), -|x-at| <= -u.(x-at).
        # The remaining function is convex; the maximum is at a vertex.
        debt = far-19.999
        for u in units:
            debt = min(debt, max(abs(v-b)-dot(u,v-at) for v in left))
        price = abs(at-b) + debt + .01
        if price < best:
            best, stop = price, b
    return stop


def _pickup_pose(c, at, stop, misses):
    """Minimize expected travel subject to covering all remaining vertices."""
    left = _remaining_polygon(c.poly, misses) if misses else c.poly
    radius = IDENTIFY_RADIUS - 1.e-6
    if any(abs(z-stop) > radius for z in left):
        return stop
    points = _camera_samples(c, misses)
    total = sum(w for x, w in points)
    if not total:
        return stop
    def cost(p):
        return abs(at-p) + sum(abs(x-p)*w for x,w in points) / total

    # Search both sides of the original approach. Every feasible pose
    # sees all vertices, hence the entire convex polygon.
    base = cost(stop)
    best = base
    chosen = stop
    axis = (at-stop)/abs(at-stop)
    for offset in (0., 1., -1., 2., -2., 4., -4., 7., -7.):
        mid = stop + axis*offset*1j
        z = early_identification(at, mid, left)
        if z == stop or any(abs(x-z)>radius for x in left):
            continue
        value = cost(z)
        if value < best:
            chosen, best = z, value
    return chosen if best + .08 < base else stop


class Pilot:
    def __init__(self, robot, question):
        self.bot = robot
        self.q = question
        self.at = complex(*robot.position())
        self._real_at = self.at
        self._unpaid_camera_leg = False
        self._order_channel = robot.channel()
        self._camera_misses = {}
        self._actual_picture_misses = {}
        self._free_looks = {}
        self._pre_optic = set()
        self._pre_radio = set()
        self._paid_quiet = set()
        self.unknown = set(CHANNELS)
        self.contacts = {}
        self.scans = []
        self.departed = -1
        self.moved_inner = -2

    def move(self, z):
        # Plan freely between observations. Travel to each real action from
        # the previous real action; no sensor can observe an intermediate bend.
        self.at = z

    def _arrive(self):
        self._q3_quiet_rejoin = False
        if self._real_at != self.at or self._unpaid_camera_leg:
            self.bot.move((self.at.real, self.at.imag))
            self._real_at = self.at
            self._unpaid_camera_leg = False

    def _read(self, ch):
        self._order_channel = ch
        transfer = getattr(self, "_q3_incoming_sweep", None)
        if transfer is not None and not transfer[2] and ch in self.unknown and self.at == transfer[0]:
            nominal, earlier, _ = transfer
            self.bot.move((earlier.real, earlier.imag))
            reading = self.bot.listen(ch)
            # The proved implication is one-way: a real miss implies a
            # nominal miss. A positive must be genuinely re-read at nominal.
            self._real_at = nominal
            self._unpaid_camera_leg = True
            if reading.kind == "absent":
                return reading
            transfer[2] = True
        if self.q == 4 and _proved_first_fix_silence(self.contacts.get(ch), self.at):
            self._real_at = self.at
            self._unpaid_camera_leg = True
            return Reading("absent")
        self._arrive()
        reading = self.bot.listen(ch)
        if self.q == 4 and reading.kind == "absent":
            self._paid_quiet.add((ch,self.at))
        return reading

    def identify(self, ch):
        c = self.contacts.get(ch)
        original = self.at
        misses = self._camera_misses.setdefault(ch, [])
        if c is not None and ch not in self._pre_optic and original != self._real_at:
            site = _camera_intercept(c, self._real_at, original, misses)
            if site is not None:
                self._pre_optic.add(ch)
                self.at = site
                if self._identify_here(ch):
                    return True
                misses.append(site)
                self.at = original
        result = self._identify_here(ch)
        if not result:
            misses.append(original)
        return result

    def _paid_picture(self, ch):
        loc = self.bot.identify(ch)
        if loc is None:
            at = complex(*self.bot.position())
            misses = self._actual_picture_misses.setdefault(ch, [])
            if not misses or abs(misses[-1]-at) > .00001:
                misses.append(at)
                del misses[:-4]
        return loc

    def _picture_before_bearing(self, c):
        misses = self._actual_picture_misses.get(c.channel, ())
        if (len(misses) < 2 or c.measurements < 2 or self.at in c.seen
                or abs(misses[-1]-self.at) > .00001
                or abs(complex(*self.bot.position())-self.at) > .00001
                or _known_silent(c,self.at,self._order_channel)
                or (self.q == 4 and _proved_first_fix_silence(c,self.at))):
            return False
        old = self.at
        z = _terminal_picture(c.poly,misses,old)
        if z is None:
            return False
        self.move(z)
        self._arrive()
        loc = self._paid_picture(c.channel)
        if loc is None:
            # No inference about an unknown channel or a completed pickup:
            # even an unexpected numeric borderline resumes the genuine read.
            self.move(old)
            self._arrive()
            return False
        self.move(complex(*loc))
        self._arrive()
        if not self.bot.eat(c.channel):
            raise RuntimeError("terminal picture did not lead to collection")
        self.contacts.pop(c.channel, None)
        return True

    def _identify_here(self, ch):
        # If a camera image is provably empty, keep the original decision pose,
        # but go directly to the next paid observation or bite. Its pose,
        # tuning and result stay unchanged; the triangle inequality ensures
        # taking this shortcut cannot add travel.
        c = self.contacts.get(ch)
        misses = self._camera_misses.get(ch, ())
        if _proved_camera_miss(c, self.at, misses) or (self.q == 4 and _proved_picture_union(c, self.at, misses)):
            self._real_at = self.at
            self._unpaid_camera_leg = True
            return False
        loc = None
        if self.q == 4 and c is not None and len(c.poly) >= 3:
            at = complex(*self.bot.position())
            stop = self.at
            if abs(at-stop) > .01:
                z = _pickup_pose(c, at, stop, misses)
                if z != stop:
                    self.move(z)
                    self._arrive()
                    loc = self._paid_picture(ch)
                    if loc is None:
                        self.move(stop)
        if loc is None:
            self._arrive()
            loc = self._paid_picture(ch)
        if loc is None:
            return False
        self.move(complex(*loc))
        self._arrive()
        if not self.bot.eat(ch):
            raise RuntimeError("identification did not lead to collection")
        self.contacts.pop(ch, None)
        return True

    def probe(self, c, station_queue=None):
        if self.at in c.seen:
            return False
        silent = _known_silent(c, self.at, self._order_channel)
        if (not silent and station_queue is None and c.channel not in self._pre_radio):
            original = self.at
            misses = self._camera_misses.setdefault(c.channel, [])
            site = _camera_intercept(c, self._real_at, original, misses,
                                     radio=True, switched=self._order_channel != c.channel)
            if site is not None:
                self._pre_radio.add(c.channel)
                self.at = site
                if self._identify_here(c.channel):
                    return True
                misses.append(site)
                self.at = original
        c.seen.add(self.at)
        if silent:
            # Preserve the baseline's logical scheduling order without
            # physically changing frequency or inventing a measured bearing.
            self._order_channel = c.channel
            r = None
        else:
            r = self._read(c.channel)
        if r is not None and r.kind == "strong":
            if station_queue is not None:
                station_queue[0].append(c.channel)
            elif not self.identify(c.channel):
                raise ArithmeticError("strong hit outside identification range")
        elif r is not None and r.kind == "bearing":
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
        return r is not None and r.kind != "absent"

    def opportunistic(self, station_queue=None):
        """Use side views along existing legs rather than making a new trip."""
        active = self._order_channel
        # Keep the currently tuned channel first. Of the rest, finish on
        # a broad Q4 fix: it may be due another reading on the next leg.
        for c in sorted(self.contacts.values(),
                        key=lambda x: (x.channel != active, x.error if self.q == 4 else 0.)):
            if len(c.seen) > 3 or self.at in c.seen:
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
                    if self.q != 4 or c.useful_side_read(self.at):
                        self.probe(c, station_queue)
                continue
            if abs(across.imag) < min(60, abs(c.aim - self.at) * 0.19):
                continue
            if abs(self.at - c.aim) > 1110 and abs(across) > 370:
                continue
            if self.q == 3 and len(self.scans) > 1:
                # Before a side read, ask how much a sightline through the
                # provisional aim would tighten the range. A poor forecast
                # only defers this optional view. It never clips the real
                # polygon, cancels a station or marks a contact as resolved.
                direction = c.aim - self.at
                if abs(direction) > 1:
                    trial = rays(c.poly, self.at, direction / abs(direction))
                    if trial and max(abs(z - c.aim) for z in trial) > 0.78 * c.error:
                        continue
            if self.q == 4 and len(self.scans) > 1 and c.side_probability(self.at) < 0.22:
                continue
            if self.q != 4 or c.useful_side_read(self.at):
                self.probe(c, station_queue)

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
        if self.departed == len(self.scans) or abs(z - self.at) <= 380:
            return False
        direction = (z - self.at) / abs(z - self.at)
        fresh = [c for c in self.contacts.values()
                 if c.measurements == 1 and abs(c.origin - self.at) < 150]
        # A straight leg aimed along an unresolved bearing gives almost no
        # parallax. If it could take us past the target, compare two small
        # side steps as well. Direct pursuit already has its own paired view.
        aligned = any(dot(direction, c.axis) > 0.86 and abs(c.aim - z) > 1
                      and abs(c.aim - self.at) < abs(z - self.at) + 250 for c in fresh)
        if not aligned and not any(abs((direction / c.axis).imag) > 0.45 for c in fresh):
            return False
        self.departed = len(self.scans)
        # A directional beacon can fall silent as the approach crosses its
        # emitting half-plane. Seek its side view slightly earlier. The side
        # score below saturates at 70 m: a larger detour often buys no gain.
        leg = abs(z - self.at)
        along = min(350, 0.32 * leg) if self.q == 3 else min(330, 0.28 * leg)
        if not aligned:
            along = self.side_distance(z, fresh, direction, leg, along)
        step = self.at + direction * along
        if aligned and self.q == 4:
            # Value only side views we can actually schedule on this leg.
            # A shorter offset is enough if it already opens the same views.
            def cost(p):
                credit = 0.
                for c in fresh:
                    view = (p - c.origin) / c.axis
                    d = abs(c.aim - p)
                    if d < 1 or abs(view.imag) < min(60, d * 0.19):
                        continue
                    if d > 1110 and abs(view) > 370:
                        continue
                    visible = c.visibility(p)
                    if visible >= 0.38:
                        credit += 70 * visible
                return abs(p - self.at) - credit + abs(p - z)

            step = min((self.at + direction * complex(along, lateral)
                        for lateral in (0, 40, -40, 80, -80)), key=cost)
        elif aligned:
            def parallax(p):
                return sum(min(70, abs(((p - c.origin) / c.axis).imag)) for c in fresh)

            step = max((step, step + 80j * direction, step - 80j * direction), key=parallax)
        self.move(step)
        self.opportunistic()
        return True

    def station(self):
        """Complete every pending channel scan before moving even for a strong hit."""
        # A logically skipped side read never changes the physical tuner.
        # Start the next full sweep on the channel actually available.
        active = self._order_channel = self.bot.channel()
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
            r = self._read(ch)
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
        when b/t >= .025. One probe must be in the emitting half-plane.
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
            desired = max(base * 0.32, z.real * 0.65 + base * 0.25)
            step = max(far * 0.16, min(far * 0.80, desired))
            offset = min(0.30 * step, max(0.025 * step, min(52, 0.11 * base)))
            if self.q == 3 and not retry:
                near = min(dot(x - c.origin, axis) for x in c.poly)
                desired = max(base * 0.40, near + (base - near) * 0.35,
                              z.real + (base - z.real) * 0.20)
                step = max(far * 0.10, min(far * 0.90, 975, desired))
                offset = min(0.30 * step, max(0.026 * step, min(33, 0.10 * base)))
            if retry:
                step = 0.67 * far
                offset = max(0.025 * step, min(0.30 * step, 18))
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
            first = complex(step, offset)
            second = complex(step, -offset)
            bound = step
            for i, receiver in enumerate((first,second)):
                far_now = max(dot(z-c.origin,axis) for z in c.poly)
                if step > far_now:
                    break  # the first miss plus earlier data already suffices
                if i and self.q == 4 and (c.channel,c.origin+axis*first) in self._paid_quiet:
                    receiver, bound = _second_after_silence(c,first,second,step,far_now)
                self.move(c.origin + axis * receiver)
                if self.probe(c):
                    self.opportunistic()
                    return
            reduced = clip(c.poly, c.origin, axis, bound + 1e-5)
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
        read = 25. if self._order_channel == c.channel else 30.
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

    def _try_free_look(self, contact, poly, centers, origin, axis):
        # This option only pays for at most two extra camera checks per bread.
        # No estimated hit is treated as a real sighting or used to stop.
        tried = self._free_looks.get(contact.channel, 0)
        if tried >= 2 or not 2 <= len(centers) <= 12:
            return centers
        at = (self._real_at - origin) / axis
        # A short, normally ordered row approached head-on usually already
        # contains a good first look. Keep it without pricing extra stops.
        # This is only a CPU shortcut, never a detection or coverage rule.
        if (at.real <= 27. and abs(centers[-1] - centers[0]) <= 40.
                and (centers[1] - centers[0]).real >= -22.
                and abs(((contact.aim - origin) / axis).imag) <= 3.):
            return centers
        proposed = _free_look_row(contact, origin, axis, poly, centers, at,
                                  self._camera_misses.get(contact.channel, ()))
        if proposed is None:
            return centers
        self._free_looks[contact.channel] = tried + 1
        return proposed[0]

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
        # A long, thin strip seen end-on needs a single forward sweep.
        # Cover equal rectangles to avoid turning back for a tiny sliver.
        # The first and last disks use all available longitudinal slack.
        if self.q == 4 and c.measurements == 1 and hi - lo < 18. and length >= 72.:
            here = (self.at-start)/u
            if here.real <= 0. and abs(here.imag) <= .24*abs(here.real):
                x0, x1 = min(z.real for z in local), max(z.real for z in local)
                half = sqrt((IDENTIFY_RADIUS-.0001)**2 - ((hi-lo)/2)**2)
                n = ceil((x1-x0)/(2*half))
                if 1 < n <= limit:
                    step = (x1-x0-2*half)/(n-1)
                    for i in range(n):
                        self.move(start + u*(x0+half+i*step))
                        if self._identify_here(c.channel):
                            return True
                    self.guarantee(c)
                    return True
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
        centers = list(centers)
        if self.q == 4:
            centers = self._try_free_look(c, local, centers, start, u)
        only_one = len(centers) == 1
        while centers:
            t = centers.pop(0)
            target = start + u * t
            if only_one:
                target = early_identification(self.at, target, c.poly)
            self.move(target)
            if self.identify(c.channel):
                return True
            if self.q == 4:
                # A real failed attempt changes the next choice. Every untried
                # original site remains in the fallback even when it is moved later.
                centers = self._try_free_look(c, local, centers, start, u)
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
        # A point consistent with all the bearings can still be unlikely
        # given the previous silences. Blend its integrated likelihood with
        # the uniform price so an unlikely tail never gets zero routing cost.
        masses = [c.location_mass(x) for x in samples]
        total_mass = sum(masses)
        weights = ([0.5 + 0.5 * len(masses) * m / total_mass for m in masses]
                   if total_mass > 1e-8 else [1.] * len(samples))

        def cost(p):
            side = abs(((p - c.aim) / axis).imag)
            total = 0.0
            for x, window, weight in zip(samples, windows, weights):
                reach = abs(p - x)
                visible = c.overlap(x, p, window)
                # Linearized longitudinal ambiguity after a crossing view.
                spread = ANGLE * (reach**2 + abs(((p - x) / axis).real) * d) / max(1, side)
                extra = min(60, 0.75 * max(0.0, spread - 18))
                total += weight * (reach + (1 - visible) * (125 + side) + visible * extra)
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
                if self._picture_before_bearing(c):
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
            self.move(target)
            hit = self.probe(c)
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
            direct = (self.at,) + walk
            legs = [(a, b, abs(a - b)) for a, b in zip(direct, direct[1:])]
            cost = sum(d for a, b, d in legs)
            for p in targets:
                cost += min(abs(walk[-1] - p),
                            min(abs(p - a) + abs(p - b) - d for a, b, d in legs))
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
            return sum(abs(a - b) for a, b in zip(nodes, nodes[1:]))

        return list(min((walk for _, walk in choices[:15]), key=refine))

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
        tour = (q4_interleave(self.at, stations, self.contacts.values()) if self.q == 4
                else interleave(self.at, stations, self.contacts.values(), limit=5))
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

    def fit_inner(self, stations, tour):
        """Adjust an early Q4 survey point to the actual pickup route.

        For each fixed target and emission direction its listening region
        is a convex half-disk. Interpolating one station is therefore safe
        when both endpoint layouts cover every such region. Apply this
        argument one coordinate at a time to the tested product of cells.
        """
        i = len(self.scans) - 1
        if len(stations) < 2 or len(tour) < 2:
            return
        if not 0 <= i < len(INNER_ALTERNATIVES) or i == self.moved_inner + 1:
            return
        base = pattern(4)
        old = stations[0]
        # The next station is still in the same rigid frame, even if the
        # first physical stop caused us to reflect the remaining route.
        reflected = phase(stations[1] / old) * phase(base[i+1] / base[i]) < 0.
        after = tour[1].aim if isinstance(tour[1], Contact) else tour[1]

        def price(q):
            return abs(q - self.at) + abs(q - after)

        candidates = [old]
        for q in inner_vertices(i, base):
            ratio = q / base[i]
            target = old * (ratio.conjugate() if reflected else ratio)
            for fraction in (.25, .5, .75, 1.):
                candidates.append(old + fraction * (target - old))
        best = min(candidates, key=price)
        # A small gain at an estimated contact can disappear after another
        # reading. Keep the original station unless the saving exceeds 10 m.
        if price(best) + 10. < price(old):
            self.moved_inner = i
            stations[0] = best

    def refit_opening(self, stations, tour):
        """Choose the first outer heading with pickups priced *after* it.

        Only the origin has been scanned. The parallax step and the first
        collections have already happened, so inserting a target on the
        incoming leg would pay for an option we are no longer taking.
        """
        if not self.at or len(self.contacts) > 6:
            return tour

        def rank(walk):
            legs = [(a, b, abs(a-b)) for a, b in zip(walk, walk[1:])]
            def detour(p):
                return min(abs(p-walk[-1]),
                           min(abs(p-a) + abs(p-b) - d for a, b, d in legs))
            return (abs(walk[0]-self.at) + sum(d for a, b, d in legs)
                    + sum(detour(c.aim) for c in self.contacts.values()))

        def price(walk):
            tail = interleave(walk[0], walk[1:], self.contacts.values(), limit=6)
            nodes = [self.at, walk[0]] + [x.aim if isinstance(x, Contact) else x for x in tail]
            return sum(abs(a-b) for a, b in zip(nodes, nodes[1:])), [walk[0]] + tail

        best, _ = price(stations)
        choices = (w for w in route_choices(3) if abs(phase(w[0]/self.at)) < 1.6)
        for walk in sorted(choices, key=rank)[:5]:
            trial = list(walk)
            _, plan = price(trial)
            flex(trial, self.scans, plan, self.at)
            value, plan = price(trial)
            # Ignore small differences at provisional contact locations.
            if value + 18 < best:
                best = value
                stations[:] = trial
                tour = plan
        return tour

    def next_station(self, stations, tour):
        if self.q == 3:
            if len(self.scans) == 1:
                tour = self.refit_opening(stations, tour)
            site = _q3_free_station(self, stations, tour)
            if site is None:
                stations.pop(0)
                return
            if (len(self.unknown) == len(CHANNELS) - MAX_FLATBREADS + 1
                    and not getattr(self, "_q3_preview", False)
                    and not getattr(self, "_q3_quiet_rejoin", False)):
                change = _q3_incoming_alternative(self, site, stations[1:])
                if change is not None:
                    transfer = [site, change, False]
                    self._q3_incoming_sweep = transfer
                    stations.pop(0)
                    self.move(site)
                    try:
                        self.station()
                    finally:
                        self._q3_incoming_sweep = None
                    self._q3_quiet_rejoin = not transfer[2]
                    return
            stations[0] = site
        elif self.q == 4:
            self.fit_inner(stations, tour)
        self.move(stations.pop(0))
        self.station()

    def run(self):
        self.initial()
        self._search_from(self.route(), True)

    def _search_from(self, stations, opening):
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
                # The last pickup may have moved the starting point of an
                # otherwise empty tail. Refit it from the actual position.
                if self.q == 3 and len(stations) <= 2:
                    flex(stations, self.scans, stations, self.at)
                self.next_station(stations, stations)
                continue
            tour = (q4_interleave(self.at, stations, self.contacts.values()) if self.q == 4
                    else interleave(self.at, stations, self.contacts.values(), limit=5))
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
