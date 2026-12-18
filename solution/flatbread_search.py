"""Coverage and local navigation for the two game modes.

Only the public Robot operations enter the strategy. Positions are represented
as complex numbers internally; phase and all geometry use radians.
"""

from __future__ import annotations

from cmath import phase, rect
from functools import lru_cache
from math import acos, asinh, ceil, comb, cos, pi, radians, sin, sqrt, tan, tau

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

    def location_mass(self, x):
        """Relative likelihood at a point in the bearing polygon, for routing only.

        Marginalize the unknown radius over [1000, 1500]. For Q4 the two
        beacon types have equal prior probability. The common normalization
        factor cancels between points, so add their unnormalized masses.
        """
        if abs(x) > ARENA_RADIUS:
            return 0.0
        low = max(MIN_RECEPTION, max(abs(p - x) for p in self.positive))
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
        for p in self.positive[1:]:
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
        # Only rigid rotations/reflections of the entire set are allowed.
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


class Pilot:
    def __init__(self, robot, question):
        self.bot = robot
        self.q = question
        self.at = complex(*robot.position())
        self.unknown = set(CHANNELS)
        self.contacts = {}
        self.scans = []
        self.departed = -1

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
        for c in sorted(self.contacts.values(), key=lambda x: x.channel != active):
            if len(c.seen) > 3 or self.at in c.seen:
                continue
            if self.q == 4 and c.visibility(self.at) < 0.38:
                continue
            across = (self.at - c.origin) / c.axis
            if c.measurements > 1:
                d = abs(c.aim - self.at)
                if c.error > 83 and abs(across.imag) > d * 0.48 and d <= 900:
                    self.probe(c, station_queue)
                continue
            if abs(across.imag) < min(40 if self.q == 4 else 60, abs(c.aim - self.at) * 0.19):
                continue
            if abs(self.at - c.aim) > 1110 and abs(across) > 370:
                continue
            if self.q == 3:
                # A second bearing almost parallel to the first can leave
                # nearly the whole depth unresolved. Estimate the shrinkage
                # with a synthetic central ray, never a real observation.
                direction = c.aim - self.at
                if abs(direction) > 1:
                    trial = rays(c.poly, self.at, direction / abs(direction))
                    if trial and max(abs(z - c.aim) for z in trial) > .84 * max(1., c.error):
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
                # The mean location need not be the nearest identification
                # point. Test 8 m short on this same leg if the fix is good;
                # on a miss keep the entire polygon and the original stop.
                if d > 8 and c.error <= 44 and abs(point - c.aim) < 8 and c.measurements > 1:
                    self.move(c.aim + (self.at - c.aim) * (8 / d))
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

    def next_station(self, stations, tour):
        if self.q == 3:
            found = len(CHANNELS) - len(self.unknown)
            tour = resize_ring(stations, self.scans, tour, self.at, found)
            if not stations:
                return
            stations[0] = forecast_stop(stations, self.scans, tour, self.at, found)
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
