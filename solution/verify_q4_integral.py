"""A non-sampling Q4 expectation bound under the continuous model.

Run from solution/: python verify_q4_integral.py
Only this offline calculation needs NumPy. No simulator or search inputs.
The integrals, block count and numerical margins are in optimization.md §11.
"""
from __future__ import annotations

from math import comb, cos, exp, factorial, pi, sin, tau

import numpy as np

from verify_q4_visits import T, projection_fee


LIMIT = 15
DISK = 1.54
RATE = 11.
CUTOFF = .48
TILT = .71
RADII = 96
ANGLES = 320
# Positive sums/products only in the block-moment recurrences. Round
# distances down, errors and positive moment bounds up, before combining.
PAD = 1.e-7
UP = 1 + PAD


def even(values):
    """Extend angular offsets from 0..pi to the full circle."""
    return np.concatenate((values, values[-2:0:-1]), axis=0)


def advance(path, twice):
    """Add an edge by circular convolution with the even one-edge kernel.

    The block at offset j is sum_i path[i] @ kernel[j-i] / ANGLES.
    The kernel is even, so take a contiguous wrap-around slice for i-j.
    Use direct nonnegative sums rather than subtracting Fourier terms.
    """
    n, m = path.shape[:2]
    left = np.ascontiguousarray(path.transpose(1, 0, 2)).reshape(m, n*m)
    step = np.empty((n//2 + 1, m, m))
    for j in range(len(step)):
        right = twice[n-j:2*n-j].reshape(n*m, m)
        step[j] = (left @ right) * (UP/n)
    return even(step)


def pair_penalty():
    """Upper bound on TILT * E[(CUTOFF - distance)_+] for two disk points.

    The normalized overlap of the disks has derivative
    -2 * sqrt(1 - d**2/(4*DISK**2)) / (pi*DISK) on the integration range.
    Use the least steep slope to majorize the overlap by a straight line.
    """
    a, b = CUTOFF, DISK
    assert 0 < a < 2*b and 0 <= TILT <= 1
    return TILT * (a**3/(3*b*b) - a**4/(3*pi*b**3) * np.sqrt(1 - a*a/(4*b*b))) + PAD


def sector_moment(r, lo, hi, dh, eps):
    """Bound the exponential moment of a centered projection of norm <= 2."""
    second = .5 * (lo**2 + hi**2)
    twice = sin(2*dh)/(2*dh)
    largest = np.maximum(second*(1+twice)/2 - r*r, second*(1-twice)/2) + PAD
    cap = 2 * RATE * eps
    # For t <= cap, (exp(t)-1-t)/t**2 <= (exp(cap)-1-cap)/cap**2.
    return (1 + (np.expm1(cap) - cap)*largest/eps**2) * UP


def blocks(nr=RADII, nt=ANGLES):
    """Upper bounds on tilted moments for labeled blocks of length 0..15."""
    assert nt % 2 == 0
    lo = np.arange(nr) * DISK / nr
    hi = lo + DISK/nr
    dh = pi/nt
    r = (2./3.) * (hi**3 - lo**3) / (hi**2 - lo**2) * sin(dh)/dh
    prob = (hi**2 - lo**2)/DISK**2
    log_w = -3.63 * ((lo + hi) / (2 * DISK))**5
    mean_log = prob @ log_w - PAD
    mass = prob * np.exp(log_w) * UP
    radial_error = DISK * (1 - cos(dh)) + PAD
    eps = np.sqrt(np.maximum((r - hi)**2, (r - lo)**2)
                  + 2 * hi * r * (1 - cos(dh))) + PAD
    v = np.sqrt(mass * sector_moment(r, lo, hi, dh, eps)) * UP

    # Kernel and endpoint fee. Each interior node gets the two adjacent
    # factors of v, while a block endpoint gets a second v on closing.
    theta = np.arange(nt//2 + 1) * tau/nt
    x, y = r[:, None, None], r[None, :, None] * np.exp(1j*theta)
    d = abs(x - y)
    fee = projection_fee(x, y, d) - eps[:, None, None] - eps[None, :, None] - PAD
    norm = v[:, None, None] * v[None, :, None]
    # Retain the pair tilt on each edge traversed inside a block.
    # All other pair factors are <= 1. The modified distance is convex
    # and 1-Lipschitz, so the same sector moments apply to this kernel.
    tilted = d + TILT * np.maximum(0., CUTOFF - d)
    edge = norm * np.exp(-RATE * (tilted - PAD))
    end = norm * np.exp(-RATE * fee)
    basis = even(np.ascontiguousarray(edge.transpose(2, 0, 1)))
    link = even(np.ascontiguousarray(end.transpose(2, 0, 1)))
    twice = np.concatenate((basis, basis), axis=0)

    # Singletons: no edge, hence no angular discretization. Integrate
    # radial subintervals with the two-unit Lipschitz allowance for F(x,x).
    step = DISK / (32 * nr)
    inner = np.arange(nr * 32) * step
    outer = inner + step
    cell_mass = ((outer**2 - inner**2) / DISK**2
                 * np.exp(np.repeat(log_w, 32)) * UP)
    z = (inner + outer) * .5
    singleton = projection_fee(z, z, np.zeros_like(z)) - step - PAD

    first, middle, last = (np.zeros(LIMIT+1) for _ in range(3))
    first[0] = last[0] = 1.
    first[1] = mass.sum() * UP
    middle[1] = (cell_mass @ np.exp(-RATE * singleton)) * UP
    last[1] = (cell_mass @ np.exp(-RATE * (T - outer - PAD))) * UP
    path = basis
    for k in range(2, LIMIT+1):
        average = path.mean(axis=0)
        first[k] = ((v * np.exp(-RATE*r)) @ average @ (v * np.exp(RATE*r))
                    * exp(RATE * radial_error) * UP)
        last[k] = ((v * np.exp(-RATE*(T-r))) @ average @ v
                   * exp(RATE * radial_error) * UP)
        # Two orientations of the same middle block have identical cost.
        middle[k] = .5 * np.sum(path * link) / nt * UP
        if k < LIMIT:
            path = advance(path, twice)
    return first, middle, last, mean_log


def ensemble(first, middle, last):
    """Z[k] for k labels; unordered middle blocks use exp(M(z))."""
    groups = np.zeros(LIMIT + 1)
    groups[0] = 1.
    for k in range(1, LIMIT+1):
        groups[k] = sum(i * middle[i] * groups[k-i] for i in range(1, k+1)) / k * UP
    series = np.convolve(groups, np.convolve(first, last))[:LIMIT+1]
    return series * np.array([factorial(k) for k in range(LIMIT+1)]) * UP


def check_recurrence():
    """Small independent checks: explicit entry sums and labeled counts."""
    for n in (4, 8, 12):
        grid = np.arange((n//2 + 1)*9).reshape(-1, 3, 3)
        kernel = even((grid % 23) / 23.)
        path = even((grid % 29) / 29.)
        nxt = advance(path, np.concatenate((kernel, kernel))) / UP
        for j in range(n):
            direct = sum(path[i] @ kernel[(j-i) % n] for i in range(n)) / n
            assert np.max(abs(direct - nxt[j])) < 1.e-12

    # Enumerated separately by cuts of labeled permutations, identifying
    # middle-block reversals and permutations of whole middle blocks.
    first = np.ones(LIMIT+1)
    middle = .5*first
    middle[:2] = (0., 1.)
    counts = ensemble(first, middle, first)
    assert np.rint(counts[:7]).tolist() == [1, 3, 12, 61, 378, 2766, 23338]


def verify():
    check_recurrence()
    first, middle, last, mean_log = blocks()
    partition = ensemble(first, middle, last)
    assert np.isfinite(partition).all() and (partition > 0.).all()
    p = (DISK/1.8)**2
    scores = []
    k = np.arange(LIMIT+1)
    for n in range(10, 16):
        # Cap before Jensen, not after computing an unbounded expectation.
        cap = .973 + 46*n/197.84
        combined = partition + exp(-RATE*cap) * first[1]**k
        lower = (k * mean_log - np.log(combined * UP)) / RATE
        lower -= k * (k-1) / 2 * pair_penalty()
        gain = np.maximum(0., lower - .973 - 1e-6)
        value = sum(gain[j] * 197.84/n * comb(n, j) * p**j * (1-p)**(n-j)
                    for j in range(n+1))
        scores.append(float(value) - 1.e-5)
    extra = sum(scores)/6
    print("G by count:", scores)
    print("mean G:", extra)
    print("arbitrary:", 293.05 + extra)
    print("synchronized:", 300.60 + 200*extra/197.84)
    assert 293.05 + extra > 300.
    return extra


if __name__ == "__main__":
    verify()
