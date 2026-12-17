"""Offline Q4 fixed-pattern lower bounds, not a playable strategy.

Run from solution/: python verify_q4_pattern.py [workers]
NumPy is required here only. Distances are in km. See optimization.md §9
for the policy class, independence model and derivation of the bounds.
"""
from __future__ import annotations

from math import asin, log, pi, sqrt, tau
import multiprocessing as mp
import sys

import numpy as np

from flatbread_search import pattern


FIRST_SEED = 317603110828116438897163350505181529811
MOVE_SEED = 223496323308715033481602253013544414271
FIRST_COUNT = 8_000_000
LAYOUTS_PER_COUNT = 512
ROTATIONS = 112
STEPS = 50
DELTA = 5e-10  # for each of the two one-sided errors
FLOOR = 17.3415
CAP = 25.
STATIONS = np.array([0j] + pattern(4)) * .001


def first_hit():
    """Minimize the sum of surviving probabilities, not the empty route."""
    rng = np.random.default_rng(FIRST_SEED)
    bits = 1 << np.arange(len(STATIONS) - 1, dtype=np.int64)
    count = np.zeros(1 << len(bits), dtype=np.int64)
    for start in range(0, FIRST_COUNT, 20_000):
        x = rng.random((min(FIRST_COUNT - start, 20_000), 5))
        target = 1.8 * np.sqrt(x[:, 0]) * np.exp(1j * tau * x[:, 1])
        radius = 1 + .5 * x[:, 2]
        directional = x[:, 3] < .5
        axis_conj = np.exp(-1j * tau * x[:, 4])

        def heard(station):
            d = station - target
            return ((abs(d) <= radius)
                    & (~directional | ((d * axis_conj).real >= -1e-12 * abs(d))))

        silent = ~heard(0j)
        signal = sum(heard(z) * bit for z, bit in zip(STATIONS[1:], bits))
        assert np.all(signal[silent])
        count += np.bincount(signal[silent], minlength=len(count))

    population = np.zeros(len(count), dtype=np.int8)
    for bit in bits:
        # Subset zeta transform: sum over signal masks inside the given mask.
        rows = count.reshape(-1, 2 * bit)
        rows[:, bit:] += rows[:, :bit]
        population[bit:2 * bit] = population[:bit] + 1

    # Complement the mask to require silence at every selected station.
    prob = count[::-1].astype(float) / FIRST_COUNT
    loss = prob.copy()
    assert loss[-1] == 0.
    for size in reversed(range(len(bits))):
        masks = np.where(population == size)[0]
        best = np.full(len(masks), np.inf)
        for bit in bits:
            best = np.minimum(best, np.where(masks & bit, np.inf, loss[masks | bit]))
        loss[masks] += best
    first = 1 + loss[0]
    six = 1 + sum(prob[(1 << i) - 1] for i in range(6)) + loss[(1 << 6) - 1]
    error = len(bits) * sqrt(log(len(prob) / DELTA) / (2 * FIRST_COUNT))
    print("First index, fixed first six, margin:", first, six, error, flush=True)
    return first - error, six - error


def after_hit():
    fraction = sum(1 if abs(z) <= 1.8 else asin(1.8 / abs(z)) / pi
                   for z in STATIONS)
    success = .08 * .750001 * fraction / 1.8**2
    strong = len(STATIONS) * .005**2 / 1.8**2
    extra = 5 - 7 * success - 5 * strong
    assert extra > 3.249
    return 3.249


def costs(food, rotations):
    """Edge costs below the true distances by a one-cell chord remainder."""
    batch, n = food.shape
    m = len(STATIONS)
    step = tau / rotations
    phi = np.arange(rotations) * step
    edges = np.empty((batch, rotations, m + n, m + n))
    edges[:, :, :m, :m] = abs(STATIONS[:, None] - STATIONS[None, :])
    edges[:, :, m:, m:] = abs(food[:, None, :, None] - food[:, None, None, :])

    fixed = STATIONS[None, None, :, None]
    goals = food[:, None, None, :]
    unit = np.exp(1j * phi[None, :, None, None])
    t = abs(np.angle(fixed * unit * goals.conj()))
    s, r = abs(fixed), abs(goals)
    dist = abs(fixed * unit - goals)
    reduced = np.maximum(0., t - step)
    # The half-angle form avoids cancellation at very short distances.
    lower = np.sqrt((s - r)**2 + 4 * s * r * np.sin(.5 * reduced)**2)
    quad = np.divide(s * r * step**2, 8 * lower, out=np.full_like(lower, np.inf),
                     where=lower > 0)
    lips = np.minimum(s, r) * step
    delta = dist - np.roll(dist, -1, axis=1)
    linear = np.divide(lips**2 - delta**2, 2 * lips,
                       out=np.zeros_like(delta), where=lips > 0)
    error = np.maximum(0., np.minimum(quad, linear))
    dist -= np.maximum(error, np.roll(error, 1, axis=1)) + 1e-10
    edges[:, :, :m, m:] = dist
    edges[:, :, m:, :m] = dist.transpose(0, 1, 3, 2)
    return edges.reshape(-1, m + n, m + n)


def min_tree(cost, pen):
    """Prim on non-root nodes, plus one cheapest edge out of the origin."""
    m, n = cost.shape[:2]
    rows = np.arange(m)
    into = cost[:, 0] + pen
    into[:, 0] = np.inf
    dest = into.argmin(axis=1)
    total = into[rows, dest] + pen[:, 0]
    deg = np.zeros((m, n), dtype=np.int16)
    deg[rows, dest] = 1
    deg[:, 0] = 1

    used = np.zeros((m, n), bool)
    used[:, :2] = True
    source = np.ones((m, n), dtype=np.int32)
    best = cost[:, 1] + pen + pen[:, 1, None]
    for _ in range(n - 2):
        best[used] = np.inf
        dest = best.argmin(axis=1)
        src = source[rows, dest]
        total += best[rows, dest]
        deg[rows, dest] += 1
        deg[rows, src] += 1
        used[rows, dest] = True
        alt = cost[rows, dest] + pen + pen[rows, dest, None]
        source = np.where(alt < best, dest[:, None], source)
        best = np.minimum(alt, best)
    last = pen[:, 1:].argmin(axis=1) + 1
    value = total - 2 * np.sum(pen, axis=1) + pen[:, 0] + pen[rows, last]
    gradient = deg - 2
    gradient[:, 0] = 0
    gradient[rows, last] += 1
    return value, gradient


def dual(edges, iterations):
    """Every iterate separately bounds the shortest open Hamiltonian path."""
    m, n = edges.shape[:2]
    pen = np.zeros((m, n))
    best = np.full(m, -np.inf)
    velocity = np.zeros((m, n))
    for k in range(iterations):
        value, gradient = min_tree(edges, pen)
        best = np.maximum(best, value)
        velocity = .65 * gradient + .35 * velocity
        pen += .16 * (1 - k / iterations)**2 * velocity
    return best


def gain(food):
    # Evaluate both parities by reflecting the food rather than the stations.
    edges = costs(np.vstack((food, food.conjugate())), ROTATIONS)
    bounds = dual(edges, STEPS).reshape(2, len(food), ROTATIONS)
    distance = np.min(bounds, axis=(0, 2)) - 1e-6
    return np.clip((distance - FLOOR) * 200 / food.shape[1], 0, CAP)


def batches():
    rng = np.random.default_rng(MOVE_SEED)
    for n in range(10, 16):
        for i in range(0, LAYOUTS_PER_COUNT, 8):
            size = (min(8, LAYOUTS_PER_COUNT - i), n)
            yield 1.8 * np.sqrt(rng.random(size)) * np.exp(1j * tau * rng.random(size))


def movement(workers):
    base = abs(STATIONS[:, None] - STATIONS[None, :])
    floor = dual(base[None, :, :], 200)[0]
    assert floor - 1e-6 > FLOOR
    with mp.Pool(workers) as pool:
        gains = np.concatenate(list(pool.imap(gain, batches())))
    by_size = gains.reshape(6, LAYOUTS_PER_COUNT).mean(axis=1)
    error = CAP * sqrt(log(1 / DELTA) / (2 * len(gains)))
    print("Floor, mean gains by n, mean, margin:", floor, by_size, gains.mean(), error)
    return gains.mean() - error


def main(workers):
    assert len(STATIONS) == 21
    first, six = first_hit()
    movement_gain = movement(workers)
    fixed = sum((200 * FLOOR + 126 * (20 - n) - 21) / n + 5
                for n in range(10, 16)) / 6
    base = fixed + movement_gain + after_hit()
    print("Lower bounds: free order, fixed first six:", base + 6 * first, base + 6 * six)


if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv) > 1 else 1)
