"""Offline Q4 lower bound with the five mobile inner survey points.

Run from solution/: python verify_q4_inner.py [workers]
NumPy is needed for this verification only. See optimization.md §12.
"""
from __future__ import annotations

from math import log, sqrt, tau
import multiprocessing as mp
import sys

import numpy as np

from flatbread_search import inner_vertices, pattern
from verify_q4_pattern import (
    CAP, DELTA, FLOOR, ROTATIONS, STATIONS, STEPS, after_hit, dual, goal_edges,
)


SIGNALS = 3200000
LAYOUTS_PER_COUNT = 512
SIGNAL_SEED = 192347156072302927364792101472301027645
LAYOUT_SEED = 113489357891422933621034685713827953382


def menus():
    base = pattern(4)
    choices = [np.array([z]) for z in STATIONS]
    for i in range(5):
        p = base[i]
        options = [p + f*(q-p) for q in inner_vertices(i, base)
                   for f in (.25, .5, .75, 1.)]
        choices[i+1] = np.array([p, *options]) * .001
    return choices


CHOICES = menus()


def step_table(i):
    """An adjacent pair may not both move."""
    cost = abs(CHOICES[i][:, None] - CHOICES[i+1][None, :])
    cost[1:, 1:] = np.inf
    return cost


def chain_floor():
    best = np.zeros(1)
    for i in range(6):
        best = (best[:, None] + step_table(i)).min(axis=0)
    rest = STATIONS[6:]
    tail = dual(abs(rest[:, None] - rest[None, :])[None, :, :], 250)[0]
    return float(best[0] + tail)


def station_edges():
    d = abs(STATIONS[:, None] - STATIONS[None, :])
    for i in range(6):
        # Nonconsecutive direct links in the ordered prefix are forbidden.
        # A large finite penalty keeps even the relaxed graph connected.
        d[i, i+2:] = d[i+2:, i] = 1.e3
        d[i, i+1] = d[i+1, i] = step_table(i).min()
    return d


def first_hit():
    """Enlarge each inner station's footprint to its whole nine-point menu."""
    rng = np.random.default_rng(SIGNAL_SEED)
    bits = 1 << np.arange(14, dtype=np.int64)
    counts = np.zeros(1 << 14, dtype=np.int64)
    prefix = 0
    for start in range(0, SIGNALS, 20_000):
        x = rng.random((min(SIGNALS-start, 20_000), 5))
        target = 1.8 * np.sqrt(x[:, 0]) * np.exp(1j * tau * x[:, 1])
        directional = x[:, 3] < .5
        radius = 1. + .5*x[:, 2]
        axis = np.exp(-1j * tau * x[:, 4])

        def heard(z):
            d = z - target
            return ((abs(d) <= radius + 1.e-9)
                    & (~directional | ((d * axis).real >= -1.e-9)))

        silent = ~heard(0j)
        for choices in CHOICES[1:7]:
            prefix += np.count_nonzero(silent)
            for z in choices:
                silent &= ~heard(z)
        masks = sum(bit * heard(z) for bit, z in zip(bits, STATIONS[7:]))
        assert not np.any(silent & (masks == 0))
        counts += np.bincount(masks[silent], minlength=len(counts))

    # Only the 14 stations after the known prefix can change order.
    pop = np.zeros(len(counts), dtype=np.int8)
    for bit in bits:
        rows = counts.reshape(-1, 2*bit)
        rows[:, bit:] += rows[:, :bit]
        pop[bit:2*bit] = pop[:bit] + 1
    dp = counts[::-1].astype(float) / SIGNALS
    for k in reversed(range(len(bits))):
        masks = np.where(pop == k)[0]
        best = np.full(len(masks), np.inf)
        for bit in bits:
            best = np.minimum(best, np.where(masks & bit, np.inf, dp[masks | bit]))
        dp[masks] += best
    index = 1 + prefix/SIGNALS + float(dp[0])
    err = 20 * sqrt(log((6 + len(dp))/DELTA) / (2*SIGNALS))
    print("First index, margin:", index, err, flush=True)
    return index - err


EDGES = station_edges()


def costs(food):
    """Relax a station's incoming and outgoing edges independently."""
    batch, n = food.shape
    m = len(STATIONS)
    edges = np.empty((batch, ROTATIONS, m+n, m+n))
    edges[:, :, :m, :m] = EDGES
    edges[:, :, m:, m:] = abs(food[:, None, :, None] - food[:, None, None, :])
    dist = goal_edges(food, ROTATIONS, np.concatenate(CHOICES), pad=1.e-9)
    start = 0
    for k, menu in enumerate(CHOICES):
        edges[:, :, k, m:] = dist[:, :, start:start+len(menu), :].min(axis=2)
        start += len(menu)
    edges[:, :, m:, :m] = edges[:, :, :m, m:].transpose(0, 1, 3, 2)
    return edges.reshape(-1, m+n, m+n)


def gain(food):
    edges = costs(np.vstack([food, food.conjugate()]))
    lower = dual(edges, STEPS).reshape(2, len(food), ROTATIONS).min(axis=(0, 2))
    return np.clip((lower - 1.e-6 - FLOOR) * 200 / food.shape[1], 0., CAP)


def batches():
    rng = np.random.default_rng(LAYOUT_SEED)
    for n in range(10, 16):
        for i in range(0, LAYOUTS_PER_COUNT, 4):
            count = min(4, LAYOUTS_PER_COUNT-i)
            r = 1.8 * np.sqrt(rng.random((count, n)))
            yield r * np.exp(1j * tau * rng.random((count, n)))


def verify(workers):
    floor = chain_floor()
    print("Chain:", floor)
    assert floor - 1.e-6 > FLOOR
    first = first_hit()
    with mp.Pool(workers) as pool:
        g = np.concatenate(list(pool.imap(gain, batches())))
    err = CAP * sqrt(log(1/DELTA) / (2 * len(g)))
    print("Movement by count, mean, margin:",
          g.reshape(6, LAYOUTS_PER_COUNT).mean(axis=1), g.mean(), err)
    base = sum((200*FLOOR + 126*(20-n) - 21)/n + 5 for n in range(10, 16))/6
    lower = base + after_hit() + 6*first + g.mean() - err
    print("Mobile inner stations:", lower)
    return lower


if __name__ == "__main__":
    verify(int(sys.argv[1]) if len(sys.argv) > 1 else 1)
