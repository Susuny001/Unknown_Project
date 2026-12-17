"""Offline check of the Q4 food-visit lower bound in optimization.md.

Requires NumPy only for the offline verification. No game imports, readouts,
seeds or policy inputs. Run with python verify_q4_visits.py [workers].
"""
from cmath import rect
from math import acos, atan, cos, log, pi, sin, sqrt, tan, tau
from multiprocessing import Pool
from random import Random
import sys

import numpy as np


A, U, C = 1.799998, 1.838, .0074
H = atan(1 / A)
T = A / cos(H)
assert U * (tau - 2*H) + T - 11*C > 11.662
SEED = 286139764698247817450443516169473820091
N = 4096
CAP = 46.


def projection_fee(x, y, distance):
    """Lower bound on the extra cost of entering x and leaving y.

    The half-angle d lies in [0, pi/2]. Every cell gives a bound on the
    ENTIRE interval by minimizing each supporting curve analytically.
    Inside a cell take the maximum over a finite set of valid projections;
    then take the minimum across cells. No sampling of actual outer sites.
    """
    cuts = (0., .15, .24, .32, .40, H, .58, .66, .77, .90, 1.05, 1.22, 1.39, pi/2)
    cells = [-distance] * (len(cuts) - 1)
    for i in range(31):
        v = pi * i / 60
        norm = np.maximum(abs(cos(v)*(x+y) + 1j*sin(v)*(x-y)),
                          abs(cos(v)*(x+y) - 1j*sin(v)*(x-y)))
        for j, (lo, hi) in enumerate(zip(cuts, cuts[1:])):
            if hi <= H:
                d = min(hi, max(lo, acos(sqrt(A*sin(v)/U))))
                base = 2*A*(cos(v) + tan(d)*sin(v)) - 2*U*d + C
            else:
                base = 2*T*min(cos(lo-v), cos(hi-v)) - 2*U*H + C
            cells[j] = np.maximum(cells[j], base - norm)
    return np.minimum.reduce(cells)


def premium(points):
    """One row per layout. DP of all paths, then all block partitions."""
    batch, k = points.shape
    size = 1 << k
    ids = [[i for i in range(k) if s >> i & 1] for s in range(size)]
    x, y = points.T[:, None, :], points.T[None, :, :]
    distance = abs(x - y)
    fee = projection_fee(x, y, distance)
    radii = abs(points.T)
    first, mid, last = (np.zeros((size, batch)) for _ in range(3))
    paths = {}
    for mask in range(1, size):
        nodes = ids[mask]
        m = len(nodes)
        if m == 1:
            i = nodes[0]
            mid[mask] = fee[i, i]
            last[mask] = T - radii[i]
            paths[mask] = np.zeros((1, 1, batch))
            continue
        # D[i,j] = shortest open path between i and j through this mask.
        cost = np.full((m, m, batch), np.inf)
        for index, j in enumerate(nodes):
            prev = mask ^ (1 << j)
            leg = paths[prev] + distance[ids[prev], j][None, :, :]
            cost[np.arange(m) != index, index] = np.min(leg, axis=1)
        paths[mask] = cost
        r = radii[nodes]
        first[mask] = np.min(cost + r[:, None] - r[None, :], axis=(0, 1))
        mid[mask] = np.min(cost + fee[nodes][:, nodes], axis=(0, 1))
        last[mask] = np.min(cost + T - r[:, None], axis=(0, 1))

    # Any number of middle blocks. Avoid enumerating a split twice by
    # keeping the least significant bit in the second half.
    for mask in range(1, size):
        tail = mask & (mask - 1)
        subset = tail
        parts = []
        while subset:
            parts.append(subset)
            subset = (subset - 1) & tail
        if parts:
            parts = np.array(parts)
            merged = np.min(mid[parts] + mid[mask ^ parts], axis=0)
            mid[mask] = np.minimum(mid[mask], merged)
    # At most one first block and one last block. Reversing all indices
    # pairs each subset with its bitwise complement inside the full mask.
    joint = mid.copy()
    for mask in range(1, size):
        subset = mask
        parts = []
        while subset:
            parts.append(subset)
            subset = (subset - 1) & mask
        parts = np.array(parts)
        merged = np.min(first[parts] + mid[mask ^ parts], axis=0)
        joint[mask] = np.minimum(joint[mask], merged)
    return np.min(joint + last[::-1], axis=0)


def select(z):
    """Omit outer, densely crowded visits first. Any subset is valid."""
    keep = np.array(z)
    while len(keep) > 12:
        d = abs(keep[:, None] - keep[None, :]) + 5*np.eye(len(keep))
        remove = np.argmax(abs(keep) - .25*d.min(axis=0))
        keep = np.delete(keep, remove)
    return keep


def batch_score(batch):
    n = len(batch[0])
    pts = np.array([select(z) for z in batch])
    extra = np.maximum(0., 11.662 + premium(pts) - 1e-6 - 12.635)
    return np.minimum(CAP, extra * 197.84 / n)


def verify(workers=1):
    rng = Random(SEED)
    with Pool(workers) as pool:
        averages = []
        for n in range(10, 16):
            sample = [[rect(1.8*sqrt(rng.random()), tau*rng.random())
                       for _ in range(n)] for _ in range(N)]
            batches = [sample[i:i+64] for i in range(0, N, 64)]
            values = np.concatenate(pool.map(batch_score, batches, chunksize=1))
            assert len(values) == N and np.all((values >= 0.) & (values <= CAP))
            averages.append(float(values.mean()))
            print(n, N, averages[-1], flush=True)
    average = sum(averages) / 6
    margin = CAP * sqrt(log(1e9) / (12*N))
    print("mean gain, one-sided margin:", average, margin)
    print("arbitrary:", 293.05 + average - margin)
    print("synchronized:", 300.60 + (average - margin)*200/197.84)


if __name__ == "__main__":
    verify(int(sys.argv[1]) if len(sys.argv) > 1 else 1)
