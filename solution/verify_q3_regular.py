"""Independent continuous-model Q3 lower bound for regular six-site rings.

From solution/: python verify_q3_regular.py [workers]
Offline only. No policy inputs, simulator state or target-map seeds.
Angles cover a continuum and all radii in RADII, not just the grid nodes.
"""
from __future__ import annotations

from math import cos, log, pi, sin, sqrt, tau
import multiprocessing as mp
import sys

import numpy as np

from verify_q4_pattern import dual


SEED = 281576246153521909015832225164602876401
PER_COUNT = 4096
CAP = 75.
DELTA = 1.e-9
NODES = 18
ITERS = 45
RADII = np.array([1.12294, 1.14, 1.16, 1.185, 1.21, 1.24, 1.28,
                  1.33, 1.395, 1.49, 1.61, 1.733])
FLOOR = 6 * RADII[0]


def activity(cells=2048):
    """Lower bounds by radial cells and angular gaps between scanned sites."""
    q = 1. + np.arange(1, cells+1)[:, None] * (.5/cells)
    r = 1.8 * np.sqrt(np.arange(cells)[None, :]/cells)
    width = 6*np.arcsin(np.minimum(1., q/np.maximum(1.e-10, r)))/pi
    free = sweep = 1. + np.mean(r > q)
    for m in range(1, 6):
        a, b = divmod(6, m)
        short = np.maximum(0., a-width)
        long = np.maximum(0., a+1-width)
        gaps = ((m-b)*short + b*long)/6
        free += np.mean(np.where(r > q, gaps, 0.))
        ordered = ((m-1)*np.maximum(0., 1-width) + np.maximum(0., 7-m-width))/6
        sweep += np.mean(np.where(r > q, ordered, 0.))
    locate = 5. - (7*.08*7 + 5*7*.005**2)/1.8**2
    fixed = sum((42*(20-n)-7)/n + 5 for n in range(10, 16))/6
    print("First-hit bounds, locating fee, fixed fee:", free, sweep, locate, fixed)
    return fixed + locate + 6*np.array([free, sweep]) - 1.e-5


def lower_edges(food):
    """Endpoint costs valid under linear interpolation in rotation.

    Minimize the radial coordinate separately on every station-food edge.
    Bound the angular chord error by both curvature and Lipschitz estimates.
    The six sites can be relabeled after a 60-degree rotation.
    """
    size, count = food.shape
    step = pi/(3*NODES)
    lo, hi = RADII[:-1], RADII[1:]
    phase = np.exp(1j*(np.arange(NODES)[:, None]*step + np.arange(6)*pi/3))
    rel = food[:, None, None, :] * phase.conj()[None, :, :, None]
    x, y = rel.real[:, None], rel.imag[:, None]
    r = abs(food)[:, None, None, None, :]
    left = lo[None, :, None, None, None]
    right = hi[None, :, None, None, None]
    nearest = np.clip(x, left, right)
    dist = np.sqrt((nearest-x)**2 + y*y)
    reduced = np.maximum(0., abs(np.angle(rel))[:, None] - step)
    inner = np.maximum(0., np.maximum(left-r, r-right))
    lb = np.sqrt(inner*inner + 4*left*r*np.sin(.5*reduced)**2)
    quad = np.divide(right*r*step*step, 8*lb, out=np.full_like(lb, np.inf), where=lb > 0.)
    err = np.minimum(np.minimum(right, r)*step*.5, quad)
    dist -= err + 1.e-8

    # Index 0 is the origin; 1..6 are stations; 7 and above are captures.
    v = 7 + count
    edges = np.empty((size, len(lo), NODES, v, v))
    edges[:, :, :, 0, 0] = 0.
    edges[:, :, :, 0, 1:7] = edges[:, :, :, 1:7, 0] = lo[None, :, None, None]
    chords = abs(phase[0, :, None] - phase[0, None, :])
    edges[:, :, :, 1:7, 1:7] = chords[None, None, None, :, :] * left
    edges[:, :, :, 0, 7:] = edges[:, :, :, 7:, 0] = abs(food)[:, None, None, :]
    edges[:, :, :, 1:7, 7:] = dist
    edges[:, :, :, 7:, 1:7] = dist.swapaxes(-1, -2)
    edges[:, :, :, 7:, 7:] = abs(food[:, :, None] - food[:, None, :])[:, None, None]
    return edges


def batch(food):
    edges = lower_edges(food)
    v = edges.shape[-1]
    values = dual(edges.reshape(-1, v, v), ITERS).reshape(len(food), -1)
    dist = np.min(values, axis=1) - 1.e-6
    return np.clip((dist-FLOOR)*200/food.shape[1], 0., CAP)


def batches():
    rng = np.random.default_rng(SEED)
    for n in range(10, 16):
        for i in range(0, PER_COUNT, 12):
            shape = min(12, PER_COUNT-i), n
            yield 1.8*np.sqrt(rng.random(shape)) * np.exp(1j*tau*rng.random(shape))


def verify_angles():
    """Independent checks, including the closing sector's relabeling."""
    assert RADII[0] < 1.8*cos(pi/6) - sqrt(1 - 1.8**2*sin(pi/6)**2)
    assert RADII[-1] > sqrt(3)
    assert np.all(np.diff(RADII) > 0.)
    rng = np.random.default_rng(7984437)
    x = 1.8*np.sqrt(rng.random((1, 32))) * np.exp(1j*tau*rng.random((1, 32)))
    edge = lower_edges(x)[0, :, :, 1:7, 7:]
    step = pi/(3*NODES)
    for j in range(NODES):
        next_edge = edge[:, j+1] if j+1 < NODES else np.roll(edge[:, 0], -1, axis=1)
        for q in (0., .13, .5, .86, 1.):
            chord = (1-q)*edge[:, j] + q*next_edge
            angles = np.arange(6)*pi/3 + step*(j+q)
            for frac in (0., .45, 1.):
                r = RADII[:-1] + frac*np.diff(RADII)
                sites = r[:, None] * np.exp(1j*angles)
                assert np.all(chord <= abs(sites[:, :, None]-x))


def main(workers):
    verify_angles()
    actions = activity()
    with mp.Pool(workers) as pool:
        values = []
        for i, v in enumerate(pool.imap(batch, batches()), 1):
            values.append(v)
            if i % ((PER_COUNT+11)//12) == 0:
                print("Count and mean improvement:", 9+i//((PER_COUNT+11)//12),
                      np.concatenate(values)[-PER_COUNT:].mean(), flush=True)
    gains = np.concatenate(values)
    assert len(gains) == 6*PER_COUNT and np.isfinite(gains).all()
    base = sum(200*FLOOR/n for n in range(10, 16))/6
    margin = CAP*sqrt(log(1/DELTA)/(2*len(gains)))
    move = base + gains.mean() - margin
    print("Base, mean improvement, margin, movement:", base, gains.mean(), margin, move)
    print("Any order, cyclic order:", actions+move)


if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv)>1 else 1)
