"""Offline lower bounds for rescheduling the Q3 sites of a completed replay.

Run from solution/: python verify_q3_replay.py [workers]
Maps are regenerated to run the public-interface policy, never to inspect
locations or reception radii in advance. All bounds are calculated afterwards.
The dual helper from verify_q4_pattern is independent of any particular sites.
"""
from __future__ import annotations

from itertools import permutations
import multiprocessing as mp
import sys

import numpy as np

from flatbread_search import Pilot
from flatbread_simulator import Simulator, generate
from verify_q4_pattern import dual


START = 37_100_000
GAMES = 8192


class Logged(Pilot):
    """Record only actual captures and before/after unknown-channel sets."""

    def __init__(self, robot):
        super().__init__(robot, 3)
        self.food = {}
        self.discovered = {}

    def station(self):
        before = self.unknown.copy()
        super().station()
        for ch in before - self.unknown:
            self.discovered[ch] = len(self.scans) - 1

    def identify(self, ch):
        ok = super().identify(ch)
        if ok:
            self.food[ch] = self.at
        return ok


def play(seed):
    sim = Simulator(generate(3, seed))
    pilot = Logged(sim.robot)
    pilot.run()
    result = sim.result()
    assert result["complete"], seed
    n = len(pilot.food)
    assert n == result["total"]
    if n == 16:
        return None
    assert len(pilot.scans) == 7 and pilot.scans[0] == 0j
    channels = sorted(pilot.food)
    pts = np.array(pilot.scans + [pilot.food[ch] for ch in channels]) * .001
    obs = np.array([pilot.discovered[ch] for ch in channels])
    return pts, obs, result["time_until_strategy_stops_s"]/n


def firsts(pts, obs, *, check=False):
    """Best total first-hit number, even allowing unknown radii to expand."""
    m, n = obs.shape
    r = abs(pts[:, 7:, None] - pts[:, None, :7])
    before = np.arange(7) < obs[:, :, None]
    # An earlier station was silent. The true omnidirectional radius
    # cannot exceed its distance, nor exceed the universal 1.5 km cap.
    radius = np.minimum(1.5, np.min(np.where(before, r, np.inf), axis=2))
    allow = (r <= radius[:, :, None] + 1.e-9) & ~before
    assert np.take_along_axis(allow, obs[:, :, None], axis=2).all()
    masks = np.sum(allow * (1 << np.arange(7)), axis=2)
    f = np.zeros((128, m))
    for k in range(126, -1, -1):
        remaining = np.sum((k & masks) == 0, axis=1)
        choices = [k | (1 << i) for i in range(7) if not k & (1 << i)]
        f[k] = remaining + np.min(f[choices], axis=0)
    if check:
        # Compare both recurrences on one replay against all 5040 orders.
        orders = np.array(list(permutations(range(7))))
        rank = (1 + np.argmax(allow[0][:, orders], axis=2)).sum(axis=0)
        assert rank.min() == f[0, 0]
        assert rank[orders[:, 0] == 0].min() == n + f[1, 0]
    return f[0]/n, 1 + f[1]/n, 1 + obs.mean(axis=1)


def main(workers):
    by_count = {}
    with mp.Pool(workers) as pool:
        for item in pool.imap(play, range(START, START+GAMES), chunksize=16):
            if item is not None:
                by_count.setdefault(len(item[1]), []).append(item)
    results = []
    print("n, games, actual, walking floor, free order, origin first, observed order")
    for n, items in sorted(by_count.items()):
        pts, obs, scores = map(np.array, zip(*items))
        floor = dual(abs(pts[:, None, :] - pts[:, :, None]), 100) - 1.e-6
        walk = 200 * floor / n
        free, origin, fixed = firsts(pts, obs, check=True)
        base = walk + (42*(20-n)-7)/n + 5.
        row = np.column_stack((scores, walk, base+6*free, base+6*origin, base+6*fixed))
        assert np.all(row[:, 2:] <= row[:, 0, None] + 1.e-7)
        results.append(row)
        print(n, len(row), row.mean(axis=0))
    values = np.vstack(results)
    print("Complete, scored, 16:", GAMES, len(values), GAMES-len(values))
    print("Overall:", values.mean(axis=0))


if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv) > 1 else 1)
