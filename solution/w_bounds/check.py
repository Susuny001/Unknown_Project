"""Check the silent-channel inequalities and the offline Q4 route bound."""

import argparse
import math
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from statistics import fmean
from subprocess import check_output, run
import sys
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from flatbread_simulator import generate
from w_bounds.switches import BLIND, OVERHEAD, PER_KM, TOTAL, verify_switches

R = 1.7999999
LISTEN = 5 - OVERHEAD
SILENT = 19 * LISTEN


def arc(r, reach, lo, hi):
    """Upper bound on the fraction of a circle covered by one disk."""
    if r <= reach and lo <= reach - r:
        return 1.
    rho = min(hi, max(lo, math.sqrt(max(0., r*r - reach*reach))))
    if not rho:
        return 0.
    c = (r*r + rho*rho - reach*reach) / (2 * r * rho)
    return math.acos(max(-1., min(1., c))) / math.pi


def verify():
    # Bound each summand separately over every closed interval.
    rings = (.1, .3, 1.8)
    weights = (.9566, .5184, 16.)
    outward = .7244
    sensor = identify = 0.
    for i in range(280000):
        lo, hi = i / 100000, (i + 1) / 100000
        a, b, c = [arc(r, 1., lo, hi) for r in rings]
        front = min(c, math.acos(min(1., R / hi)) / math.pi)
        sensor = max(sensor, sum(x*w for x, w in zip((a, b, c), weights))/3 + outward*front)
        identify = max(identify, sum(arc(r, .02, lo, hi) * w for r, w in zip(
            rings, (weights[0], weights[1], weights[2] + outward))))
    total = (sum(weights) + outward) * (1 - math.comb(18, 2) * math.sqrt(1e-11))
    if not (sensor < 1. and identify < .062 and total > 18.19):
        raise ArithmeticError((sensor, identify, total))
    # The largest possible deduction per blind test occurs with five empty channels.
    residual = 3 - .041 * 200 / 5 - BLIND
    if min(LISTEN*l + residual*max(0, math.ceil((18.19-l)/.062)) for l in range(20)) < SILENT:
        raise ArithmeticError("invalid observation bound")
    print(f"listen ≤ {sensor:.8f}, identify ≤ {identify:.8f}, required ≥ {total:.8f}")


def bounds(exe, cases):
    data = "".join(f"{len(points)} " + " ".join(str(v / 1000) for p in points for v in p)
                   + "\n" for points in cases)
    out = check_output([exe], input=data, text=True)
    lengths = list(map(float, out.split()))
    results = []
    for points, length in zip(cases, lengths, strict=True):
        n = len(points)
        empty = 20 - n
        bound = ((200 - PER_KM) * length + empty * (TOTAL + SILENT) - 1) / n + 5
        results.append((n, length, bound))
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=50001)
    parser.add_argument("--rounds", type=int, default=3000)
    parser.add_argument("--workers", type=int, default=3)
    args = parser.parse_args()
    verify()
    verify_switches()
    maps = [generate(4, k).flatbreads for k in range(args.seed, args.seed + args.rounds)]
    cases = [[b.position for b in case] for case in maps if len(case) < 16]
    if not cases or args.workers < 1:
        parser.error("need non-16 maps and positive workers")
    with TemporaryDirectory() as directory:
        exe = Path(directory) / "route"
        run(["g++", "-O3", "-std=c++17", str(HERE / "route.cpp"), "-o", str(exe)], check=True)
        with ThreadPoolExecutor(args.workers) as pool:
            tasks = [pool.submit(bounds, exe, cases[i::args.workers]) for i in range(args.workers)]
            result = [r for task in tasks for r in task.result()]
    for n in [*range(10, 16), None]:
        group = [r for r in result if n is None or r[0] == n]
        if group:
            avg = fmean(r[2] for r in group)
            print(f"{n or 'all'} n={len(group)} route_term_km={fmean(r[1] for r in group):.5f}"
                  f" base={avg:.5f} one_listen_each={avg+6:.5f}")


if __name__ == "__main__":
    main()
