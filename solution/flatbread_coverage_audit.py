"""Independent offline check of active-stop time and actual swept-channel sites."""

import argparse
import json
import math
from functools import lru_cache
from pathlib import Path

from flatbread_q3 import field_covered
from flatbread_q4_coverage import certifies_arena_exact
from flatbread_simulator import CHANNELS, MAX_FLATBREADS


@lru_cache(maxsize=128)
def covered(question, sites):
    if question == 3:
        return field_covered(set(sites))
    if question == 4:
        return certifies_arena_exact(sites)
    raise ValueError("expected Q3 or Q4")


def audit(replay):
    scene, result = replay['scenario'], replay['result']
    question = scene['question']
    expected = {item['channel'] for item in scene['flatbreads']}
    total = len(expected)
    eaten = set()
    sites = {channel: set() for channel in CHANNELS}
    elapsed = 0.
    repeated = 0
    for action in result['actions']:
        elapsed += action['duration_s']
        if action['action'] == 'eat' and action['result']:
            eaten.add(action['channel'])
        if action['action'] == 'listen':
            channel = action['channel']
            point = tuple(action['position_m'])
            repeated += int(point in sites[channel])
            sites[channel].add(point)
    t = elapsed / total
    complete = eaten == expected and result['total'] == total and result['eaten'] == total
    account = (math.isclose(elapsed, result['time_until_strategy_stops_s'], rel_tol=1e-12)
               and math.isclose(t, result['seconds_per_flatbread_until_stop'], rel_tol=1e-12))
    at_limit = len(eaten) == MAX_FLATBREADS and complete
    missing = sorted(set(CHANNELS) - expected)
    unproved = [] if at_limit else [ch for ch in missing if not covered(question, frozenset(sites[ch]))]
    verified = complete and account and not unproved
    cutoffs = (200,) if question == 3 else (500, 450, 400, 350)
    return dict(question=question, seed=scene['seed'], total=total, complete=complete,
                time_verified=account, stop_s=elapsed, seconds_per_item=t, repeated_listens=repeated,
                site_counts={ch: len(sites[ch]) for ch in missing}, unproved=unproved,
                basis='count_limit' if at_limit else 'per_channel', verified=verified,
                comparisons={limit: ('=' if t == limit else '<' if t < limit else '>') for limit in cutoffs})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('replays', type=Path, nargs='+')
    reports = [audit(json.loads(path.read_text(encoding='utf-8'))) for path in parser.parse_args().replays]
    reports.sort(key=lambda row: row['seed'])
    seeds = [row['seed'] for row in reports]
    consecutive = (len({row['question'] for row in reports}) == 1
                   and seeds == list(range(seeds[0], seeds[0] + 10)))
    verified = all(row['verified'] for row in reports)
    print(json.dumps(dict(ten_consecutive=consecutive, verified=verified, cases=reports), indent=2))
    if not verified:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
