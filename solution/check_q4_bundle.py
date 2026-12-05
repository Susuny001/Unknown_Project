"""Verify Q4 default behavior from exactly the Python files shipped to the browser.

The browser Worker writes the release modules and calls flatbread_game.play_game.
This reproduces that source-loading/entry path in separate Python processes;
it does not replace a deployed Chromium/Pyodide end-to-end check.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory


RUN = r"""
import json
import math
import sys

# This process sees only the modules delivered in its release bundle.
sys.path.insert(0, sys.argv[1])
from flatbread_game import play_game
from flatbread_q4_coverage import certifies_arena_exact
from flatbread_simulator import CHANNELS, MAX_FLATBREADS

game = play_game(4, int(sys.argv[2]))
result = game["result"]
actions = result["actions"]
assert actions and all(a["elapsed_s"] >= 0 for a in actions)
assert math.isclose(sum(a["duration_s"] for a in actions), result["time_until_strategy_stops_s"],
                    rel_tol=0., abs_tol=1e-7)
assert result["threshold_seconds"] == 250 and not result["threshold_inclusive"]
assert result["eaten"] == result["total"]
if result["eaten"] < MAX_FLATBREADS:
    eaten = {a["channel"] for a in actions if a["action"] == "eat" and a["result"]}
    # This detector expects the project's actual beacon-only closure: independently
    # prove every missing channel saw a complete set of negative beacon observations.
    certificates = {}
    for channel in set(CHANNELS) - eaten:
        sites = frozenset(tuple(a["position_m"]) for a in actions if a["action"] == "listen"
                          and a["channel"] == channel and a["result"] == "absent")
        if sites not in certificates:
            certificates[sites] = certifies_arena_exact(sites)
        assert certificates[sites], f"unproven coverage on untouched channel {channel}"
game["legal_beacon_closure_checked"] = True
print(json.dumps(game))
"""


def play_release(path: Path, seed: int) -> dict:
    release = json.loads(path.read_text(encoding="utf-8"))
    with TemporaryDirectory(prefix="q4-web-") as output:
        base = Path(output)
        for name, source in release["modules"].items():
            if Path(name).name != name or not name.endswith(".py"):
                raise ValueError(f"unsafe release module: {name}")
            (base / name).write_text(source, encoding="utf-8")
        raw = subprocess.check_output([sys.executable, "-I", "-B", "-c", RUN, output, str(seed)],
                                      cwd=output, env=dict(os.environ), text=True, timeout=300.)
    replay = json.loads(raw)
    replay["algorithm_commit"] = release["commit"]
    return replay


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("seed", type=int)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    old, new = play_release(args.reference, args.seed), play_release(args.candidate, args.seed)
    actions_before, actions_after = (game["result"]["actions"] for game in (old, new))
    mismatch = next((i for i, (a, b) in enumerate(zip(actions_before, actions_after), 1) if a != b), None)
    if mismatch is None and len(actions_before) == len(actions_after):
        raise AssertionError("same replay actions; commit label alone is not a behavior change")
    if mismatch is None:
        mismatch = min(len(actions_before), len(actions_after)) + 1
    if args.output:
        args.output.mkdir(parents=True, exist_ok=True)
        for name, replay in (("old", old), ("new", new)):
            (args.output / f"q4-{args.seed}-{name}.json").write_text(
                json.dumps(replay, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({
        "seed": args.seed,
        "first_differing_action": mismatch,
        "old": {**{k: v for k, v in old["result"].items() if k != "actions"},
                "differing": actions_before[mismatch - 1:mismatch + 2]},
        "new": {**{k: v for k, v in new["result"].items() if k != "actions"},
                "differing": actions_after[mismatch - 1:mismatch + 2]},
    }, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
