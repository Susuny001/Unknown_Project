#!/usr/bin/env python3
"""Offline receipt verifier for the flatbread adaptation. See README.zh.md."""
import argparse
import csv
import hashlib
import hmac
import json
import math
import os
from pathlib import Path
import re
import sys
from functools import lru_cache

SITE = "https://susuny001.github.io/Unknown_Project/"
SCHEMA = "flatbread.pages.capture.v1"
HEX = r"[0-9a-f]"
KEYS = {(q, i) for q in (3, 4) for i in range(1, 11)}
LIMITS = {3: (250,), 4: (500, 450, 400, 350)}
CAP = 32 * 1024 * 1024

class EvidenceError(ValueError):
    pass

def need(test):
    if not test:
        raise EvidenceError()

def unique(pairs):
    res = {}
    for k, v in pairs:
        need(k not in res)
        res[k] = v
    return res

def parse(b):
    def bad(_):
        raise EvidenceError()
    return json.loads(b, object_pairs_hook=unique, parse_constant=bad)

def read(path, cap):
    with path.open("rb") as f:
        b = f.read(cap + 1)
    need(len(b) <= cap)
    return b

def number(x):
    need(type(x) in (int, float) and math.isfinite(x) and abs(x) <= 1e12)
    return float(x)

def count(x):
    need(type(x) is int)
    return x

def pair(x):
    need(type(x) is list and len(x) == 2)
    return tuple(number(v) for v in x)

def matchhex(v, n):
    return type(v) is str and bool(re.fullmatch(HEX + "{" + str(n) + "}", v))

def authenticated(args):
    # The TRUST decision is made by a separate collector at capture, not by this script.
    key = read(args.capture_key, 32)
    need(len(key) == 32)
    manifest_bytes = read(args.bundle / "capture.json", 131072)
    sig = read(args.bundle / "capture.hmac", 80).decode("ascii").strip()
    need(matchhex(sig, 64))
    need(hmac.compare_digest(hmac.new(key, manifest_bytes, "sha256").hexdigest(), sig))
    m = parse(manifest_bytes)
    need(m["schema"] == SCHEMA and m["origin"] == SITE)
    need(m["verified_runtime_commit"] == args.sha and m["mode"] == "original-series")
    entries = {}
    need(type(m["records"]) is list and len(m["records"]) <= 20)
    seen = set()
    for row in m["records"]:
        slot = count(row["question"]), count(row["round"])
        blob = row["replay_sha256"]
        need(slot in KEYS and slot not in entries and matchhex(blob, 64) and blob not in seen)
        seen.add(blob)
        entries[slot] = blob
    return entries

# Each binary64 station has an exact rational value with power-of-two denominator.
def exact_point(p, scale):
    vals = []
    for f in p:
        a, b = f.as_integer_ratio()
        vals.append(a * (scale // b))
    return tuple(vals)

def cross(a, b, p):
    return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])

def hull(points):
    points = sorted(set(points))
    if len(points) < 3:
        return []
    def half(ps):
        h = []
        for p in ps:
            while len(h) >= 2 and cross(h[-2], h[-1], p) <= 0:
                h.pop()
            h.append(p)
        return h
    return half(points)[:-1] + half(reversed(points))[:-1]

@lru_cache(maxsize=64)
def coverage(q, listens, identifies):
    """Sufficient continuous proof; no grid-point sampling can prove a pass."""
    D = max(1 << 24, max((v.as_integer_ratio()[1] for p in listens + identifies for v in p), default=1))
    R = 1800 * D
    ls = [exact_point(p, D) for p in listens]
    ids = [exact_point(p, D) for p in identifies]
    # One mm inside each reception limit for robustness around binary64 boundaries.
    # Uses no direction/locations or reception radii from hidden scenario truth.
    # A strict positive hull margin also avoids directional boundary roundoff.
    rl = (1000 * D - D // 1000) ** 2
    ri = (20 * D - D // 1000) ** 2
    margin = D // 1000
    if not ids and len(ls) < (1 if q == 3 else 3):
        return False
    nodes = [(-R, -R, R, R, 0)]
    work = 0
    while nodes:
        a, b, c, d, depth = nodes.pop()
        work += len(ls) + len(ids) + 1
        if work > 1000000:
            return False
        if max(a, -c, 0)**2 + max(b, -d, 0)**2 > R*R:
            continue
        def maxdist2(p):
            return max(abs(a-p[0]), abs(c-p[0]))**2 + max(abs(b-p[1]), abs(d-p[1]))**2
        if any(maxdist2(p) <= ri for p in ids):
            continue
        near = [p for p in ls if maxdist2(p) <= rl]
        if q == 3 and near:
            continue
        if q == 4 and len(near) >= 3:
            h = hull(near)
            def safe_edge(u, v):
                # Conservative 1mm inward margin (L1 edge length >= L2).
                gap = margin * (abs(v[0]-u[0]) + abs(v[1]-u[1]))
                return all(cross(u, v, p) >= gap for p in ((a,b),(a,d),(c,b),(c,d)))
            if len(h) >= 3 and all(safe_edge(h[i-1], p) for i, p in enumerate(h)):
                continue
        if depth >= 15:
            return False
        x, y = (a+c)//2, (b+d)//2
        nodes.extend([(u,v,w,z,depth+1) for u,w in ((a,x),(x,c)) for v,z in ((b,y),(y,d))])
    return True

def audit(g, q, seed, sha):
    s, r = g["scenario"], g["result"]
    need(g["algorithm_commit"] == sha and g.get("custom", False) is False)
    need(matchhex(g["id"], 32))
    need(count(s["question"]) == count(r["question"]) == q)
    need(count(s["seed"]) == count(r["seed"]) == seed)
    N = count(r["total"])
    breads = s["flatbreads"]
    need(type(breads) is list and 10 <= N == len(breads) <= 16)
    entire = set(range(1, 21))
    positions = {}
    for bread in breads:
        ch, p = count(bread["channel"]), pair(bread["position"])
        need(ch in entire and ch not in positions and math.hypot(*p) <= 1800.000001)
        rb = number(bread["reception_radius"])
        deg = bread["direction_deg"]
        need(1000 <= rb <= 1500 and (deg is None or (q == 4 and 0 <= number(deg) < 360)))
        positions[ch] = p
    unknown = entire - set(positions)
    listens = {ch: set() for ch in unknown}
    identifies = {ch: set() for ch in unknown}
    actions = r["actions"]
    need(type(actions) is list and 0 < len(actions) <= 100000)
    t, pos, tuned = 0.0, (0.0, 0.0), 1
    eaten, identified = set(), set()
    last_bite = None
    for a in actions:
        name = a["action"]
        sec, after, p = number(a["duration_s"]), number(a["elapsed_s"]), pair(a["position_m"])
        need(sec > 0 and after > t and after == t + sec)
        t = after
        if name == "move":
            length = math.dist(pos, p)
            need(length > 0 and math.isclose(length, number(a["distance_m"]), rel_tol=1e-12, abs_tol=1e-9))
            need(math.isclose(sec, length/5, rel_tol=1e-12, abs_tol=1e-9))
            pos = p
            continue
        ch = count(a["channel"])
        need(ch in entire and p == pos)
        if name == "switch":
            need(sec == 1 and ch != tuned)
            tuned = ch
        elif name == "listen":
            kind = a["result"]
            need(sec == 5 and ch == tuned and kind in ("absent", "strong", "bearing"))
            if ch in unknown:
                need(kind == "absent")
                listens[ch].add(p)
        elif name == "identify":
            value = a["result"]
            found = ch in positions and ch not in eaten and math.dist(p, positions[ch]) <= 20
            need(sec == 3 and (value is not None) == found)
            if found:
                need(pair(value) == positions[ch])
                identified.add(ch)
            if ch in unknown:
                identifies[ch].add(p)
        elif name == "eat":
            found = ch in identified and ch not in eaten and p == positions[ch]
            need(sec == 2 and a["result"] is found)
            if found:
                eaten.add(ch)
                last_bite = t
        else:
            raise EvidenceError()
    all_eaten = len(eaten) == N
    need(count(r["eaten"]) == len(eaten) and r["complete"] is all_eaten)
    need(r["uneaten_channels"] == sorted(set(positions) - eaten))
    need(r["collection_time_s"] == last_bite)
    need(number(r["time_until_strategy_stops_s"]) == t)
    need(number(r["seconds_per_flatbread_until_stop"]) == t / N)
    complete_proof = all_eaten and all(coverage(q, tuple(sorted(listens[ch])), tuple(sorted(identifies[ch])))
                                      for ch in sorted(unknown))
    return g["id"], t, N, all_eaten, complete_proof

def grade(records, q, limit):
    rows = [records.get((q,i)) for i in range(1, 11)]
    # A counterexample in any authenticated, uniquely mapped slot suffices.
    if any(row and (row[1] > limit * row[2] or not row[3]) for row in rows):
        return "不通过"
    if all(row and row[4] for row in rows):
        return "通过"
    return "无法验收"

def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--sha", required=True, help="frozen 40-character lowercase Git commit SHA")
    ap.add_argument("--bundle", type=Path, required=True, help="private bundle directory")
    ap.add_argument("--first-seed-file", type=Path, required=True, help="private original selection; single integer, not a CLI value")
    ap.add_argument("--capture-key", type=Path, help="independently trusted original recorder's raw 32-byte HMAC key")
    ap.add_argument("--csv", type=Path, help="optional new local private chart CSV, never overwritten")
    args = ap.parse_args(argv)
    if not matchhex(args.sha,40):
        print("无法验收：版本必须是完整的 40 位小写 SHA。", file=sys.stderr)
        return 2
    records = {}
    caught = (OSError, UnicodeError, ValueError, KeyError, OverflowError, TypeError, RecursionError)
    try:
        need(args.capture_key is not None)
        manifest = authenticated(args)
        raw = read(args.first_seed_file, 128).decode("ascii").strip()
        need(re.fullmatch(r"-?(0|[1-9][0-9]*)", raw))
        base = int(raw)
        need(-(2**53-1) <= base <= 2**53-1-9)
    except caught:
        manifest = {}
    ids = {}
    for (q,i), digest in sorted(manifest.items()):
        try:
            b = read(args.bundle / f"q{q}" / f"{i:02}.json", CAP)
            need(hashlib.sha256(b).hexdigest() == digest)
            r = audit(parse(b), q, base+i-1, args.sha)
            ids.setdefault(r[0], []).append((q,i))
            records[q,i] = r
        except caught:
            continue
    for slots in ids.values():
        if len(slots) > 1:
            for k in slots:
                records.pop(k, None)
    print(f"版本 {args.sha}")
    grades = []
    for q in (3,4):
        for lim in LIMITS[q]:
            verdict = grade(records, q, lim)
            grades.append(verdict)
            print(f"第{q}问 ≤{lim} 秒/枚：{verdict}")
    if args.csv:
        if set(records) != KEYS:
            print("未写图表：缺少可核验且不重复的二十局计时。", file=sys.stderr)
            return 2
        try:
            # Never overwrite a source file or an earlier chart.
            with os.fdopen(os.open(args.csv, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600),
                           "w", encoding="utf-8", newline="") as f:
                out = csv.writer(f)
                out.writerow(("question","round","seconds_per_item","stop_seconds"))
                for (q,i), (_,t,n,_,_) in sorted(records.items()):
                    out.writerow((q,i,repr(t/n),repr(t)))
        except OSError:
            print("无法新建图表文件。", file=sys.stderr)
            return 2
    return 2 if "无法验收" in grades else int("不通过" in grades)

if __name__ == "__main__":
    sys.exit(main())
