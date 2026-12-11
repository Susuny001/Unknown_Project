"""Offline audit: consumes frozen logs only. Never imports or runs any game policy."""
import argparse
import hashlib
import json
import math
import re
from pathlib import Path
from score_consecutive import score


def digest(data):
    return hashlib.sha256(data).hexdigest()


def canonical(obj):
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), ensure_ascii=True,
                      allow_nan=False).encode("ascii")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def number(x):
    return type(x) in (int, float) and math.isfinite(x) and x >= 0


def audit(plan, question, role, receipt_bytes, expected_receipt_sha256, read_bytes):
    require(role in ("baseline", "candidate"), "invalid role")
    ref = plan.get(role+"_ref")
    require(isinstance(ref,str) and re.fullmatch(r"[0-9a-f]{40}",ref), "source not frozen")
    require(digest(receipt_bytes) == expected_receipt_sha256, "receipt digest mismatch")
    receipt = json.loads(receipt_bytes)
    require(receipt["source_ref"] == ref, "recorded source does not match frozen version")
    q = plan["cases"][str(question)]
    start = q["start_seed"]
    require(plan["rounds"] == 10 and q["end_seed"] == start+9, "bad batch bounds")
    seeds = range(start,start+10)
    names = [f"question{question}-seed{i}.json" for i in seeds]
    require(set(receipt["files"]) == set(names), "receipt must cover exactly the ten logs")
    batch, rows = [], []
    for i,name in zip(seeds,names):
        data = read_bytes(name)
        require(digest(data) == receipt["files"][name], "log digest mismatch: "+name)
        log = json.loads(data)
        require(log.get("algorithm_commit",ref) == ref, "log source mismatch: "+name)
        sc,r = log["scenario"],log["result"]
        require(all(type(x.get(k)) is int and x[k] == val for x in (sc,r)
                    for k,val in (("question",question),("seed",i))), "wrong input identity: "+name)
        rows.append({"seed":i,"scenario_sha256":digest(canonical(sc))})
        targets = [x["channel"] for x in sc["flatbreads"]]
        require(all(type(t) is int for t in targets) and len(set(targets)) == len(targets)
                and len(targets) > 0, "invalid scenario IDs: "+name)
        seen,elapsed = set(),0.0
        for a in r["actions"]:
            d,end = a["duration_s"],a["elapsed_s"]
            require(number(d) and number(end), "invalid action time: "+name)
            elapsed += d
            require(elapsed == end, "broken time chain: "+name)
            if a["action"] == "eat" and a.get("result") is True:
                c = a["channel"]
                require(type(c) is int and c in targets and c not in seen,
                        "unknown/duplicate collection: "+name)
                seen.add(c)
        stop = r["time_until_strategy_stops_s"]
        require(number(stop) and elapsed == stop, "stop time mismatch: "+name)
        require(type(r["total"]) is int and r["total"] == len(targets) and
                type(r["eaten"]) is int and r["eaten"] == len(seen) and
                r["complete"] is (len(seen)==len(targets)), "collection mismatch: "+name)
        batch.append(log)
    require(digest(canonical(rows)) == q["inputs_sha256"], "frozen inputs mismatch")
    report = score(question,start,batch,plan["metric"])
    require(plan["clock"] == "time_until_strategy_stops_s" and plan["comparison"] == "<=" and
            set(report["thresholds"]) == {str(v) for v in q["thresholds"]}, "score/manifest mismatch")
    return {"receipt_matched_source_ref":ref,"receipt_sha256":expected_receipt_sha256,
            "coverage":"not_verified_no_coverage_certificate_checked","score":report}


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--manifest", required=True,type=Path)
    p.add_argument("--role", choices=("baseline","candidate"),required=True)
    p.add_argument("--question",type=int,choices=(3,4),required=True)
    p.add_argument("--logs",type=Path,required=True)
    p.add_argument("--receipt",type=Path,required=True)
    p.add_argument("--receipt-sha256",required=True,help="Independently recorded run-receipt hash.")
    a=p.parse_args()
    try:
        report=audit(json.loads(a.manifest.read_bytes()),a.question,a.role,a.receipt.read_bytes(),
                     a.receipt_sha256,lambda n:(a.logs/n).read_bytes())
    except (OSError,ValueError,TypeError,KeyError) as e:
        p.error(str(e))
    print(json.dumps(report,indent=2,allow_nan=False))
