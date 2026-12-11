import copy
import unittest
from audit_course_replays import audit,canonical,digest


def fixture():
    samples={}
    for i in range(10,20):
        sc={"question":4,"seed":i,"flatbreads":[{"channel":1},{"channel":2}]}
        acts=[{"action":"eat","channel":n,"result":True,"duration_s":1.0,"elapsed_s":float(n)}
              for n in (1,2)]
        r={"question":4,"seed":i,"actions":acts,"time_until_strategy_stops_s":2.0,
           "total":2,"eaten":2,"complete":True}
        samples["question4-seed%d.json"%i]={"scenario":sc,"result":r}
    input_rows=[{"seed":j["scenario"]["seed"],"scenario_sha256":digest(canonical(j["scenario"]))}
                for j in samples.values()]
    plan={"baseline_ref":"a"*40,"candidate_ref":None,"rounds":10,"metric":"seconds-per-item",
          "clock":"time_until_strategy_stops_s","comparison":"<=","cases":{"4":{"start_seed":10,
          "end_seed":19,"inputs_sha256":digest(canonical(input_rows)),"thresholds":[500,450,400,350]}}}
    return plan,samples


def run(p,s,role="baseline",edit_receipt=None,expected=None):
    raw={k:canonical(v) for k,v in s.items()}
    receipt={"source_ref":p["baseline_ref"],"files":{k:digest(v) for k,v in raw.items()}}
    if edit_receipt:
        edit_receipt(receipt)
    b=canonical(receipt)
    return audit(p,4,role,b,expected if expected is not None else digest(b),raw.__getitem__)


class AuditTest(unittest.TestCase):
    def test_clean_but_no_coverage_proof(self):
        p,s=fixture()
        r=run(p,s)
        self.assertTrue(r["score"]["thresholds"]["350"])
        self.assertIn("not_verified",r["coverage"])
        self.assertEqual(r["receipt_matched_source_ref"],p["baseline_ref"])

    def test_frozen_inputs_source_bytes(self):
        p,s=fixture()
        for args in (dict(role="candidate"),dict(expected="0"*64),
                     dict(edit_receipt=lambda r:r.update(source_ref="b"*40)),
                     dict(edit_receipt=lambda r:r["files"].pop(next(iter(s)))),
                     dict(edit_receipt=lambda r:r["files"].update({next(iter(s)):"0"*64}))):
            with self.subTest(args=list(args)):
                with self.assertRaises(ValueError): run(p,s,**args)
        s[next(iter(s))]["scenario"]["new_field"]=1
        with self.assertRaisesRegex(ValueError,"inputs mismatch"): run(p,s)

    def test_action_chain_collection_and_seed_even_if_resealed(self):
        p,original=fixture()
        for kind in ("duration","stop","duplicate","unknown","eaten","complete","seed","version"):
            s=copy.deepcopy(original)
            j=s[next(iter(s))]
            r=j["result"]
            if kind=="duration": r["actions"][-1]["duration_s"]=0.5
            if kind=="stop": r["time_until_strategy_stops_s"]=2.5
            if kind=="duplicate": r["actions"][-1]["channel"]=1
            if kind=="unknown": r["actions"][-1]["channel"]=3
            if kind=="eaten": r["eaten"]=1
            if kind=="complete": r["complete"]=False
            if kind=="seed": r["seed"]=99
            if kind=="version": j["algorithm_commit"]="b"*40
            with self.subTest(kind=kind):
                with self.assertRaises(ValueError): run(p,s)

    def test_raw_floats_round_trip_but_independent_rounding_changes_record(self):
        p,s=fixture()
        r=next(iter(s.values()))["result"]
        r["actions"][0].update(duration_s=0.1,elapsed_s=0.1)
        r["actions"][1].update(duration_s=0.2,elapsed_s=0.1+0.2)
        r["time_until_strategy_stops_s"]=0.1+0.2
        self.assertEqual(run(p,s)["score"]["cases"][0]["stop_seconds"],0.1+0.2)
        r["actions"][1]["elapsed_s"]=0.3
        with self.assertRaisesRegex(ValueError,"time chain"):
            run(p,s)
