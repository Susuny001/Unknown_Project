import unittest
from score_consecutive import score


def fixture(question=4, stop=3500):
    return [dict(result=dict(question=question, seed=i, eaten=10, total=10, complete=True,
                             time_until_strategy_stops_s=stop, collection_time_s=50,
                             passes=False)) for i in range(100,110)]


class ScoreTest(unittest.TestCase):
    def test_inclusive_and_clock(self):
        logs=fixture()
        self.assertTrue(score(4,100,logs,"seconds-per-item")["thresholds"]["350"])
        logs[4]["result"]["time_until_strategy_stops_s"] += 0.01
        self.assertEqual(score(4,100,logs,"seconds-per-item")["thresholds"],
                         {"500":True,"450":True,"400":True,"350":False})
        self.assertFalse(score(4,100,logs,"total-seconds")["thresholds"]["500"])
        self.assertTrue(score(3,100,fixture(3,2000),"seconds-per-item")["thresholds"]["200"])

    def test_ten_and_complete(self):
        for kind in ("short","duplicate","uneaten","unfinished","wrong_question","nan"):
            with self.subTest(kind=kind):
                logs=fixture()
                if kind=="short": logs.pop()
                elif kind=="duplicate": logs[-1]["result"]["seed"]=100
                elif kind=="uneaten": logs[0]["result"]["eaten"]=9
                elif kind=="unfinished": logs[0]["result"]["unfinished_route_proof"]={}
                elif kind=="wrong_question": logs[0]["result"]["question"]=3
                elif kind=="nan": logs[0]["result"]["time_until_strategy_stops_s"]=float("nan")
                if kind in ("uneaten","unfinished"):
                    self.assertFalse(any(score(4,100,logs,"seconds-per-item")["thresholds"].values()))
                else:
                    with self.assertRaises(ValueError): score(4,100,logs,"seconds-per-item")
