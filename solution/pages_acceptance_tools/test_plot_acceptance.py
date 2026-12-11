"""CLI regression tests. All inputs below are generated synthetic values."""
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from xml.etree import ElementTree as ET

SCRIPT = Path(__file__).with_name("plot_acceptance.py")
HEAD = "question,round,seconds_per_item,stop_seconds"
TREND = "question,checked_at,seconds_per_item"
NS = {"s": "http://www.w3.org/2000/svg"}


class PlotTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.csv = Path(temp.name) / "synthetic.csv"
        self.svg = self.csv.with_suffix(".svg")
        self.rows = [f"{q},{i},{int(q[1])+i/10},{20+i}" for q in ("Q3","Q4") for i in range(1,11)]

    def run_plot(self, rows, trend=False, ok=True, header=None, options=()):
        self.csv.write_text("\n".join([header or (TREND if trend else HEAD), *rows]) + "\n", encoding="utf-8-sig")
        result = subprocess.run([sys.executable, str(SCRIPT), *(["--trend"] if trend else []),
                                 *options, str(self.csv), str(self.svg)], capture_output=True, encoding="utf-8")
        self.assertEqual(ok, result.returncode == 0, result.stderr)
        if ok:
            return ET.parse(self.svg)
        self.assertIn("图未更新", result.stderr)
        return result.stderr

    def test_batch_graph_order_and_geometry(self):
        tree = self.run_plot(self.rows)
        svg = self.svg.read_bytes()
        self.run_plot(reversed(self.rows))
        self.assertEqual(svg, self.svg.read_bytes())
        lines = tree.findall(".//s:polyline", NS)
        self.assertEqual([len(line.get("points").split()) for line in lines], [10]*4)
        self.assertEqual(len(tree.findall(".//s:g[@id='seconds_per_item-Q3']/s:circle", NS)), 10)
        # Read actual samples: Q3 and Q4 share one y scale within a panel.
        a,b,c,d = [[tuple(map(float, p.split(","))) for p in line.get("points").split()] for line in lines]
        self.assertGreater(a[0][1], b[0][1])
        self.assertEqual(c, d)  # equal synthetic stop times
        self.assertEqual(c[-1], (900., 408.))

    def test_missing_or_bad_metrics_preserve_an_existing_svg(self):
        self.run_plot(self.rows)
        original = self.svg.read_bytes()
        for value in ("", "nan", "inf", "-1", "N/A"):
            with self.subTest(value=value):
                self.assertIn("seconds_per_item", self.run_plot(["Q3,1,"+value+",20",*self.rows[1:]], ok=False))
                self.assertEqual(original, self.svg.read_bytes())
        self.assertIn("stop_seconds", self.run_plot(["Q3,1,1,", *self.rows[1:]], ok=False))

    def test_duplicate_missing_invalid_or_extra(self):
        for rows, msg in [(self.rows+ [self.rows[0]], "重复"), (self.rows[:-1], "Q4/10"),
                          (["Q3,11,1,1",*self.rows[1:]], "局序"),
                          (["Q5,1,1,1",*self.rows[1:]], "question"),
                          (["Q3,1,1,2,extra",*self.rows[1:]], "4 列")]:
            with self.subTest(msg=msg):
                self.assertIn(msg, self.run_plot(rows, ok=False))
                self.assertFalse(self.svg.exists())

    def test_zero_is_a_valid_metric_not_a_placeholder(self):
        self.run_plot([f"{q},{i},0,0" for q in ("3","4") for i in range(1,11)])
        self.assertNotIn(b"nan", self.svg.read_bytes().lower())

    def test_trend_spacing_and_timezone_normalization(self):
        # Three constructed timestamps; the middle one is 1/4 into the interval.
        rows = [f"{q},2000-01-{d:02d}T00:00:00Z,1" for q in ("Q3","Q4") for d in (1,2,5)]
        rows[3] = "Q4,2000-01-01T08:00:00+08:00,1"
        tree = self.run_plot(rows, trend=True)
        first = tree.find(".//s:polyline", NS)
        xs = [float(p.split(",")[0]) for p in first.get("points").split()]
        self.assertEqual(xs, [100,300,900])
        self.assertEqual(len(tree.findall(".//s:polyline", NS)), 2)
        self.assertEqual(len(tree.findall(".//s:g[@id='stop_seconds-Q3']", NS)), 0)
        # Different actual timestamps are accepted; no phantom alignment points.
        tree = self.run_plot(rows[:-1], trend=True)
        self.assertEqual([len(p.get("points").split()) for p in tree.findall(".//s:polyline", NS)], [3,2])
        self.assertIn("Q4", self.run_plot(rows[:3], trend=True, ok=False))
        tree = self.run_plot([row+",9999" for row in rows], trend=True, header=TREND+",stop_seconds")
        self.assertNotIn("9999", self.svg.read_text())
        self.assertEqual(len(tree.findall(".//s:polyline", NS)), 2)
        self.assertIn("checked_at", self.run_plot(["Q3,2000-01-01,1"], trend=True, ok=False))

    def test_trend_one_snapshot_and_duplicates(self):
        rows = ["Q3,2000-01-01T00:00Z,2", "Q4,2000-01-01T00:00Z,2"]
        tree = self.run_plot(rows, trend=True)
        self.assertEqual(len(tree.findall(".//s:polyline", NS)), 0)  # singleton = observed marker only
        self.assertEqual(len(tree.findall(".//s:g[@id]/s:*/s:title", NS)), 2)
        self.assertIn("重复", self.run_plot([*rows, rows[0]], trend=True, ok=False))


    def test_twenty_four_planned_starts_but_no_made_up_observations(self):
        start = ["--window-start", "2000-01-01T00:00Z"]
        end = ["--window-end", "2000-01-01T11:30Z"]
        tree = self.run_plot([], trend=True, options=start)
        self.assertIn("没有可绘制的实测", self.svg.read_text())
        self.assertEqual(len(tree.findall(".//s:g[@id='planned-slot-starts']/s:line", NS)), 24)
        for q in ("Q3", "Q4"):
            self.assertEqual(len(tree.find(f".//s:g[@id='seconds_per_item-{q}']", NS)), 0)
        empty = self.svg.read_bytes()
        self.run_plot([], trend=True, options=end)
        self.assertEqual(empty, self.svg.read_bytes())
        self.run_plot([], trend=True, options=start+end)
        self.assertEqual(empty, self.svg.read_bytes())
        self.assertIn("没有数据行", self.run_plot([], trend=True, ok=False))
        self.assertIn("末槽", self.run_plot([], trend=True, ok=False,
                                      options=start+["--window-end","2000-01-01T12:00Z"]))

    def test_real_timestamps_gaps_and_last_half_hour(self):
        rows = ["Q3,2000-01-01T00:15Z,2", "Q3,2000-01-01T00:47Z,3",
                "Q3,2000-01-01T02:07Z,4", "Q4,2000-01-01T11:59Z,5",
                "Q4,2000-01-01T12:00Z,900"]  # exclusive end
        tree = self.run_plot(rows, trend=True, options=["--window-start","2000-01-01T00:00Z"])
        group = tree.find(".//s:g[@id='seconds_per_item-Q3']", NS)
        self.assertEqual([float(p.get("cx")) for p in group.findall("s:circle", NS)],
                         [116.67,152.22,241.11])
        self.assertEqual([len(p.get("points").split()) for p in group.findall("s:polyline", NS)], [2])
        q4 = tree.find(".//s:g[@id='seconds_per_item-Q4']", NS)
        self.assertEqual(len(q4.findall("s:path", NS)), 1)
        self.assertIn("2000-01-01T11:59", q4.find("s:path/s:title", NS).text)
        tree = self.run_plot(rows[:1], trend=True, options=["--window-start","2000-01-01T00:00Z"])
        self.assertEqual(len(tree.find(".//s:g[@id='seconds_per_item-Q4']", NS)), 0)


if __name__ == "__main__":
    unittest.main()
