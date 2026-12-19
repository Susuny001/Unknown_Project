"""Compare geometric pruning and Q4 selection with the original dense solver."""
import random
import unittest
from types import SimpleNamespace

from flatbread_search import WINDOW, interleave, q4_interleave


class Q4ContactWindowTests(unittest.TestCase):
    def check_layout(self, at, stops, visits):
        chosen = list(visits)
        if len(chosen) > WINDOW:
            chosen.sort(key=lambda v: abs(v.aim - at))
            if not stops:
                chosen = chosen[:WINDOW]
            elif len(chosen) > 8:
                anchors = [at] + list(stops[:2])
                far = sorted(chosen[WINDOW:], key=lambda c: min(
                    abs(c.aim - a) + abs(c.aim - b) - abs(a - b)
                    for a, b in zip(anchors, anchors[1:])))
                chosen = chosen[:WINDOW] + far[:8 - WINDOW]
        expected = interleave(at, stops, chosen, limit=max(1, len(chosen)))
        got = q4_interleave(at, stops, visits)
        self.assertEqual(got, expected)

    def test_coincident_waypoints_keep_station_first_on_ties(self):
        for count in range(10):
            visits = [SimpleNamespace(aim=0j, channel=i) for i in range(count)]
            for stops in ([], [0j], [0j, 0j]):
                self.check_layout(0j, stops, visits)

    def test_small_and_overflow_windows_with_varied_station_counts(self):
        # Generates geometry only; it does not access any official game seed.
        rng = random.Random(162195000)
        for trial in range(360):
            def point():
                if trial % 3 == 0:
                    return complex(rng.randrange(-4, 5), rng.randrange(-4, 5))
                return complex(rng.uniform(-1700, 1700), rng.uniform(-1700, 1700))
            at = point()
            stops = [point() for _ in range(rng.randrange(18))]
            visits = [SimpleNamespace(aim=point(), channel=i)
                      for i in range(rng.randrange(13))]
            self.check_layout(at, stops, visits)


if __name__ == "__main__":
    unittest.main()
