import json
import unittest
from dataclasses import asdict
from pathlib import Path
from tempfile import TemporaryDirectory

from flatbread_replay import ReplayStore
from flatbread_replay_audit import audit
from flatbread_simulator import Flatbread, Scenario, Simulator


class ReplayTests(unittest.TestCase):
    def test_old_history_uses_stop_mean_without_rewriting_the_saved_game(self):
        with TemporaryDirectory() as folder:
            directory = Path(folder)
            game_id = "a" * 32
            path = directory / f"{game_id}.json"
            saved = {"id": game_id, "created_at": "2026-06-01T00:00:00+00:00", "result": {
                "question": 4, "seed": 7, "eaten": 10, "total": 10, "collection_time_s": 2000.,
                "time_until_strategy_stops_s": 3500., "seconds_per_flatbread": 200.,
                "passes": True, "threshold_seconds": 250, "threshold_inclusive": False,
            }}
            raw = json.dumps(saved)
            path.write_text(raw, encoding="utf-8")
            store = ReplayStore(directory)
            self.assertEqual(store.history()[0]["seconds_per_flatbread"], 350.)
            self.assertEqual(store.load(game_id), saved)
            self.assertEqual(path.read_text(encoding="utf-8"), raw)

    def test_a_generated_game_is_available_on_reopening(self):
        with TemporaryDirectory() as folder:
            directory = Path(folder)
            saved = ReplayStore(directory).save_game(4, 66823)
            self.assertTrue(saved["result"]["complete"])
            self.assertEqual(saved["result"]["eaten"], 10)

            reopened = ReplayStore(directory)
            history = reopened.history()
            self.assertEqual([record["id"] for record in history], [saved["id"]])
            replay = reopened.load(history[0]["id"])
            self.assertEqual(replay["scenario"]["seed"], 66823)
            self.assertEqual(sum(action["action"] == "eat" and action["result"] is True
                                 for action in replay["result"]["actions"]), 10)

    def test_audit_distinguishes_discovery_and_confirmation(self):
        scenario = Scenario(4, 0, (Flatbread(2, (3.0, 0.0), 1000.0),))
        sim = Simulator(scenario, log=True)
        sim.robot.listen(2)
        sim.robot.identify(2)
        sim.robot.move((3.0, 0.0))
        sim.robot.eat(2)
        sim.robot.listen(3)
        sim.robot.move((900.0, 0.0))
        sim.robot.listen(3)
        sim.robot.move((3.0, 0.0))
        sim.robot.listen(3)

        report = audit({"scenario": asdict(scenario), "result": sim.result()})
        timed, *confirmation = report["survey_stops"]
        self.assertEqual(timed["new_detections"], [{"channel": 2, "action_index": 1, "elapsed_s": 6.0}])
        self.assertFalse(timed["after_last_bite"])
        self.assertEqual(len(confirmation), 3)
        self.assertTrue(all(stop["after_last_bite"] for stop in confirmation))
        self.assertEqual(confirmation[-1]["rechecked_channels_at_same_position"], [3])
        self.assertEqual(report["longest_moves_through_last_bite"][0]["distance_m"], 3.0)
        self.assertEqual(report["longest_moves"][0]["distance_m"], 897.0)

    def test_audit_reads_the_last_bite_from_a_historical_interruption(self):
        scenario = Scenario(4, 0, (Flatbread(1, (0., 0.), 1000.), Flatbread(2, (100., 0.), 1000.)))
        simulation = Simulator(scenario, log=True)
        simulation.robot.listen(1)
        no_bites = audit({"scenario": asdict(scenario), "result": simulation.result()})
        self.assertFalse(no_bites["survey_stops"][0]["after_last_bite"])
        self.assertEqual(no_bites["longest_moves_through_last_bite"], [])
        simulation.robot.identify(1)
        simulation.robot.eat(1)
        simulation.robot.move((200., 0.))
        legacy = simulation.result()
        legacy["collection_time_s"] = legacy["time_until_strategy_stops_s"]
        report = audit({"scenario": asdict(scenario), "result": legacy})
        self.assertEqual(report["action_seconds_after_last_bite"], {"move": 40.})
        self.assertEqual(report["longest_moves_through_last_bite"], [])


if __name__ == "__main__":
    unittest.main()
