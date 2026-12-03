import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from flatbread_replay import ReplayStore


class ReplayTests(unittest.TestCase):
    def test_a_generated_game_is_available_on_reopening(self):
        with TemporaryDirectory() as folder:
            directory = Path(folder)
            saved = ReplayStore(directory).save_game(4, 3444)
            self.assertTrue(saved["result"]["complete"])
            self.assertEqual(saved["result"]["eaten"], 10)

            reopened = ReplayStore(directory)
            history = reopened.history()
            self.assertEqual([record["id"] for record in history], [saved["id"]])
            replay = reopened.load(history[0]["id"])
            self.assertEqual(replay["scenario"]["seed"], 3444)
            self.assertEqual(sum(action["action"] == "eat" and action["result"] is True
                                 for action in replay["result"]["actions"]), 10)


if __name__ == "__main__":
    unittest.main()
