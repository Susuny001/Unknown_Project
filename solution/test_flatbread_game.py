import unittest

from flatbread_game import play_custom, scenario_from_dict


def sample(question=3):
    breads = [
        {"channel": 5, "position": [300.0, 200.0], "reception_radius": 1200.0},
        {"channel": 8, "position": [-500.0, 400.0], "reception_radius": 1400.0},
    ]
    if question == 4:
        breads[0]["direction_deg"] = 45.0
    return {"question": question, "seed": 7, "flatbreads": breads}


class ScenarioFromDictTests(unittest.TestCase):
    def test_round_trip(self):
        scenario = scenario_from_dict(sample())
        self.assertEqual(scenario.question, 3)
        self.assertEqual(scenario.seed, 7)
        self.assertEqual([bread.channel for bread in scenario.flatbreads], [5, 8])

    def test_direction_is_kept_for_question_four(self):
        scenario = scenario_from_dict(sample(4))
        self.assertEqual(scenario.flatbreads[0].direction_deg, 45.0)
        self.assertIsNone(scenario.flatbreads[1].direction_deg)

    def test_rejects_invalid_maps(self):
        duplicate = sample()
        duplicate["flatbreads"][1]["channel"] = 5
        outside = sample()
        outside["flatbreads"][0]["position"] = [1801.0, 0.0]
        directional_q3 = sample(3)
        directional_q3["flatbreads"][0]["direction_deg"] = 0.0
        for data in (duplicate, outside, directional_q3, {"question": 3, "flatbreads": []}):
            with self.subTest(data=data):
                with self.assertRaises(ValueError):
                    scenario_from_dict(data)

    def test_play_custom_marks_the_map_and_finishes(self):
        game = play_custom({"question": 3, "seed": 3, "flatbreads": [
            {"channel": 2, "position": [100.0, 100.0], "reception_radius": 1200.0},
        ]})
        self.assertTrue(game["custom"])
        self.assertTrue(game["result"]["complete"])
        self.assertEqual(game["result"]["eaten"], 1)


if __name__ == "__main__":
    unittest.main()
