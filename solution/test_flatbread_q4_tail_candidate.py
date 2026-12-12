"""Fast invariant and a public 16-item count-cap stress case; no private inputs."""
import unittest
from flatbread_active import TARGETS
from flatbread_game import play_scenario
from flatbread_simulator import Flatbread, Scenario
from flatbread_q4_skeleton_tour import ID as CANDIDATE_ID, solve_course_q4

class PublicCourseTests(unittest.TestCase):
    def test_targets_are_distinct_and_real(self):
        self.assertEqual(TARGETS,{3:"flatbread_q3_missed_contact.solve_course_q3",4:"flatbread_q4_skeleton_tour.solve_course_q4"})
        with self.assertRaises((ValueError,AttributeError)):
            solve_course_q4(None)

    def test_all_sixteen_at_origin_still_survey_whole_board(self):
        foods=tuple(Flatbread(c,(0.,0.),1250.,None) for c in range(1,17))
        game=play_scenario(Scenario(4,0,foods),custom=True)
        evidence=game["result"]["course_strategy"]
        self.assertEqual(game["algorithm_entrypoint"],TARGETS[4])
        self.assertEqual(evidence["id"],CANDIDATE_ID)
        self.assertEqual((game["result"]["eaten"],game["result"]["total"]),(16,16))
        self.assertIs(evidence["coverage_certificate"],True)
        self.assertGreater(evidence["post_count_cap_sweeps"],0)
        self.assertIs(evidence["count_cap_unruled_out"],False)
        self.assertTrue(game["result"]["q4_eligibility"]["full_field"])
        self.assertFalse(game["result"]["q4_eligibility"]["eligible"])
        self.assertIs(evidence["count_cap_reached"],True)
        self.assertIs(evidence["eligible_for_course_acceptance"],False)
