import unittest

from flatbread_q4_belief import BearingBelief
from flatbread_search import Track
from flatbread_simulator import Reading


class BearingBeliefTests(unittest.TestCase):
    def test_joint_region_counts_an_overlap_only_once(self):
        track = Track()
        track.add((0., 0.), Reading("bearing", 0.))
        belief = BearingBelief(track)
        near = belief.site((650., 300.))
        opposite = belief.site((650., -300.))
        self.assertGreater(belief.good_union(near), 0.)
        self.assertAlmostEqual(belief.good_union(near, near), belief.good_union(near))
        self.assertGreater(belief.good_union(near, opposite), belief.good_union(near))
        self.assertLessEqual(belief.good_union(near, opposite),
                             belief.good_union(near) + belief.good_union(opposite))

    def test_a_miss_constrains_heading_and_range_without_excluding_all_positions(self):
        track = Track()
        track.add((0., 0.), Reading("bearing", 0.))
        clear = BearingBelief(track)
        missed = (600., 180.)
        track.add(missed, Reading("absent"))
        constrained = BearingBelief(track)
        self.assertGreater(constrained.total, 0.)
        self.assertLess(constrained.total, clear.total)
        self.assertAlmostEqual(float(constrained.site(missed).hearing_mass.sum()), 0.)
