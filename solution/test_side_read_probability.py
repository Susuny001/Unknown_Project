import unittest
from flatbread_search import Contact


class SideReadProbability(unittest.TestCase):
    def contact(self):
        c = Contact(4, 0j, 1+0j, [], 4)
        c.poly = [590-5j, 610-5j, 610+5j, 590+5j]
        c.aim = 600+0j
        return c

    def test_range_matters_even_without_a_prior_miss(self):
        c = self.contact()
        self.assertTrue(c.useful_side_read(-100+0j))
        self.assertFalse(c.useful_side_read(600+1600j))
        self.assertTrue(c.useful_side_read(900+0j))

    def test_new_real_negative_invalidates_cached_decision(self):
        c = self.contact()
        self.assertTrue(c.useful_side_read(900+0j))
        c.absent.append(900+0j)
        # An in-range miss on the opposite side rules out the omnidirectional
        # component. The first positive still supports a left-side reading.
        self.assertFalse(c.useful_side_read(900+0j))
        self.assertTrue(c.useful_side_read(-100+0j))

    def test_degenerate_polygon_uses_a_finite_fallback(self):
        c = self.contact()
        c.poly = [600+0j]
        self.assertTrue(c.useful_side_read(500+5j))
        self.assertFalse(c.useful_side_read(600+1550j))

    def test_shortcut_agrees_with_complete_quadrature(self):
        c = self.contact()
        for absent in ([], [1020+12j], [1020+12j, 840+180j]):
            c.absent = absent
            for site in (460+700j, 1000+0j, 520+1001j, -620-270j,
                         -400+700j, 820-1680j, 310-295j, 635+8j):
                polygon = tuple(c.poly)
                seen = set(c.seen)
                estimate = c.useful_side_read(site)
                _, cells, total, _ = c._side_read_cache
                self.assertGreater(total, 0.)
                exhaustive = sum(w*c.location_mass(p, site) for p,w,_ in cells)
                self.assertEqual(estimate, exhaustive >= .38*total)
                self.assertEqual(estimate, c.useful_side_read(site))
                self.assertEqual(polygon, tuple(c.poly))
                self.assertEqual(seen, c.seen)


if __name__ == "__main__":
    unittest.main()
