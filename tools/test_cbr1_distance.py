import unittest

from cbr1_distance import matched, observations


class DistanceTest(unittest.TestCase):
    def test_matched_mass_no_extrapolation(self):
        rows = [(5, 1, 362, 3, -4, 5)] * 3 + [(6, 1, 362, 3, -4, -10)]
        rows += [(5, 2, 361, 3, -4, 100), (6, 1, 365, 3, -4, 100)]
        mass, counts, stats = matched(rows, 5, 6, 5)
        self.assertEqual((mass, counts), (1, [3, 1]))
        self.assertEqual(stats, [[5, 1, 1, 7], [10, 2, 1, 7]])
        with self.assertRaises(ValueError):
            matched([(5, 1, 376, 3, -4, 5), (6, 1, 375, 3, -4, 1)], 5, 6, 10)

    def test_geometry_binding_and_nonfinite(self):
        r = {'pose': 1, 'line': 2, 'index': 0, 'depth_mm': -1, 'raw_z_mm': 350}
        z = dict(r, dn0=3, dn1=-4)
        self.assertEqual(observations([r], [z]), [(1, 2, 350, 3, -4, -1)])
        for bad in [dict(z, depth_mm=1), dict(z, line=4), dict(z, dn0='nan'),
                    dict(z, dn0=0, dn1=0)]:
            with self.assertRaises(ValueError):
                observations([r], [bad])
