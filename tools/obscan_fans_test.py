import unittest
import numpy as np
from obscan_fans import measure


class FanTest(unittest.TestCase):
    def setUp(self):
        self.v = np.array([[0., 0, 0], [1., 0, 0], [0., 1, 0], [-1., 0, 0], [0., -1, 0]])
        self.f = np.array([[0, 1, 2], [3, 0, 2], [0, 3, 4], [4, 1, 0]])
        self.q = np.array([.5, .2, .4, .6, .8])

    def test_geometry_does_not_imply_score(self):
        self.assertEqual(measure(self.v, self.f, self.q, .05)['both'], 1)
        self.q[0] += .01
        r = measure(self.v, self.f, self.q, .05)
        self.assertEqual((r['geometry'], r['both']), (1, 0))

    def test_open_duplicate_and_disjoint_links(self):
        for f in (self.f[:-1], np.vstack([self.f, self.f]),
                  np.vstack([self.f, np.where(self.f == 0, 0, self.f+4)])):
            self.assertEqual(measure(np.vstack([self.v, self.v[1:]]), f,
                                     np.r_[self.q, self.q[1:]], .05)['closed'], 0)

    def test_bad_index(self):
        with self.assertRaises(ValueError):
            measure(self.v, self.f-1, self.q, .05)

    def test_normal_offset_preserves_only_score(self):
        self.v[0, 2] = .01
        r = measure(self.v, self.f, self.q, .05, np.tile([0., 0., 1.], (5, 1)))
        self.assertEqual((r['both'], r['score'], r['normal_only']), (0, 1, 1))
