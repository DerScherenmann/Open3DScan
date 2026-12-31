import unittest
import numpy as np
from obscan_disc import make_disc


class Disc(unittest.TestCase):
    def test_partial_rim_requires_explicit_gap_and_wraps(self):
        angles = (np.arange(1, 11) + .5) * np.pi / 6
        rim = np.column_stack((3.1*np.cos(angles), 3.1*np.sin(angles), np.arange(10.)))
        with self.assertRaises(ValueError):
            make_disc(rim, 3., 1., .25, 12, max_gap=1)
        v, _, _ = make_disc(rim, 3., 1., .25, 12, max_gap=2)
        np.testing.assert_allclose(v[[11, 0], 2], [6., 3.])

    def test_disc_skips_core_and_has_one_oriented_boundary(self):
        theta = np.arange(120) * np.pi / 60
        rim = np.column_stack((3.1*np.cos(theta), 3.1*np.sin(theta), np.full(len(theta), .15)))
        v, f, fixed = make_disc(np.vstack((rim, [0., 0., 10.])), 3., 1., .25, 12)
        self.assertTrue(np.all(v[fixed, 2] == .15))
        self.assertTrue(np.isnan(v[~fixed, 2]).all())
        self.assertEqual(len(f), 2*len(v) - fixed.sum() - 2)
        a, b = np.diff(v[f, :2], axis=1).transpose(1, 0, 2)
        self.assertTrue(np.all(a[:, 0]*b[:, 1] > a[:, 1]*b[:, 0]))
        self.assertEqual(len(np.unique(f)), len(v))
        with self.assertRaises(ValueError):
            make_disc(rim[:60], 3., 1., .25, 12)
