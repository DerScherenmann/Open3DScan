import unittest
import numpy as np
from obscan_normal_grid import edge_distance, span_quantiles


class NormalGrid(unittest.TestCase):
    def test_bounded_distance_and_sign(self):
        x = np.array([[.2, .2, .49], [.45, .45, .45], [.22, .03, .4], [.2, .3, .4]])
        n = np.array([[1., 1., 0.], [1., 1., 0.], [1., 0., 0.], [0., 0., 0.]])
        for direction in (n, -n):
            np.testing.assert_allclose(edge_distance(x, direction),
                                       [0., .45 * np.sqrt(2) - .5, .03, np.hypot(.2, .3)], atol=1e-10)

    def test_crosses_nearest_integer(self):
        x = np.array([[.49, .49, .45]])
        n = np.array([[.51, -.49, 0.]])
        self.assertGreater(edge_distance(x, n)[0], .005)
        x[0, :2] = [.499, .01]
        n[0, :2] = [.501, -.01]
        self.assertLess(edge_distance(x, n)[0], .005)

    def test_span_windows_are_disjoint(self):
        v = np.array([[0., 0., 0.], [0., .5, 0.], [1., 0., 0.], [2., 0., 0.], [1.4, 0., 0.]])
        f = np.array([[0, 1, i] for i in (2, 3, 4)])
        q = np.arange(5.)
        result = span_quantiles(v, f, q, 1.)
        self.assertEqual(result['1']['n'], 1)
        self.assertEqual(result['2']['median'], 4 / 3)
        self.assertEqual(result['other']['n'], 1)
