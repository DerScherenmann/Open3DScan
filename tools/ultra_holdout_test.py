import unittest
import numpy as np
from ultra_holdout import first_depth_errors, depth_report


class VisibilityTest(unittest.TestCase):
    def test_occluding_sheet_misses_and_translated_camera(self):
        # The second sheet contains the measurement exactly but is occluded.
        v = np.array([[-1., -1., 3.], [1., -1., 3.], [0., 1., 3.]])
        vertices = np.vstack([v + [0, 0, 1], v])
        faces = np.array([[0, 1, 2], [5, 4, 3]])
        origins = np.tile([0., 0., 1.], (4, 1))
        points = np.array([[0., 0., 4.], [0., 0., 3.], [0., 0., 2.], [4., 0., 3.]])
        errors = first_depth_errors(vertices, faces, origins, points)
        np.testing.assert_allclose(errors, [-1., 0., 1., np.nan], equal_nan=True)
        result = depth_report(errors)
        self.assertEqual(result['miss'], 1)
        self.assertEqual(result['early_0.5'], 1)
        self.assertEqual(result['late_0.5'], 1)
        self.assertEqual(result['hits']['0.1'], 1)
        self.assertEqual(result['n'], 4)

    def test_off_axis_metric_and_degenerate_ray(self):
        v = np.array([[0., -1., 4.], [6., -1., 4.], [3., 1., 4.]])
        f = np.array([[0, 1, 2]])
        o = np.zeros((1, 3))
        np.testing.assert_allclose(first_depth_errors(v, f, o, np.array([[6., 0., 8.]])), [-5.])
        with self.assertRaises(ValueError):
            first_depth_errors(v, f, o, o)
        self.assertEqual(depth_report(np.array([np.nan]))['miss'], 1)
