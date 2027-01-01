import unittest
import numpy as np
import obscan_patches as op


class PatchTests(unittest.TestCase):
    def test_distance_is_to_triangle_not_vertex(self):
        v = np.array([[0., 0, 0], [1., 0, 0], [0., 1, 0]])
        f = np.array([[0, 1, 2]], dtype=np.int64)
        q = np.array([[.2, .2, .001], [.2, .2, .04], [0., 0., .02]])
        np.testing.assert_array_equal(op.changed(q, v, f, .03), [False, True, False])

    def test_components_and_holdout(self):
        grid = np.indices((4, 4)).reshape(2, -1).T * .2
        flat = np.column_stack([grid, np.zeros(len(grid))])
        points = np.vstack([flat, flat + [2, 0, 0], [[10., 0, 0]]])
        rows = op.patches(points, flat + [0, 0, .1], flat + [12, 0, 0], .3, 5)
        self.assertEqual(len(rows), 2)
        self.assertEqual(sorted(r['repeat_hits'] for r in rows), [0, 16])
        self.assertTrue(all(r['control_hits'] == 0 and r['plane_p95_mm'] == 0 for r in rows))
