import unittest
import numpy as np
from obscan_first_face import first_normals


class FirstFaceTest(unittest.TestCase):
    def test_local_edge_precision_and_first_cube(self):
        from obscan_first_face import local_vertices
        from obscan_lom import BLOCK
        data = np.zeros(1, dtype=BLOCK)
        data['key'][0] = [-1, 0, 0]
        data['s'][0, 0] = -.25
        data['s'][0, [1, 8, 64]] = .75
        data['id'][0, 0] = 123
        edges = {64 << 32: 2, 1 << 32: 0, 8 << 32: 1}
        x, tags = local_vertices(data, .2, edges, np.array([[0, 1, 2]]))
        self.assertEqual(x.dtype, np.float32)
        np.testing.assert_allclose(x*1000, [[-.1, -1.45, .1], [-.15, -1.5, .1],
                                           [-.1, -1.5, .15]], atol=2e-7)
        np.testing.assert_array_equal(tags, [123, 123, 123])

    def test_explicit_cube_peak_uses_neighbor_weight_before_triangulation(self):
        from obscan_first_face import batches
        from obscan_lom import BLOCK
        d = np.zeros(2, dtype=BLOCK)
        d['key'][:, 0] = [-1, 0]
        d['s'][0] = -.25
        d['s'][1] = .75
        d['w'] = 1
        d['w'][1, 0] = 4
        for size in (1, 2):
            [(x, _, _)] = list(batches(d, .2, size, True, cube_peak=4))
            self.assertEqual(len(x), 4)
            self.assertFalse(list(batches(d, .2, size, True, cube_peak=5)))
        with self.assertRaises(ValueError):
            list(batches(d, .2, 1, True, cube_peak=float('nan')))

    def test_halo_seam_has_single_owner(self):
        from obscan_first_face import batches
        from obscan_lom import BLOCK
        d = np.zeros(2, dtype=BLOCK)
        d['key'][:, 0] = [-1, 0]
        d['s'][0] = -.25
        d['s'][1] = .75
        d['id'][0] = 123
        self.assertFalse(list(batches(d, .2, 1)))
        for size in (1, 2):
            [(x, n, tags)] = list(batches(d, .2, size, halo=True))
            self.assertEqual(len(x), 64)
            np.testing.assert_allclose(x[:, 1], -.05)
            np.testing.assert_array_equal(tags, np.full(64, 123))
            self.assertTrue(np.isfinite(n).all())

    def test_batch_boundary_and_empty_blocks(self):
        from obscan_first_face import batches
        from obscan_lom import BLOCK
        d = np.zeros(3, dtype=BLOCK)
        d['key'][:, 0] = [-1, 0, 1]
        d['s'] = .75
        d['s'][[0, 2], 0] = -.25
        d['id'][:, 0] = [1, 2, 3]
        def joined(size):
            return np.vstack([np.column_stack((x, n, tags))
                              for x, n, tags in batches(d, .2, size)])
        np.testing.assert_array_equal(joined(1), joined(3))
        np.testing.assert_array_equal(joined(2)[:, 6], [1, 1, 1, 3, 3, 3])

    def test_order_and_winding(self):
        x = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]])
        f = np.array([[0, 1, 2], [0, 3, 1]])
        np.testing.assert_array_equal(first_normals(x, f), [[0, 0, 1]]*3 + [[0, 1, 0]])
        np.testing.assert_array_equal(first_normals(x, f[::-1])[0], [0, 1, 0])

    def test_unused_or_degenerate_has_no_direction(self):
        n = first_normals(np.zeros((4, 3)), np.array([[0, 1, 2]]))
        self.assertTrue(np.isnan(n).all())
