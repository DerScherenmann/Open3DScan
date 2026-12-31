import unittest
import tempfile
from pathlib import Path
import struct
import numpy as np
from obscan_lom import load, crossings, BLOCK, MAGIC


class LomTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)/'test.obmc'
        self.data = np.zeros(2, dtype=BLOCK)
        self.data['key'][0] = [-1, 0, 0]
        self.data['s'] = 999
        self.data['s'][0, 7] = -.25
        self.data['s'][1, 0] = .75
        self.data['w'][0, 7] = self.data['w'][1, 0] = 1

    def save(self):
        self.path.write_bytes(MAGIC + struct.pack('<fI', .0002, 2) + self.data.tobytes())

    def test_signed_block_seam_and_rotation(self):
        self.save()
        points = np.vstack(list(crossings(*load(self.path))))
        np.testing.assert_allclose(points, [[-.1, -.05, .1]], atol=1e-7)

    def test_internal_y_and_z_and_missing(self):
        self.data['s'][0, [15, 71]] = .25
        self.data['w'][0, [15, 71]] = 1
        self.save()
        points = np.vstack(list(crossings(*load(self.path))))
        self.assertEqual(len(points), 3)
        for p in ([-.2, -.1, .1], [-.1, -.1, .2]):
            self.assertTrue(np.isclose(points, p).all(1).any())

    def test_second_empty_code_is_not_a_positive_sample(self):
        self.data['s'][0, 6] = 99999
        self.save()
        original = self.path.read_bytes()
        self.assertEqual(len(np.vstack(list(crossings(*load(self.path))))), 1)
        self.assertEqual(self.path.read_bytes(), original)
        self.data['w'][0, 6] = 1
        self.save()
        with self.assertRaises(ValueError):
            load(self.path)

    def test_corruption(self):
        self.save()
        self.path.write_bytes(self.path.read_bytes()[:-1])
        with self.assertRaises(ValueError):
            load(self.path)
        self.data['key'][0] = 0
        self.save()
        with self.assertRaises(ValueError):
            load(self.path)

    def test_cube_anchor_stays_in_block(self):
        from obscan_lom import cube_anchor
        for axis, expected in enumerate([1, 8, 64]):
            np.testing.assert_array_equal(cube_anchor(np.array([0, 73, 511]), axis),
                                          [0, expected, 438 + expected])

    def test_lower_endpoint_gradient_and_tag_across_seam(self):
        from obscan_lom import oriented
        self.data['s'] = 999
        self.data['w'] = 0
        self.data['s'][0, [79, 78, 71, 87, 15, 143]] = [-.25, -.25, -.75, -.25, -.5, -.5]
        self.data['s'][1, 72] = .75
        self.data['w'][self.data['s'] != 999] = 1
        self.data['w'][0, 79] = 2
        self.data['id'][0, 79] = 72
        self.data['id'][0, 7] = 42
        self.data['id'][1, 72] = 99
        self.save()
        points, counts = oriented(*load(self.path), 2)
        np.testing.assert_allclose(points[:, :4], [[-.3, -.05, .3, 72]], atol=1e-7)
        np.testing.assert_allclose(points[0, 4:], np.array([-1, 2, 0])/np.sqrt(5))
        self.assertEqual(counts['crossings'], 1)
        other, _ = oriented(*load(self.path), 2, tag_source='block-cube')
        points[0, 3] = 42
        np.testing.assert_array_equal(other, points)
        self.assertEqual(len(oriented(*load(self.path), 3)[0]), 0)
        self.data['s'][0, 78] = 999
        self.data['w'][0, 78] = 0
        self.save()
        self.assertEqual(oriented(*load(self.path), 2)[1]['missing_neighbors'], 1)
