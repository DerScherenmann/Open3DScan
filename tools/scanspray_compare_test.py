import unittest
import numpy as np
from scipy.spatial.transform import Rotation
import scanspray_compare as sc


class ScanTest(unittest.TestCase):
    def test_rigid_with_bad_matches(self):
        rng = np.random.default_rng(42)
        cloud = rng.normal(size=(500, 3)) * 10
        normals = rng.normal(size=cloud.shape)
        normals /= np.linalg.norm(normals, axis=1)[:, None]
        moved = cloud @ Rotation.from_rotvec([.01, .01, -.02]).as_matrix() + [.1, .2, .15]
        rot, offset = sc.align(np.vstack([moved, [150, 100, -500]]), cloud, normals)
        np.testing.assert_allclose(moved @ rot + offset, cloud, atol=1e-6)
        self.assertAlmostEqual(np.linalg.det(rot), 1.)

    def test_no_registration_from_one_plane(self):
        grid = np.indices((12, 12)).reshape(2, -1).T
        cloud = np.column_stack([grid, np.zeros(len(grid))])
        with self.assertRaises(ValueError):
            sc.align(cloud, cloud, np.tile([0., 0., 1.], (len(grid), 1)))

    def test_regions_separate_table_and_keep_missing_distances(self):
        pts = np.array([[0, 0, 0], [1, 0, 48], [5, 0, 20], [3, 70, 50]])
        regions = sc.regions(pts)
        self.assertEqual(regions['bar'].tolist(), [False, True, False, False])
        self.assertEqual(regions['ribs'].tolist(), [False, False, True, False])
        self.assertEqual(sc.stats(np.array([.01, 4.]))['within_0.1mm_pct'], 50.)
