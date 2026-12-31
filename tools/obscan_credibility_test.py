import unittest
import numpy as np
from obscan_credibility import topology


class TopologyTest(unittest.TestCase):
    def test_reverse_bijection_keeps_winding_and_actual_distance(self):
        from obscan_credibility import match_mesh
        x = np.array([[0.,0,0], [.00004,0,0], [0,1,0]])
        y = x.copy()
        y[1, 0] = .000019
        f = np.array([[0,1,2]])
        match, distance, direction = match_mesh(x, f, y, f)
        self.assertEqual(match, (1, 1))
        self.assertEqual(direction, 'prediction_to_reference')
        self.assertAlmostEqual(distance, .000021, places=10)
        self.assertEqual(match_mesh(x, f, y, f[:, ::-1])[0], (1, 0))
        self.assertIsNone(match_mesh(x, f, y[:2], f[:0])[0])

    def test_island_interval_cannot_split_tied_components(self):
        from obscan_credibility import island_interval
        counts = np.array([4]*4 + [2]*4 + [1])
        self.assertEqual(island_interval(counts, 8), (1, 2, 4))
        self.assertEqual(island_interval(counts, 9), (0, 1, 4))
        self.assertEqual(island_interval(counts, 4), (2, 4, 4))
        for size in (0, 3, 6, 10):
            self.assertIsNone(island_interval(counts, size))

    def test_patch_connection_requires_edges_between_outliers(self):
        from obscan_credibility import patch_connections
        v = np.array([[1., 0, 0], [11., 0, 0], [12., 0, 0], [13., 0, 0], [14., 0, 0]])
        f = np.array([[0, 1, 2], [2, 3, 4]])
        result = patch_connections(v, f, np.array([1., 1., 0., 1., 1.]), np.zeros((1, 3)))
        self.assertEqual(result['components'], 2)
        self.assertEqual(result['remote_attached'], 1)
        self.assertEqual(result['remote_detached'], 2)
        self.assertEqual(patch_connections(v, f, np.zeros(5), np.zeros((1, 3)))['components'], 0)

    def test_patch_bands_keep_boundary_and_remote_outliers(self):
        from obscan_credibility import patch_bands
        points = np.array([[5., 0, 0], [9., 0, 0], [10., 0, 0], [30., 0, 0]])
        bands = patch_bands(points, np.array([0., .03, .04, 1.]),
                            np.array([[0., 0, 0], [30., 0, 0]]))
        self.assertEqual([b['n'] for b in bands], [2, 1, 1])
        self.assertEqual([b['over_0.03_mm'] for b in bands], [1, 0, 1])
        self.assertEqual(bands[0]['max_mm'], 1.)
        with self.assertRaises(ValueError):
            patch_bands(points, np.zeros(4), np.empty((0, 3)))

    def test_coincident_vertices_with_different_neighbors(self):
        xyz = np.array([[0,0,0], [1,0,0], [0,1,0], [0,0,0], [0,0,1]])
        faces = np.array([[0,1,2], [3,2,4]])
        target_faces = np.array([[2,4,0], [1,2,3]])
        nearest = np.array([0,1,2,0,4])
        self.assertEqual(topology(xyz, faces, target_faces, nearest), (2, 2))
        self.assertEqual(topology(xyz, faces, target_faces[:, ::-1], nearest), (2, 0))

    def test_nonbijective_mapping_is_not_a_match(self):
        xyz = np.eye(3)
        faces = np.array([[0,1,2]])
        self.assertIsNone(topology(xyz, faces, faces, np.array([0,1,1])))

    def test_counts_multiplicity_not_just_distinct_triangles(self):
        a = np.array([[0,1,2], [0,1,2], [0,2,3]])
        b = np.array([[0,1,2], [0,2,3], [0,2,3]])
        self.assertEqual(topology(np.eye(4), a, b, np.arange(4)), (2, 2))
