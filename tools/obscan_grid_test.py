import unittest
import numpy as np
from obscan_grid import measure


class GridTest(unittest.TestCase):
    def test_coarse_edges_require_common_phase_and_cell(self):
        v = np.array([[.4, 0, 0], [0, 1.6, 0], [0, 0, .2], [0, 1, .5]])
        r = measure(v + [1.2, 1.2, 1.2], np.array([[0, 1, 2], [0, 1, 3]]), 1.)
        self.assertEqual(r['shared_cube_edges'], 0)
        self.assertEqual(r['coarse_only_edges']['2'], 1)

    def test_grid_translation_and_cross_cell_triangle(self):
        v = np.array([[.4, 0, 0], [0, .6, 0], [0, 0, .2], [2.4, 0, 0],
                      [.3, .2, .4], [1, 1, 1]])
        f = np.array([[0, 1, 2], [1, 2, 3], [0, 1, 4]])
        r = measure((v + [.9999, -.31, 5.7]) * .125, f, .125)
        self.assertEqual(r['edge_interior'], 4)
        self.assertEqual(r['corner'], 1)
        self.assertEqual(r['shared_cube_edges'], 1)
        self.assertEqual(r['shared_cube'], 2)

    def test_invalid_inputs(self):
        for h in (0, float('nan'), -1):
            with self.assertRaises(ValueError):
                measure(np.eye(3), np.array([[0, 1, 2]]), h)
        with self.assertRaises(ValueError):
            measure(np.eye(3), np.array([[0, 1, -1]]), 1.)
