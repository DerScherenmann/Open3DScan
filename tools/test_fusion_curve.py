"""Independent controls for the offline, bidirectional surface comparison."""
import unittest
from pathlib import Path
import tempfile
import numpy as np
import fusion_curve as fc


class CurveTests(unittest.TestCase):
    def setUp(self):
        self.a = np.array([[[0., 0, 0], [1, 0, 0], [0, 1, 0]]])
        self.b = self.a + [0, 0, 1]
        self.b[:, 1, 0] = 3

    def test_one_way_nearness_cannot_hide_a_missing_sheet(self):
        ref = np.concatenate([self.a, self.b])
        result = fc.compare(ref, self.a, np.zeros(3), 4, [0.05, 2.0])
        np.testing.assert_allclose(result['reference_hit'], [0.25, 1.0])
        np.testing.assert_allclose(result['candidate_hit'], [1.0, 1.0])
        np.testing.assert_allclose(result['agreement'], [0.4, 1.0])

    def test_empty_output_is_failure_not_perfect_precision(self):
        r = fc.compare(self.a, self.a[:0], np.zeros(3), 4, [0.1])
        self.assertEqual(r['agreement'][0], 0)

    def test_offset_step_and_reverse_penalty(self):
        r = fc.compare(self.a, self.a + [0, 0, .02], np.zeros(3), 4, [.019, .021])
        np.testing.assert_array_equal(r['agreement'], [0, 1])
        r = fc.compare(self.a, np.concatenate([self.a, self.b]), np.zeros(3), 4, [.05])
        self.assertAlmostEqual(r['candidate_hit'][0], .25)

    def test_closure_independent_of_distance(self):
        closed = np.eye(4, 3)[[[0, 1, 2], [0, 3, 1], [1, 3, 2], [2, 3, 0]]]
        self.assertEqual(fc.edges(closed, np.zeros(3), 2)['open'], 0)
        self.assertEqual(fc.edges(closed[1:], np.zeros(3), 2)['open'], 3)
        double = np.concatenate([closed, closed[:1]])
        self.assertEqual(fc.edges(double, np.zeros(3), 2)['overfull'], 3)

    def test_crop_does_not_invent_boundary(self):
        m = np.array([[[0., 0, 0], [1, 0, 0], [0, 20, 0]],
                      [[1., 0, 0], [0, 0, 0], [0, -20, 0]]])
        self.assertEqual(fc.edges(m, np.zeros(3), 2)['open'], 0)

    def test_truncated_reference_fails_closed(self):
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / 'short.stl'
            path.write_bytes(bytes(80) + (2).to_bytes(4, 'little') + bytes(50))
            with self.assertRaises(ValueError):
                fc.load_stl(path)

    def test_pairing_not_silently_registered(self):
        row = np.array([[0., 0, 0, 0, 0, 1]])
        with self.assertRaises(ValueError):
            fc.validate_pair(row, self.a + 3)

    def test_probe_exposes_every_grid_even_when_empty(self):
        with tempfile.TemporaryDirectory() as td:
            with self.assertRaises(FileNotFoundError):
                list(fc.read_probe(Path(td)))
            for h in fc.GRIDS:
                for name in fc.METHODS:
                    (Path(td) / f'{h:.3f}-{name}.dat').write_bytes(bytes(8))
            results = list(fc.read_probe(Path(td)))
            self.assertEqual(len(results), 12)
            self.assertTrue(all(m.shape == (0, 3, 3) for _, _, m in results))

    def test_pool_by_area_not_by_patch_count(self):
        small = (np.array([0.]), np.array([1.]))
        large = (np.array([1.]), np.array([3.]))
        merged = fc.pool([small, large])
        result = fc.curve(merged, merged, [.05])
        self.assertAlmostEqual(result['agreement'][0], .25)
