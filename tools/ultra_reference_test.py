import unittest
import numpy as np
import ultra_reference as ur


class ReferenceTests(unittest.TestCase):
    def test_studio_changes_only_extraction_threshold(self):
        rows = list(ur.recipes())
        for name, h, r, band in rows:
            if name == 'V2-3h':
                self.assertIn(('Studio-support', h, r, band), rows)
        self.assertEqual(len(set(rows)), len(rows))

    def test_jacobi_fixes_boundary_and_does_not_mutate_input(self):
        rim = np.array([[1., 0, 0], [0, 1, 0], [-1, 0, 0], [0, -1, 0]])
        mesh = np.stack([rim, np.roll(rim, 1, axis=0), np.tile([0., 0, 1], (4, 1))], axis=1)
        changed = ur.jacobi_control(mesh)
        np.testing.assert_array_equal(changed[:, :2], mesh[:, :2])
        np.testing.assert_allclose(changed[:, 2, 2], .5 ** 10)
        np.testing.assert_array_equal(mesh[:, 2, 2], np.ones(4))

    def test_supported_patch_requires_interior_evidence_and_keeps_rim(self):
        rim = .07 * np.array([[1., 0, 0], [0, 1, 0], [-1, 0, 0], [0, -1, 0]])
        mesh = np.array([face for a, b in zip(rim, np.roll(rim, -1, axis=0))
                         for face in [[a, 2*a, 2*b], [a, 2*b, b]]])
        sample = np.array([[.01, .01, 0., 0., 0., 1.]])
        filled = ur.supported_patch(mesh, sample, .32)
        np.testing.assert_array_equal(filled[:8], mesh)
        self.assertEqual(len(filled), 12)
        np.testing.assert_array_equal(filled[8:, 2], np.repeat(sample[:, :3], 4, axis=0))
        self.assertEqual(len(ur.boundary(filled, np.zeros(3))[1]), 4)
        for xyz in [[.12, 0., 0.], [0., 0., .04], rim[0]]:
            sample[0, :3] = xyz
            np.testing.assert_array_equal(ur.supported_patch(mesh, sample, .32), mesh)
        np.testing.assert_array_equal(ur.supported_patch(mesh, sample[:0], .32), mesh)

    def test_interpolation_requires_surrounding_support_and_never_caps_island(self):
        rim = .07 * np.array([[1., 0, 0], [0, 1, 0], [-1, 0, 0], [0, -1, 0]])
        mesh = np.array([face for a, b in zip(rim, np.roll(rim, -1, axis=0))
                         for face in [[a, 2*a, 2*b], [a, 2*b, b]]])
        evidence = np.column_stack([rim, np.tile([0., 0., 1.], (4, 1))])
        filled = ur.supported_patch(mesh, evidence, .32, interpolate=True)
        self.assertEqual(len(filled), 12)
        np.testing.assert_array_equal(filled[:8], mesh)
        self.assertEqual(len(ur.supported_patch(mesh, evidence[:2], .32, interpolate=True)), 8)
        self.assertEqual(len(ur.supported_patch(filled, evidence, .32, interpolate=True)), 12)

    def test_weighted_percentile_counts_missing_surface(self):
        pair = np.array([4., 1., np.inf]), np.array([.1, .8, .1])
        self.assertEqual(ur.percentile(pair, .5), 1.)
        self.assertTrue(np.isinf(ur.percentile(pair, .95)))
        self.assertIsNone(ur.percentile((np.array([]), np.array([])), .5))

    def test_complete_cycle_away_from_reference_segments(self):
        face = np.eye(3)[None, :, :]
        ref = ur.boundary(face, np.zeros(3))
        self.assertEqual(ur.topology(ref, ref)['remote'], 0)
        stats = ur.topology(ur.boundary(face + 1, np.zeros(3)), ref)
        self.assertEqual((stats['open'], stats['cycles'], stats['remote']), (3, 1, 1))
        self.assertAlmostEqual(stats['mm'], 3 * np.sqrt(2))

    def test_clipping_does_not_create_free_edges(self):
        faces = np.array([[[0., 0, 0], [1, 0, 0], [0, 8, 0]],
                          [[0., 0, 0], [1, 0, 0], [0, -8, 0]]])
        edges = ur.boundary(faces, np.zeros(3))
        self.assertEqual(ur.topology(edges, edges)['open'], 0)


if __name__ == '__main__':
    unittest.main()
