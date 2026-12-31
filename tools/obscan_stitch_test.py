import unittest
import numpy as np
import igl
from obscan_stitch import candidates, triangulate, simple


class StitchTest(unittest.TestCase):
    def test_seam_requires_opposite_winding_and_exactly_two_faces(self):
        from obscan_stitch import check_seam
        v = np.array([[0.,0.,0.], [1.,0.,0.], [0.,1.,0.], [0.,0.,1.]])
        f = np.array([[0,2,1], [0,1,3], [1,2,3], [2,0,3]])
        check_seam(v, f, 3)
        with self.assertRaises(ValueError):
            check_seam(v, np.vstack((f, f[-1])), 3)
        with self.assertRaises(ValueError):
            check_seam(v, np.vstack((f[:3], f[-1, ::-1])), 3)
        v[3] = v[0]
        with self.assertRaises(ValueError):
            check_seam(v, f, 3)

    def test_outer_plane_ignores_sticker_and_rejects_missing_side(self):
        from obscan_stitch import outer_plane
        a = (np.arange(120)+.5)*np.pi/60
        xy = np.column_stack((6.5*np.cos(a), 6.5*np.sin(a)))
        shell = np.column_stack((xy, .02*xy[:, 0]-.1))
        model = outer_plane(np.vstack((shell, [0., 0., 1.])), 4.5, 1.5)
        np.testing.assert_allclose(model, [.02, 0., -.1], atol=1e-10)
        with self.assertRaises(ValueError):
            outer_plane(shell[:60], 4.5, 1.5)

    def test_annulus_reuses_every_inner_edge_not_outer_perimeter(self):
        a = np.arange(64) * np.pi/32
        inner = np.column_stack((3*np.cos(a), 3*np.sin(a), a*0))
        v = np.vstack((inner, inner*1.5))
        f = np.array([face for i in range(64) for j in [(i+1)%64]
                      for face in [[i, i+64, j], [j, i+64, j+64]]])
        loops = list(candidates(v, f))
        self.assertEqual(len(loops), 1)
        loop = loops[0]
        uv, faces = triangulate(loop['xy'], .2)
        self.assertGreater(len(uv), 64)
        idx = np.r_[loop['ids'], np.arange(len(uv)-64)+len(v)]
        new = np.vstack((f, idx[faces]))
        boundary = igl.boundary_facets(new)[0]
        self.assertEqual(len(boundary), 64)
        self.assertEqual(set(boundary.ravel()), set(range(64, 128)))
        edges = new[:, [0, 1, 2, 0]]
        self.assertEqual(len(set(zip(edges[:, :-1].ravel(), edges[:, 1:].ravel()))), new.size)

    def test_crossed_and_repeated_rim_rejected(self):
        self.assertFalse(simple(np.array([[0.,0.],[1.,1.],[0.,1.],[1.,0.]])))
        self.assertFalse(simple(np.array([[0.,0.],[1.,1.],[0.,1.],[1.,1.]])))
