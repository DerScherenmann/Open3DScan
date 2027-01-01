import unittest
import numpy as np
from obscan_support import features, train, score


class SupportTest(unittest.TestCase):
    def test_plane_invariant_under_rigid_motion(self):
        x = np.arange(40, dtype=float)
        pts = np.c_[x, x**2, x*0, x*0, x*0, x*0+1]
        v = np.array([[0.,0.,.35],[2.,4.,.1]])
        a = features(pts, v)
        np.testing.assert_allclose(a[:,1], -np.log2(1e-6))
        pts[:, :3] += [1,2,3]
        b = features(pts[:, [1,2,0,4,5,3]], (v+[1,2,3])[:, [1,2,0]])
        np.testing.assert_allclose(a,b)
        with self.assertRaises(ValueError):
            features(pts[:31], v)

    def test_no_refit_on_target(self):
        x = np.array([[0.,0.],[1.,0.],[0.,1.],[1.,1.]])
        y = x @ [.1,.2] + .15
        models = train(x,y)
        self.assertAlmostEqual(score(models,x,y)['both']['mae'],0.)
        self.assertAlmostEqual(score(models,x,y+.5)['both']['mae'],.5)
        with self.assertRaises(ValueError):
            train(x*0,y)
