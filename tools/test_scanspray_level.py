import unittest
import numpy as np
from scanspray_level import table_fit, correct, estimate


class LevelTest(unittest.TestCase):
    def test_rigid_plane_alignment(self):
        x,y = np.mgrid[-50:51:10,-50:51:10].reshape(2,-1)
        plane = np.c_[x,y,.002*x-.001*y+.1]
        points = np.vstack([plane,[5.,5.,50.]])
        fitted = table_fit(points)
        fixed = correct(points,fitted,1.)
        np.testing.assert_allclose(fixed[:-1,2],0,atol=1e-6)
        np.testing.assert_allclose(np.linalg.norm(points-points[-1],axis=1),
                                   np.linalg.norm(fixed-fixed[-1],axis=1))
        self.assertIsNone(table_fit(plane[:20]))
        self.assertIsNone(table_fit(np.repeat(plane[:1],100,axis=0)))

    def test_no_self_fit_or_far_neighbors(self):
        fits = {i:np.array([.001,0.,0.]) for i in range(10)}
        fits[5] = np.full(3,10.)
        fits[4] = np.full(3,10.)
        np.testing.assert_allclose(estimate(fits,5),[.001,0,0])
        self.assertIsNone(estimate(fits,40))
        self.assertIsNone(estimate({5:fits[5]},5))
