import unittest
import numpy as np


class SubstrateTest(unittest.TestCase):
    def test_patch_connected_surface_only(self):
        from obscan_substrate import project
        x = np.array([[0.,0.,.2],[1,0,.2],[0,1,.2],[2,0,.2],
                      [0,0,-.1],[1,0,-.1],[0,1,-.1]])
        f = np.array([[0,1,2],[2,1,3],[4,5,6]])
        z = project(x, f, [0], np.zeros(3), 1., 1.)
        np.testing.assert_allclose(z, [0,0,0,.2,-.1,-.1,-.1])
        self.assertEqual(x[0,2], .2)
        with self.assertRaises(ValueError):
            project(x, f, [0], np.zeros(3), 1., 0.)
