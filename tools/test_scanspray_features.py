import unittest
import numpy as np
from scanspray_features import ring, profile


class FeatureTest(unittest.TestCase):
    def test_free_diameter_and_incomplete_wall(self):
        a = np.arange(720)*np.pi/360
        xy = np.c_[2.13*np.cos(a)+.03, 2.13*np.sin(a)-.04]
        result = ring(xy)
        self.assertAlmostEqual(result['diameter'],4.26,places=3)
        self.assertEqual(result['sectors'],36)
        self.assertIsNone(ring(xy[:150])['diameter'])

    def test_chamfer_not_radius(self):
        t = np.linspace(-1.6,1.6,3201)
        s = np.maximum(1,abs(t))
        p = profile((s+t)/2,(s-t)/2)
        self.assertAlmostEqual(p['angle'],45,places=3)
        self.assertAlmostEqual(p['middle'],1)
        self.assertLess(p['bow'],.001)
        s = 3-np.sqrt(4.5-np.minimum(abs(t),1.5)**2)
        self.assertGreater(profile((s+t)/2,(s-t)/2)['bow'],.05)
