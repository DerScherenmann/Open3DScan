import unittest
import numpy as np
from obscan_transfer import sample_field, compare


class TransferTest(unittest.TestCase):
    def test_linear_field_and_distance(self):
        xyz = np.eye(3)
        q = np.array([[.25,.25,.5],[1.,0.,.2]])
        d, values = sample_field(q, xyz, np.array([[0,1,2]]), np.array([0.,2.,3.]))
        self.assertAlmostEqual(values[0], 2.)
        self.assertAlmostEqual(d[0], 0.)
        self.assertGreater(d[1], .1)

    def test_holdout_not_used_for_fit(self):
        x = np.tile([.25,.45,.65,.85], 4)
        y = 1.1*x-.01
        y[8:] += .05
        d = np.zeros(16)
        d[-1] = 1.
        r = compare(x,y,d,np.arange(16)>=8,.02)
        self.assertAlmostEqual(r['slope'],1.1)
        self.assertEqual(r['eligible'],15)
        self.assertEqual(r['test'][1]['n'],1)
        self.assertAlmostEqual(r['test'][0]['fit_mae'],.05)
        with self.assertRaises(ValueError):
            compare(x,y,d,np.ones(16,bool),.02)
