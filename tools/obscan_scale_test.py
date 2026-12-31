import unittest
import numpy as np
from obscan_scale import auc, scale_report


class ScaleTest(unittest.TestCase):
    def test_relative_support_independent_of_global_units(self):
        from obscan_scale import relative_support
        x = np.array([[1., 3., .1], [2., 4., .2], [4., 7., .3]])
        np.testing.assert_allclose(relative_support(x), [-2., 0., 5.])
        np.testing.assert_allclose(relative_support(x-2), relative_support(x))

    def test_fixed_threshold_groups_ties_and_never_refits(self):
        from obscan_scale import cutoff, classify
        y = np.array([True, False, False, True, False])
        v = np.array([3., 2., 2., 2., 1.])
        threshold = cutoff(y, v)
        self.assertEqual(threshold, 3.)
        self.assertEqual(classify(y, v, threshold)['balanced'], .75)
        self.assertEqual(classify(y, v+5, threshold)['balanced'], .5)
        with self.assertRaises(ValueError):
            cutoff(y, v*np.nan)
        with self.assertRaises(ValueError):
            cutoff(y[:1], v[:1])

    def test_tied_ranks_and_degenerate_class(self):
        y = np.array([True, False, True, False])
        self.assertEqual(auc(y, np.array([2., 1., 1., 0.])), .875)
        self.assertEqual(auc(y, np.ones(4)), .5)
        self.assertIsNone(auc(~np.zeros(4, bool), np.ones(4)))

    def test_scale_invariant_and_no_quality_leak(self):
        span = np.repeat([.05, .1, .2], 20)
        x = np.c_[-np.log2(span), -np.log2(span), span]
        a = scale_report(span, x, -span)
        b = scale_report(2*span, x, span)
        self.assertEqual(a['fine'], 20)
        self.assertEqual(a['auc']['density'], 1.)
        self.assertEqual(b['auc']['density'], 1.)
        self.assertEqual(b['auc']['cache_control'], 0.)
        self.assertEqual(a['auc']['cache_control'], 1.)
        with self.assertRaises(ValueError):
            scale_report(span*0, x, span)
