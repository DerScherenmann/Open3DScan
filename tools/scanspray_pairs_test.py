import unittest
import numpy as np


class PairTest(unittest.TestCase):
    def test_local_top_only_uses_corresponding_frame(self):
        from scanspray_pairs import local_depth
        depth = np.array([.1]*5+[.25]+[-.1]*4+[.25])
        top = np.array([True]*5+[False]+[True]*4+[False])
        adjusted = local_depth(depth, top, np.repeat([1, 2], [6, 5]))
        self.assertAlmostEqual(adjusted[5], .15)
        self.assertTrue(np.isnan(adjusted[-1]))

    def test_one_vote_per_frame_no_cross_frame_or_opposite_wall(self):
        from scanspray_pairs import paired
        xy = np.array([[2.4,0],[2.,0],[2.4,0],[-2.,0],[2.,0],[2.4,0],[2.4,0]])
        rows = paired(xy, np.array([.15,.6,.15,.6,.6,.15,.15]),
                      np.array([1,1,2,2,3,4,1]))
        self.assertEqual(list(rows), [1])
        self.assertAlmostEqual(rows[1], .4)

    def test_wrap_and_sharp_control(self):
        from scanspray_pairs import paired
        self.assertAlmostEqual(paired(np.array([[-2.,.01],[-2.,-.01]]),
                                     np.array([.11,.7]), np.array([2,2]))[2], 0.)
