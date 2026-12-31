import unittest

from cbr1_field import compare, observations


class FieldTest(unittest.TestCase):
    def test_same_row_uses_other_lasers_once_and_only_in_pose(self):
        from cbr1_field import same_row
        rows = [(1, k, 0, 7, 300, e) for k, e in [(0, 7), (0, 9), (1, 3), (2, 1)]]
        rows += [(2, 3, 0, 7, 300, 100), (1, 3, 0, 8, 300, 200)]
        self.assertEqual(list(same_row(rows)), [(1, 7, 2), (1, 9, 2), (1, 3, 4.5),
                                                (1, 1, 5.5), (2, 100, None), (1, 200, None)])


    def test_block_excludes_neighbours_and_other_lasers(self):
        from cbr1_field import blocked
        rows = [(1, 2, 0, v, 300, 2*v+1) for v in (0, 1, 40, 41)]
        rows += [(1, 2, 0, v, 300, 999) for v in (15, 20, 32)]
        rows += [(1, 3, 0, 0, 300, -100), (2, 2, 0, 0, 300, -200)]
        result = blocked(rows, 16, 4)
        self.assertEqual(len(result), len(rows))
        self.assertEqual(result[5], (1, 2, 999, 42, 41, 41))
        self.assertEqual(result[-1], (2, 2, -200, None, None, None))


    def test_equal_pose_weight_and_no_self_prediction(self):
        rows = [(1, 'a', 1.)] * 8 + [(2, 'a', 3.), (3, 'a', -2.), (1, 'b', 5.)]
        summary = compare(rows)
        self.assertEqual(summary['a'], [(1, 1., 0.5), (2, 3., -0.5), (3, -2., 2.)])
        self.assertEqual(summary['b'], [(1, 5., None)])

    def test_identity_and_nonfinite(self):
        row = {'pose': 1, 'index': 0, 'line': 2, 'depth_mm': -0.1, 'raw_z_mm': 300}
        win = dict(row, camera='jpeg', u=321, v=120)
        self.assertEqual(observations([row], [win]), [(1, 2, 321., 120., 300., -0.1)])
        for bad in [[], [win, win], [dict(win, line=4)], [dict(win, u='nan')]]:
            with self.assertRaises(ValueError):
                observations([row], bad)
