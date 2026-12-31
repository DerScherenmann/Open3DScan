"""Synthetic checks for cross-view coverage, not accuracy tests."""

import unittest

from cbr1_support import coverage


class Support(unittest.TestCase):
    def test_independent_view_and_same_line_required(self):
        a = dict(kind="both", pose=1, line=2, error=15, dz=-0.2, same_pair=1,
                 primary_u=900, row=600, board_z_mm=210)
        b = dict(a, error=0, pose=2, primary_u=1000, row=700, board_z_mm=235)
        for change in (dict(line=1), dict(pose=1), dict(kind="free"), dict(same_pair=0),
                       dict(board_z_mm=float("nan")), dict(error=2)):
            self.assertEqual(coverage([a, dict(b, **change)])[(1, 2)], [1, 0, 0, 0])
        self.assertEqual(coverage([a, b, b])[(1, 2)], [1, 0, 1, 1])
