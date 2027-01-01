"""Synthetic controls for signed normal error accounting."""

import io
import unittest

from cbr1_components import components, load


class ComponentTest(unittest.TestCase):
    def test_unequal_groups_preserve_squared_error(self):
        # Two poses with means +2 and -1, first has two different lines.
        rows = [(1, 0, 0.), (1, 0, 2.), (1, 1, 4.), (2, 1, -1.)]
        result = components(rows)
        self.assertAlmostEqual(result['pose_ms'], 13 / 4)
        self.assertAlmostEqual(result['line_ms'], 6 / 4)
        self.assertAlmostEqual(result['within_ms'], 2 / 4)
        self.assertAlmostEqual(result['rms'] ** 2, 21 / 4)
        self.assertEqual(result['max_abs'], 4.)

    def test_no_silent_subsetting(self):
        header = 'pose,index,line,raw_mm,offset_mm,depth_mm\n'
        row = '1,0,2,1,1,1\n'
        for extra in [row, '1,2,2,1,1,1\n', '1,1,2,1,nan,1\n', '1,1,7,1,1,1\n']:
            with self.assertRaises(ValueError):
                load(io.StringIO(header + row + extra))
        self.assertEqual(len(load(io.StringIO(header + row))), 1)
