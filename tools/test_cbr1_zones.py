"""Paired spatial controls: never regroup on the candidate result."""

import io
import unittest

from cbr1_zones import compare, zone

HEADER = 'pose,index,line,x_mm,y_mm,depth_mm\n'


class Zones(unittest.TestCase):
    def test_signed_window_margin(self):
        self.assertEqual(zone(-8.001, 50), 'outside')
        self.assertEqual(zone(188, 50), 'edge')
        self.assertEqual(zone(10, 149), 'edge')
        self.assertEqual(zone(90, 75), 'inner')

    def test_paired_by_id_and_reference_location(self):
        base = HEADER + '1,0,2,188,50,3\n1,1,1,90,75,-2\n'
        alt = HEADER + '1,1,1,90,75,1\n1,0,2,189,50,-4\n'
        result = compare(io.StringIO(base), io.StringIO(alt), 2)
        self.assertEqual(result[1, 'edge'], [(3., -4.)])
        self.assertEqual(result[1, 'inner'], [(-2., 1.)])
        for bad in [alt.replace('1,0,2', '1,0,3'), alt.replace('189', 'nan'),
                    alt.replace('1,0,2', '1,1,2'), HEADER, alt.replace('1,0,2', '1,2,2')]:
            with self.assertRaises(ValueError):
                compare(io.StringIO(base), io.StringIO(bad), 2)
