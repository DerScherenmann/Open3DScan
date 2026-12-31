import io
import unittest

import thermal_precision as tp


def log(rows):
    header = 'seconds,' + ','.join(f'slot_{i}_C' for i in range(10))
    return io.StringIO(header + '\n' + ''.join(
        f'{t},{x},{y},0,0,0,0,0,0,0,0\n' for t, x, y in rows))


class ThermalTests(unittest.TestCase):
    def test_gauge_interpolation_and_uncertainty(self):
        rows = [(1, 20, 30), (3, 22, 30), (20, 23, 30), (21, 0, 30)]
        gauges = io.StringIO('seconds,measured_mm\n0,99\n1,100\n2,101\n3,104\n'
                              '10,99\n20.5,99\n22,99\n')
        result = tp.analyze(log(rows), gauges=gauges, reference=100)['gauge']
        a = result['fits']['slot_0_C']
        self.assertEqual(a['paired'], 3)
        self.assertEqual(a['unpaired'], 4)
        self.assertAlmostEqual(a['mean_error_mm'], 5/3)
        self.assertAlmostEqual(a['mm_per_C'], 2)
        self.assertAlmostEqual(a['slope_se_mm_per_C'], (1/3)**0.5)
        self.assertIsNone(result['fits']['slot_1_C']['mm_per_C'])

    def test_too_few_pairs_and_bad_gauge(self):
        rows = [(1, 20, 30), (2, 22, 30)]
        for ref, value in [(None, '10'), (0, '10'), (10, ''), (10, 'inf')]:
            with self.assertRaises(ValueError):
                tp.analyze(log(rows), gauges=io.StringIO(
                    f'seconds,measured_mm\n1,{value}\n'), reference=ref)
        gauges = io.StringIO('seconds,measured_mm\n1,11\n2,12\n')
        fit = tp.analyze(log(rows), gauges=gauges, reference=10)['gauge']['fits']['slot_0_C']
        self.assertIsNone(fit['slope_se_mm_per_C'])
        self.assertIsNone(fit['mm_per_C'])

    def test_gap_resets_window_and_slope(self):
        rows = [(0, 20, 30), (1, 21, 30), (4, 24, 30), (20, 25, 30)]
        report = tp.analyze(log(rows), window=4)
        a = report['channels']['slot_0_C']
        self.assertAlmostEqual(a['segments'][0]['C_per_min'], 60)
        self.assertIsNone(a['segments'][1]['C_per_min'])
        self.assertIsNone(report['stable_at_end'])
        self.assertEqual(report['disabled'], [f'slot_{i}_C' for i in range(2, 10)])

    def test_joint_stability_requires_full_valid_window_and_small_range(self):
        rows = [(0, 20, 30), (2, 21, 30), (4, 20, 30)]
        self.assertFalse(tp.analyze(log(rows), window=4)['stable_at_end'])
        rows += [(6, '', 30), (8, 20, 30), (10, 20, 30)]
        self.assertIsNone(tp.analyze(log(rows), window=4)['stable_at_end'])
        rows.append((12, 20, 30))
        result = tp.analyze(log(rows), window=4)
        self.assertEqual(result['first_stable_end_s'], 12)
        self.assertTrue(result['stable_at_end'])

    def test_invalid_logs(self):
        for rows in ([], [(0, 0, 0)], [(1, 'nan', 30)], [(1, 20, 30)] * 2):
            with self.subTest(rows=rows), self.assertRaises(ValueError):
                tp.analyze(log(rows))


if __name__ == '__main__':
    unittest.main()
