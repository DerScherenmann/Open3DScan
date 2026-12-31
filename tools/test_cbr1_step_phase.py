import unittest

from cbr1_step_phase import counts


class PhaseTest(unittest.TestCase):
    def test_swap_and_missing_phases(self):
        base = {'pose': 1, 'index': 0, 'line': 4, 'variant': 'extended', 'du1': 0, 'du2': 0}
        row = dict(base, v=8, **{f'dn{x}': 40 for x in range(-2, 3)})
        pair = [dict(row, camera='jpeg', dn1=255), dict(row, camera='rle', v=7, dn1=1022)]
        result = counts(pair, [base], [dict(base, du1=0.25)])
        self.assertEqual(result['jpeg', 0, True], [1, 1])
        self.assertEqual(result['rle', 7, False], [0, 1])
        self.assertEqual(len(result), 2)
        for bad in [pair[:1], pair + pair, [pair[0], dict(pair[1], line=2)]]:
            with self.assertRaises(ValueError):
                counts(bad, [base], [base])
