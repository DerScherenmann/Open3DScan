"""Controls for blinded laser-sheet proposals, not a physical reference."""
import unittest
from cbr1_assignment import propose


class Assignment(unittest.TestCase):
    def test_only_unique_finite_support_before_fit(self):
        base = dict(chosen=2, line=2, d1_mm=11)
        near = dict(chosen=2, line=3, d1_mm=9, gap10=-1.5, rms10_px=0.1)
        self.assertEqual(propose([base, near]), 3)
        self.assertEqual(propose([dict(near, error=999), dict(base, error=0)]), 3)
        self.assertIsNone(propose([base, near, dict(near, line=1, rms10_px=float('nan'))]))
        for update in (dict(gap10=1.51), dict(rms10_px=float('nan')), dict(d1_mm=11)):
            self.assertIsNone(propose([base, dict(near, **update)]))
        for distance in (10, float('nan'), float('inf')):
            self.assertIsNone(propose([dict(base, d1_mm=distance), near]))

    def test_never_mix_sheets_or_repeat_an_id(self):
        a = dict(chosen=1, line=1, d1_mm=12)
        b = dict(chosen=1, line=2, d1_mm=1, gap10=0, rms10_px=0)
        for group in ([a, b, b], [a, dict(b, chosen=0)], [b]):
            with self.assertRaises(ValueError):
                propose(group)
