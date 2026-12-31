import unittest
from cbr1_multiview import evaluate, witnesses


class MultiView(unittest.TestCase):
    def test_alternatives_never_confirm_each_other(self):
        rows, points = [], []
        for pose in (1, 2, 3):
            base = dict(pose=pose, row=1, u_bits=2**60+1, chosen=0, cx=30*pose, cy=0, cz=0)
            rows.append(dict(base, line=0, d1_mm=30, error=30*pose))
            rows.append(dict(base, line=1, d1_mm=2, gap10=1, rms10_px=1, joint10_mm=0))
            points.append(dict(base, line=0, x=0, y=0, z=30*pose))
            points.append(dict(base, line=1, x=0, y=0, z=0))
        report = evaluate(rows, points, 10, 20)
        self.assertEqual(report['counts'], {'open_gross': 3})
        self.assertEqual(report['decisions'][0], (1, 1, 2**60+1, 0, 1, None, None))
        with self.assertRaises(ValueError):
            evaluate(rows, points[:-1], 10, 20)

    def test_baseline_and_agreement(self):
        centers = {0: (0, 0, 0), 1: (20, 0, 0), 2: (21, 0, 0), 3: (0, 30, 0)}
        points = {0: [(0, 0, 0)], 1: [(1, 0, 0)] * 4, 2: [(2, 0, 0)]}
        def check():
            return witnesses(0, (0, 0, 0), centers, points, 10, 20)
        self.assertIsNone(check())
        points[3] = [(-10, 0, 0)]
        self.assertIsNone(check())  # within radius but conflicts with both
        points[3] = [(11, 0, 0), (0, 2, 0)]
        self.assertEqual(check(), (1, 3))
        centers[3] = (0, 1, 0)
        self.assertIsNone(check())
