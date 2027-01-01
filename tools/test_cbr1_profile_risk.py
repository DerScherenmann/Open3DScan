import unittest

from cbr1_profile_risk import quartiles, rank_profiles


class RiskTest(unittest.TestCase):
    def test_scale_excludes_test_pose(self):
        from cbr1_profile_risk import scaled_losses
        self.assertEqual(scaled_losses({1: [(6, 3, 2)], 2: [(9, 2, 1)]}, 2), [25, 36])

    def test_stationary_transfer_native_dn_and_missing_contrast(self):
        from cbr1_profile_risk import stationary_fit, transfer
        rows = ['TRACK,1,2,4,50,120,120,120,104,4,2,0,0.2',
                'TRACK,2,2,4,50,120,120,120,29,4,2,0,0.1']
        model = stationary_fit(rows)
        p = {'rle_peak': 404, 'rle_bg': 4, 'jpeg_peak': 104, 'jpeg_bg': 4}
        base, estimate = transfer(model, p, (3, -4))
        self.assertAlmostEqual(base, 0.52**0.5)
        self.assertAlmostEqual(estimate, base / 2)
        self.assertIsNone(transfer(model, dict(p, jpeg_bg=104), (3, -4)))
        with self.assertRaises(ValueError):
            stationary_fit(rows + rows)


    def test_sensitivity_as_distance_control(self):
        key = {'pose': 5, 'index': 0, 'line': 3}
        zones = [{**key, 'dn0': 3, 'dn1': 4, 'depth_mm': -1}]
        shifts = [{**key, 'variant': 'extended', 'du1': 0, 'du2': 0}]
        groups, _ = rank_profiles(zones, [key], shifts, 'sensitivity')
        self.assertEqual(groups[5, 3], [(5, -0.2)])

    def test_prediction_excludes_entire_pose_and_preserves_tied_scores(self):
        from cbr1_profile_risk import predict_holdout
        rows = [(1, 0, 1, 2), (1, 0, 1, 4), (2, 0, 2, 8), (2, 1, 1, 10),
                (3, 0, 1, 999), (3, 0, 4, 999)]
        self.assertEqual(predict_holdout(rows, 3), [(5.5, 3), (5.5, 8)])
        self.assertEqual(predict_holdout(rows[:-2]+[(3, 0, 1, 0)], 3), [(5.5, 3)])
        with self.assertRaises(ValueError):
            predict_holdout([(1, 0, 1, 2), (2, 1, 1, 3)], 2)

    def test_equal_scores_share_mass_without_using_error_order(self):
        rows = [(0, 1), (0, 3), (2, 4), (3, 5)]
        self.assertEqual(quartiles(rows), [5, 5, 16, 25])
        self.assertEqual(quartiles(rows[::-1]), quartiles(rows))
        self.assertEqual(quartiles([(1, -3)]), [9] * 4)

    def test_single_camera_contrast_does_not_require_width_or_other_eye(self):
        key = {'pose': 5, 'index': 0, 'line': 3}
        zones = [{**key, 'dn0': 3, 'dn1': 4, 'depth_mm': -1}]
        profiles = [{**key, 'jpeg_peak': 200, 'jpeg_bg': 30, 'jpeg_width': 'NaN'}]
        shifts = [{**key, 'variant': 'extended', 'du1': 0, 'du2': 0}]
        groups, extra = rank_profiles(zones, profiles, shifts, 'jpeg_contrast')
        self.assertEqual(groups[5, 3], [(170 / 255, -0.2)])
        self.assertFalse(extra)
        profiles[0]['jpeg_width'] = 4
        groups, _ = rank_profiles(zones, profiles, shifts, 'jpeg_width')
        self.assertEqual(groups[5, 3], [(4, -0.2)])

    def test_matched_geometry_and_missing_profiles(self):
        zones, profiles, shifts = [], [], []
        for i in range(6):
            key = {'pose': 1, 'index': i, 'line': i // 4}
            zones.append({**key, 'dn0': 3, 'dn1': -4, 'depth_mm': 5*(i+1)})
            profiles.append({**key, 'rle_peak': 1023, 'rle_bg': 0, 'rle_width': i+1,
                             'jpeg_peak': 255, 'jpeg_bg': 0, 'jpeg_width': i+1})
            shifts.append({**key, 'variant': 'extended', 'du1': 0, 'du2': 0})
        profiles[4]['jpeg_width'] = 'NaN'
        shifts[5]['du2'] = 1
        groups, extra = rank_profiles(zones, profiles[::-1], shifts)
        self.assertEqual(groups, {(1, 0): [(1, 1), (2, 2), (3, 3), (4, 4)]})
        self.assertEqual(extra, {'unknown': [5], 'reassigned': [6]})
        with self.assertRaises(ValueError):
            rank_profiles(zones, profiles[:-1], shifts)
