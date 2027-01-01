"""Controls for semi-synthetic feature tests, no scanner data required."""

import unittest

import numpy as np
from wave_capture import cross_region, gains, rigid_check
from wave_compare import harmonic, transfer
from wave_features import predict, shape
from wave_progress import changes
from wave_surfels import disks
from wave_tangent import oriented


class FeatureTest(unittest.TestCase):
    def test_depth_lattice_detects_shifted_steps_and_wraparound(self):
        from wave_depth import concentration

        uniform = np.arange(1000)/1000 + .0005
        self.assertAlmostEqual(concentration(uniform, 1.), .02)
        for offset in (0., .231):
            z = 200 + np.arange(100)*.5 + offset + np.tile([-.001, .001], 50)
            self.assertEqual(concentration(z.astype(np.float32), .5), 1.)
    def test_pixel_phase_reprojects_and_removes_line_frame_offset(self):
        from wave_pixel import harmonic, project

        xyz = np.array([[1., -2., 4.]])
        np.testing.assert_allclose(project(xyz, (4, 6, 10, 12), [0]*8), [[11, 9]])
        phase = np.tile(np.arange(32)/32, 2)
        group = np.repeat([0, 1], 32)
        h = group + .02*np.sin(phase*2*np.pi)
        features, residual = harmonic(phase, group, h)
        np.testing.assert_allclose(features @ [.02, 0], residual, atol=1e-12)
    def test_marker_fit_corrects_rotation_translation_and_rejects_line(self):
        from wave_pose import fit

        a = np.array([[0., 0, 0], [20, 0, 0], [0, 20, 0], [20, 20, 0]])
        b = a[:, [1, 0, 2]] * [-1, 1, 1] + [1, 2, 3]
        r, t = fit(a, b)
        np.testing.assert_allclose(a @ r + t, b)
        self.assertAlmostEqual(np.linalg.det(r), 1.)
        a[:, 1] = 0
        self.assertIsNone(fit(a, b))
    def test_matched_lags_require_same_line_distance_angle_and_anchor(self):
        from wave_duplicates import matched_lags

        uv = np.zeros((6, 2))
        uv[:, 0] = [0, .051, .059, .053, .054, .1]
        view = np.tile([0., 0., 1.], (6, 1))
        view[4] = [0., 1., 0.]
        frame = np.array([0, 3, 50, 51, 52, 70])
        line = np.array([0, 0, 0, 1, 0, 0])
        np.testing.assert_array_equal(matched_lags(frame, uv, line, view), [[0, 1, 2]])
        frame[2] = 49
        self.assertEqual(len(matched_lags(frame, uv, line, view)), 0)
    def test_duplicates_distinguish_reordered_geometry_from_repeat_id(self):
        from wave_duplicates import Audit, point_key
        a = Audit()
        p = np.array([[1., 2., 3.], [4., 5., 6.]])
        a.add((1, 100), point_key(p))
        a.add((2, 101), point_key(p[::-1]))
        a.add((2, 101), point_key(p + 1e-10))
        a.add((3, 102), point_key(p))
        self.assertEqual((a.repeated_keys, a.repeated_payloads, a.adjacent), (1, 2, 1))

    def test_raw_repeat_check_rejects_bad_crc(self):
        import io
        import struct

        from wave_duplicates import images
        blob = struct.pack('<8sII', b'RAPTRAW1', 2, 1) + struct.pack('<B23xI', 1, 1)
        with self.assertRaisesRegex(ValueError, 'CRC'):
            images(io.BytesIO(blob+b'x'+bytes(4)))
    def test_burst_limits_drift_and_keeps_folds_and_lines_separate(self):
        from wave_transfer import bursts, vote
        f = np.array([48, 49, 50, 51, 52, 53, 54, 60, 60])
        a = np.deg2rad([0., 0., 0., 3., 6., 6., 6., 6., 6.])
        view = np.column_stack([np.sin(a), np.cos(a), np.zeros_like(a)])
        line = np.zeros(len(f), int)
        line[-1] = 1
        cell = np.zeros_like(line)
        group = bursts(cell, f, line, view, 5.)
        self.assertEqual(len(np.unique(group)), 5)
        self.assertEqual(group[2], group[3])
        self.assertNotEqual(group[3], group[4])
        self.assertNotEqual(group[7], group[8])
        order = np.arange(len(f))[::-1]
        reverse = bursts(cell, f[order], line[order], view[order], 5.)
        np.testing.assert_array_equal(group, reverse[order])
        mult = np.array([10., 10., 1., 1., 1., 1., 1., 1., 1.])
        np.testing.assert_allclose(np.bincount(group, weights=vote(group, mult, 1.)), 1.)
        np.testing.assert_allclose(vote(group, mult, 0.), mult)
    def test_stripe_transfer_caps_and_unsupported_bins(self):
        from wave_transfer import transfer
        group = np.repeat([0, 1, 2], [60, 40, 80])
        frame = np.r_[np.arange(60), np.arange(40), np.zeros(80, int)]
        height = np.repeat([0.01, -1., 0.3], [60, 40, 80])
        bias, weight = transfer(group, frame, height, np.arange(4))
        np.testing.assert_allclose(bias, [0.01, -1., 0., 0.])
        np.testing.assert_allclose(weight, [2., 0.5, 1., 1.])

    def test_stripe_transfer_uses_only_other_time_blocks(self):
        from wave_transfer import score
        frame = np.array([0, 1, 50, 51, 52])
        cell = np.array([0, 0, 0, 0, 1])
        height = np.array([1., 3., 5., 7., 8.])
        actual = score(cell, frame, height, height, np.ones(5))
        np.testing.assert_allclose(actual, [2, np.sqrt(20), 5.8, np.sqrt(17)])

    def test_stripe_holdout_removes_same_line_and_same_block(self):
        from wave_transfer import cross_line
        cell = np.array([0, 0, 0, 0, 1])
        frame = np.array([0, 0, 50, 50, 50])
        lines = np.array([0, 1, 0, 1, 0])
        h = np.array([0., 1., 2., 3., 9.])
        n, rms = cross_line(cell, frame, lines, h, h, np.ones(5))
        self.assertEqual(n, 4)
        self.assertAlmostEqual(rms, np.sqrt(5))
    def test_stripe_rows_do_not_mix_missing_data_and_motion(self):
        from wave_stripes import fixed_rows
        frame, key = np.indices((10, 7*22)).reshape(2, -1)
        h = key + 0.1*frame
        keep = (frame != 1) | (key % 22 >= 2)
        table = fixed_rows(frame[keep], (key//22)[keep], (key%22)[keep], h[keep], 10)
        np.testing.assert_allclose(table, np.repeat((np.arange(10)-4.5)[:, None]/10, 7, axis=1))
    def test_stripe_holdout_never_predicts_from_target(self):
        from wave_stripes import holdout
        data = np.arange(7)[None, :] + np.tile([-1., 1.], 20)[:, None]
        baseline, remainder = holdout(data)
        np.testing.assert_allclose(remainder, 0.)
        self.assertTrue((abs(baseline) == 1).all())
        data[4, 3] += 9
        self.assertEqual(holdout(data)[1][4, 3], 9.)
        data[4, :4] = np.nan
        self.assertTrue(np.isnan(holdout(data)[1][4]).all())
    def test_self_ambiguity_is_not_reported_as_change(self):
        from wave_loss import transitions
        result = transitions(['normal', 'multiple', 'multiple', 'normal'],
                             ['absent', 'absent', 'normal', 'normal'])
        self.assertEqual(result, {'absent': 1, 'source_unclear': 2, 'normal': 1})
    def test_gap_and_thin_wall_are_not_confirmed_by_nearby_faces(self):
        from wave_loss import compare_meshes
        def strip(left, right):
            a, b, c, d = [[left, 0, 0], [right, 0, 0], [right, 1, 0], [left, 1, 0]]
            return np.array([[a, b, c], [c, d, a]], dtype=float)
        sides = np.vstack([strip(-1, -0.1), strip(0.1, 1)])
        bridge = strip(-0.1, 0.1)
        filled = np.vstack([sides, bridge])
        self.assertEqual(compare_meshes(filled, sides, 0.25), {'normal': 4, 'edge': 2})
        self.assertEqual(compare_meshes(sides, filled, 0.25), {'normal': 4})
        back = bridge[:, ::-1] - [0, 0, 0.1]
        wall = np.vstack([bridge, back])
        self.assertEqual(compare_meshes(bridge, back, 0.25), {'angle': 2})
        self.assertEqual(compare_meshes(wall, wall, 0.25), {'multiple': 4})
        self.assertEqual(compare_meshes(wall, wall, 0.05), {'normal': 4})

    def test_through_hole_against_cap_in_both_directions(self):
        from wave_loss import compare_meshes
        t = np.arange(16)*np.pi/8
        inner = np.column_stack([np.cos(t), np.sin(t), np.zeros_like(t)])
        ring, cap = [], []
        for a, b in zip(inner, np.roll(inner, -1, axis=0)):
            ring.extend([[a, 2*a, 2*b], [2*b, b, a]])
            c, d = a-[0, 0, 1], b-[0, 0, 1]
            ring.extend([[a, b, d], [d, c, a]])
            cap.append([[0, 0, 0], a, b])
        open_mesh = np.array(ring)
        closed = np.vstack([open_mesh, cap])
        self.assertEqual(compare_meshes(open_mesh, closed, 0.25), {'normal': len(ring)})
        self.assertEqual(compare_meshes(closed, open_mesh, 0.25),
                         {'normal': len(ring), 'absent': len(cap)})
        self.assertEqual(compare_meshes(closed, closed, 0.25), {'normal': len(closed)})
    def test_surface_matching_is_independent_of_view_axes(self):
        from wave_loss import match_surface
        face = np.array([[0., 0, 0], [1., 0, 0], [0., 1, 0]])
        point = np.array([0.25, 0.25, 0])
        rotation = np.array([[0., -1, 0], [0.6, 0, -0.8], [0.8, 0, 0.6]])
        for shift in (-0.12, 0.12):
            target = (face + [0, 0, shift]) @ rotation + 125
            kind, distance = match_surface(point @ rotation + 125, face @ rotation + 125,
                                           target[None], 0.25)
            self.assertEqual(kind, 'normal')
            self.assertAlmostEqual(distance, abs(shift))
    def test_surface_matching_distinguishes_edges_and_other_walls(self):
        from wave_loss import match_surface
        face = np.array([[0., 0, 0], [1., 0, 0], [0., 1, 0]])
        point = np.array([0.25, 0.25, 0])
        def check(*faces, p=point):
            return match_surface(p, face, np.array(faces), 0.25)
        self.assertEqual(check(face)[0], 'normal')
        self.assertEqual(check(face[::-1])[0], 'angle')
        self.assertEqual(check(face, face + [0, 0, 0.1])[0], 'multiple')
        self.assertEqual(check(face, face[::-1] + [0, 0, 0.1])[0], 'multiple')
        self.assertEqual(check(face, face)[0], 'normal')
        self.assertEqual(check(face + [0, 0, 0.26])[0], 'absent')
        self.assertEqual(check(face, p=np.array([-0.1, 0.2, 0]))[0], 'edge')
        self.assertAlmostEqual(check(face, p=np.array([-0.1, 0.2, 0]))[1], 0.1)
        self.assertEqual(check(face*0)[0], 'absent')
    def test_dual_edge_and_extraction_support(self):
        from wave_loss import edge, status
        tri = np.array([[-0.5, 0, 0], [0, 0, 0], [0, 0, 0.5]])
        ends = edge(tri)
        self.assertEqual(ends, ((-1, -1, 0), (-1, 0, 0)))
        self.assertIsNone(edge(tri + 0.25))
        field = {ends[0]: -0.5}
        self.assertEqual(status(ends, lambda p: field.get(p, 0)), 'crossing')
        field[ends[1]] = -0.1
        self.assertEqual(status(ends, lambda p: field.get(p, 0)), 'same_sign')
        field[ends[1]] = None
        self.assertEqual(status(ends, lambda p: field.get(p, 0)), 'endpoint')
        field[ends[1]] = 0.1
        field[-2, 0, 1] = None
        self.assertEqual(status(ends, lambda p: field.get(p, 0)), 'ring')
    def test_loss_recovery_and_motion(self):
        n = np.nan
        h = np.array([[0, 0, n, 0], [n, 0.125, 0, n], [0, 0.25, 0, n]])
        new, lost, recovered, motion = changes(h)
        np.testing.assert_array_equal(new, [3, 1, 0])
        np.testing.assert_array_equal(lost, [0, 2, 0])
        np.testing.assert_array_equal(recovered, [0, 0, 1])
        np.testing.assert_allclose(motion[1][np.isfinite(motion[1])], [0.125])
    def test_tilt_transfers_across_sign_change(self):
        rng = np.random.default_rng(42)
        frames = np.repeat(np.arange(100), 12)
        rays = rng.normal(size=(100, 3))
        centers = np.array([[x, z] for x in (-80, -40, -10, 10, 40, 80) for z in (-20, 20)])
        tiles = []
        for x, _ in centers:
            p = rng.uniform(-5, 5, (len(frames), 2))
            h = 0.001 * (x + p[:, 0]) * rays[frames, 0]
            tiles.append((p, h, frames))
        result = rigid_check(tiles, centers, centers[:, 0] > 0, rays, 10, 5)
        self.assertTrue((result[:, 0] < 0).all())
        self.assertTrue((result[:, 2] > 95).all())
    def test_cross_region_cannot_learn_target_sign(self):
        rng = np.random.default_rng(16)
        frames = np.repeat(np.arange(100), 8)
        rays = rng.normal(size=(100, 3))
        tiles = []
        for k in range(4):
            xz = rng.uniform(-5, 5, (len(frames), 2))
            y = rays[frames, 1] + xz[:, 0]**2
            tiles.append((xz, y, frames))
        side = np.array([0, 0, 1, 1])
        g = cross_region(tiles, side, rays, 5)
        self.assertTrue((g[:, 0] > 99).all())
        for k in (2, 3):
            xz, y, f = tiles[k]
            tiles[k] = (xz, -y, f)
        g = cross_region(tiles, side, rays, 5)
        self.assertTrue((g[:, 0] < -280).all())
        self.assertTrue((g[:, 1] > 99).all())
    def test_capture_direction_and_order(self):
        rng = np.random.default_rng(16)
        frames = np.repeat(np.arange(100), 20)
        p = rng.uniform(-5, 5, (len(frames), 2))
        rays = rng.normal(size=(100, 3))[frames]
        rays /= np.linalg.norm(rays, axis=1, keepdims=True)
        for k, signal in enumerate([frames / 100, rays[:, 0]], start=1):
            g = gains(p, signal + p[:, 0]**2, frames, rays, 5)
            self.assertGreater(g[k], 99)
            self.assertLess(g[0], 5)
            self.assertLess(g[3-k], 5)
    def test_wave_transfer_rejects_reversed_phase(self):
        x = np.random.default_rng(42).uniform(-6, 6, (500, 2))
        group = np.arange(len(x)) % 2
        modes = np.array([[2, 1], [3, 1], [1, 3]])
        signal = np.sin(x @ modes[0] * np.pi / 6)
        trend = x[:, 0]**2 * 0.02 + group * 0.1
        score = transfer(x, signal + trend, group, modes)
        self.assertAlmostEqual(score[0], 1)
        self.assertEqual(score.argmax(), 0)
        flipped = transfer(x, signal * (1 - 2*group) + trend, group, modes)
        self.assertAlmostEqual(flipped[0], -3)
    def test_wave_on_irregular_quadratic_patch(self):
        x, z = np.random.default_rng(42).uniform(-6, 6, (2, 200))
        phase = (2 * x + z) * np.pi / 6
        y = 0.1*x - 0.05*z*z + 0.04*np.sin(phase) - 0.03*np.cos(phase)
        coef, residual = harmonic(x, z, y[:, None])
        np.testing.assert_allclose(coef[:, 0], [0.04, -0.03], atol=1e-10)
        self.assertEqual(residual.shape, (200, 1))
    def test_exact_hit_is_not_a_direction(self):
        p = np.array([[0, 0, 0], [-0.1, 0, 0.1], [-0.1, 0, -0.1]])
        out = oriented(p, np.zeros((1, 2)), 0.45)
        self.assertTrue(np.isnan(out[0, 2]))

    def test_tangent_and_boundary(self):
        x, z = np.meshgrid(np.arange(5) * 0.25, np.arange(5) * 0.25)
        p = np.c_[x.ravel(), (0.4*x - 0.2*z).ravel(), z.ravel()]
        q = np.array([[0.41, 0.36], [-0.08, 0.5], [2, 2]])
        estimate = oriented(p, q, 0.45)
        self.assertAlmostEqual(estimate[0, 1], 0.4*0.41 - 0.2*0.36)
        self.assertAlmostEqual(estimate[0, 2], estimate[0, 1])
        self.assertTrue(np.isfinite(estimate[1, 1]))
        self.assertTrue(np.isnan(estimate[1, 2]))
        self.assertTrue(np.isnan(estimate[2]).all())
    def test_separate_sheets_and_empty_space(self):
        p = np.array([[-0.1, 0, 0], [0.1, 0.3, 0]])
        q = np.array([[-0.09, 0], [0.09, 0], [1, 0]])
        out = disks(p, q)
        np.testing.assert_allclose(out[:2, 1], [0, 0.3], atol=1e-10)
        self.assertTrue(np.isnan(out[2]).all())
        self.assertGreater(out[0, 0], 0)
        self.assertLess(out[1, 0], 0.3)

    def test_pitch_and_phase(self):
        p = np.array([[0.01, 0.01, 0], [0.35, 0.31, 0]])
        q = np.array([[0.02, 0]])
        self.assertAlmostEqual(disks(p, q, 0.5)[0, 1], 0.16)
        self.assertAlmostEqual(disks(p, q, 0.25)[0, 1], 0.01)
        self.assertAlmostEqual(disks(p + 0.25, q + 0.25, 0.5)[0, 1] - 0.25, 0.01)

    def test_letter_and_gap(self):
        x = np.array([[0, 0], [0, 1], [1, 1], [2, 0]])
        np.testing.assert_allclose(shape(x, "H", 0.6), [-0.3, 0, -0.3, 0])
        np.testing.assert_equal(np.isnan(shape(x, "gap", 1)), [True, True, False, False])

    def test_sloped_plane_and_missing_support(self):
        p = np.array(np.meshgrid(np.arange(-4, 5), np.arange(-4, 5))).reshape(2, -1).T * 0.2
        y = p @ [0.1, -0.2] + 0.12
        ids = np.arange(len(y)) % 4
        q = np.array([[0.1, 0.2], [4, 0]])
        out = predict(p, ids, y, q)
        np.testing.assert_allclose(out[0], 0.09, atol=1e-10)
        self.assertTrue(np.isnan(out[1]).all())
        self.assertTrue(np.isnan(predict(p, ids * 0, y, q)).all())
