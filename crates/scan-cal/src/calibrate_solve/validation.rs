//! Offline paired length errors without fitting a scale to the test board.
use super::*;
mod bias;
mod spatial;

#[derive(Debug)]
pub struct PairError {
    pub dots: [usize; 2],
    pub nominal_mm: f64,
    /// Signed measured minus nominal, [factory, trained].
    pub error_mm: [f64; 2],
}
#[derive(Clone, Copy, Debug)]
pub struct LaserView {
    /// IR1 optical depth at the board intersection, not the fitted laser hit.
    pub z_mm: f64,
    /// Unsigned inclination of board normal to IR1 optical axis.
    pub tilt_deg: f64,
    /// Observed IR2 pixel minus projected IR1 board hit, in calibration space.
    /// Different scanlines may legitimately sample different points.
    pub secondary_delta_px: [f64; 2],
    /// IR2 projection of the sheet hit minus that of the board hit on the
    /// same IR1 ray. Independent of the selected secondary stripe sample.
    pub sheet_minus_board_px: Option<[f64; 2]>,
}

#[derive(Debug)]
pub struct LengthFold {
    pub index: usize,
    pub pairs: Vec<PairError>,
    pub rms_mm: [f64; 2],
    pub laser_planes_updated: [bool; 7],
    /// Training observations by line [primary, additional secondary].
    pub training_rays: [[usize; 2]; 7],
    /// Inclusive IR1 glass Z bounds of actual fit inputs per sheet (mm).
    /// None for factory fallback. Interior gaps are not represented.
    pub fitted_z_mm: [Option<[f64; 2]>; 7],
    pub laser_depth_mm: [Option<f64>; 2],
    pub laser_counts: [usize; 2],
    /// Signed Z residuals in mm by original laser_obs index [factory, trained].
    /// None means not evaluated, never a zero residual.
    pub depth_errors: Vec<[Option<f64>; 2]>,
    /// Trained secondary ray/sheet intersection: signed board-normal error (mm).
    /// Original observation order. None for failed primary checks or missing hit.
    pub secondary_mm: Vec<Option<f64>>,
    /// Trained primary and successful joint fits, signed board-normal error (mm).
    /// A failed fit is None, not the primary fallback.
    pub primary_mm: Vec<Option<f64>>,
    /// First unavailable primary check, replayed with the aligned test pose.
    pub primary_miss: Vec<Option<BoardMiss>>,
    /// Test-board XY at the primary ray intersection, before window and dot checks.
    /// Evaluation only: never used to fit a correction or select a match.
    pub board_xy_mm: Vec<Option<[f64; 2]>>,
    pub joint_mm: Vec<Option<f64>>,
    /// Offline hypothesis only: pose-balanced training offset in calibrated u2.
    pub secondary_bias_px: Option<f64>,
    /// Pose-balanced mean of calibrated column residual times board depth squared.
    pub secondary_scale_px_mm2: Option<f64>,
    /// Joint refit after subtracting that offset, without changing matching.
    pub offset_joint_mm: Vec<Option<f64>>,
    pub view: Vec<Option<LaserView>>,
    /// Trained stereo only, before laser gates, in original observation order.
    /// [signed board-normal displacement, shortest ray separation] in mm.
    /// None for invalid intersections. The two rows need not hit the same point.
    pub stereo_control: Vec<Option<[f64; 2]>>,
    /// Interpolated stereo-dot height at each stereo laser midpoint, mm.
    /// None outside the supported footprint or when triangulation failed.
    pub dot_height_mm: Vec<Option<f64>>,
    /// [observed, interpolated from other dots] in the same board frame, mm.
    /// The frame is shared, so this is not an independent calibration test.
    pub dot_check_mm: Vec<Option<[f64; 2]>>,
    trained: ScannerCalibration,
    board_from_ir1: RigidTransform,
}
fn stereo_difference(a: &RigidTransform, b: &RigidTransform) -> [f64; 2] {
    let t = a
        .translation
        .iter()
        .zip(b.translation)
        .map(|(x, y)| (x - y).powi(2))
        .sum::<f64>()
        .sqrt();
    [t, rotation_angle_deg(&a.rotation, &b.rotation)]
}

fn interior_height([x, y, z]: [f64; 3], dots: &[[f64; 2]]) -> Option<f64> {
    if !(0.0..=180.0).contains(&x) || !(0.0..=150.0).contains(&y) || !z.is_finite() {
        return None;
    }
    board_gate([x, y], dots).ok()?;
    Some(z)
}

// Test the sightline footprint, not the XY of a potentially wrong depth.
fn ray_height(eye: [f64; 3], p: [f64; 3], dots: &[[f64; 2]]) -> Option<f64> {
    let t = -eye[2] / (p[2] - eye[2]);
    if !t.is_finite() || t <= 0.0 {
        return None;
    }
    let [x, y] = [0, 1].map(|i| eye[i] + t * (p[i] - eye[i]));
    interior_height([x, y, p[2]], dots)
}

impl LengthFold {
    /// Rigid dot-based registration for offline cross-view checks, without
    /// projecting onto the plate or masking samples by expected geometry.
    pub fn replay_position(&self, point_mm: [f64; 3]) -> [f64; 3] {
        self.board_from_ir1.transform_point(point_mm)
    }

    /// Offline replay only. Laser parameters exclude this view; the board frame
    /// is estimated from its dots. Heights are not independent reference errors.
    pub fn replay_reference(
        &self,
        board: &CalibrationBoard,
    ) -> (&ScannerCalibration, impl Fn([f64; 3]) -> Option<f64> + '_) {
        let mut dots = board.points_mm.to_vec();
        dots.extend_from_slice(&CBR1_LARGE_FIDUCIALS_MM);
        let eye = self.board_from_ir1.transform_point([0.; 3]);
        (&self.trained, move |p| {
            ray_height(eye, self.board_from_ir1.transform_point(p), &dots)
        })
    }

    /// Re-evaluate the held-out pose with alternative observations, without
    /// refitting any scanner parameter. Keep its dots fixed for a paired test.
    /// Signed optical Z errors in mm, in input order; None if unavailable.
    pub fn frozen_depth_errors(
        &self,
        board: &CalibrationBoard,
        pose: &CalibrationPoseCapture,
    ) -> Vec<Option<f64>> {
        let mut errors = vec![None; pose.laser_obs.len()];
        evaluate_with_depth(
            &self.trained,
            board,
            std::slice::from_ref(pose),
            |i, dz, _, _, _, _| errors[i] = dz.is_finite().then_some(dz),
        );
        errors
    }

    /// Pairwise change of trained IR1-to-IR2 parameters [translation mm, rotation degrees].
    /// Not a covariance or an estimate of absolute error.
    pub fn stereo_change(&self, other: &Self) -> [f64; 2] {
        stereo_difference(&self.trained.ir1_to_ir2, &other.trained.ir1_to_ir2)
    }
}

#[test]
fn stereo_spread_separates_translation_and_rotation() {
    let a = RigidTransform::default();
    let b = RigidTransform {
        translation: [3., 4., 0.],
        rotation: [[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]],
    };
    let [t, r] = stereo_difference(&a, &b);
    // A common scale error in imported rotations must not mask small changes.
    let (s, c) = 0.001_f64.to_radians().sin_cos();
    let mut tiny = RigidTransform::default();
    tiny.rotation = [[c, -s, 0.], [s, c, 0.], [0., 0., 1.]].map(|row| row.map(|x| x * 1.000001));
    assert!((stereo_difference(&a, &tiny)[1] - 0.001).abs() < 1e-10);
    assert_eq!(t, 5.);
    assert!((r - 90.).abs() < 1e-10);
}

// Intersect the observed stripe segment with the epipolar plane in ray space.
// Interpolate pixels before undistortion; never extend the measured segment.
pub(super) fn epipolar_segment(
    c: &ScannerCalibration,
    [x, y]: [f64; 2],
    start: [f64; 2],
    end: [f64; 2],
) -> Option<([f64; 3], f64)> {
    if ![x, y, start[0], start[1], end[0], end[1]]
        .iter()
        .all(|v| v.is_finite())
        || (end[1] - start[1]).abs() < 1e-8
    {
        return None;
    }
    let a = undistort_pixel(x, y, &c.ir1_intrinsics, &c.ir1_distortion);
    let r = c
        .ir1_to_ir2
        .rotation
        .map(|row| row[0] * a[0] + row[1] * a[1] + row[2] * a[2]);
    let [tx, ty, tz] = c.ir1_to_ir2.translation;
    let normal = [
        ty * r[2] - tz * r[1],
        tz * r[0] - tx * r[2],
        tx * r[1] - ty * r[0],
    ];
    let sample = |t: f64| {
        let [u, v] = std::array::from_fn(|i| start[i] + t * (end[i] - start[i]));
        let b = undistort_pixel(u, v, &c.ir2_intrinsics, &c.ir2_distortion);
        (normal[0] * b[0] + normal[1] * b[1] + normal[2] * b[2], b)
    };
    let (left, right) = (sample(0.).0, sample(1.).0);
    if !left.is_finite() || !right.is_finite() || left * right > 0. || (left - right).abs() < 1e-10
    {
        return None;
    }
    let (mut lo, mut hi) = (0., 1.);
    for _ in 0..28 {
        let mid = (lo + hi) * 0.5;
        let d = sample(mid).0;
        if !d.is_finite() {
            return None;
        }
        if d * left > 0. {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let (p, gap) = triangulate_stereo_rays(a, sample((lo + hi) * 0.5).1, &c.ir1_to_ir2)?;
    (gap.is_finite() && p.iter().all(|v| v.is_finite())).then_some((p, gap))
}

// Choose the smallest query-centred disk containing a supporting triangle.
// Rank only by XY, never by the residual the diagnostic is measuring.
fn local_height(dots: &[[f64; 3]], [x, y]: [f64; 2]) -> Option<f64> {
    if !x.is_finite() || !y.is_finite() {
        return None;
    }
    let mut pts: Vec<_> = dots.iter().map(|&[u, v, z]| [u - x, v - y, z]).collect();
    let radius = |a: &[f64; 3]| a[0] * a[0] + a[1] * a[1];
    pts.sort_by(|a, b| radius(a).total_cmp(&radius(b)));
    let cross = |a: [f64; 3], b: [f64; 3]| a[0] * b[1] - a[1] * b[0];
    for (k, &c) in pts.iter().enumerate().skip(2) {
        for (j, &b) in pts[..k].iter().enumerate() {
            for &a in &pts[..j] {
                let weights = [cross(b, c), cross(c, a), cross(a, b)];
                let area = weights.iter().sum::<f64>();
                if area.abs() <= 1e-8 * radius(&c) || weights.iter().any(|w| w * area < 0.) {
                    continue;
                }
                let z = (weights[0] * a[2] + weights[1] * b[2] + weights[2] * c[2]) / area;
                if z.is_finite() {
                    return Some(z);
                }
            }
        }
    }
    None
}

#[test]
fn local_height_reproduces_tilt_without_using_query_height_or_extrapolating() {
    let dots = [[0., 0., 1.], [2., 0., 3.], [0., 2., 5.], [0.5, 0.5, 99.]];
    assert_eq!(local_height(&dots[..3], [0.5, 0.5]), Some(2.5));
    assert_eq!(local_height(&dots[..3], [2., 2.]), None);
    assert_eq!(local_height(&dots[..3], [f64::NAN, 0.]), None);
    assert_eq!(
        local_height(&[[0., 0., 2.], [1., 0., 1.], [2., 0., 0.]], [1., 0.]),
        None
    );
    assert_eq!(local_height(&dots, [0.5, 0.5]), Some(99.));
}

#[test]
fn replay_height_requires_board_interior_and_dot_clearance() {
    let dots = [[10., 10.]];
    let eye = [0., 0., -100.];
    assert_eq!(ray_height(eye, [20., 20., 100.], &dots), None);
    assert_eq!(ray_height(eye, [40., 20., 100.], &dots), Some(100.));
    assert_eq!(ray_height(eye, [40., 20., -100.], &dots), None);
    assert_eq!(interior_height([20., 10., -0.3], &dots), Some(-0.3));
    assert_eq!(interior_height([10., 10., 0.], &dots), None);
    assert_eq!(interior_height([-1., 10., 0.], &dots), None);
    assert_eq!(interior_height([20., 10., f64::NAN], &dots), None);
}

#[test]
fn board_gate_distinguishes_dot_clearance_and_window_including_limits() {
    let dots = [[0., 0.], [180., 150.]];
    assert_eq!(board_gate([7.5, 0.], &dots), Ok(()));
    assert_eq!(board_gate([188., 158.], &dots), Ok(()));
    assert!(matches!(
        board_gate([180., 149.], &dots),
        Err(BoardMiss::Dot {
            index: 1,
            distance_mm: 1.0
        })
    ));
    assert!(matches!(
        board_gate([-8.01, 20.], &dots),
        Err(BoardMiss::Window { .. })
    ));
}

pub(super) fn column_response(
    c: &ScannerCalibration,
    normal: [f64; 3],
    obs: &PoseLaserObservation,
) -> Option<[[f64; 2]; 2]> {
    differentiate(c, normal, obs, 1e-4, |o| Some(stereo_midpoint(c, o, 0.)?.0))
}

fn depth_offset(
    c: &ScannerCalibration,
    obs: &PoseLaserObservation,
    scale: f64,
) -> Option<[f64; 2]> {
    let z = stereo_midpoint(c, obs, 0.)?.0[2];
    if !(70.0..=850.).contains(&z) || !scale.is_finite() {
        return None;
    }
    Some([z, scale / z.powi(2)])
}

pub(super) fn depth_response(
    c: &ScannerCalibration,
    normal: [f64; 3],
    obs: &PoseLaserObservation,
    scale: f64,
    h: f64,
) -> Option<[[f64; 2]; 2]> {
    differentiate(c, normal, obs, h, |o| {
        let [_, bias] = depth_offset(c, o, scale)?;
        Some(stereo_midpoint(c, o, bias)?.0)
    })
}

fn differentiate(
    c: &ScannerCalibration,
    normal: [f64; 3],
    obs: &PoseLaserObservation,
    h: f64,
    eval: impl Fn(&PoseLaserObservation) -> Option<[f64; 3]>,
) -> Option<[[f64; 2]; 2]> {
    if !h.is_finite() || h <= 0. {
        return None;
    }
    let at = |ir1_cal_uv, ir2_cal_uv| {
        eval(&PoseLaserObservation {
            ir1_cal_uv,
            ir2_cal_uv,
            ..*obs
        })
    };
    let uv = [obs.ir1_cal_uv, obs.ir2_cal_uv];
    at(uv[0], uv[1])?;
    let mut jac = [[0.; 2]; 2];
    for (i, row) in jac.iter_mut().enumerate() {
        let mut shifted = uv;
        shifted[i][0] += h;
        let plus = at(shifted[0], shifted[1])?;
        shifted[i][0] = uv[i][0] - h;
        let minus = at(shifted[0], shifted[1])?;
        let sign = if c.frame_mapping.flip_x { -1. } else { 1. };
        let d: [f64; 3] = std::array::from_fn(|k| sign * (plus[k] - minus[k]) / (2. * h));
        *row = [d[2], d.iter().zip(normal).map(|(x, n)| x * n).sum()];
    }
    if c.frame_mapping.swap_cameras {
        jac.swap(0, 1);
    }
    jac.iter().flatten().all(|x| x.is_finite()).then_some(jac)
}

pub(super) fn stereo_midpoint(
    c: &ScannerCalibration,
    obs: &PoseLaserObservation,
    bias: f64,
) -> Option<([f64; 3], f64)> {
    let [x, y] = obs.ir1_cal_uv;
    let [u, v] = obs.ir2_cal_uv;
    if ![x, y, u - bias, v].iter().all(|p| p.is_finite()) {
        return None;
    }
    let a = undistort_pixel(x, y, &c.ir1_intrinsics, &c.ir1_distortion);
    let b = undistort_pixel(u - bias, v, &c.ir2_intrinsics, &c.ir2_distortion);
    let (mid, gap) = triangulate_stereo_rays(a, b, &c.ir1_to_ir2)?;
    (gap.is_finite() && mid.iter().all(|x| x.is_finite())).then_some((mid, gap))
}

impl LengthFold {
    /// Fixed matching, raw camera order, [Z, normal] mm/px. Re-evaluates
    /// disparity correction on both sides; step is not a noise estimate.
    pub fn depth_column_response(
        &self,
        obs: &PoseLaserObservation,
        step_px: f64,
    ) -> Option<[[f64; 2]; 2]> {
        depth_response(
            &self.trained,
            self.board_from_ir1.rotation[2],
            obs,
            self.secondary_scale_px_mm2?,
            step_px,
        )
    }

    /// Offline inverse-square disparity correction. Returns normal error and
    /// ray gap (mm), uncorrected stereo Z (mm), applied column offset (px).
    /// No test board depth or laser plane is used to predict the correction.
    pub fn depth_stereo_control(&self, obs: &PoseLaserObservation) -> Option<[f64; 4]> {
        let [z, offset] = depth_offset(&self.trained, obs, self.secondary_scale_px_mm2?)?;
        let (mid, gap) = stereo_midpoint(&self.trained, obs, offset)?;
        let signed = self.board_from_ir1.transform_point(mid)[2];
        signed.is_finite().then_some([signed, gap, z, offset])
    }

    /// Board-normal residual and ray gap in mm, without imposing a laser sheet.
    /// Use only the offset trained on the other poses, never a test residual.
    pub fn offset_stereo_control(&self, obs: &PoseLaserObservation) -> Option<[f64; 2]> {
        let (mid, gap) = stereo_midpoint(&self.trained, obs, self.secondary_bias_px?)?;
        let signed = self.board_from_ir1.transform_point(mid)[2];
        signed.is_finite().then_some([signed, gap])
    }

    /// Reuse a single Joint LUT for this fold. Fixed observed rows, no fallback.
    /// Output indices and signs follow stereo_column_response (raw camera order).
    pub fn joint_column_probe(
        &self,
    ) -> impl Fn(&PoseLaserObservation, f64) -> Option<[[f64; 2]; 2]> + '_ {
        let c = &self.trained;
        let model = crate::triangulate::uncertainty::JointModel::new(c);
        let normal = self.board_from_ir1.rotation[2];
        move |obs, step_px| {
            let [x, y] = obs.ir1_cal_uv;
            let [u, v] = obs.ir2_cal_uv;
            if y.fract() != 0. || y < 0. {
                return None;
            }
            let plane = c.laser_planes.iter().find(|p| p.index == obs.plane_index)?;
            let (_, j) = model.response_at_step(plane, y as u32, [x, u, v], step_px)?;
            let sign = if c.frame_mapping.flip_x { -1. } else { 1. };
            let mut raw = [0, 1].map(|i| {
                let dn = j.iter().zip(normal).map(|(r, n)| r[i] * n).sum::<f64>();
                [sign * j[2][i], sign * dn]
            });
            if c.frame_mapping.swap_cameras {
                raw.swap(0, 1);
            }
            raw.iter().flatten().all(|x| x.is_finite()).then_some(raw)
        }
    }

    /// Fixed-row stereo midpoint derivatives, in raw camera order, per increasing
    /// raw column: [optical Z in calibration IR1, signed board height] in mm/px.
    /// Not a joint laser-sheet derivative or an uncertainty estimate.
    pub fn stereo_column_response(&self, obs: &PoseLaserObservation) -> Option<[[f64; 2]; 2]> {
        column_response(&self.trained, self.board_from_ir1.rotation[2], obs)
    }

    /// Offline diagnostic: return signed normal and ray gap in mm at an
    /// epipolar crossing between the original secondary peak and its neighbour.
    pub fn epipolar_control(
        &self,
        obs: &PoseLaserObservation,
        neighbour: [f64; 2],
    ) -> Option<[f64; 2]> {
        let (p, gap) = epipolar_segment(&self.trained, obs.ir1_cal_uv, obs.ir2_cal_uv, neighbour)?;
        let z = self.board_from_ir1.transform_point(p)[2];
        z.is_finite().then_some([z, gap])
    }

    /// Group other lengths by endpoint A only, B only, neither. Exclude AB itself.
    /// Returns count and RMS in mm [factory, trained]. Shared dots correlate errors.
    pub fn endpoint_rms(&self, [a, b]: [usize; 2]) -> [Option<(usize, [f64; 2])>; 3] {
        let mut sums = [[0.; 2]; 3];
        let mut counts = [0usize; 3];
        for p in &self.pairs {
            let k = match (p.dots.contains(&a), p.dots.contains(&b)) {
                (true, true) => continue,
                (true, false) => 0,
                (false, true) => 1,
                (false, false) => 2,
            };
            counts[k] += 1;
            for (s, x) in sums[k].iter_mut().zip(p.error_mm) {
                *s += x * x;
            }
        }
        [0, 1, 2].map(|i| {
            let n = counts[i];
            (n > 0).then(|| (n, sums[i].map(|v| (v / n as f64).sqrt())))
        })
    }
}

fn measure(cal: &ScannerCalibration, d: &PoseDotObservation) -> Option<[f64; 3]> {
    let [u, v] = d.ir1_cal_uv;
    let a = undistort_pixel(u, v, &cal.ir1_intrinsics, &cal.ir1_distortion);
    let [u, v] = d.ir2_cal_uv;
    let b = undistort_pixel(u, v, &cal.ir2_intrinsics, &cal.ir2_distortion);
    let (p, _) = triangulate_stereo_rays(a, b, &cal.ir1_to_ir2)?;
    (p.iter().all(|x| x.is_finite()) && (70.0..=850.).contains(&p[2])).then_some(p)
}
/// Offline only: hold out every capture of the same guided position together.
/// One result per input capture in original order. Group IDs need not be dense.
/// The caller must associate retakes with their original position, not file order.
pub fn validate_cbr1_grouped_lengths(
    factory: &ScannerCalibration,
    board: &CalibrationBoard,
    poses: &[CalibrationPoseCapture],
    cfg: &CalibrationSolveConfig,
    groups: &[usize],
) -> Result<Vec<LengthFold>, String> {
    if groups.len() != poses.len()
        || groups.iter().collect::<std::collections::BTreeSet<_>>().len() < 4
    {
        return Err("Need one group ID per pose and at least four distinct groups".into());
    }
    validate_split(
        factory,
        board,
        poses,
        cfg,
        SheetFit::Primary,
        OffsetWeight::Uniform,
        Some(groups),
    )
}

/// One fit per held-out pose. Never activate or save a fold as calibration.
/// Pair errors share dots and are not independent uncertainty estimates.
pub fn validate_cbr1_lengths(
    factory: &ScannerCalibration,
    board: &CalibrationBoard,
    poses: &[CalibrationPoseCapture],
    cfg: &CalibrationSolveConfig,
) -> Result<Vec<LengthFold>, String> {
    validate(factory, board, poses, cfg, SheetFit::Primary, OffsetWeight::Uniform)
}

/// Offline weak curvature prior; does not expose a profile for activation.
pub fn validate_cbr1_curvature_lengths(
    factory: &ScannerCalibration,
    board: &CalibrationBoard,
    poses: &[CalibrationPoseCapture],
    cfg: &CalibrationSolveConfig,
) -> Result<Vec<LengthFold>, String> {
    validate(factory, board, poses, cfg, SheetFit::Curvature, OffsetWeight::Uniform)
}

/// Experimental offline fit only. No calibration is returned for activation.
pub fn validate_cbr1_dual_lengths(
    factory: &ScannerCalibration,
    board: &CalibrationBoard,
    poses: &[CalibrationPoseCapture],
    cfg: &CalibrationSolveConfig,
) -> Result<Vec<LengthFold>, String> {
    validate(factory, board, poses, cfg, SheetFit::Dual, OffsetWeight::Uniform)
}

/// The two image rows may observe different points on the same sheet.
/// Intersect the actual second ray with the board, not the primary ray.
pub(super) fn second_glass(
    obs: &PoseLaserObservation,
    bp: &RigidTransform,
    cal: &ScannerCalibration,
    dots: &[[f64; 2]],
) -> Option<[f64; 3]> {
    let [u, v] = obs.ir2_cal_uv;
    let ray = undistort_pixel(u, v, &cal.ir2_intrinsics, &cal.ir2_distortion);
    let inv = cal.ir1_to_ir2.inverse();
    let origin = inv.translation;
    let dir = inv.rotation.map(|r| r[0] * ray[0] + r[1] * ray[1] + r[2]);
    let board = bp.inverse();
    let normal = board.rotation[2];
    let denom = normal[0] * dir[0] + normal[1] * dir[1] + normal[2] * dir[2];
    if denom.abs() < 1e-6 {
        return None;
    }
    let t = -board.transform_point(origin)[2] / denom;
    let q = std::array::from_fn(|i| origin[i] + t * dir[i]);
    if t <= 0. || !(70.0..=850.0).contains(&q[2]) {
        return None;
    }
    let [x, y, _] = board.transform_point(q);
    if !(-8.0..=188.0).contains(&x)
        || !(-8.0..=158.0).contains(&y)
        || dots
            .iter()
            .any(|d| (x - d[0]).powi(2) + (y - d[1]).powi(2) < 7.5 * 7.5)
    {
        return None;
    }
    Some(q)
}

#[test]
fn secondary_claims_share_one_vote_only_among_used_observations() {
    let a = [10., 4.];
    let b = [10.1, 4.];
    let c = [10., 5.];
    let weights = secondary_votes(&[a, b, a, c, a], &[0, 1, 2, 3]);
    assert_eq!(weights, vec![0.5, 1., 0.5, 1., 0.]);
    assert_eq!(secondary_votes(&[a, a], &[1]), vec![0., 1.]);
}

#[test]
fn overlap_keeps_isolated_and_distinct_planes_independent() {
    let obs = |plane_index, y| PoseLaserObservation {
        plane_index,
        ir1_cal_uv: [42., y],
        ir2_cal_uv: [67., y],
    };
    let rows = [obs(0, 0.), obs(0, 1.), obs(0, 6.), obs(1, 0.)];
    let weights = overlap_weights(&rows).unwrap();
    assert_eq!(weights, [5. / 9., 5. / 9., 1., 1.]);
    assert_eq!(overlap_weights(&[rows[0]; 2]).unwrap(), [0.5; 2]);
    assert!(overlap_weights(&[obs(0, 0.5)]).is_none());
}

fn secondary_votes(uv: &[[f64; 2]], used: &[usize]) -> Vec<f64> {
    let mut counts = std::collections::BTreeMap::new();
    let key = |i: usize| uv[i].map(f64::to_bits);
    for &i in used {
        *counts.entry(key(i)).or_insert(0usize) += 1;
    }
    let mut votes = vec![0.; uv.len()];
    for &i in used {
        votes[i] = 1. / counts[&key(i)] as f64;
    }
    votes
}

#[derive(Clone, Copy)]
enum OffsetWeight {
    Uniform,
    PrimaryOverlap,
    SecondaryClaims,
}

/// Offline only: one vote per exactly repeated secondary center in each training pose.
pub fn validate_cbr1_claim_lengths(
    factory: &ScannerCalibration,
    board: &CalibrationBoard,
    poses: &[CalibrationPoseCapture],
    cfg: &CalibrationSolveConfig,
) -> Result<Vec<LengthFold>, String> {
    validate(
        factory,
        board,
        poses,
        cfg,
        SheetFit::Primary,
        OffsetWeight::SecondaryClaims,
    )
}

/// Offline only: adjust training offsets for five-row primary support.
pub fn validate_cbr1_overlap_lengths(
    factory: &ScannerCalibration,
    board: &CalibrationBoard,
    poses: &[CalibrationPoseCapture],
    cfg: &CalibrationSolveConfig,
) -> Result<Vec<LengthFold>, String> {
    validate(
        factory,
        board,
        poses,
        cfg,
        SheetFit::Primary,
        OffsetWeight::PrimaryOverlap,
    )
}
// Nominal support overlap, not an estimate of absolute measurement variance.
fn overlap_weights(rows: &[PoseLaserObservation]) -> Option<Vec<f64>> {
    let mut counts = std::collections::BTreeMap::new();
    for r in rows {
        let y = r.ir1_cal_uv[1];
        if y.fract() != 0. || !(0.0..=65535.).contains(&y) {
            return None;
        }
        *counts.entry((r.plane_index, y as i32)).or_insert(0usize) += 1;
    }
    Some(
        rows.iter()
            .map(|r| {
                let support: usize = (-4i32..=4)
                    .map(|d| {
                        let key = (r.plane_index, r.ir1_cal_uv[1] as i32 + d);
                        (5 - d.unsigned_abs() as usize) * counts.get(&key).copied().unwrap_or(0)
                    })
                    .sum();
                5. / support as f64
            })
            .collect(),
    )
}

// Never estimate a correction from the target pose. Require support in every
// training pose so a missing view cannot silently change the weighting.
fn training_offset(
    cal: &ScannerCalibration,
    board: &CalibrationBoard,
    train: &[CalibrationPoseCapture],
    weight: OffsetWeight,
) -> Option<[f64; 2]> {
    let mut total = [0.; 2];
    for pose in train {
        let mut sum = [0.; 2];
        let mut count = 0.;
        let mut terms = Vec::with_capacity(pose.laser_obs.len());
        evaluate_with_depth(
            cal,
            board,
            std::slice::from_ref(pose),
            |i, _, _, _, _, glass| {
                if let Some((u, _)) = project_point(
                    cal.ir1_to_ir2.transform_point(glass),
                    &cal.ir2_intrinsics,
                    &cal.ir2_distortion,
                ) {
                    let dx = pose.laser_obs[i].ir2_cal_uv[0] - u;
                    terms.push((i, dx, glass[2].powi(2)));
                }
            },
        );
        let weights = match weight {
            OffsetWeight::Uniform => None,
            OffsetWeight::PrimaryOverlap => Some(overlap_weights(&pose.laser_obs)?),
            OffsetWeight::SecondaryClaims => {
                let uv: Vec<_> = pose.laser_obs.iter().map(|o| o.ir2_cal_uv).collect();
                let used: Vec<_> = terms.iter().map(|t| t.0).collect();
                Some(secondary_votes(&uv, &used))
            }
        };
        for (i, dx, z2) in terms {
            let w = weights.as_ref().map_or(1., |v| v[i]);
            sum[0] += w * dx;
            sum[1] += w * dx * z2;
            count += w;
        }
        if count == 0. {
            return None;
        }
        for (t, s) in total.iter_mut().zip(sum) {
            *t += s / count;
        }
    }
    let mean = total.map(|t| t / train.len() as f64);
    mean.iter().all(|v| v.is_finite()).then_some(mean)
}

fn validate(
    factory: &ScannerCalibration,
    board: &CalibrationBoard,
    poses: &[CalibrationPoseCapture],
    cfg: &CalibrationSolveConfig,
    mode: SheetFit,
    weight: OffsetWeight,
) -> Result<Vec<LengthFold>, String> {
    validate_split(factory, board, poses, cfg, mode, weight, None)
}

fn validate_split(
    factory: &ScannerCalibration,
    board: &CalibrationBoard,
    poses: &[CalibrationPoseCapture],
    cfg: &CalibrationSolveConfig,
    mode: SheetFit,
    weight: OffsetWeight,
    groups: Option<&[usize]>,
) -> Result<Vec<LengthFold>, String> {
    if poses.len() < 4 {
        return Err("Need three training poses and a test pose".into());
    }
    for (i, p) in poses.iter().enumerate() {
        let mut ids = std::collections::BTreeSet::new();
        if p.dots.len() < 3
            || p.dots.iter().any(|d| {
                !ids.insert(d.dot_index)
                    || board.points_mm.get(d.dot_index) != Some(&d.board_mm)
                    || !d
                        .board_mm
                        .iter()
                        .chain(&d.ir1_cal_uv)
                        .chain(&d.ir2_cal_uv)
                        .all(|x| x.is_finite())
            })
        {
            return Err(format!("Pose {i}: invalid board observations"));
        }
    }
    let mut folds = Vec::new();
    for (index, test) in poses.iter().enumerate() {
        let train: Vec<_> = poses
            .iter()
            .enumerate()
            .filter(|(i, _)| groups.map_or(*i != index, |ids| ids[*i] != ids[index]))
            .map(|(_, p)| p.clone())
            .collect();
        let mut audit = TrainingAudit::default();
        let (trained, laser_planes_updated) =
            solve_rays(factory, board, &train, cfg, mode, &mut audit)
                .map_err(|e| format!("Fold {index}: {e}"))?;
        let models = [factory, &trained];
        let mut pairs = Vec::new();
        let mut xyz = Vec::<[[f64; 3]; 2]>::new();
        let mut sum = [0.; 2];
        for (i, d) in test.dots.iter().enumerate() {
            let [Some(a), Some(b)] = models.map(|c| measure(c, d)) else {
                return Err(format!("Pose {index}: invalid dot {}", d.dot_index));
            };
            let q = [a, b];
            for (prev, other) in xyz.iter().zip(&test.dots[..i]) {
                let nominal_mm =
                    (d.board_mm[0] - other.board_mm[0]).hypot(d.board_mm[1] - other.board_mm[1]);
                let error_mm = [0, 1].map(|j| {
                    (0..3)
                        .map(|k| (q[j][k] - prev[j][k]).powi(2))
                        .sum::<f64>()
                        .sqrt()
                        - nominal_mm
                });
                if nominal_mm <= 0. || !error_mm.iter().all(|x| x.is_finite()) {
                    return Err(format!("Pose {index}: invalid length"));
                }
                for j in 0..2 {
                    sum[j] += error_mm[j].powi(2);
                }
                pairs.push(PairError {
                    dots: [other.dot_index, d.dot_index],
                    nominal_mm,
                    error_mm,
                });
            }
            xyz.push(q);
        }
        let board_xy: Vec<_> = test.dots.iter().map(|d| d.board_mm).collect();
        let measured: Vec<_> = xyz.iter().map(|q| q[1]).collect();
        let (pose, _) = align_planar_board_to_3d(&board_xy, &measured)
            .ok_or_else(|| format!("Pose {index}: cannot align stereo control board"))?;
        let board_from_ir1 = pose.inverse();
        let board_xy_mm = test
            .laser_obs
            .iter()
            .map(|obs| {
                let point = primary_glass_hit(obs, &pose, &trained).ok()?;
                let [x, y, _] = board_from_ir1.transform_point(point);
                (x.is_finite() && y.is_finite()).then_some([x, y])
            })
            .collect();
        let dots: Vec<_> = measured
            .iter()
            .map(|&p| board_from_ir1.transform_point(p))
            .collect();
        let dot_check_mm = dots
            .iter()
            .enumerate()
            .map(|(i, &[x, y, z])| {
                let mut other = dots.clone();
                other.remove(i);
                Some([z, local_height(&other, [x, y])?])
            })
            .collect();
        let mut dot_height_mm = vec![None; test.laser_obs.len()];
        let stereo_control = test
            .laser_obs
            .iter()
            .enumerate()
            .map(|(i, obs)| {
                let (mid, gap) = stereo_midpoint(&trained, obs, 0.)?;
                let [x, y, signed] = board_from_ir1.transform_point(mid);
                if signed.is_finite() && gap.is_finite() {
                    dot_height_mm[i] = local_height(&dots, [x, y]);
                }
                (signed.is_finite() && gap.is_finite()).then_some([signed, gap])
            })
            .collect();
        let mut depth_errors = vec![[None; 2]; test.laser_obs.len()];
        let mut secondary_mm = vec![None; test.laser_obs.len()];
        let mut primary_mm = vec![None; test.laser_obs.len()];
        let mut joint_mm = vec![None; test.laser_obs.len()];
        let offsets = training_offset(&trained, board, &train, weight);
        let secondary_bias_px = offsets.map(|v| v[0]);
        let mut offset_joint_mm = vec![None; test.laser_obs.len()];
        let mut view = vec![None; test.laser_obs.len()];
        let metrics = [0, 1].map(|j| {
            evaluate_with_depth(
                models[j],
                board,
                std::slice::from_ref(test),
                |i, dz, bp, plane, point_mm, glass| {
                    if j == 1 {
                        let [u, v] = test.laser_obs[i].ir2_cal_uv;
                        let sheet = project_point(
                            trained.ir1_to_ir2.transform_point(point_mm),
                            &trained.ir2_intrinsics,
                            &trained.ir2_distortion,
                        );
                        view[i] = project_point(
                            trained.ir1_to_ir2.transform_point(glass),
                            &trained.ir2_intrinsics,
                            &trained.ir2_distortion,
                        )
                        .map(|(px, py)| LaserView {
                            z_mm: glass[2],
                            tilt_deg: bp.rotation[2][2].abs().min(1.).acos().to_degrees(),
                            secondary_delta_px: [u - px, v - py],
                            sheet_minus_board_px: sheet
                                .map(|(x, y)| [x - px, y - py])
                                .filter(|d| d.iter().all(|x| x.is_finite())),
                        })
                        .filter(|v| v.secondary_delta_px.iter().all(|x| x.is_finite()));
                        let board_from_ir1 = bp.inverse();
                        let normal = |q| board_from_ir1.transform_point(q)[2];
                        primary_mm[i] = Some(normal(point_mm)).filter(|x| x.is_finite());
                        let [x, y] = test.laser_obs[i].ir1_cal_uv;
                        if y.fract() == 0.
                            && (0.0..trained.ir1_intrinsics.height as f64).contains(&y)
                            && let Some((px, _)) = sheet
                        {
                            let original = crate::triangulate::TriangulatedLaserPoint {
                                point_mm,
                                row: y as u32,
                                plane_index: plane.index,
                                match_error_px: (px - u).abs() as f32,
                            };
                            offset_joint_mm[i] = secondary_bias_px.and_then(|bias| {
                                crate::triangulate::refine_joint(
                                    original,
                                    plane,
                                    &trained,
                                    x,
                                    u - bias,
                                    v,
                                )
                                .map(|(fit, _)| normal(fit.point_mm))
                                .filter(|x| x.is_finite())
                            });
                            joint_mm[i] = crate::triangulate::refine_joint(
                                original, plane, &trained, x, u, v,
                            )
                            .map(|(fit, _)| normal(fit.point_mm))
                            .filter(|x| x.is_finite());
                        }
                        secondary_mm[i] = crate::triangulate::secondary_hit(plane, &trained, u, v)
                            .filter(|q| {
                                (70.0..=850.0).contains(&q[2])
                                    && trained.ir1_to_ir2.transform_point(*q)[2] > 0.
                            })
                            .map(|q| bp.inverse().transform_point(q)[2])
                            .filter(|x| x.is_finite());
                    }
                    depth_errors[i][j] = Some(dz);
                },
            )
        });
        if depth_errors
            .iter()
            .flatten()
            .flatten()
            .any(|v| !v.is_finite())
        {
            return Err(format!("Pose {index}: nonfinite laser depth error"));
        }
        let mut centers = board.points_mm.to_vec();
        centers.extend_from_slice(&CBR1_LARGE_FIDUCIALS_MM);
        let primary_miss = test
            .laser_obs
            .iter()
            .zip(&primary_mm)
            .map(|(obs, primary)| {
                if primary.is_some() {
                    return None;
                }
                Some(
                    project_laser_obs_to_board_plane(obs, &pose, &trained, &centers)
                        .err()
                        .unwrap_or(BoardMiss::OtherPrimary),
                )
            })
            .collect();
        let laser_counts = metrics.each_ref().map(|m| m.laser_sample_count);
        let laser_depth_mm = metrics.map(|m| {
            (m.laser_sample_count > 0 && m.laser_depth_rms_mm.is_finite())
                .then_some(m.laser_depth_rms_mm)
        });
        let rms_mm = sum.map(|s| (s / pairs.len() as f64).sqrt());
        folds.push(LengthFold {
            index,
            pairs,
            rms_mm,
            laser_planes_updated,
            training_rays: audit.counts,
            fitted_z_mm: audit.fitted_z_mm,
            laser_counts,
            depth_errors,
            secondary_mm,
            primary_mm,
            primary_miss,
            board_xy_mm,
            joint_mm,
            secondary_bias_px,
            secondary_scale_px_mm2: offsets.map(|v| v[1]),
            offset_joint_mm,
            view,
            stereo_control,
            dot_height_mm,
            dot_check_mm,
            trained,
            board_from_ir1,
            laser_depth_mm,
        });
    }
    Ok(folds)
}
