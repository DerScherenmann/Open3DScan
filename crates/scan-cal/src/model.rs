//! Core calibration data structures matching Orbbec/Raptor camera, stereo, laser, and IMU models.

/// Pinhole camera intrinsic matrix (`K`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CameraIntrinsics {
    pub width: u32,
    pub height: u32,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
}

/// 8-parameter Brown-Conrady / OpenCV rational lens distortion model.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct BrownDistortion {
    pub k1: f64,
    pub k2: f64,
    pub p1: f64,
    pub p2: f64,
    pub k3: f64,
    pub k4: f64,
    pub k5: f64,
    pub k6: f64,
}

/// 3D rigid body transform `p_dst = R * p_src + t` (row-major 3x3 rotation + translation in mm).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RigidTransform {
    pub rotation: [[f64; 3]; 3],
    pub translation: [f64; 3],
}

impl Default for RigidTransform {
    fn default() -> Self {
        Self {
            rotation: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            translation: [0.0, 0.0, 0.0],
        }
    }
}

/// Laser sheet surface `a*x + b*y + c*z + d + cy2*y^2 = 0` in the reference (IR1) camera frame (mm).
///
/// Laser stripe orientation of a scanner mode — device laser geometry, shared by the stripe
/// extraction config (`scan_compute::StripeConfig`) and the marker mask cleanup in `board`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StripeOrientation {
    /// Standard vertical laser stripes scanned along horizontal rows (e.g. Raptor 7-line).
    Vertical,
    /// Horizontal laser stripes scanned along vertical columns.
    Horizontal,
    /// Cross-line laser grid (e.g. Raptor Pro / Raptor X): runs both passes.
    CrossGrid,
}

/// For flat planes, `cy2 == 0.0`. Factory Raptor blue-laser calibration records store
/// `x = c0*y^2 + py*y + pz*z + pd`, which normalizes to `(a, b, c, d, cy2) = (1, -py, -pz, -pd, -c0) / norm`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LaserPlane {
    pub index: u8,
    pub a: f64,
    pub b: f64,
    pub c: f64,
    pub d: f64,
    pub cy2: f64,
}

impl LaserPlane {
    pub fn new(index: u8, a: f64, b: f64, c: f64, d: f64) -> Self {
        Self::with_curvature(index, a, b, c, d, 0.0)
    }

    pub fn with_curvature(index: u8, a: f64, b: f64, c: f64, d: f64, cy2: f64) -> Self {
        let norm = (a * a + b * b + c * c).sqrt();
        if norm > 1e-12 {
            Self {
                index,
                a: a / norm,
                b: b / norm,
                c: c / norm,
                d: d / norm,
                cy2: cy2 / norm,
            }
        } else {
            Self {
                index,
                a,
                b,
                c,
                d,
                cy2,
            }
        }
    }
}

/// Mapping between captured V4L2 camera streams `(cam1, cam2)` and calibration `(IR1, IR2)`.
///
/// In rectified NIR mode, streams match calibration directly (`false, false`).
/// In raw unrectified blue-laser mode, V4L2 streams are swapped and horizontally mirrored
/// relative to the `flash_0x200000` reference frame (`IR1 = flipX(cam2)`, `IR2 = flipX(cam1)`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct StereoFrameMapping {
    pub swap_cameras: bool,
    pub flip_x: bool,
}

/// Factory IMU calibration (Orbbec/Raptor prop 4036 `OBIMUCalibrateParams`).
///
/// Biases are stored in factory units: accelerometer in g (9.80665 m/s²), gyroscope in deg/s.
/// `imu_to_ir1` maps the IMU body frame to the IR1 (depth camera) frame.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ImuCalibration {
    /// Per-axis accelerometer bias (g).
    pub accel_bias: [f64; 3],
    /// Per-axis gyroscope bias (deg/s).
    pub gyro_bias: [f64; 3],
    /// IMU -> IR1 (depth camera) rigid transform.
    pub imu_to_ir1: RigidTransform,
    /// Time offset between camera and IMU timestamps (s), as stored in the factory blob.
    pub timeshift_cam_to_imu: f64,
}

impl ImuCalibration {
    const G: f64 = 9.80665;
    const DEG2RAD: f64 = std::f64::consts::PI / 180.0;

    /// Apply factory accelerometer bias correction to a reading in m/s².
    /// A default (zero-bias) calibration is a no-op.
    pub fn correct_accel(&self, a_mps2: [f32; 3]) -> [f32; 3] {
        [
            (a_mps2[0] as f64 - Self::G * self.accel_bias[0]) as f32,
            (a_mps2[1] as f64 - Self::G * self.accel_bias[1]) as f32,
            (a_mps2[2] as f64 - Self::G * self.accel_bias[2]) as f32,
        ]
    }

    /// Apply factory gyroscope bias correction to a reading in rad/s.
    /// A default (zero-bias) calibration is a no-op.
    pub fn correct_gyro(&self, g_rads: [f32; 3]) -> [f32; 3] {
        [
            (g_rads[0] as f64 - Self::DEG2RAD * self.gyro_bias[0]) as f32,
            (g_rads[1] as f64 - Self::DEG2RAD * self.gyro_bias[1]) as f32,
            (g_rads[2] as f64 - Self::DEG2RAD * self.gyro_bias[2]) as f32,
        ]
    }
}

/// Complete CR-Scan Raptor factory calibration set.
#[derive(Debug, Clone, PartialEq)]
pub struct ScannerCalibration {
    pub ir1_intrinsics: CameraIntrinsics,
    pub ir1_distortion: BrownDistortion,
    pub ir2_intrinsics: CameraIntrinsics,
    pub ir2_distortion: BrownDistortion,
    pub rgb_intrinsics: CameraIntrinsics,
    pub rgb_distortion: BrownDistortion,
    pub ir1_to_ir2: RigidTransform,
    pub ir1_to_rgb: RigidTransform,
    /// Up to 7 parallel blue laser planes in the IR1 coordinate frame.
    pub laser_planes: Vec<LaserPlane>,
    pub imu: ImuCalibration,
    pub frame_mapping: StereoFrameMapping,
}

impl ScannerCalibration {
    /// Perpendicular distance (mm) from the stereo optical baseline midpoint along the scanner's
    /// forward normal for a 3D point expressed in the IR1 camera frame.
    ///
    /// For rectified stereo (`R = I`, `t = [-B, 0, 0]`), this equals `pt_ir1[2]`.
    /// For toed-in stereo rigs (such as Raptor's 20° converging blue-laser cameras), this removes
    /// the camera yaw tilt and baseline midpoint Z offset without altering 3D optical coordinates.
    pub fn scanner_forward_distance_mm(&self, pt_ir1: [f64; 3]) -> f64 {
        let o2 = self.ir1_to_ir2.inverse().translation;
        let bx_len = o2[0].hypot(o2[2]);
        if !bx_len.is_finite() || bx_len < 1e-6 {
            return pt_ir1[2];
        }
        let bx_x = o2[0] / bx_len;
        let bx_z = o2[2] / bx_len;
        // Forward unit vector in the XZ plane perpendicular to the baseline, oriented along +Z.
        let sign = if bx_x < 0.0 { -1.0 } else { 1.0 };
        let bz_x = -bx_z * sign;
        let bz_z = bx_x * sign;
        let mid_x = 0.5 * o2[0];
        let mid_z = 0.5 * o2[2];
        (pt_ir1[0] - mid_x) * bz_x + (pt_ir1[2] - mid_z) * bz_z
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base_cal(ir1_to_ir2: RigidTransform) -> ScannerCalibration {
        let k = CameraIntrinsics {
            width: 1920,
            height: 1200,
            fx: 2100.0,
            fy: 2100.0,
            cx: 960.0,
            cy: 600.0,
        };
        ScannerCalibration {
            ir1_intrinsics: k,
            ir1_distortion: BrownDistortion::default(),
            ir2_intrinsics: k,
            ir2_distortion: BrownDistortion::default(),
            rgb_intrinsics: k,
            rgb_distortion: BrownDistortion::default(),
            ir1_to_ir2,
            ir1_to_rgb: RigidTransform::default(),
            laser_planes: Vec::new(),
            imu: ImuCalibration::default(),
            frame_mapping: StereoFrameMapping::default(),
        }
    }

    #[test]
    fn raptor_temperature_uses_separate_references_without_mutating_source() {
        let cal = base_cal(RigidTransform {
            translation: [-131.26, 0.1, 0.2],
            ..Default::default()
        });
        let block = |left: f32, right: f32| {
            let mut flash = vec![0u8; 8192];
            flash[..4].copy_from_slice(b"\x08sDF");
            flash[8..12].copy_from_slice(&2952u32.to_le_bytes());
            flash[12..16].copy_from_slice(&0xb0000u32.to_le_bytes());
            flash[48..52].copy_from_slice(b"\x05aDF");
            flash[52..56].copy_from_slice(&3u32.to_le_bytes());
            flash[56..60].copy_from_slice(&964u32.to_le_bytes());
            for offset in [1000, 1964, 2928] {
                flash[offset..offset + 4].copy_from_slice(&left.to_le_bytes());
                flash[offset + 4..offset + 8].copy_from_slice(&right.to_le_bytes());
            }
            flash
        };
        let user = block(24., 25.);
        let backup = block(27., 28.);
        let mut sample = [0u8; 44];
        sample[2..6].copy_from_slice(&37f32.to_le_bytes());
        sample[6..10].copy_from_slice(&33f32.to_le_bytes());
        let apply = |u: &[u8], s: &[u8]| crate::raptor_temperature::snapshot(&cal, u, &backup, s);
        let corrected = apply(&user, &sample).unwrap();
        let mut expected = cal.clone();
        expected.ir1_intrinsics.fx = 2099.7;
        expected.ir1_intrinsics.fy = 2099.7;
        expected.ir2_intrinsics.fx = 2099.85;
        expected.ir2_intrinsics.fy = 2099.85;
        expected.ir1_to_ir2.translation[0] -= 0.021;
        assert_eq!(corrected, expected);
        assert_eq!(apply(&user, &sample).unwrap(), corrected);
        use crate::raptor_temperature::{History, changed};
        let mut history = History::default();
        history.start(&sample, corrected.clone()).unwrap();
        let mut warm = sample;
        warm[2..6].copy_from_slice(&37.2f32.to_le_bytes());
        assert!(!changed(&sample, &warm).unwrap());
        warm[2..6].copy_from_slice(&38f32.to_le_bytes());
        assert!(changed(&sample, &warm).unwrap());
        let next = apply(&user, &warm).unwrap();
        let event = |s: &[u8], c| [s, &crate::capture::encode_active_calibration(c)].concat();
        assert!(history.push(100, &event(&warm, &corrected)).is_err());
        history.push(100, &event(&warm, &next)).unwrap();
        assert!(history.push(100, &event(&sample, &corrected)).is_err());
        history.push(200, &event(&sample, &corrected)).unwrap();
        assert_eq!(history.at(99), None);
        assert_eq!(history.at(100), Some(&next));
        assert_eq!(history.at(200), Some(&corrected));
        for fx in [f64::INFINITY, 0.1] {
            let mut invalid = cal.clone();
            invalid.ir1_intrinsics.fx = fx;
            assert!(
                crate::raptor_temperature::snapshot(&invalid, &user, &backup, &sample).is_err()
            );
        }
        assert!(apply(&user[..1008], &sample).is_err());
        assert!(apply(&user, &sample[..40]).is_err());
        assert!(apply(&block(f32::NAN, 25.), &sample).is_err());
        sample[2..6].copy_from_slice(&0f32.to_le_bytes());
        assert!(apply(&user, &sample).is_err());
    }

    #[test]
    fn scanner_forward_distance_matches_z_for_rectified_stereo() {
        let cal = base_cal(RigidTransform {
            translation: [-131.26, 0.0, 0.0],
            ..Default::default()
        });
        assert!((cal.scanner_forward_distance_mm([42.0, -15.0, 300.0]) - 300.0).abs() < 1e-9);
    }

    #[test]
    fn scanner_forward_distance_removes_toe_in_bias_for_converging_cameras() {
        // 20 deg total convergence (10 deg toe-in per camera), 131.27 mm baseline
        let th = 20.0_f64.to_radians();
        let (s, c) = th.sin_cos();
        // o2 in IR1 = [B * cos(10°), 0, B * sin(10°)] -> t = -R * o2
        let half = 10.0_f64.to_radians();
        let o2 = [131.27 * half.cos(), 0.0, 131.27 * half.sin()];
        let r = [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]];
        let t = [
            -(r[0][0] * o2[0] + r[0][2] * o2[2]),
            0.0,
            -(r[2][0] * o2[0] + r[2][2] * o2[2]),
        ];
        let cal = base_cal(RigidTransform {
            rotation: r,
            translation: t,
        });
        // Points on a flat wall parallel to the scanner face at true distance 300 mm from baseline
        let mid = [0.5 * o2[0], 0.0, 0.5 * o2[2]];
        let bx = [half.cos(), 0.0, half.sin()];
        let bz = [-half.sin(), 0.0, half.cos()];
        for lateral in [-80.0_f64, 0.0, 80.0] {
            let pt = [
                mid[0] + lateral * bx[0] + 300.0 * bz[0],
                0.0,
                mid[2] + lateral * bx[2] + 300.0 * bz[2],
            ];
            let d = cal.scanner_forward_distance_mm(pt);
            assert!(
                (d - 300.0).abs() < 1e-6,
                "lateral={lateral}: expected 300.0, got {d}"
            );
        }
    }

    #[test]
    fn imu_correction_subtracts_factory_bias_in_physical_units() {
        let cal = ImuCalibration {
            accel_bias: [0.01, -0.02, 0.03], // g
            gyro_bias: [1.0, -2.0, 3.0],     // deg/s
            ..Default::default()
        };
        let a = cal.correct_accel([1.0, 2.0, 3.0]);
        let g = 9.80665_f32;
        assert!((a[0] - (1.0 - 0.01 * g)).abs() < 1e-4);
        assert!((a[1] - (2.0 + 0.02 * g)).abs() < 1e-4);
        assert!((a[2] - (3.0 - 0.03 * g)).abs() < 1e-4);
        let r = std::f32::consts::PI / 180.0;
        let w = cal.correct_gyro([0.1, 0.2, 0.3]);
        assert!((w[0] - (0.1 - 1.0 * r)).abs() < 1e-6);
        assert!((w[1] - (0.2 + 2.0 * r)).abs() < 1e-6);
        assert!((w[2] - (0.3 - 3.0 * r)).abs() < 1e-6);
    }

    #[test]
    fn default_imu_calibration_is_noop() {
        let cal = ImuCalibration::default();
        assert_eq!(cal.correct_accel([1.5, -2.5, 9.8]), [1.5, -2.5, 9.8]);
        assert_eq!(cal.correct_gyro([0.1, 0.2, -0.3]), [0.1, 0.2, -0.3]);
    }
}
