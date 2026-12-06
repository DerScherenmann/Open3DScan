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

/// Plane equation `a*x + b*y + c*z + d = 0` in the reference (IR1) camera frame (mm).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LaserPlane {
    pub index: u8,
    pub a: f64,
    pub b: f64,
    pub c: f64,
    pub d: f64,
}

impl LaserPlane {
    pub fn new(index: u8, a: f64, b: f64, c: f64, d: f64) -> Self {
        let norm = (a * a + b * b + c * c).sqrt();
        if norm > 1e-12 {
            Self {
                index,
                a: a / norm,
                b: b / norm,
                c: c / norm,
                d: d / norm,
            }
        } else {
            Self { index, a, b, c, d }
        }
    }
}

/// Factory IMU bias and scale calibration.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ImuCalibration {
    pub accel_bias: [f64; 3],
    pub gyro_bias: [f64; 3],
    pub imu_to_ir1: RigidTransform,
}

/// Complete CR-Scan Raptor factory calibration set.
#[derive(Debug, Clone, PartialEq)]
pub struct RaptorCalibration {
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
}
