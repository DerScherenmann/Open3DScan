//! Factory calibration data structures, Brown-Conrady undistortion, stereo geometry,
//! 6-DoF extrinsic refinement, and 7-line blue laser ray-plane triangulation for the
//! Creality CR-Scan Raptor.

pub mod board;
pub mod cal_store;
pub mod calibrate_solve;
pub mod capture;
pub mod cbr1;
pub mod extrinsics;
pub mod geometry;
pub mod model;
pub mod orbbec_flash;
pub mod raptor_temperature;
pub mod texture;
pub mod triangulate;

pub use board::CalibrationBoard;
pub use extrinsics::{ExtrinsicObservation, ExtrinsicRefinement, refine_extrinsics_fixed_intrinsics};
pub use model::{
    BrownDistortion, CameraIntrinsics, ImuCalibration, LaserPlane, RigidTransform,
    ScannerCalibration, StereoFrameMapping, StripeOrientation,
};
