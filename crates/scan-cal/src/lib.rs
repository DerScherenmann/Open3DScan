//! Factory calibration data structures, Brown-Conrady undistortion, stereo geometry,
//! and 7-line blue laser ray-plane triangulation for the Creality CR-Scan Raptor.

pub mod board;
pub mod geometry;
pub mod model;
pub mod orbbec_flash;
pub mod texture;
pub mod triangulate;

pub use board::CalibrationBoard;
pub use model::{
    BrownDistortion, CameraIntrinsics, ImuCalibration, LaserPlane, RigidTransform,
    ScannerCalibration, StereoFrameMapping, StripeOrientation,
};
