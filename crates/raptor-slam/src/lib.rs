//! Real-time marker & ICP tracking, IMU orientation fusion, sparse voxel-hash TSDF fusion,
//! point-cloud editing (floor cut, outlier/island removal), and CAD metrology tools.

pub mod distance;
pub mod editing;
pub mod math;
pub mod metrology;
pub mod multiscan;
pub mod tracker;
pub mod tsdf;

pub use distance::{DistanceTelemetry, DistanceZone, evaluate_distance_z};

pub use math::Pose3;
pub use tracker::{
    FrameTrackingObs, IcpConfig, IcpResult, ImuIntegrator, TrackingEvent, TrackingLossReason,
    TrackingMonitor, TrackingMonitorConfig, TrackingState,
};
pub use tsdf::{TsdfMesh, TsdfVolume};
