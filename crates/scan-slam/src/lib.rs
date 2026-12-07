//! Real-time marker & ICP tracking, IMU orientation fusion, sparse voxel-hash TSDF fusion,
//! point-cloud editing (floor cut, outlier/island removal), and CAD metrology tools.

pub mod distance;
pub mod editing;
pub mod math;
pub mod metrology;
pub mod multiscan;
pub mod tracker;
pub mod tsdf;

pub use distance::{
    DistanceTelemetry, DistanceZone, evaluate_distance_z, evaluate_distance_z_range,
};

pub use math::Pose3;
pub use tracker::{
    FrameTrackingObs, GlobalMarkerMap, IcpConfig, IcpResult, ImuIntegrator, MarkerMapMatch,
    TrackingEvent, TrackingLossReason, TrackingMonitor, TrackingMonitorConfig, TrackingState,
    rotation_align_to_plus_y,
};
pub use tsdf::{MarkerHole, TsdfMesh, TsdfVolume};

pub mod live;
