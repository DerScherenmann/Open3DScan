//! Real-time marker & ICP tracking, IMU orientation fusion, sparse voxel-hash TSDF fusion,
//! point-cloud editing (floor cut, outlier/island removal), and CAD metrology tools.

pub mod blob_track;
pub mod credibility;
pub mod distance;
pub mod editing;
pub mod math;
pub mod metrology;
pub mod multiscan;
pub mod reloc;
pub mod fusion_v2;
pub mod replay_normals;
pub mod ssd;
pub mod texture_track;
pub mod tracker;
pub mod tsdf;

pub use blob_track::BlobTrackSet;
pub use distance::{
    DistanceTelemetry, DistanceZone, evaluate_distance_z, evaluate_distance_z_range,
};

pub use math::Pose3;
pub use reloc::{RelocMatch, RelocTracker, RelocTuning};
pub use texture_track::TextureKeypointTracker;
pub use tracker::{
    FrameTrackingObs, GlobalMarkerMap, IcpConfig, IcpResult, ImuIntegrator, MarkerMapMatch,
    TrackingEvent, TrackingLossReason, TrackingMonitor, TrackingMonitorConfig, TrackingState,
    rotation_align_to_plus_y,
};
pub use tsdf::{
    ExtractOptions, ExtractionMask, FusionWeighting, MarkerHole, MeshTopology, SurfaceMethod,
    TsdfIntegrationError, TsdfMesh, TsdfVolume, VertexStats, WeightingMode,
};

pub mod live;
