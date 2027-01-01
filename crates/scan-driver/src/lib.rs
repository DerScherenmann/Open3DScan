//! Multi-scanner USB / UVC / V4L2 / HID driver layer and scanner registry.

pub mod drivers;
pub mod profiles;
pub mod raptor_fan;
pub mod registry;
pub mod traits;
pub mod transport;
pub mod webcam;

pub use drivers::creality_raptor::{RAPTOR_PID, RAPTOR_VID};
pub use registry::ScannerRegistry;
pub use traits::{
    CameraNode, CameraRole, CaptureRecord, DiscoveredScanner, EmitterState, RecordBatchSink, RecordSink,
    ScannerComputeOverrides, ScannerDriver, ScannerSession, SessionConfig, SessionHealth,
    SessionPacket, monotonic_us,
};
pub use transport::{hid, orbbec_xu, rle, sync, texture, usb, v4l2, xu};
