//! Hardware-agnostic scanner driver and live session traits.

use std::io;
use std::path::PathBuf;
use std::time::Instant;

use scan_api::{DiscoveredScannerInfo, ScanMode, TrackingMode};
use scan_cal::ScannerCalibration;

use crate::transport::hid::{ButtonEvent, ImuSample};
use crate::transport::texture::RgbKeyframe;
use crate::transport::usb::UsbDeviceInfo;

/// Semantic camera role mapped by a scanner driver from USB interface numbers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CameraRole {
    Ir1,
    Ir2,
    Rgb,
}

impl CameraRole {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Ir1 => "ir1",
            Self::Ir2 => "ir2",
            Self::Rgb => "rgb",
        }
    }

    pub fn default_xu_unit_id(self) -> u8 {
        match self {
            Self::Ir1 => 4,
            Self::Ir2 => 8,
            Self::Rgb => 12,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CameraNode {
    pub role: CameraRole,
    pub dev_path: PathBuf,
    pub interface_num: u8,
    pub xu_unit_id: u8,
    pub name: String,
}

/// A probed, driver-recognized physical 3D scanner.
#[derive(Debug, Clone)]
pub struct DiscoveredScanner {
    pub info: DiscoveredScannerInfo,
    pub usb: UsbDeviceInfo,
    pub cameras: Vec<CameraNode>,
    pub hidraw_path: Option<PathBuf>,
    pub firmware_version: String,
    pub hardware_version: String,
    pub sdk_version: String,
}

impl DiscoveredScanner {
    pub fn camera(&self, role: CameraRole) -> Option<&CameraNode> {
        self.cameras.iter().find(|c| c.role == role)
    }
}

/// Hardware-agnostic session startup configuration.
#[derive(Debug, Clone)]
pub struct SessionConfig {
    pub scan_mode: ScanMode,
    pub tracking_mode: TrackingMode,
    pub blue_marker_light: Option<bool>,
    pub exposure_us: u32,
    pub gain: u32,
    pub laser_power: u8,
    pub enable_rgb: bool,
    pub enable_imu: bool,
    /// Start illuminated aiming preview without accumulating geometry.
    pub start_armed: bool,
}

impl Default for SessionConfig {
    fn default() -> Self {
        Self {
            scan_mode: ScanMode::BlueLaser7Line,
            tracking_mode: TrackingMode::Marker,
            blue_marker_light: None,
            exposure_us: 1200,
            gain: 1000,
            laser_power: 4,
            enable_rgb: false,
            enable_imu: true,
            start_armed: true,
        }
    }
}

/// Hardware illumination state for an active scanner session.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EmitterState {
    /// Initial armed preview before first scan: laser + LEDs ON for aiming.
    ArmedPreview,
    /// Active scan: emitters ON.
    Scanning,
    /// Paused after scanning: emitters OFF.
    PausedOff,
}

/// Decoded sensor packets produced by a live [`ScannerSession`].
#[derive(Debug, Clone)]
pub enum SessionPacket {
    Ir1 {
        sequence: u32,
        timestamp_us: i64,
        width: u32,
        height: u32,
        gray8: Vec<u8>,
        /// Laser-mode image; markers and stripes may coexist.
        is_laser_frame: bool,
    },
    Ir2 {
        sequence: u32,
        timestamp_us: i64,
        width: u32,
        height: u32,
        gray8: Vec<u8>,
    },
    Rgb(RgbKeyframe),
    Imu(ImuSample),
    Button(ButtonEvent),
}

/// Original transport payload before decoding, forwarded to raw recording sinks.
#[derive(Debug, Clone)]
pub struct CaptureRecord {
    pub kind: u8,
    pub width: u16,
    pub height: u16,
    pub fourcc: u32,
    pub sequence: u32,
    pub timestamp_us: i64,
    pub payload: Vec<u8>,
}

pub type RecordSink = Box<dyn FnMut(CaptureRecord) -> io::Result<()> + Send>;
/// One archive handoff, e.g. camera original followed by its timing record.
pub type RecordBatchSink = Box<dyn FnMut(Vec<CaptureRecord>) -> io::Result<()> + Send>;

#[derive(Debug, Clone, Default)]
pub struct SessionHealth {
    pub ir1_recovery_enabled: bool,
    pub partial_ir1_frames: u64,
    pub ir1_gaps: std::collections::VecDeque<(u32, i64, std::ops::Range<usize>)>,
    /// Valid direct pairs received before the live consumer was ready.
    pub startup_pairs: u64,
    pub live_queue_dropped_pairs: u64,
    pub usb_payload_faults: u64,
    pub usb_handoff_drops: u64,
    pub unmatched_ir_frames: u64,
    pub dropped_packets: u64,
    pub rejected_frames: u64,
    /// Missing intervals between valid IR1 buffers, estimated from kernel timestamps.
    pub ir1_missing_estimate: u64,
    pub decode_errors: u64,
    /// Host monotonic receipt of each last decodable IR image, zero before first success.
    pub last_decoded_ir_us: [i64; 2],
    pub last_decode_error: Option<String>,
    /// Non-fatal raw recording failure (stops recording without aborting the live scan).
    pub recording_error: Option<String>,
    pub fatal_error: Option<String>,
}

/// Per-scanner / per-mode compute tuning overrides returned by a [`ScannerDriver`].
///
/// Kept free of `scan-compute` types so `scan-driver` does not depend on GPU crates;
/// `scan-backend` / `scan-cli` apply these overrides onto `ComputeProfile`.
#[derive(Debug, Clone)]
pub struct ScannerComputeOverrides {
    pub stripe_row_stride: u32,
    pub stripe_threshold_offset: u32,
    pub stripe_threshold_min: u32,
    pub stripe_threshold_max: u32,
    pub stripe_min_width_px: u32,
    pub stripe_max_width_px: u32,
    pub stripe_cross_lines: bool,
    pub nir_stride: u32,
    pub nir_z_min_mm: f32,
    pub nir_z_max_mm: f32,
    pub nir_min_zncc: f32,
    pub nir_min_separation: f32,
    pub marker_use_nir_detector: bool,
    pub marker_z_min_mm: f64,
    pub marker_z_max_mm: f64,
    pub world_origin_mm: [f64; 3],
    pub stereo_pair_tolerance_us: u64,
    pub marker_pose_max_age_us: i64,
    pub rgb_max_age_us: u64,
    pub imu_invert_y: bool,
}

impl Default for ScannerComputeOverrides {
    fn default() -> Self {
        Self {
            stripe_row_stride: 4,
            stripe_threshold_offset: 8,
            stripe_threshold_min: 16,
            stripe_threshold_max: 145,
            stripe_min_width_px: 1,
            stripe_max_width_px: 22,
            stripe_cross_lines: false,
            nir_stride: 20,
            nir_z_min_mm: 150.0,
            nir_z_max_mm: 650.0,
            nir_min_zncc: 0.8,
            nir_min_separation: 0.08,
            marker_use_nir_detector: false,
            marker_z_min_mm: 100.0,
            marker_z_max_mm: 550.0,
            world_origin_mm: [66.8, 0.0, 275.0],
            stereo_pair_tolerance_us: 5_000,
            marker_pose_max_age_us: 40_000,
            rgb_max_age_us: 100_000,
            imu_invert_y: true,
        }
    }
}

/// Optional laser reconstruction requiring the packed IR1 precision plane.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PrecisionGeometry {
    JointV1,
    LinesV2,
    ProfileV3,
}

impl PrecisionGeometry {
    pub fn raw_tag(self) -> &'static str {
        match self {
            Self::JointV1 => "joint-v1",
            Self::LinesV2 => "lines-v2",
            Self::ProfileV3 => "profile-v3",
        }
    }
}

/// Active multi-threaded hardware capture session. Implementations MUST shut down
/// emitters safely on `Drop`.
pub trait ScannerSession: Send {
    /// Queue a read on the USB control thread; never block frame processing.
    fn request_temperature(&self, _reply: std::sync::mpsc::SyncSender<io::Result<Vec<u8>>>) -> io::Result<()> {
        Err(io::Error::from(io::ErrorKind::Unsupported))
    }
    /// V4L2 seven-line centroid refinement; separate from direct-only estimators.
    fn v4l2_10bit(&self) -> bool {
        false
    }
    /// Only the interactive scanning backend opts in, never calibration.
    fn enable_ir1_recovery(&self) {}
    fn ir1_gap(&self, _seq: u32, _us: i64) -> Option<std::ops::Range<usize>> { None }
    /// Optional original UVC clock, never a synthesized kernel or receipt timestamp.
    fn v4l2_pts(&self, _stream: u8, _sequence: u32, _timestamp_us: i64) -> Option<u32> {
        None
    }
    fn precision_geometry(&self) -> Option<PrecisionGeometry> {
        None
    }
    fn joint_laser_geometry(&self) -> bool {
        self.precision_geometry() == Some(PrecisionGeometry::JointV1)
    }
    /// Packed low two bits (MSB first) of IR1 for the most recently dequeued stereo pair.
    /// Consume once, before receiving another pair. Never infer identity by time alone.
    fn take_ir1_precision(&self, _sequence: u32, _timestamp_us: i64) -> Option<Vec<u8>> {
        None
    }
    fn try_recv_timed(&self) -> Option<(SessionPacket, Instant)>;
    fn try_recv(&self) -> Option<SessionPacket> {
        self.try_recv_timed().map(|(pkt, _)| pkt)
    }
    fn set_emitter_state(&self, state: EmitterState) -> io::Result<()>;
    fn set_emitters_active(&self, active: bool) -> io::Result<()> {
        self.set_emitter_state(if active {
            EmitterState::Scanning
        } else {
            EmitterState::PausedOff
        })
    }
    fn set_exposure_us(&self, exposure_us: u32) -> io::Result<()>;
    /// Firmware where automatic mid-session drive writes disrupt projection.
    fn fixed_laser_drive(&self) -> bool { false }
    fn set_gain(&self, _gain: u32) -> io::Result<()> {
        Ok(())
    }
    /// Monotonic timestamp (µs) until which incoming frames may still reflect an in-flight
    /// asynchronous exposure/gain control write and should be skipped from preview/fusion.
    fn control_settle_until_us(&self) -> i64 {
        0
    }
    fn set_laser_enabled(&self, enabled: bool) -> io::Result<()>;
    fn set_led_level(&self, level: u8) -> io::Result<()>;
    fn set_white_led_level(&self, _level: u8) -> io::Result<()> {
        Ok(())
    }
    fn set_record_sink(&self, sink: Option<RecordSink>);
    /// Replaces the single-record sink. Either setter accepts `None` to detach.
    /// Legacy drivers deliver one record per batch.
    fn set_record_batch_sink(&self, sink: Option<RecordBatchSink>) {
        self.set_record_sink(sink.map(|mut writer| -> RecordSink {
            Box::new(move |record| writer(vec![record]))
        }));
    }
    fn health(&self) -> SessionHealth;
    fn stop(&mut self);
}

pub type CalibrationLoadResult = Result<(ScannerCalibration, Vec<(u32, Vec<u8>)>), String>;

/// Pluggable driver contract for a 3D scanner model or family.
pub trait ScannerDriver: Send + Sync {
    fn driver_id(&self) -> &str;
    /// Reject unrelated IDs before reading potentially blocking USB strings.
    /// Drivers requiring additional descriptors retain full matching by default.
    fn accepts_usb_id(&self, _vid: u16, _pid: u16) -> bool { true }
    fn matches(&self, usb: &UsbDeviceInfo) -> bool;
    /// Map cached sysfs descriptors only. Never open camera, HID or USB nodes here.
    fn describe(&self, usb: &UsbDeviceInfo) -> DiscoveredScanner;
    /// Active query for explicit device inspection or capture, never hotplug polling.
    fn probe(&self, usb: &UsbDeviceInfo) -> io::Result<DiscoveredScanner>;
    fn load_calibration(&self, dev: &DiscoveredScanner, mode: ScanMode) -> CalibrationLoadResult;
    fn start_session(
        &self,
        dev: &DiscoveredScanner,
        cfg: SessionConfig,
    ) -> io::Result<Box<dyn ScannerSession>>;
    /// Optional out-of-band interrupt for drivers supporting cancellable capture.
    fn start_session_cancellable(
        &self, dev: &DiscoveredScanner, cfg: SessionConfig,
        cancelled: std::sync::Arc<std::sync::atomic::AtomicBool>,
    ) -> io::Result<Box<dyn ScannerSession>> {
        if cancelled.load(std::sync::atomic::Ordering::Acquire) {
            return Err(io::Error::new(io::ErrorKind::Interrupted, "Capture stopped"));
        }
        self.start_session(dev, cfg)
    }
    fn compute_overrides(&self, mode: ScanMode) -> ScannerComputeOverrides;
}

pub fn monotonic_us() -> i64 {
    #[repr(C)]
    struct Timespec {
        sec: i64,
        nsec: i64,
    }
    unsafe extern "C" {
        fn clock_gettime(clock: i32, time: *mut Timespec) -> i32;
    }
    let mut t = Timespec { sec: 0, nsec: 0 };
    if unsafe { clock_gettime(1, &mut t) } == 0 {
        t.sec * 1_000_000 + t.nsec / 1000
    } else {
        0
    }
}