//! Declarative driver & live session implementation for the Orbbec / Creality UVC-XU scanner family.
//!
//! Each scanner model (CR-Scan Raptor, Raptor Pro, Raptor X, Otter, Ferret) is described by an
//! [`OrbbecScannerSpec`]. Unverified models (`verified: false`) allow read-only USB discovery
//! and probing, while refusing active emitter/mode writes until their XU protocol is verified.

use std::io;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicI64, AtomicU8, Ordering};
use std::sync::mpsc::{self, Receiver};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Instant;

use scan_api::{DiscoveredScannerInfo, ScanMode, ScannerCapabilities, ScannerId, TrackingMode};
use scan_cal::ScannerCalibration;
use scan_cal::orbbec_flash::{nir_stereo_calibration, parse_imu_calib_blob, parse_laser_flash_blob};

use crate::traits::{
    CameraNode, CameraRole, CaptureRecord, DiscoveredScanner, EmitterState, RecordBatchSink, RecordSink,
    ScannerComputeOverrides, ScannerDriver, ScannerSession, SessionConfig, SessionHealth,
    SessionPacket, monotonic_us,
};
use crate::transport::hid::{ButtonEvent, HidImu, ImuSample};
use crate::transport::orbbec_xu::{
    PROP_ACCEL_FULL_SCALE, PROP_ACCEL_ODR, PROP_ACCEL_SWITCH, PROP_EMITTER_DRIVE_MIN, PROP_RAW_IMU_CALIB,
    OrbbecXuClient, PROP_BLUE_LASER_MODE, PROP_BUTTON_LED, PROP_EMITTER_ENABLE, PROP_IR_LED_ENABLE,
    PROP_LASER_ENABLE, PROP_LASER_ENABLE_V14, PROP_LASER_EXPOSURE, PROP_LASER_STREAM_SYNC,
    PROP_LASER_STROBE, PROP_LED_LEVEL, PROP_RAW_BASELINE, PROP_RAW_CALIB_TABLE, PROP_SYNC_CONFIG,
    PROP_VERSION_INFO, PROP_WHITE_LED_LEVEL, RingLedState, WorkMode, emitter_result,
};
use crate::transport::rle::decode_mjpg_gray;
use crate::transport::texture::{RgbKeyframe, yuyv_to_rgb8};
use crate::transport::usb::UsbDeviceInfo;
use crate::transport::v4l2::{FOURCC_GREY, FOURCC_MJPG, FOURCC_YUYV, V4l2Camera};
use crate::transport::xu::XuHandle;

#[derive(Debug, Clone)]
pub struct ModeSpec {
    pub scan_mode: ScanMode,
    pub work_mode: WorkMode,
    pub work_mode_name: String,
    pub width: u32,
    pub height: u32,
    pub fps: u32,
    pub depth_min_mm: f32,
    pub depth_max_mm: f32,
}

#[derive(Debug, Clone)]
pub struct OrbbecScannerSpec {
    pub driver_id: String,
    pub display_name: String,
    pub vid: u16,
    /// Matched USB Product IDs (empty slice disables USB matching for template-only specs).
    pub pids: Vec<u16>,
    /// Safety gate: only `true` for live-verified hardware protocols.
    pub verified: bool,
    pub xu_unit_id: u8,
    pub ir1_ifaces: Vec<u8>,
    pub ir2_ifaces: Vec<u8>,
    pub rgb_ifaces: Vec<u8>,
    pub hid_interface: Option<u8>,
    pub laser_flash_addr: u32,
    pub laser_flash_len: usize,
    pub mode_switch_settle_ms: u64,
    pub modes: Vec<ModeSpec>,
    pub capabilities: ScannerCapabilities,
    pub default_overrides: ScannerComputeOverrides,
}

impl OrbbecScannerSpec {
    pub fn mode_spec(&self, mode: ScanMode) -> Option<ModeSpec> {
        self.modes.iter().find(|m| m.scan_mode == mode).cloned()
    }
}

pub struct OrbbecFamilyDriver {
    spec: OrbbecScannerSpec,
}

impl OrbbecFamilyDriver {
    pub fn new(spec: OrbbecScannerSpec) -> Self {
        Self { spec }
    }

    pub fn spec(&self) -> &OrbbecScannerSpec {
        &self.spec
    }

    fn map_cameras(&self, usb: &UsbDeviceInfo) -> Vec<CameraNode> {
        let mut cameras = Vec::new();
        for vn in &usb.video_nodes {
            let role = if self.spec.ir1_ifaces.contains(&vn.interface_num) {
                CameraRole::Ir1
            } else if self.spec.ir2_ifaces.contains(&vn.interface_num) {
                CameraRole::Ir2
            } else if self.spec.rgb_ifaces.contains(&vn.interface_num) {
                CameraRole::Rgb
            } else {
                continue;
            };
            cameras.push(CameraNode {
                role,
                dev_path: vn.dev_path.clone(),
                interface_num: vn.interface_num,
                xu_unit_id: match role {
                    CameraRole::Ir1 => self.spec.xu_unit_id,
                    _ => role.default_xu_unit_id(),
                },
                name: vn.name.clone(),
            });
        }
        cameras.sort_by_key(|c| c.interface_num);
        cameras
    }
}

impl ScannerDriver for OrbbecFamilyDriver {
    fn driver_id(&self) -> &str {
        &self.spec.driver_id
    }

    fn accepts_usb_id(&self, vid: u16, pid: u16) -> bool {
        vid == self.spec.vid && self.spec.pids.contains(&pid)
    }

    fn matches(&self, usb: &UsbDeviceInfo) -> bool {
        self.accepts_usb_id(usb.vid, usb.pid)
    }

    fn probe(&self, usb: &UsbDeviceInfo) -> io::Result<DiscoveredScanner> {
        let mut dev = self.describe(usb);
        if let Some(ir1) = dev.camera(CameraRole::Ir1)
            && let Ok(xu) = XuHandle::open(&ir1.dev_path)
        {
            let client = OrbbecXuClient::with_unit(&xu, self.spec.xu_unit_id);
            if let Ok(ver) = client.get_struct(PROP_VERSION_INFO) {
                dev.firmware_version = cstr(&ver[..ver.len().min(16)]);
                if ver.len() >= 32 {
                    dev.hardware_version = cstr(&ver[16..32]);
                }
                if ver.len() >= 48 {
                    dev.sdk_version = cstr(&ver[32..48]);
                }
            }
        }
        Ok(dev)
    }

    fn describe(&self, usb: &UsbDeviceInfo) -> DiscoveredScanner {
        let cameras = self.map_cameras(usb);
        let hidraw_path = self.spec.hid_interface
            .and_then(|iface| usb.hid_for_interface(iface))
            .map(|h| h.dev_path.clone());
        let product_name = if usb.product.is_empty() {
            self.spec.display_name.to_string()
        } else if usb.manufacturer.is_empty() {
            usb.product.clone()
        } else {
            format!("{} {}", usb.manufacturer, usb.product)
        };

        DiscoveredScanner {
            info: DiscoveredScannerInfo {
                id: ScannerId(usb.stable_id()),
                driver_id: self.spec.driver_id.clone(),
                product_name,
                usb_speed_mbps: usb.speed_mbps.clone(),
                verified: self.spec.verified,
                capabilities: self.spec.capabilities.clone(),
            },
            usb: usb.clone(),
            cameras,
            hidraw_path,
            firmware_version: "—".into(),
            hardware_version: "—".into(),
            sdk_version: "—".into(),
        }
    }

    fn load_calibration(
        &self,
        dev: &DiscoveredScanner,
        mode: ScanMode,
    ) -> Result<(ScannerCalibration, Vec<(u32, Vec<u8>)>), String> {
        let ir1 = dev
            .camera(CameraRole::Ir1)
            .ok_or_else(|| "IR1 camera missing".to_string())?;
        let mode_spec = self.spec.mode_spec(mode).ok_or_else(|| {
            format!(
                "Scan mode {mode:?} unsupported by {}",
                self.spec.display_name
            )
        })?;
        let xu = XuHandle::open(&ir1.dev_path).map_err(|e| e.to_string())?;
        let client = OrbbecXuClient::with_unit(&xu, self.spec.xu_unit_id);

        // Factory IMU calibration (prop 4036). Non-fatal: devices without a parseable
        // blob fall back to the integrator's online gyro-bias learning.
        let imu_raw = client.read_raw_data(PROP_RAW_IMU_CALIB).ok();
        let imu = imu_raw
            .as_ref()
            .and_then(|raw| {
                parse_imu_calib_blob(raw)
                    .ok()
                    .and_then(|v| v.into_iter().next())
            })
            .map(|p| p.to_imu_calibration())
            .unwrap_or_default();

        if mode_spec.work_mode != WorkMode::LaserLines {
            let params = client
                .read_raw_data(PROP_RAW_BASELINE)
                .map_err(|e| e.to_string())?;
            let table = client
                .read_raw_data(PROP_RAW_CALIB_TABLE)
                .map_err(|e| e.to_string())?;
            let mut calibration =
                nir_stereo_calibration(&params, &table, mode_spec.width, mode_spec.height)?;
            calibration.imu = imu;
            let mut records = vec![(PROP_RAW_BASELINE, params), (PROP_RAW_CALIB_TABLE, table)];
            if let Some(raw) = imu_raw {
                records.push((PROP_RAW_IMU_CALIB, raw));
            }
            Ok((calibration, records))
        } else {
            let blob = client
                .read_flash(self.spec.laser_flash_addr, self.spec.laser_flash_len)
                .map_err(|e| e.to_string())?;
            let mut calibration = parse_laser_flash_blob(&blob)?
                .into_iter()
                .next()
                .ok_or_else(|| "missing laser calibration".to_string())?;
            calibration.imu = imu;
            let mut records = vec![(self.spec.laser_flash_addr, blob)];
            if let Some(raw) = imu_raw {
                records.push((PROP_RAW_IMU_CALIB, raw));
            }
            Ok((calibration, records))
        }
    }

    fn start_session(
        &self,
        dev: &DiscoveredScanner,
        cfg: SessionConfig,
    ) -> io::Result<Box<dyn ScannerSession>> {
        self.start_session_cancellable(dev, cfg, Arc::new(AtomicBool::new(false)))
    }

    fn start_session_cancellable(&self, dev: &DiscoveredScanner, cfg: SessionConfig, stop: Arc<AtomicBool>) -> io::Result<Box<dyn ScannerSession>> {
        ensure_running(&stop)?;
        if !self.spec.verified {
            return Err(io::Error::new(
                io::ErrorKind::Unsupported,
                format!(
                    "Driver '{}' is not yet hardware-verified; refusing to send emitter/mode writes",
                    self.spec.driver_id
                ),
            ));
        }
        let mode_spec = self.spec.mode_spec(cfg.scan_mode).ok_or_else(|| {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                format!(
                    "Scan mode {:?} unsupported by {}",
                    cfg.scan_mode, self.spec.display_name
                ),
            )
        })?;
        let started = OrbbecSession::start(dev, &self.spec, mode_spec, cfg, stop);
        // A partially initialized session can fail its shutdown during Drop.
        #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
        if let Err(error) = &started
            && !error.to_string().contains("Emitter shutdown not confirmed")
        { bulk::check_shutdown()?; }
        let session = started?;
        Ok(Box::new(session))
    }

    fn compute_overrides(&self, mode: ScanMode) -> ScannerComputeOverrides {
        let mut o = self.spec.default_overrides.clone();
        if let Some(ms) = self.spec.mode_spec(mode)
            && matches!(mode, ScanMode::NirStructuredLight | ScanMode::NirBinned)
        {
            o.nir_z_min_mm = ms.depth_min_mm;
            o.nir_z_max_mm = ms.depth_max_mm;
        }
        match mode {
            ScanMode::BlueLaser7Line => {
                o.marker_use_nir_detector = false;
                o.stripe_cross_lines = false;
            }
            ScanMode::BlueLaserCrossLines => {
                o.marker_use_nir_detector = false;
                o.stripe_cross_lines = true;
            }
            ScanMode::NirStructuredLight => {
                o.marker_use_nir_detector = true;
                o.nir_stride = 4;
                o.nir_min_zncc = 0.72;
                o.nir_min_separation = 0.05;
            }
            ScanMode::NirBinned => {
                o.marker_use_nir_detector = true;
                o.nir_stride = 3;
                o.nir_min_zncc = 0.72;
                o.nir_min_separation = 0.05;
            }
        }
        o
    }
}

#[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
pub mod bulk;

type SharedSink = Arc<Mutex<Option<RecordBatchSink>>>;

enum UsbCtrlCmd {
    Temperature(mpsc::SyncSender<io::Result<Vec<u8>>>),
    ExposureUs(u32),
    Gain(u32),
    LedLevel(u8),
    WhiteLedLevel(u8),
    Stop,
}

fn control_result(health: &Mutex<SessionHealth>, operation: &str, result: io::Result<()>) -> bool {
    match result {
        Ok(()) => true,
        Err(error) => {
            health.lock().unwrap().recording_error.get_or_insert_with(|| format!("USB control {operation} failed: {error}"));
            false
        }
    }
}

fn ensure_running(stop: &AtomicBool) -> io::Result<()> {
    if stop.load(Ordering::Acquire) {
        Err(io::Error::new(io::ErrorKind::Interrupted, "Capture stopped"))
    } else {
        Ok(())
    }
}

fn await_usb_control(rx: &mpsc::Receiver<UsbCtrlCmd>, stop: &AtomicBool) -> Option<UsbCtrlCmd> {
    while !stop.load(Ordering::Acquire) {
        match rx.recv_timeout(std::time::Duration::from_millis(10)) {
            Ok(cmd) => return (!stop.load(Ordering::Acquire)).then_some(cmd),
            Err(mpsc::RecvTimeoutError::Disconnected) => return None,
            Err(mpsc::RecvTimeoutError::Timeout) => {},
        }
    }
    None
}

struct OrbbecSession {
    #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
    bulk_control: Arc<std::sync::OnceLock<bulk::Controls>>,
    #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
    bulk_packets: Option<bulk::Packets>,
    stop: Arc<AtomicBool>,
    finalized: bool,
    emitter_io: Arc<Mutex<()>>,
    emitter_off_confirmed: Arc<AtomicBool>,
    ir1_dev_path: PathBuf,
    xu_unit_id: u8,
    work_mode: WorkMode,
    /// Parsed firmware version `(major, minor, patch)` from `dev.info.firmware_version`.
    /// Gates FW-specific prop behavior: the legacy laser-enable prop (239) is only
    /// written on FW < 1.5 — FW 1.5+ uses the owner's `PROP_LASER_ENABLE_V14` (152) only.
    fw: (u32, u32, u32),
    drive_policy: bool,
    enable_blue_markers: bool,
    white_led_level: Arc<AtomicU8>,
    stream_synced: AtomicBool,
    imu_rx: Receiver<(SessionPacket, Instant)>,
    rx: Receiver<(CameraPacket, Instant)>,
    v4l: std::cell::RefCell<V4lDelivery>,
    v4l_10bit: bool,
    buttons: Receiver<(ButtonEvent, Instant)>,
    ctrl_tx: mpsc::SyncSender<UsbCtrlCmd>,
    ctrl_settle_until_us: Arc<AtomicI64>,
    workers: Vec<JoinHandle<()>>,
    health: Arc<Mutex<SessionHealth>>,
    recorder: SharedSink,
}

// Keep the low plane in the same bounded queue entry: a dropped frame
// cannot publish precision or overwrite a frame still waiting for delivery.
struct CameraPacket(SessionPacket, Option<Vec<u8>>, Option<u32>);

#[derive(Default)]
struct V4lDelivery {
    frames: [std::collections::VecDeque<FrameSidecar>; 2],
}

struct FrameSidecar {
    low: Option<Vec<u8>>,
    sequence: u32,
    timestamp_us: i64,
    pts: Option<u32>,
}

impl V4lDelivery {
    fn deliver(&mut self, CameraPacket(packet, low, pts): CameraPacket) -> SessionPacket {
        let (eye, sequence, timestamp_us) = match &packet {
            SessionPacket::Ir1 { sequence, timestamp_us, .. } => (0, *sequence, *timestamp_us),
            SessionPacket::Ir2 { sequence, timestamp_us, .. } => (1, *sequence, *timestamp_us),
            _ => return packet,
        };
        // StereoSynchronizer holds up to eight unpaired frames per eye.
        let history = &mut self.frames[eye];
        if history.len() == 8 {
            history.pop_front();
        }
        history.push_back(FrameSidecar { sequence, timestamp_us, pts, low });
        packet
    }
}

fn send_packet<T>(
    tx: &mpsc::SyncSender<(T, Instant)>,
    health: &Mutex<SessionHealth>,
    packet: T,
    rejection: Option<(&SharedSink, u8, u32, i64)>,
) -> bool {
    if tx.try_send((packet, Instant::now())).is_err() {
        health.lock().unwrap().dropped_packets += 1;
        if let Some((sink, stream, sequence, timestamp_us)) = rejection {
            // Reason 3 is downstream queue backpressure; the original survives.
            reject_frame(sink, health, stream, sequence, timestamp_us, 3);
        }
        return false;
    }
    true
}

fn record(sink: &SharedSink, health: &Mutex<SessionHealth>, rec: CaptureRecord) {
    record_batch(sink, health, || vec![rec]);
}

fn record_batch(
    sink: &SharedSink,
    health: &Mutex<SessionHealth>,
    records: impl FnOnce() -> Vec<CaptureRecord>,
) {
    let mut sink = sink.lock().unwrap();
    if let Some(writer) = sink.as_mut()
        && let Err(e) = writer(records())
    {
        health.lock().unwrap().recording_error = Some(format!("Raw recording stopped: {e}"));
        *sink = None;
    }
}

fn packed_frame(frame: &crate::v4l2::CapturedFrame, bytes_per_pixel: u32) -> bool {
    let fmt = frame.format;
    let Some(stride) = fmt.width.checked_mul(bytes_per_pixel) else {
        return false;
    };
    (fmt.bytesperline == 0 || fmt.bytesperline == stride)
        && frame.data.len() == stride as usize * fmt.height as usize
}

/// Borrow wire data for conversion outside the recorder lock, then hand off
/// the original before publishing *any* result (including errors). Timing kind 13
/// keeps kernel timestamps distinct from receipt time and marks exposure time
/// unavailable (schema flags bit 1 is deliberately clear).
fn process_camera_frame<T>(
    sink: &SharedSink,
    health: &Mutex<SessionHealth>,
    kind: u8,
    frame: &mut crate::transport::v4l2::CapturedFrame,
    convert: impl FnOnce(&crate::transport::v4l2::CapturedFrame) -> T,
) -> Option<T> {
    let valid = frame.transport_flags & 0x40 == 0 && !frame.data.is_empty();
    let result = valid.then(|| convert(frame));
    record_batch(sink, health, || {
        let original = CaptureRecord {
            kind,
            width: frame.format.width as u16,
            height: frame.format.height as u16,
            fourcc: frame.format.pixelformat,
            sequence: frame.sequence,
            timestamp_us: frame.timestamp_us,
            // Only packed GREY has two consumers of the same pixels. For
            // compressed IR, YUYV and bad buffers the archive takes ownership.
            payload: if valid && frame.format.pixelformat == FOURCC_GREY
                && packed_frame(frame, 1)
            {
                frame.data.clone()
            } else {
                std::mem::take(&mut frame.data)
            },
        };
        let mut payload = Vec::with_capacity(28);
        payload.extend_from_slice(&[1, kind, 1, 0]);
        payload.extend_from_slice(&frame.sequence.to_le_bytes());
        payload.extend_from_slice(&frame.host_receipt_us.to_le_bytes());
        payload.extend_from_slice(&frame.timestamp_us.to_le_bytes());
        payload.extend_from_slice(&frame.transport_flags.to_le_bytes());
        if matches!(kind, 1 | 2) && let Some(pts) = frame.uvc_pts {
            // V4L2 plus UVCH. Never masquerade as direct USB (schema 2).
            payload[0] = 3;
            payload.extend_from_slice(&pts.to_le_bytes());
        }
        let timing = CaptureRecord {
            kind: 13,
            width: 0,
            height: 0,
            fourcc: 0,
            sequence: frame.sequence,
            timestamp_us: frame.host_receipt_us,
            payload,
        };
        // A stop/detach cannot split the original and its timing companion.
        vec![original, timing]
    });
    if !valid {
        reject_frame(sink, health, kind, frame.sequence, frame.host_receipt_us, 1);
    }
    result
}

// V4L2 can return many tiny, invalid buffers in a single camera period.
// Only advance on decoded images, never on a sequence number or host receipt.
struct Ir1Cadence {
    previous_us: Option<i64>,
    time_per_frame: (u32, u32),
}

impl Ir1Cadence {
    fn new(negotiated: (u32, u32), requested_fps: u32) -> Self {
        // VIDIOC_S_PARM returns seconds per frame, not frames per second.
        let time_per_frame = match negotiated {
            (0, _) | (_, 0) => (1, requested_fps),
            valid => valid,
        };
        Self { previous_us: None, time_per_frame }
    }

    fn observe(&mut self, timestamp_us: i64) -> u64 {
        let previous = self.previous_us;
        // A backwards jump invalidates both ends of this interval. Do not
        // reuse the outlier as the origin of a fictitious gap on recovery.
        self.previous_us = (timestamp_us > 0 && previous.is_none_or(|t| timestamp_us >= t))
            .then_some(timestamp_us);
        let Some(last) = previous.filter(|&t| t < timestamp_us) else {
            return 0;
        };
        let elapsed_us = (timestamp_us - last) as u128;
        let (num, den) = self.time_per_frame;
        let divisor = u128::from(num) * 1_000_000;
        let periods = (elapsed_us * u128::from(den) + divisor / 2) / divisor;
        u64::try_from(periods.saturating_sub(1)).unwrap_or(u64::MAX)
    }
}

// Transport only. Do not select the 1.5.7 emitter or sync policy on 1.5.9.
fn ir_format(
    laser: bool,
    fw: (u32, u32, u32),
    driver: &str,
    dimensions: (u32, u32),
    grey_test: bool,
) -> u32 {
    let raptor = driver == "creality-raptor";
    if !laser
        || (raptor && fw == (1, 5, 7))
        || (grey_test && raptor && fw == (1, 5, 9) && dimensions == (1920, 1200))
    {
        FOURCC_GREY
    } else {
        FOURCC_MJPG
    }
}

fn trial_fps(grey_trial: bool, reduced: bool, nominal: u32) -> u32 {
    if grey_trial && reduced && nominal == 50 { 30 } else { nominal }
}

fn verify_trial_interval((num, den): (u32, u32)) -> io::Result<()> {
    // Allow rounded UVC 100 ns intervals, never silently accept a fallback rate.
    if den == 0 || (30 * u64::from(num)).abs_diff(u64::from(den)) * 1000 > u64::from(den) {
        return Err(io::Error::other(format!(
            "GREY30 requires 30 Hz on both cameras; V4L2 returned {num}/{den} s"
        )));
    }
    Ok(())
}

#[cfg(test)]
fn decode_camera_gray(
    sink: &SharedSink,
    health: &Mutex<SessionHealth>,
    stream: u8,
    frame: &mut crate::transport::v4l2::CapturedFrame,
) -> Option<Vec<u8>> {
    decode_ir(sink, health, stream, frame, &mut IrDecoder::Standard).map(|(gray, _)| gray)
}

fn raptor_v4l_profile(
    driver: &str,
    mode: ScanMode,
    size_rate: (u32, u32, u32),
    fourcc: u32,
    (num, den): (u32, u32),
) -> bool {
    driver == "creality-raptor"
        && mode == ScanMode::BlueLaser7Line
        && size_rate == (1920, 1200, 50)
        && fourcc == FOURCC_MJPG
        && num != 0
        && u64::from(num) * 50 == u64::from(den)
}

enum IrDecoder {
    Standard,
    RaptorIr1,
    RaptorIr2(crate::transport::raptor_ir2::V4lDecoder),
}

impl IrDecoder {
    fn reset(&mut self) {
        if let Self::RaptorIr2(decoder) = self {
            decoder.discontinuity();
        }
    }
}

fn decode_ir(
    sink: &SharedSink,
    health: &Mutex<SessionHealth>,
    stream: u8,
    frame: &mut crate::transport::v4l2::CapturedFrame,
    decoder: &mut IrDecoder,
) -> Option<(Vec<u8>, Option<Vec<u8>>)> {
    let mut low = None;
    let result = process_camera_frame(sink, health, stream, frame, |frame| {
        let fmt = frame.format;
        let (w, h) = (fmt.width as usize, fmt.height as usize);
        match fmt.pixelformat {
            // Laser IR2 fragments must never be treated as IR1 RLE.
            FOURCC_MJPG if stream == 2 && (w, h) == (1920, 1200)
                && !frame.data.starts_with(&[0xff, 0xd8, 0xff]) =>
            {
                decoder.reset();
                Err(format!("missing JPEG header ({} bytes)", frame.data.len()))
            }
            FOURCC_MJPG => match decoder {
                IrDecoder::RaptorIr1 => {
                    let (gray, bits) = crate::transport::rle::extract_gray8_with_low2_from_rle(
                        &frame.data, w, h,
                    ).or_else(|error| {
                        if (stream, w, h) != (1, 1920, 1200) || !health.lock().unwrap().ir1_recovery_enabled {
                            return Err(error);
                        }
                        let partial = crate::rle::recover_ir1(&frame.data).ok_or(error)?;
                        let mut stats = health.lock().unwrap();
                        // 64 in the transport queue + 8 pending in the synchronizer.
                        // Failed sends are removed below so they cannot evict pending masks.
                        if stats.ir1_gaps.len() >= 80 { stats.ir1_gaps.pop_front(); }
                        stats.ir1_gaps.push_back((frame.sequence, frame.timestamp_us, partial.gap));
                        stats.partial_ir1_frames += 1;
                        Ok((partial.gray, partial.low))
                    })?;
                    low = Some(bits);
                    Ok(Some(gray))
                }
                IrDecoder::RaptorIr2(jpeg) => jpeg
                    .decode(&frame.data, frame.sequence, frame.timestamp_us, frame.uvc_pts)
                    .map(Some),
                IrDecoder::Standard => decode_mjpg_gray(&frame.data, w, h).map(Some),
            },
            FOURCC_GREY if packed_frame(frame, 1) => Ok(None),
            _ => {
                decoder.reset();
                Err("incorrect GREY frame length or format".into())
            }
        }
    });
    match result {
        None => {
            decoder.reset();
            None
        }
        Some(Ok(gray)) => {
            health.lock().unwrap().last_decoded_ir_us[usize::from(stream - 1)] = frame.host_receipt_us;
            Some((gray.unwrap_or_else(|| std::mem::take(&mut frame.data)), low))
        }
        Some(Err(error)) => {
            // The IR2 decoder invalidates corrupt data itself and may retain
            // a newly validated tail while waiting for confirmation.
            reject_frame(
                sink,
                health,
                stream,
                frame.sequence,
                frame.host_receipt_us,
                0,
            );
            let mut health = health.lock().unwrap();
            health.decode_errors += 1;
            health.last_decode_error = Some(format!(
                "IR{stream} #{}: {error}; v4l2_us={} receipt_us={} flags={:#010x}",
                frame.sequence, frame.timestamp_us, frame.host_receipt_us, frame.transport_flags
            ));
            None
        }
    }
}

fn reject_frame(
    sink: &SharedSink,
    health: &Mutex<SessionHealth>,
    stream: u8,
    sequence: u32,
    timestamp_us: i64,
    reason: u16,
) {
    health.lock().unwrap().rejected_frames += 1;
    let mut payload = vec![stream];
    payload.extend_from_slice(&sequence.to_le_bytes());
    payload.extend_from_slice(&reason.to_le_bytes());
    record(
        sink,
        health,
        CaptureRecord {
            kind: 12,
            width: 0,
            height: 0,
            fourcc: 0,
            sequence,
            timestamp_us,
            payload,
        },
    );
}

impl OrbbecSession {
    fn start(
        dev: &DiscoveredScanner,
        spec: &OrbbecScannerSpec,
        mode_spec: ModeSpec,
        cfg: SessionConfig,
        stop: Arc<AtomicBool>,
    ) -> io::Result<Self> {
        // Validate before even opening an XU handle: no mode/emitter writes on rejection.
        let (enable_white_leds, stream_rgb) = rgb_capture_policy(
            mode_spec.work_mode, cfg.enable_rgb, cfg.tracking_mode,
            spec.capabilities.has_rgb && dev.camera(CameraRole::Rgb).is_some(),
        )?;
        #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
        bulk::available()?;
        let ir1_path = dev
            .camera(CameraRole::Ir1)
            .ok_or_else(|| io::Error::other("IR1 camera missing"))?
            .dev_path
            .clone();
        let xu = XuHandle::open(&ir1_path)?;
        crate::raptor_fan::before_capture(dev, &xu, spec.xu_unit_id)?;
        let client = OrbbecXuClient::with_unit(&xu, spec.xu_unit_id);
        let (imu_tx, imu_rx) = mpsc::sync_channel(2048);
        // Keep the camera packet queue tightly bounded (~240 ms max at 50 fps) so slow
        // reconstruction frames never build a multi-second / gigabyte FIFO backlog.
        let (tx, rx) = mpsc::sync_channel(64);
        let (button_tx, buttons) = mpsc::channel();
        let (ctrl_tx, ctrl_rx) = mpsc::sync_channel::<UsbCtrlCmd>(32);
        let ctrl_settle_until_us = Arc::new(AtomicI64::new(0));

        let auto_markers = cfg.tracking_mode == TrackingMode::Marker;
        let enable_blue_markers = if cfg.scan_mode == ScanMode::BlueLaser7Line
            && dev.info.driver_id == "creality-raptor"
        {
            cfg.blue_marker_light.unwrap_or(auto_markers)
        } else {
            auto_markers
        };

        let ir2_path = dev
            .camera(CameraRole::Ir2)
            .ok_or_else(|| io::Error::other("Stereo capture requires IR2"))?
            .dev_path
            .clone();

        // The upstream drive sequence and dual-GREY timing were measured on FW 1.5.7.
        // Do not change the separately tested 1.4.8/1.5.9 transport and marker controls.
        let fw = OrbbecXuClient::parse_fw_version(&dev.firmware_version);
        let drive_policy = fw == (1, 5, 7) && dev.info.driver_id == "creality-raptor";
        let laser_mode = mode_spec.work_mode == WorkMode::LaserLines;
        // Freeze transport and control settling policy for both cameras before starting workers.
        let trial = std::env::var("ODS_RAPTOR_IR_TEST").unwrap_or_default();
        #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
        let direct = bulk::requested(&trial, &dev.info.driver_id, fw,
            (mode_spec.width, mode_spec.height, mode_spec.fps),
            laser_mode && cfg.scan_mode == ScanMode::BlueLaser7Line && spec.xu_unit_id == 4)?;
        #[cfg(not(all(target_os = "linux", feature = "experimental-ir1-bulk")))]
        let direct = false;
        if trial == "BULK" && !direct { return Err(io::ErrorKind::Unsupported.into()); }
        if direct && client.get_int(62)? != 2 { return Err(io::Error::other("Automatic cooling required")); }
        let mut session = Self {
            #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
            bulk_control: Default::default(),
            #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
            bulk_packets: None,
            stop,
            finalized: false,
            emitter_io: Default::default(),
            emitter_off_confirmed: Default::default(),
            ir1_dev_path: ir1_path.clone(),
            xu_unit_id: spec.xu_unit_id,
            work_mode: mode_spec.work_mode,
            fw,
            drive_policy,
            enable_blue_markers,
            white_led_level: Arc::new(AtomicU8::new(u8::from(enable_white_leds))),
            stream_synced: AtomicBool::new(true),
            imu_rx,
            rx,
            v4l: Default::default(),
            v4l_10bit: false,
            buttons,
            ctrl_tx,
            ctrl_settle_until_us: Arc::clone(&ctrl_settle_until_us),
            workers: Vec::new(),
            health: Arc::new(Mutex::new(SessionHealth::default())),
            recorder: Arc::new(Mutex::new(None)),
        };

        let fourcc = ir_format(
            laser_mode,
            fw,
            &dev.info.driver_id,
            (mode_spec.width, mode_spec.height),
            matches!(trial.as_str(), "GREY" | "GREY30"),
        );
        let grey_trial = laser_mode && !drive_policy && fourcc == FOURCC_GREY;
        let fps = trial_fps(grey_trial, trial == "GREY30", mode_spec.fps);
        let reduced_trial = fps != mode_spec.fps;

        // Dedicated async USB control worker so exposure/gain XU/V4L2 ioctls never block tracking.
        // Keeps device handles open and stamps `ctrl_settle_until_us` AFTER each ioctl completes
        // so torn sensor/V4L2 ring transition frames are reliably skipped from preview and fusion.
        {
            let ir1_ctrl = ir1_path.clone();
            let ir2_ctrl = ir2_path.clone();
            let unit_id = spec.xu_unit_id;
            let settle_us: i64 = if fps <= 30 { 140_000 } else { 90_000 };
            let health = Arc::clone(&session.health);
            let stop = session.stop.clone();
            let emitter_io = session.emitter_io.clone();
            let confirmed = session.emitter_off_confirmed.clone();
            #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
            let bulk_control = session.bulk_control.clone();
            session.workers.push(
                thread::Builder::new()
                    .name("raptor-usb-ctrl".into())
                    .spawn(move || {
                        let mut xu_handle: Option<XuHandle> = None;
                        let mut ir1_cam: Option<V4l2Camera> = None;
                        let mut ir2_cam: Option<V4l2Camera> = None;
                        while let Some(first) = await_usb_control(&ctrl_rx, &stop) {
                            let mut latest_exp = None;
                            let mut latest_gain = None;
                            let mut latest_led = None;
                            let mut latest_white_led = None;
                            let mut temperature = None;
                            let mut stop_now = false;
                            let mut apply = |cmd: UsbCtrlCmd| match cmd {
                                UsbCtrlCmd::ExposureUs(us) => latest_exp = Some(us),
                                UsbCtrlCmd::Gain(g) => latest_gain = Some(g),
                                UsbCtrlCmd::LedLevel(lvl) => latest_led = Some(lvl),
                                UsbCtrlCmd::WhiteLedLevel(lvl) => latest_white_led = Some(lvl),
                                UsbCtrlCmd::Temperature(reply) => temperature = Some(reply),
                                UsbCtrlCmd::Stop => stop_now = true,
                            };
                            apply(first);
                            while let Ok(next) = ctrl_rx.try_recv() {
                                apply(next);
                            }
                            if stop_now || stop.load(Ordering::Acquire) {
                                break;
                            }
                            if let Some(reply) = temperature {
                                let _guard = emitter_io.lock().unwrap();
                                if stop.load(Ordering::Acquire) { break; }
                                let result = (|| {
                                    use scan_cal::raptor_temperature::CURRENT;
                                    #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
                                    if let Some(ctrl) = bulk_control.get() {
                                        return ctrl.client().get_struct_ext(CURRENT);
                                    }
                                    let xu = XuHandle::open(&ir1_ctrl)?;
                                    OrbbecXuClient::with_unit(&xu, unit_id).get_struct_ext(CURRENT)
                                })();
                                let _ = reply.try_send(result);
                                if latest_exp.is_none() && latest_gain.is_none() && latest_led.is_none() && latest_white_led.is_none() {
                                    continue;
                                }
                            }
                            #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
                            if let Some(ctrl) = bulk_control.get() {
                                let _guard = emitter_io.lock().unwrap();
                                if stop.load(Ordering::Acquire) { break; }
                                control_result(&health, "direct IR", ctrl.update(latest_exp, latest_gain, latest_led, latest_white_led));
                                if latest_exp.is_some() || latest_gain.is_some() {
                                    ctrl_settle_until_us.fetch_max(monotonic_us() + settle_us, Ordering::Release);
                                }
                                continue;
                            }
                            let mut exp_wrote = false;
                            if let Some(us) = latest_exp {
                                if !laser_mode {
                                    // NIR speckle modes expose sensor exposure via
                                    // V4L2 `exposure_time_absolute` (100..=3000 µs)
                                    // on IR1; IR2 slaves. Prop 2026 (emitter drive)
                                    // is written once at session init only — the
                                    // same mid-session re-latch hazard applies.
                                    if ir1_cam.is_none() {
                                        ir1_cam = V4l2Camera::open(&ir1_ctrl).map_err(|error| { control_result(&health, "IR1 control open", Err(error)); }).ok();
                                    }
                                    if let Some(ref c1) = ir1_cam {
                                        if control_result(&health, "IR1 exposure", c1.set_exposure_absolute(us.clamp(100, 3000))) {
                                            exp_wrote = true;
                                        } else {
                                            ir1_cam = None;
                                        }
                                    }
                                }
                                let write_drive = laser_mode || !drive_policy;
                                if write_drive && xu_handle.is_none() {
                                    xu_handle = XuHandle::open(&ir1_ctrl).map_err(|error| { control_result(&health, "XU control open", Err(error)); }).ok();
                                }
                                if write_drive && let Some(ref xu) = xu_handle {
                                    let c = OrbbecXuClient::with_unit(xu, unit_id);
                                    let us = if drive_policy { us.max(PROP_EMITTER_DRIVE_MIN) } else { us };
                                    if control_result(&health, "XU exposure", c.set_int(PROP_LASER_EXPOSURE, us as i32)) {
                                        if laser_mode {
                                            exp_wrote = true;
                                        }
                                    } else {
                                        xu_handle = None;
                                    }
                                }
                            }
                            if let Some(g) = latest_gain {
                                if ir1_cam.is_none() {
                                    ir1_cam = V4l2Camera::open(&ir1_ctrl).map_err(|error| { control_result(&health, "IR1 control open", Err(error)); }).ok();
                                }
                                if let Some(ref c1) = ir1_cam
                                    && !control_result(&health, "IR1 gain", c1.set_gain(g))
                                {
                                    ir1_cam = None;
                                }
                                if ir2_cam.is_none() {
                                    ir2_cam = V4l2Camera::open(&ir2_ctrl).map_err(|error| { control_result(&health, "IR2 control open", Err(error)); }).ok();
                                }
                                if let Some(ref c2) = ir2_cam
                                    && !control_result(&health, "IR2 gain", c2.set_gain(g))
                                {
                                    ir2_cam = None;
                                }
                            }
                            if let Some(lvl) = latest_led {
                                if xu_handle.is_none() {
                                    xu_handle = XuHandle::open(&ir1_ctrl).map_err(|error| { control_result(&health, "XU control open", Err(error)); }).ok();
                                }
                                if let Some(ref xu) = xu_handle {
                                    let c = OrbbecXuClient::with_unit(xu, unit_id);
                                    if !control_result(&health, "ring LED", c.set_int(PROP_LED_LEVEL, i32::from(lvl.min(6)))) {
                                        xu_handle = None;
                                    }
                                }
                            }
                            if let Some(lvl) = latest_white_led {
                                if xu_handle.is_none() {
                                    xu_handle = XuHandle::open(&ir1_ctrl).map_err(|error| { control_result(&health, "XU control open", Err(error)); }).ok();
                                }
                                if let Some(ref xu) = xu_handle {
                                    let c = OrbbecXuClient::with_unit(xu, unit_id);
                                    let v = i32::from(lvl.min(4));
                                    if !control_result(&health, "white LED", c.set_int(PROP_WHITE_LED_LEVEL, v))
                                        || !control_result(&health, "IR LED", c.set_int(PROP_IR_LED_ENABLE, i32::from(v > 0)))
                                    {
                                        xu_handle = None;
                                    }
                                }
                            }
                            if exp_wrote {
                                ctrl_settle_until_us
                                    .fetch_max(monotonic_us() + settle_us, Ordering::Release);
                            }
                        }
                        // This executes on the capture side even while the backend is busy.
                        let _guard = emitter_io.lock().unwrap_or_else(|e| e.into_inner());
                        let off = (|| {
                            #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
                            if let Some(ctrl) = bulk_control.get() { return ctrl.shutdown(); }
                            XuHandle::open(&ir1_ctrl)
                                .and_then(|xu| OrbbecXuClient::with_unit(&xu, unit_id).try_stop_emitters())
                        })();
                        match off {
                            Ok(()) => confirmed.store(true, Ordering::Release),
                            Err(e) => health.lock().unwrap().fatal_error = Some(format!("Emitter shutdown not confirmed: {e}")),
                        }
                    })
                    .expect("failed to spawn raptor-usb-ctrl thread"),
            );
        }

        // Work mode switch: STRICT-then-FALLBACK is the proven mechanism on ALL firmware
        // versions — this device family rejects the dynamic work-mode list probe (prop
        // 4037) with status=0x0002, so the verified hardcoded payloads are what actually
        // works (verified on FW 1.4.8 and 1.5.9). Do NOT gate this per firmware version.
        {
            let _guard = session.emitter_io.lock().unwrap();
            ensure_running(&session.stop)?;
            #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
            if direct {
                bulk::initialize_off(&client, "before mode switch")?;
                ensure_running(&session.stop)?;
            }
            if drive_policy {
                if client.current_work_mode_name().map_or(true, |name| name == mode_spec.work_mode.as_str()) {
                    let hop = if laser_mode { WorkMode::ChipScaleSpeckle } else { WorkMode::LaserLines };
                    ensure_running(&session.stop)?;
                    client.set_work_mode_by_name(hop.as_str(), hop)?;
                    thread::sleep(std::time::Duration::from_millis(spec.mode_switch_settle_ms));
                }
                ensure_running(&session.stop)?;
                client.set_int(PROP_LASER_EXPOSURE, cfg.exposure_us.max(PROP_EMITTER_DRIVE_MIN) as i32)?;
                ensure_running(&session.stop)?;
            }
            client.set_work_mode_by_name(&mode_spec.work_mode_name, mode_spec.work_mode)?;
        }
        thread::sleep(std::time::Duration::from_millis(spec.mode_switch_settle_ms));

        {
        let _guard = session.emitter_io.lock().unwrap();
        let mut init = vec![
            (85, 0),
            (81, 0),
            (PROP_SYNC_CONFIG, 0x4743_5000),
        ];
        if !drive_policy {
            init.push((PROP_LASER_STREAM_SYNC, 1));
        }
        init.extend([(160, 25), (161, 20)]);
        if drive_policy {
            init.extend([(PROP_ACCEL_ODR, 8), (PROP_ACCEL_FULL_SCALE, 2)]);
            init.extend(emitter_led_props(true, laser_mode, RingLedState::PulsatingGreen));
        } else {
            init.extend([
                (PROP_IR_LED_ENABLE, i32::from(enable_white_leds)),
                (PROP_BLUE_LASER_MODE, i32::from(enable_blue_markers)),
                (PROP_LASER_EXPOSURE, cfg.exposure_us as i32),
                (PROP_ACCEL_ODR, 8), (PROP_ACCEL_FULL_SCALE, 2),
                (PROP_WHITE_LED_LEVEL, i32::from(enable_white_leds)),
            ]);
        }
        for (prop, value) in init {
            ensure_running(&session.stop)?;
            client.set_int(prop, value)?;
        }
        #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
        if direct {
            ensure_running(&session.stop)?;
            bulk::initialize_off(&client, "after mode setup")?;
        }
        }

        if grey_trial {
            eprintln!("Raptor 1.5.9: experimental dual-GREY requested at {fps} Hz (ODS_RAPTOR_IR_TEST)");
        }
        drop(xu);
        let use_hid = cfg.enable_imu && spec.capabilities.has_imu;
        let open_hid = || {
            let path = dev.hidraw_path.as_ref()
                .ok_or_else(|| io::Error::other("HID IMU/buttons missing"))?;
            HidImu::open_readonly(path)
        };
        // Avoid opening hidraw under full stereo load or with UVC detached.
        let prepared_hid = if direct && use_hid {
            ensure_running(&session.stop)?;
            let start = Instant::now();
            let hid = open_hid()?;
            eprintln!("Raptor HID open before BULK: {:?}", start.elapsed());
            ensure_running(&session.stop)?;
            Some(hid)
        } else { None };
        let paths = if direct { Vec::new() } else { vec![(true, ir1_path), (false, ir2_path)] };
        let (ready_tx, ready_rx) = mpsc::channel();
        #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
        if direct { session.start_bulk(dev, ready_tx.clone(), cfg.gain)?; }

        for (ir1, path) in paths {
            let mut cam = V4l2Camera::open_streaming(&path)?;
            if !laser_mode && ir1 {
                let _ = cam.set_exposure_absolute(cfg.exposure_us.clamp(100, 3000));
            }
            if cfg.gain > 0 {
                let _ = cam.set_gain(cfg.gain);
            }
            // The 1.5.7 GREY result does not establish support on later firmware.
            let actual = cam.set_format(mode_spec.width, mode_spec.height, fourcc)?;
            if actual.width != mode_spec.width
                || actual.height != mode_spec.height
                || actual.pixelformat != fourcc
                || (grey_trial
                    && (actual.bytesperline != actual.width
                        || actual.sizeimage < actual.width * actual.height))
            {
                return Err(io::Error::other(
                    "Camera negotiated a different format than calibration requires",
                ));
            }
            let time_per_frame = cam.set_fps(fps)?;
            if grey_trial {
                let stream = if ir1 { 1 } else { 2 };
                eprintln!("GREY IR{stream}: V4L2 interval {}/{} s", time_per_frame.0, time_per_frame.1);
            }
            if reduced_trial {
                verify_trial_interval(time_per_frame)?;
            }
            let stop = Arc::clone(&session.stop);
            let health = Arc::clone(&session.health);
            let recorder = Arc::clone(&session.recorder);
            let tx = tx.clone();
            let ready = ready_tx.clone();
            let (w, h) = (mode_spec.width, mode_spec.height);
            let stream = if ir1 { 1 } else { 2 };
            let mut decoder = if laser_mode && fw == (1, 5, 9) && raptor_v4l_profile(
                &dev.info.driver_id,
                cfg.scan_mode,
                (actual.width, actual.height, fps),
                actual.pixelformat,
                time_per_frame,
            ) {
                cam.enable_raptor_metadata();
                if ir1 {
                    // Preserve the usual centroid estimator. Direct-USB profile-v3
                    // is not a V4L2 calibration or replay contract.
                    session.v4l_10bit = true;
                    IrDecoder::RaptorIr1
                } else {
                    IrDecoder::RaptorIr2(crate::transport::raptor_ir2::V4lDecoder::default())
                }
            } else {
                IrDecoder::Standard
            };
            // Both workers inherit the same requested rate.
            session.workers.push(thread::spawn(move || {
                let mut first = true;
                let mut cadence = Ir1Cadence::new(time_per_frame, fps);
                let result = cam.stream_recycling(&stop, |frame| {
                    let Some((gray8, low)) =
                        decode_ir(&recorder, &health, stream, frame, &mut decoder)
                    else {
                        return;
                    };
                    if first {
                        let _ = ready.send(());
                        first = false;
                    }
                    let packet = if ir1 {
                        let missing = cadence.observe(frame.timestamp_us);
                        if missing > 0 {
                            let mut h = health.lock().unwrap();
                            h.ir1_missing_estimate = h.ir1_missing_estimate.saturating_add(missing);
                        }
                        SessionPacket::Ir1 {
                            sequence: frame.sequence,
                            timestamp_us: frame.timestamp_us,
                            width: w,
                            height: h,
                            gray8,
                            is_laser_frame: laser_mode,
                        }
                    } else {
                        SessionPacket::Ir2 {
                            sequence: frame.sequence,
                            timestamp_us: frame.timestamp_us,
                            width: w,
                            height: h,
                            gray8,
                        }
                    };
                    if !send_packet(
                        &tx,
                        &health,
                        CameraPacket(packet, low, frame.uvc_pts),
                        Some((&recorder, stream, frame.sequence, frame.host_receipt_us)),
                    ) {
                        if ir1 {
                            health.lock().unwrap().ir1_gaps.retain(|(seq, us, _)|
                                (*seq, *us) != (frame.sequence, frame.timestamp_us));
                        }
                        decoder.reset();
                    }
                });
                if let Err(e) = result {
                    health.lock().unwrap().fatal_error = Some(format!("{}: {e}", path.display()));
                }
            }));
        }

        if stream_rgb {
            let path = dev
                .camera(CameraRole::Rgb)
                .ok_or_else(|| io::Error::other("RGB camera missing"))?
                .dev_path
                .clone();
            let cam = V4l2Camera::open_streaming(&path)?;
            let fmt = cam.set_format(1280, 800, FOURCC_YUYV)?;
            if fmt.width != 1280 || fmt.height != 800 || fmt.pixelformat != FOURCC_YUYV {
                return Err(io::Error::other(
                    "RGB camera negotiated an unexpected format",
                ));
            }
            cam.set_fps(30)?;
            let stop = session.stop.clone();
            let health = session.health.clone();
            let recorder = session.recorder.clone();
            let tx = tx.clone();
            let ready = ready_tx.clone();
            session.workers.push(thread::spawn(move || {
                let mut first = true;
                let result = cam.stream_recycling(&stop, |frame| {
                    let Some(rgb) = process_camera_frame(&recorder, &health, 3, frame, |f| {
                        packed_frame(f, 2).then(|| yuyv_to_rgb8(&f.data, 1280, 800))
                    }) else {
                        return;
                    };
                    let Some(rgb8) = rgb else {
                        reject_frame(
                            &recorder,
                            &health,
                            3,
                            frame.sequence,
                            frame.host_receipt_us,
                            1,
                        );
                        return;
                    };
                    if first {
                        let _ = ready.send(());
                        first = false;
                    }
                    send_packet(
                        &tx,
                        &health,
                        CameraPacket(SessionPacket::Rgb(RgbKeyframe {
                            width: 1280,
                            height: 800,
                            timestamp_us: frame.timestamp_us,
                            rgb8,
                        }), None, None),
                        Some((&recorder, 3, frame.sequence, frame.host_receipt_us)),
                    );
                });
                if let Err(e) = result {
                    health.lock().unwrap().fatal_error = Some(format!("RGB capture: {e}"));
                }
            }));
        }

        let expected_cams = 2 - usize::from(direct) + usize::from(stream_rgb);
        for got in 0..expected_cams {
            let deadline = Instant::now() + std::time::Duration::from_secs(5);
            loop {
                ensure_running(&session.stop)?;
                match ready_rx.recv_timeout(std::time::Duration::from_millis(25)) {
                    Ok(()) => break,
                    Err(mpsc::RecvTimeoutError::Timeout) if Instant::now() < deadline => continue,
                    Err(_) => {},
                }
                let fatal = session.health.lock().unwrap().fatal_error.clone();
                let detail = match fatal {
                    Some(err) => {
                        format!("Camera startup timed out ({got}/{expected_cams} ready): {err}")
                    }
                    None => format!(
                        "Camera startup timed out before first frame ({got}/{expected_cams} ready)"
                    ),
                };
                return Err(io::Error::other(detail));
            }
        }

        if !drive_policy {
            session.with_xu(|client| {
                client.set_int(PROP_ACCEL_ODR, 8)?;
                client.set_int(PROP_ACCEL_FULL_SCALE, 2)
            })?;
        }
        if !direct && cfg.gain > 0 {
            let _ = session.set_gain(cfg.gain);
        }

        if use_hid {
            let mut hid = match prepared_hid {
                Some(hid) => hid,
                None => open_hid()?,
            };
            #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
            let retirement = direct.then(|| session.bulk_control.clone());
            #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
            if direct {
                let mut buf = [0u8; 256];
                let n = bulk::drain_setup_hid(|| {
                    ensure_running(&session.stop)?;
                    hid.read_packet_timeout(&mut buf, 0).map(|p| p.is_some())
                })?;
                eprintln!("Raptor HID pre-roll reports: {n}");
            }
            let stop = Arc::clone(&session.stop);
            let health = Arc::clone(&session.health);
            let recorder = Arc::clone(&session.recorder);
            session.workers.push(thread::spawn(move || {
                let mut buf = [0u8; 256];
                let mut sequence = 0u32;
                while !stop.load(Ordering::Relaxed) {
                    match hid.read_packet_timeout(&mut buf, 50) {
                        Ok(Some(n)) => {
                            let host_receipt_us = monotonic_us();
                            record(
                                &recorder,
                                &health,
                                CaptureRecord {
                                    kind: 4,
                                    width: 0,
                                    height: 0,
                                    fourcc: u32::from_le_bytes(*b"HID1"),
                                    sequence,
                                    timestamp_us: host_receipt_us,
                                    payload: buf[..n].to_vec(),
                                },
                            );

                            if let Some(ev) = ButtonEvent::decode_raw(&buf[..n]) {
                                let _ = button_tx.send((ev, Instant::now()));
                            }
                            for sample in ImuSample::decode_batch(&buf[..n]) {
                                send_packet(&imu_tx, &health, SessionPacket::Imu(sample), Some((&recorder, 4, sequence, host_receipt_us)));
                            }
                            sequence = sequence.wrapping_add(1);
                        }
                        Ok(None) => {}
                        Err(e) => {
                            health.lock().unwrap().fatal_error = Some(format!("HID capture: {e}"));
                            if direct { stop.store(true, Ordering::Release); }
                            break;
                        }
                    }
                }
                // The worker has stopped producing records. Only the inert descriptor
                // crosses into guarded cleanup, never the reader or the recorder.
                #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
                if let Some(ctrl) = retirement.as_ref().and_then(|c| c.get()) {
                    *ctrl.retired_hid.lock().unwrap_or_else(|e| e.into_inner()) = Some(hid);
                }
            }));
        }

        session.set_emitter_state(if cfg.start_armed {
            EmitterState::ArmedPreview
        } else {
            EmitterState::Scanning
        })?;
        #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
        if let Some(packets) = session.bulk_packets.as_ref() {
            ensure_running(&session.stop)?;
            packets.begin_delivery(monotonic_us());
        }
        Ok(session)
    }

    fn with_xu<T>(&self, f: impl FnOnce(&OrbbecXuClient<'_>) -> io::Result<T>) -> io::Result<T> {
        let _guard = self.emitter_io.lock().unwrap();
        ensure_running(&self.stop)?;
        #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
        if let Some(ctrl) = self.bulk_control.get() { return f(&ctrl.client()); }
        let xu = XuHandle::open(&self.ir1_dev_path)?;
        let client = OrbbecXuClient::with_unit(&xu, self.xu_unit_id);
        f(&client)
    }

    fn emitter_commands(&self, state: EmitterState, sync_changed: bool) -> Vec<(u32, i32)> {
        let active = state != EmitterState::PausedOff;
        let laser = active && self.work_mode == WorkMode::LaserLines;
        if self.drive_policy {
            let ring = match state {
                EmitterState::Scanning if laser => RingLedState::StaticBlue,
                EmitterState::Scanning => RingLedState::StaticLightBlue,
                _ => RingLedState::StaticGreen,
            };
            let mut props = emitter_led_props(active, laser, ring).to_vec();
            props.push((PROP_LASER_ENABLE_V14, i32::from(laser)));
            return props;
        }
        let white_lvl = if active && self.work_mode != WorkMode::LaserLines {
            i32::from(self.white_led_level.load(Ordering::Relaxed).min(4))
        } else {
            0
        };
        // FW gating: the legacy laser-enable prop (239) is the pre-1.5 switch. On FW 1.5+
        // only the owner's PROP_LASER_ENABLE_V14 (152) is written — deprecated props are
        // never sent to newer firmware, and 1.4.x keeps its verified dual-write behavior.
        let write_legacy_laser = self.fw < (1, 5, 0);
        [
            (PROP_WHITE_LED_LEVEL, white_lvl),
            (PROP_IR_LED_ENABLE, i32::from(white_lvl > 0)),
            (
                PROP_BLUE_LASER_MODE,
                i32::from(active && self.enable_blue_markers),
            ),
            (PROP_LASER_STREAM_SYNC, i32::from(active)),
            (PROP_EMITTER_ENABLE, i32::from(active)),
            (PROP_LASER_ENABLE_V14, i32::from(laser)),
            (PROP_LASER_STROBE, i32::from(laser)),
            // Keep prop 183 = 0 so the ring LED stays static (1 enables fast flashing)
            (PROP_BUTTON_LED, 0),
            (
                PROP_LED_LEVEL,
                match state {
                    EmitterState::Scanning if laser => RingLedState::StaticBlue,
                    EmitterState::Scanning => RingLedState::StaticLightBlue,
                    _ => RingLedState::StaticGreen,
                } as i32,
            ),
        ]
        .into_iter()
        .chain(if write_legacy_laser {
            Some((PROP_LASER_ENABLE, i32::from(laser)))
        } else {
            None
        })
        // Redundant mid-stream sync writes disrupt FW 1.4.8 IR1 DMA line phase.
        .filter(|(prop, _)| *prop != PROP_LASER_STREAM_SYNC || sync_changed)
        .collect()
    }

    fn queue_control(&self, command: UsbCtrlCmd) -> io::Result<()> {
        self.ctrl_tx.try_send(command).map_err(|error| {
            let kind = match error {
                mpsc::TrySendError::Full(_) => io::ErrorKind::WouldBlock,
                mpsc::TrySendError::Disconnected(_) => io::ErrorKind::BrokenPipe,
            };
            let message = format!("USB control queue: {error}");
            self.health.lock().unwrap().recording_error.get_or_insert(message.clone());
            io::Error::new(kind, message)
        })
    }
}

/// Emitter / illumination property table applied at work-mode entry and on every
/// emitter state change.
///
/// Re-derived 2026-12-08 from a fresh decompilation of the official app's
/// `lib_orbbec_scan.dll` (Ghidra) plus live wire verification on FW 1.5.7 — see
/// `docs/protocol/raptor-emitter-policy.md` for the full evidence chain:
/// - **Official scan-mode config sequence** (`configScanMode`): write SDK bool
///   properties 38/39/77/139 = 1, stop both depth sensors, then switch the depth
///   work mode by name (prop 1043 via the prop-4037 mode list). **The firmware
///   clears the laser emitter props on every work-mode switch** (live: 158/151/2020
///   read back 0 right after a switch; prop 3 persists) — emitters must be
///   (re)armed strictly after the mode switch, which session init + this table do.
/// - **A real mode transition re-initialises the emitter subsystem**: after an
///   emitter teardown or a stale same-mode state, writing 158 = 1 reads back armed
///   but never projects (live A/B 2026-12-08). `start_session` therefore guarantees
///   a real transition (hop via another mode when already at the target) before
///   arming. Transitions also heal the residue of harmful mid-session writes
///   (live: 157/2026 poisoning recovers after a transition).
/// - **Official stream start** (`RaptorSerialDeviceHandle::startStream`): sets the
///   Pioneer IR frame light type of IR sensors 6/7 to 0xffff (auto); no further
///   XU emitter writes — consistent with firmware owning the speckle pattern.
/// - **Blue-laser work mode**: prop 158 (7-line pattern) + prop 151 (strobe) ON,
///   NIR emitter (prop 3) OFF. The combined emitter drive (prop 2026) is written
///   ONCE, before the final work-mode switch — never mid-session (see below).
/// - **NIR work modes** (Chip Scale / Sensor Binned): prop 3 ON while scanning
///   (live: 7298 px >100 at drive 2403 vs 1818 with prop 3 off); 151/157/158 OFF.
///   Prop 2026 also scales NIR speckle brightness — the same floor applies.
/// - **Props 192/239 stay 0**: a live probe (2026-12-08) showed they produce no
///   emission visible to the IR sensors (white/aux fill for the RGB path); the
///   official app keeps them off in laser-mode steady state.
/// - **Prop 157 must NEVER be written once the sync config (prop 5) is applied**:
///   a 157=0 write after the base props permanently collapses laser output to
///   ~10% (live L2/L6), and 157=0 + 3=0 together kill projection outright
///   (M1/M3: 266 px vs 10600). A 157 pulse (157=1 → hold → 157=0) kills it even
///   harder (T2q: 277 px). The flood stays at its firmware default (0); RGB
///   keyframes use ambient light, exactly like the official app.
/// - **Prop 2026 must be written before the final work-mode switch, never
///   mid-session**: any 2026 write after the base props are applied re-latches
///   the emitter subsystem and permanently dims the laser to ~22% (live Q1-Q3,
///   R1q/R2q, S2q), regardless of value or re-arm toggles. A sub-1600 value
///   latches the emitters fully dead until the next transition (R3q/R6q).
///   `start_session` writes it pre-switch; auto-exposure never writes it in
///   laser mode; the TUI brightness keys are the only mid-session writer and
///   clamp to `PROP_EMITTER_DRIVE_MIN`.
/// - Ring/button LEDs: we keep the ring static (183 = 0) and drive 164 from the
///   emitter state.
fn emitter_led_props(active: bool, laser: bool, ring: RingLedState) -> [(u32, i32); 6] {
    [
        (PROP_BLUE_LASER_MODE, i32::from(laser)),
        (PROP_ACCEL_SWITCH, i32::from(active)),
        (PROP_EMITTER_ENABLE, i32::from(active && !laser)),
        (PROP_LASER_STROBE, i32::from(laser)),
        // Keep prop 183 = 0 so the ring LED stays static (1 enables fast flashing)
        (PROP_BUTTON_LED, 0),
        (PROP_LED_LEVEL, ring as i32),
    ]
}

impl ScannerSession for OrbbecSession {
    fn request_temperature(&self, reply: mpsc::SyncSender<io::Result<Vec<u8>>>) -> io::Result<()> {
        self.queue_control(UsbCtrlCmd::Temperature(reply))
    }
    fn precision_geometry(&self) -> Option<crate::traits::PrecisionGeometry> {
        #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
        if let Some(bulk) = &self.bulk_packets {
            return bulk.geometry;
        }
        None
    }
    fn v4l2_10bit(&self) -> bool {
        self.v4l_10bit
    }
    fn enable_ir1_recovery(&self) {
        if self.v4l_10bit { self.health.lock().unwrap().ir1_recovery_enabled = true; }
    }
    fn ir1_gap(&self, seq: u32, us: i64) -> Option<std::ops::Range<usize>> {
        self.health.lock().unwrap().ir1_gaps.iter().rev()
            .find(|f| f.0 == seq && f.1 == us).map(|f| f.2.clone())
    }
    fn v4l2_pts(&self, stream: u8, sequence: u32, timestamp_us: i64) -> Option<u32> {
        let eye = usize::from(stream.checked_sub(1)?);
        self.v4l.borrow().frames.get(eye)?.iter().rev()
            .find(|f| f.sequence == sequence && f.timestamp_us == timestamp_us)?.pts
    }

    fn take_ir1_precision(&self, sequence: u32, timestamp_us: i64) -> Option<Vec<u8>> {
        #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
        if let Some(bulk) = &self.bulk_packets {
            return bulk.take_precision(sequence, timestamp_us);
        }
        self.v4l.borrow_mut().frames[0].iter_mut().rev()
            .find(|f| f.sequence == sequence && f.timestamp_us == timestamp_us)?
            .low.take()
    }

    fn try_recv_timed(&self) -> Option<(SessionPacket, Instant)> {
        ensure_running(&self.stop).ok()?;
        if let Ok((button, queued)) = self.buttons.try_recv() {
            return Some((SessionPacket::Button(button), queued));
        }
        if let Ok(imu) = self.imu_rx.try_recv() {
            return Some(imu);
        }
        #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
        if let Some(pkt) = self.bulk_packets.as_ref().and_then(bulk::Packets::next) { return Some(pkt); }
        let (packet, queued) = self.rx.try_recv().ok()?;
        Some((self.v4l.borrow_mut().deliver(packet), queued))
    }

    fn set_emitter_state(&self, state: EmitterState) -> io::Result<()> {
        let active = state != EmitterState::PausedOff;
        self.with_xu(|client| {
            let sync_changed = self.stream_synced.load(Ordering::Acquire) != active;
            for (prop, value) in self.emitter_commands(state, sync_changed) {
                ensure_running(&self.stop)?;
                if let Err(e) = emitter_result(prop, client.set_int(prop, value)) {
                    client.stop_emitters();
                    // Shutdown also clears stream sync. A retry must restore it.
                    self.stream_synced.store(false, Ordering::Release);
                    return Err(e);
                }
            }
            self.stream_synced.store(active, Ordering::Release);
            Ok(())
        })
    }

    fn fixed_laser_drive(&self) -> bool {
        self.drive_policy && self.work_mode == WorkMode::LaserLines
    }

    fn set_exposure_us(&self, exposure_us: u32) -> io::Result<()> {
        self.queue_control(UsbCtrlCmd::ExposureUs(exposure_us))
    }

    fn set_gain(&self, gain: u32) -> io::Result<()> {
        self.queue_control(UsbCtrlCmd::Gain(gain))
    }

    fn control_settle_until_us(&self) -> i64 {
        self.ctrl_settle_until_us.load(Ordering::Acquire)
    }

    fn set_laser_enabled(&self, enabled: bool) -> io::Result<()> {
        // Prop 158 gates the 7-line blue laser pattern on FW 1.5.7; FW 1.4.8
        // also requires prop 152 (ignore status=0x0002 when unsupported).
        // Prop 239 is the aux enable (handled by `emitter_led_props`).
        self.with_xu(|c| {
            // Legacy prop only on pre-1.5 firmware (FW gating — see set_emitter_state).
            let mut result = Ok(());
            for (prop, value) in [
                (PROP_LASER_ENABLE, i32::from(enabled)),
                (PROP_LASER_ENABLE_V14, i32::from(enabled)),
                (PROP_LASER_STROBE, i32::from(enabled)),
                (PROP_BLUE_LASER_MODE, i32::from(if self.drive_policy { enabled } else { self.enable_blue_markers })),
            ] {
                if prop == PROP_LASER_ENABLE && self.fw >= (1, 5, 0) {
                    continue;
                }
                // On disable, attempt every write but retain the first error.
                result = result.and(emitter_result(prop, c.set_int(prop, value)));
                if enabled && result.is_err() {
                    break;
                }
            }
            result
        })
    }

    fn set_led_level(&self, level: u8) -> io::Result<()> {
        self.queue_control(UsbCtrlCmd::LedLevel(level.min(6)))
    }

    fn set_white_led_level(&self, level: u8) -> io::Result<()> {
        if self.drive_policy {
            return if level == 0 { Ok(()) } else { Err(io::Error::other("Flood control unavailable on FW 1.5.7")) };
        }
        if self.work_mode == WorkMode::LaserLines && level > 0 {
            return Err(io::Error::new(io::ErrorKind::InvalidInput,
                "White/IR flood illumination is disabled in blue laser modes; RGB capture remains available"));
        }
        let clamped = level.min(4);
        self.queue_control(UsbCtrlCmd::WhiteLedLevel(clamped))?;
        self.white_led_level.store(clamped, Ordering::Relaxed);
        Ok(())
    }

    fn set_record_sink(&self, sink: Option<RecordSink>) {
        self.set_record_batch_sink(sink.map(|mut writer| -> RecordBatchSink {
            Box::new(move |batch| batch.into_iter().try_for_each(&mut writer))
        }));
    }

    fn set_record_batch_sink(&self, sink: Option<RecordBatchSink>) {
        *self.recorder.lock().unwrap() = sink;
    }

    fn health(&self) -> SessionHealth {
        self.health.lock().unwrap().clone()
    }

    fn stop(&mut self) {
        if std::mem::replace(&mut self.finalized, true) { return; }
        self.stop.store(true, Ordering::Release);
        let _ = self.ctrl_tx.try_send(UsbCtrlCmd::Stop);
        let stop_start = Instant::now();
        for handle in self.workers.drain(..) {
            let name = handle.thread().name().unwrap_or("HID/video").to_owned();
            let start = Instant::now();
            if handle.join().is_err() {
                self.health.lock().unwrap().fatal_error.get_or_insert("Capture worker panicked".into());
            }
            eprintln!("Capture stop: {name} join={:?}, elapsed={:?}", start.elapsed(), stop_start.elapsed());
        }
        #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
        if let Some(ctrl) = self.bulk_control.get() {
            match ctrl.shutdown() {
                Ok(()) => self.emitter_off_confirmed.store(true, Ordering::Release),
                Err(e) => self.health.lock().unwrap().fatal_error = Some(format!("Emitter shutdown not confirmed: {e}; Scanner sofort von der Stromversorgung trennen!")),
            }
            self.bulk_packets.take();
            bulk::release(std::mem::take(&mut self.bulk_control));
            eprintln!("Raptor stop after release wait: {:?}", stop_start.elapsed());
            self.set_record_sink(None);
            return;
        }
        if !self.emitter_off_confirmed.load(Ordering::Acquire) {
            let shutdown = XuHandle::open(&self.ir1_dev_path)
                .and_then(|xu| OrbbecXuClient::with_unit(&xu, self.xu_unit_id).try_stop_emitters());
            match shutdown {
                Ok(()) => self.emitter_off_confirmed.store(true, Ordering::Release),
                Err(e) => self.health.lock().unwrap().fatal_error = Some(format!("Emitter shutdown not confirmed: {e}")),
            }
        }
        // Reset hardware stream sync after V4L2 STREAMOFF so the next session starts with a
        // clean MX6600 IR1 line phase instead of inheriting a wrapped DMA readout offset.
        if let Ok(xu) = XuHandle::open(&self.ir1_dev_path) {
            let _ =
                OrbbecXuClient::with_unit(&xu, self.xu_unit_id).set_int(PROP_LASER_STREAM_SYNC, 0);
        }
        self.set_record_sink(None);
        if self.emitter_off_confirmed.load(Ordering::Acquire) {
            eprintln!("Capture transport workers joined; emitter-off commands acknowledged");
        }
    }
}

impl Drop for OrbbecSession {
    fn drop(&mut self) {
        self.stop();
    }
}

fn cstr(b: &[u8]) -> String {
    let end = b.iter().position(|&c| c == 0).unwrap_or(b.len());
    String::from_utf8_lossy(&b[..end]).trim().to_string()
}

/// Sibling Creality/Orbbec scanner specs loaded from the static device profiles file
/// (`profiles/orbbec_scanners.toml`). All sibling models are gated with `verified: false`
/// (read-only USB discovery & probing only) until verified on live hardware.
pub fn creality_sibling_specs() -> Vec<OrbbecScannerSpec> {
    crate::profiles::load_builtin_orbbec_specs()
        .into_iter()
        .filter(|spec| spec.driver_id != "creality-raptor")
        .collect()
}

// FW 1.5.9 production A/B/A: starting continuous RGB suppresses IR1 laser stripes
// and corrupts IR2 even with flood off. Mechanism unknown; reject, never silently omit.
fn rgb_capture_policy(mode: WorkMode, requested: bool, tracking: TrackingMode, available: bool) -> io::Result<(bool, bool)> {
    let rgb = requested || tracking == TrackingMode::Texture;
    if mode == WorkMode::LaserLines && rgb {
        return Err(io::Error::new(io::ErrorKind::Unsupported,
            "RGB unavailable in LaserLines: continuous RGB startup suppresses laser stripes/corrupts IR on tested Raptor FW 1.5.9; request enable_rgb=false and non-Texture tracking (capture remains RGB MISSING/incomplete)"));
    }
    Ok((rgb && mode != WorkMode::LaserLines, rgb && available))
}

#[cfg(test)]
mod tests {
    #[test]
    fn blue_rgb_capture_is_rejected_after_hardware_disproved_passive_rgb_hypothesis() {
        let specs = crate::profiles::load_builtin_orbbec_specs();
        for mode in [ScanMode::BlueLaser7Line, ScanMode::BlueLaserCrossLines] {
            let modes: Vec<_> = specs.iter().filter_map(|s| s.mode_spec(mode)).collect();
            assert!(!modes.is_empty());
            for m in modes { assert_eq!(m.work_mode, WorkMode::LaserLines); }
        }
        for tracking in [TrackingMode::Marker, TrackingMode::Texture] {
            // Replaces the old passive-RGB assertion: real FW 1.5.9 A/B/A
            // disproved compatibility even with both flood properties off.
            let error = rgb_capture_policy(WorkMode::LaserLines, true, tracking, true).unwrap_err();
            assert_eq!(error.kind(), io::ErrorKind::Unsupported);
            assert!(error.to_string().contains("RGB unavailable"));
        }
        assert!(rgb_capture_policy(WorkMode::LaserLines, false, TrackingMode::Texture, true).is_err());
        assert_eq!(rgb_capture_policy(WorkMode::LaserLines, false, TrackingMode::Marker, true).unwrap(), (false, false));
    }

    use super::*;
    use crate::transport::orbbec_xu::{PROP_AUX_ENABLE, PROP_AUX_LEVEL, PROP_IR_LED_ENABLE};

    /// The emitter table must match the official CrealityScan LED policy observed
    /// on the wire (usbmon trace 2026-12-06) plus the live write-safety rules from
    /// the 2026-12-08 sweep: laser mode = 158+151 on / 3 off; NIR mode = 3 on /
    /// rest off. Prop 157 must be ABSENT: writing it after the sync config
    /// permanently collapses laser output (10%, or dead together with 3=0).
    /// Props 192/239 are deliberately absent: inert for illumination on FW 1.5.7
    /// (live emitter probe 2026-12-08) and 0 in every official steady state.
    #[test]
    fn emitter_led_props_match_official_policy() {
        let get = |table: [(u32, i32); 6], prop: u32| {
            table
                .iter()
                .find(|(id, _)| *id == prop)
                .map(|(_, v)| *v)
        };

        // Blue-laser scanning.
        let laser = emitter_led_props(true, true, RingLedState::StaticBlue);
        assert_eq!(get(laser, PROP_BLUE_LASER_MODE), Some(1));
        assert_eq!(get(laser, PROP_LASER_STROBE), Some(1));
        assert_eq!(get(laser, PROP_EMITTER_ENABLE), Some(0));
        assert_eq!(get(laser, PROP_ACCEL_SWITCH), Some(1));
        assert_eq!(get(laser, PROP_BUTTON_LED), Some(0));
        // 157 must NEVER be written post-sync-config (kills/dims the laser).
        assert!(get(laser, PROP_IR_LED_ENABLE).is_none());
        // 192/239 must not be written by the steady-state table.
        assert!(get(laser, PROP_AUX_LEVEL).is_none());
        assert!(get(laser, PROP_AUX_ENABLE).is_none());

        // NIR scanning (Chip Scale / Sensor Binned).
        let nir = emitter_led_props(true, false, RingLedState::StaticLightBlue);
        assert_eq!(get(nir, PROP_EMITTER_ENABLE), Some(1));
        assert_eq!(get(nir, PROP_BLUE_LASER_MODE), Some(0));
        assert_eq!(get(nir, PROP_LASER_STROBE), Some(0));
        assert!(get(nir, PROP_IR_LED_ENABLE).is_none());

        // Paused: every emitter off.
        let off = emitter_led_props(false, false, RingLedState::StaticGreen);
        assert_eq!(get(off, PROP_EMITTER_ENABLE), Some(0));
        assert_eq!(get(off, PROP_BLUE_LASER_MODE), Some(0));
        assert_eq!(get(off, PROP_ACCEL_SWITCH), Some(0));
    }

    #[test]
    fn incompatible_rgb_is_rejected_before_missing_camera_or_xu_open_offline() {
        // No camera nodes or usable transport: an attempted open would fail differently.
        let spec = crate::profiles::load_builtin_orbbec_specs().into_iter()
            .find(|s| s.driver_id == "creality-raptor").unwrap();
        let dev = DiscoveredScanner {
            info: scan_api::DiscoveredScannerInfo {
                id: scan_api::ScannerId("offline-no-hardware".into()), driver_id:spec.driver_id.clone(),
                product_name:"offline".into(), usb_speed_mbps:String::new(), verified:true,
                capabilities:spec.capabilities.clone(),
            },
            usb: UsbDeviceInfo { vid:0, pid:0, bus_num:0, dev_num:0, speed_mbps:String::new(),
                manufacturer:String::new(), product:String::new(), serial:None, sysfs_dir:PathBuf::new(),
                video_nodes:vec![], hid_nodes:vec![] },
            cameras:vec![], hidraw_path:None, firmware_version:"1.5.9".into(),
            hardware_version:String::new(), sdk_version:String::new(),
        };
        for mode in spec.modes.iter().filter(|m| m.work_mode == WorkMode::LaserLines).map(|m| m.scan_mode) {
            let cfg = SessionConfig { scan_mode:mode, enable_rgb:true, ..Default::default() };
            let error = match OrbbecSession::start(&dev, &spec, spec.mode_spec(mode).unwrap(), cfg, Arc::new(AtomicBool::new(false))) {
                Err(error) => error, Ok(_) => panic!("incompatible config accepted"),
            };
            assert_eq!(error.kind(), io::ErrorKind::Unsupported);
            assert!(error.to_string().contains("RGB unavailable"));
        }
    }

    fn offline_session(mode: WorkMode) -> (OrbbecSession, mpsc::Receiver<UsbCtrlCmd>) {
        let (ctrl_tx, ctrl_rx) = mpsc::sync_channel(4);
        let (_, imu_rx) = mpsc::channel();
        let (_, rx) = mpsc::channel();
        let (_, buttons) = mpsc::channel();
        (OrbbecSession {
            #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
            bulk_control: Default::default(),
            #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
            bulk_packets: None,
            stop: Arc::new(AtomicBool::new(false)), finalized: true, emitter_io: Default::default(),
            emitter_off_confirmed: Default::default(), ir1_dev_path:PathBuf::new(), xu_unit_id:0,
            work_mode:mode, fw:(1,5,9), drive_policy:false, enable_blue_markers:true,
            white_led_level:Arc::new(AtomicU8::new(4)), stream_synced:AtomicBool::new(false),
            v4l: Default::default(),
            v4l_10bit: false,
            imu_rx, rx, buttons, ctrl_tx, ctrl_settle_until_us:Arc::new(AtomicI64::new(0)),
            workers:vec![], health:Arc::new(Mutex::new(SessionHealth::default())),
            recorder:Arc::new(Mutex::new(None)),
        }, ctrl_rx)
    }

    #[test]
    fn ir1_cadence_uses_negotiated_seconds_per_frame_without_rounding_fps() {
        let mut cadence = Ir1Cadence::new((1, 25), 50);
        assert_eq!(cadence.observe(1_000_000), 0);
        assert_eq!(cadence.observe(1_040_000), 0);
        assert_eq!(cadence.observe(1_120_000), 1);

        let mut fractional = Ir1Cadence::new((1001, 30_000), 30);
        assert_eq!(fractional.observe(1_000_000), 0);
        assert_eq!(fractional.observe(1_050_000), 0);
        assert_eq!(fractional.observe(1_100_050), 1);

        for invalid in [(0, 25), (1, 0)] {
            let mut fallback = Ir1Cadence::new(invalid, 50);
            assert_eq!(fallback.observe(1_000_000), 0);
            assert_eq!(fallback.observe(1_040_000), 1);
        }
    }

    #[test]
    fn ir1_cadence_does_not_count_a_clock_regression_as_a_gap_on_recovery() {
        let mut cadence = Ir1Cadence::new((1, 50), 50);
        assert_eq!(cadence.observe(1_000_000), 0);
        assert_eq!(cadence.observe(100_000), 0);
        assert_eq!(cadence.observe(1_020_000), 0);
    }

    #[test]
    fn ir1_cadence_counts_missing_intervals_not_fragment_buffers() {
        let mut cadence = Ir1Cadence::new((1, 50), 50);
        assert_eq!(cadence.observe(9059955696), 0);
        // Only decoded frames advance the clock. 38 rejected buffers in between.
        assert_eq!(cadence.observe(9060015716), 2);
        assert_eq!(cadence.observe(9060035716), 0);
        assert_eq!(cadence.observe(9060075727), 1);
        assert_eq!(cadence.observe(9060075727), 0);
        assert_eq!(cadence.observe(0), 0);
        assert_eq!(cadence.observe(9123456789), 0);
    }

    #[test]
    fn cancelled_session_neither_drains_old_controls_nor_reopens_emitter_io() {
        let (session, rx) = offline_session(WorkMode::LaserLines);
        session.set_exposure_us(1200).unwrap();
        session.stop.store(true, Ordering::Release);
        assert!(await_usb_control(&rx, &session.stop).is_none());
        assert!(matches!(rx.try_recv(), Ok(UsbCtrlCmd::ExposureUs(1200))));
        let error = session.set_emitter_state(EmitterState::Scanning).unwrap_err();
        assert_eq!(error.kind(), io::ErrorKind::Interrupted);
        assert!(session.try_recv_timed().is_none());
    }

    #[test]
    fn upstream_drive_policy_is_separate_from_marker_override_and_never_queues_flood() {
        let (mut session, rx) = offline_session(WorkMode::LaserLines);
        session.enable_blue_markers = false;
        assert!(!session.fixed_laser_drive());
        assert!(session.emitter_commands(EmitterState::Scanning, false).contains(&(PROP_BLUE_LASER_MODE, 0)));
        session.fw = (1, 5, 7);
        session.drive_policy = true;
        assert!(session.fixed_laser_drive());
        session.set_white_led_level(0).unwrap();
        assert!(session.set_white_led_level(2).is_err());
        assert!(rx.try_recv().is_err());
        for state in [EmitterState::Scanning, EmitterState::PausedOff] {
            let plan = session.emitter_commands(state, true);
            assert!(!plan.iter().any(|(p, _)| matches!(*p, PROP_IR_LED_ENABLE | PROP_LASER_EXPOSURE | PROP_AUX_ENABLE)));
            let on = i32::from(state == EmitterState::Scanning);
            assert!(plan.contains(&(PROP_BLUE_LASER_MODE, on)));
            assert!(plan.contains(&(PROP_LASER_STROBE, on)));
            assert!(plan.contains(&(PROP_EMITTER_ENABLE, 0)));
        }
    }

    #[test]
    fn blue_emitter_plan_preserves_laser_but_never_floods_on_arm_or_resume() {
        let (mut session, _rx) = offline_session(WorkMode::LaserLines);
        for fw in [(1,4,8), (1,5,9)] {
            session.fw = fw;
            for state in [EmitterState::ArmedPreview, EmitterState::Scanning, EmitterState::PausedOff] {
                for changed in [false, true] {
                    let cmds = session.emitter_commands(state, changed);
                    let active = state != EmitterState::PausedOff;
                    for prop in [PROP_WHITE_LED_LEVEL, PROP_IR_LED_ENABLE] {
                        assert!(cmds.contains(&(prop, 0)), "blue flood must remain off, including stale requested level");
                    }
                    for prop in [PROP_LASER_ENABLE_V14, PROP_LASER_STROBE, PROP_BLUE_LASER_MODE] {
                        assert!(cmds.contains(&(prop, i32::from(active))));
                    }
                    assert_eq!(cmds.iter().any(|(p,_)| *p == PROP_LASER_STREAM_SYNC), changed);
                    assert_eq!(cmds.iter().any(|(p,_)| *p == PROP_LASER_ENABLE), fw < (1,5,0));
                }
            }
        }
    }

    #[test]
    fn blue_manual_white_level_is_rejected_without_queueing_or_state_change() {
        let (session, rx) = offline_session(WorkMode::LaserLines);
        assert_eq!(session.set_white_led_level(2).unwrap_err().kind(), io::ErrorKind::InvalidInput);
        assert!(rx.try_recv().is_err());
        assert_eq!(session.white_led_level.load(Ordering::Relaxed), 4);
        session.set_white_led_level(0).unwrap();
        assert!(matches!(rx.try_recv().unwrap(), UsbCtrlCmd::WhiteLedLevel(0)));
    }

    #[test]
    fn nir_rgb_and_texture_keep_existing_flood_and_manual_control_behavior() {
        for mode in [WorkMode::ChipScaleSpeckle, WorkMode::SensorBinnedSpeckle] {
            assert_eq!(rgb_capture_policy(mode, true, TrackingMode::Marker, true).unwrap(), (true, true));
            assert_eq!(rgb_capture_policy(mode, false, TrackingMode::Texture, true).unwrap(), (true, true));
            assert_eq!(rgb_capture_policy(mode, false, TrackingMode::Marker, true).unwrap(), (false, false));
            assert_eq!(rgb_capture_policy(mode, true, TrackingMode::Marker, false).unwrap(), (true, false));
            let (session, rx) = offline_session(mode);
            session.set_white_led_level(3).unwrap();
            assert!(matches!(rx.try_recv().unwrap(), UsbCtrlCmd::WhiteLedLevel(3)));
            for state in [EmitterState::ArmedPreview, EmitterState::Scanning, EmitterState::PausedOff] {
                let cmds = session.emitter_commands(state, true);
                let active = state != EmitterState::PausedOff;
                assert!(cmds.contains(&(PROP_WHITE_LED_LEVEL, if active {3} else {0})));
                assert!(cmds.contains(&(PROP_IR_LED_ENABLE, i32::from(active))));
                assert!(cmds.contains(&(PROP_LASER_ENABLE_V14, 0)));
                assert!(cmds.contains(&(PROP_LASER_STROBE, 0)));
            }
        }
    }

    #[test]
    fn asynchronous_control_write_failure_invalidates_capture_without_hiding_cause() {
        let health = Mutex::new(SessionHealth::default());
        assert!(!control_result(&health, "IR2 gain", Err(io::Error::other("injected ioctl failure"))));
        assert!(control_result(&health, "IR1 gain", Ok(())));
        assert!(!control_result(&health, "IR1 exposure", Err(io::Error::other("second failure"))));
        let error = health.lock().unwrap().recording_error.clone().unwrap();
        assert!(error.contains("IR2 gain") && error.contains("injected ioctl failure"));
        assert!(!error.contains("second failure"));
    }

    #[test]
    fn full_control_queue_is_visible_in_return_value_and_capture_health() {
        let (ctrl_tx, _ctrl_rx) = mpsc::sync_channel(1);
        let (_, imu_rx) = mpsc::channel();
        let (_, rx) = mpsc::channel();
        let (_, buttons) = mpsc::channel();
        let session = OrbbecSession {
            #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
            bulk_control: Default::default(),
            #[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
            bulk_packets: None,
            // Prevent Drop from issuing any hardware calls in this offline fixture.
            stop: Arc::new(AtomicBool::new(false)), finalized: true, emitter_io: Default::default(),
            emitter_off_confirmed: Default::default(), ir1_dev_path:PathBuf::new(), xu_unit_id:0,
            work_mode:WorkMode::ChipScaleSpeckle, fw:(1,5,9), drive_policy:false, enable_blue_markers:false,
            white_led_level:Arc::new(AtomicU8::new(0)), stream_synced:AtomicBool::new(false),
            v4l: Default::default(),
            v4l_10bit: false,
            imu_rx, rx, buttons, ctrl_tx, ctrl_settle_until_us:Arc::new(AtomicI64::new(0)),
            workers:vec![], health:Arc::new(Mutex::new(SessionHealth::default())),
            recorder:Arc::new(Mutex::new(None)),
        };
        session.set_exposure_us(1000).unwrap();
        for result in [session.set_exposure_us(2000), session.set_gain(5), session.set_led_level(3), session.set_white_led_level(2)] {
            assert_eq!(result.unwrap_err().kind(), io::ErrorKind::WouldBlock);
        }
        assert_eq!(session.white_led_level.load(Ordering::Relaxed), 0, "rejected command must not change accepted state");
        assert!(session.health().recording_error.unwrap().contains("control queue"));
    }

    #[test]
    fn grey30_requires_both_negotiated_rates_and_rejects_silent_fallback() {
        assert_eq!(trial_fps(false, true, 50), 50);
        assert_eq!(trial_fps(true, false, 50), 50);
        assert_eq!(trial_fps(true, true, 50), 30);
        assert_eq!(trial_fps(true, true, 25), 25);
        assert!(verify_trial_interval((1, 30)).is_ok());
        assert!(verify_trial_interval((333333, 10_000_000)).is_ok());
        for rate in [(0, 0), (0, 30), (1, 0), (1, 50), (1, 25)] {
            assert!(verify_trial_interval(rate).is_err());
        }
    }

    #[test]
    fn grey_ab_only_changes_raptor_159_laser_transport_on_request() {
        let choose = |fw, name, test| ir_format(true, fw, name, (1920, 1200), test);
        let r = "creality-raptor";
        assert_eq!(choose((1, 5, 9), r, false), FOURCC_MJPG);
        assert_eq!(choose((1, 5, 9), r, true), FOURCC_GREY);
        assert_eq!(choose((1, 5, 7), r, false), FOURCC_GREY);
        assert_eq!(choose((1, 4, 8), r, true), FOURCC_MJPG);
        assert_eq!(choose((1, 5, 9), "other", true), FOURCC_MJPG);
        assert_eq!(ir_format(true, (1, 5, 9), r, (960, 600), true), FOURCC_MJPG);
        assert_eq!(ir_format(false, (1, 5, 9), r, (960, 600), false), FOURCC_GREY);
    }

    #[test]
    fn v4l_ir1_precision_follows_exact_dequeued_frame_once() {
        let (mut session, _) = offline_session(WorkMode::LaserLines);
        let (tx, rx) = mpsc::sync_channel(1);
        session.rx = rx;
        let packet = |sequence| SessionPacket::Ir1 {
            sequence, timestamp_us: 123, width: 4, height: 1,
            gray8: vec![7; 4], is_laser_frame: true,
        };
        send_packet(&tx, &session.health, CameraPacket(packet(9), Some(vec![0x1b]), None), None);
        send_packet(&tx, &session.health, CameraPacket(packet(10), Some(vec![0xff]), None), None);
        assert!(session.take_ir1_precision(9, 123).is_none());
        let (SessionPacket::Ir1 { gray8, .. }, _) = session.try_recv_timed().unwrap() else {
            panic!("expected IR1");
        };
        assert_eq!(gray8, [7; 4]);
        assert!(session.take_ir1_precision(10, 123).is_none()); // queue overflow
        // The synchronizer may still be waiting for IR2 when more IR1s arrive.
        for seq in 11..18 {
            send_packet(&tx, &session.health, CameraPacket(packet(seq), Some(vec![42]), None), None);
            session.try_recv_timed().unwrap();
        }
        assert!(session.take_ir1_precision(8, 123).is_none());
        assert!(session.take_ir1_precision(9, 124).is_none());
        assert_eq!(session.take_ir1_precision(9, 123), Some(vec![0x1b]));
        assert!(session.take_ir1_precision(9, 123).is_none());
    }

    #[test]
    fn v4l_pts_is_bounded_and_keyed_by_eye_sequence_and_kernel_time() {
        let (mut session, _) = offline_session(WorkMode::LaserLines);
        let (tx, rx) = mpsc::sync_channel(1);
        session.rx = rx;
        let deliver = |packet, pts: Option<u32>| {
            send_packet(&tx, &session.health, CameraPacket(packet, None, pts), None);
            session.try_recv_timed().unwrap();
        };
        deliver(SessionPacket::Ir1 {
            sequence: 7, timestamp_us: 111, width: 1, height: 1,
            gray8: vec![0], is_laser_frame: true,
        }, Some(0));
        let right = |sequence| SessionPacket::Ir2 {
            sequence, timestamp_us: 111, width: 1, height: 1, gray8: vec![0],
        };
        deliver(right(7), Some(1234));
        assert_eq!(session.v4l2_pts(1, 7, 111), Some(0));
        assert_eq!(session.v4l2_pts(2, 7, 111), Some(1234));
        assert_eq!(session.v4l2_pts(2, 7, 112), None);
        assert_eq!(session.v4l2_pts(2, 8, 111), None);
        assert_eq!(session.v4l2_pts(0, 7, 111), None);
        for seq in 8..80 {
            deliver(right(seq), None);
        }
        assert_eq!(session.v4l2_pts(2, 7, 111), None);
        assert_eq!(session.v4l2_pts(1, 7, 111), Some(0));
    }

    #[test]
    fn v4l_partial_ir1_is_opt_in_and_keeps_both_planes() {
        use crate::v4l2::{CapturedFrame, StreamFormat};
        let (mut session, _) = offline_session(WorkMode::LaserLines);
        session.v4l_10bit = true;
        let mut wire = Vec::new();
        for y in 0..1200 {
            for (mut n, v) in [(1920, (y % 240 + 1) as u8), (960, 0), (480, 0x1b)] {
                while n > 0 {
                    let k = n.min(127);
                    wire.extend([v, 128 + k as u8]);
                    n -= k;
                }
            }
        }
        let mid = wire.len()/2;
        wire[mid+1] = 0;
        wire.resize(6*12276+4, 0);
        let mut frame = CapturedFrame {
            uvc_pts: None,
            format: StreamFormat { width: 1920, height: 1200, pixelformat: FOURCC_MJPG,
                bytesperline: 0, sizeimage: wire.len() as u32 },
            sequence: 42, timestamp_us: 4000, host_receipt_us: 4125,
            transport_flags: 0, data: wire.clone(),
        };
        let decode = |f: &mut CapturedFrame| decode_ir(&session.recorder, &session.health, 1, f, &mut IrDecoder::RaptorIr1);
        assert!(decode(&mut frame).is_none());
        session.enable_ir1_recovery();
        let (gray, low) = decode(&mut frame).unwrap();
        assert_eq!(frame.data, wire);
        assert_eq!(session.ir1_gap(42, 4000), Some(599..602));
        assert_eq!(session.ir1_gap(42, 4001), None);
        assert_eq!(gray[602*1920], 123);
        assert_eq!(low.unwrap()[602*480], 0x1b);
        assert!(gray[599*1920..602*1920].iter().all(|&b| b==0));
    }

    #[test]
    fn v4l_raptor_rle_preserves_wire_gray_and_packed_low_plane() {
        use crate::v4l2::{CapturedFrame, StreamFormat};
        let (session, _) = offline_session(WorkMode::LaserLines);
        let (tx, rx) = mpsc::channel();
        session.set_record_batch_sink(Some(Box::new(move |batch| {
            tx.send(batch).unwrap();
            Ok(())
        })));
        // 120-byte runs: 16 gray runs, eight auxiliary, four low per row.
        let mut wire = Vec::new();
        for _ in 0..1200 {
            for (value, count) in [(7, 16), (99, 8), (0x1b, 4)] {
                for _ in 0..count {
                    wire.extend_from_slice(&[value, 0x80 | 120]);
                }
            }
        }
        let mut frame = CapturedFrame {
            uvc_pts: Some(0),
            format: StreamFormat { width: 1920, height: 1200, pixelformat: FOURCC_MJPG,
                bytesperline: 0, sizeimage: wire.len() as u32 },
            sequence: 42, timestamp_us: 4000, host_receipt_us: 4125,
            transport_flags: 0, data: wire.clone(),
        };
        let (gray, low) = decode_ir(
            &session.recorder, &session.health, 1, &mut frame, &mut IrDecoder::RaptorIr1,
        ).unwrap();
        let batch = rx.try_recv().unwrap();
        assert_eq!(batch[0].payload, wire);
        assert_eq!(&batch[1].payload[..4], &[3, 1, 1, 0]);
        assert_eq!(&batch[1].payload[28..], &0u32.to_le_bytes());
        assert_eq!(gray.len(), 1920 * 1200);
        assert!(gray.iter().all(|&x| x == 7));
        let low = low.expect("missing IR1 precision");
        assert_eq!(low.len(), 480 * 1200);
        assert!(low.iter().all(|&x| x == 0x1b));
    }

    #[test]
    fn v4l_raptor_profile_requires_exact_negotiated_blue7_mode() {
        let check = |driver, mode, size, format, interval| {
            raptor_v4l_profile(driver, mode, size, format, interval)
        };
        let r = "creality-raptor";
        let blue = ScanMode::BlueLaser7Line;
        let full = (1920, 1200, 50);
        assert!(check(r, blue, full, FOURCC_MJPG, (2, 100)));
        assert!(!check(r, blue, full, FOURCC_MJPG, (0, 0)));
        assert!(!check(r, blue, full, FOURCC_MJPG, (1, 30)));
        assert!(!check(r, blue, full, FOURCC_GREY, (1, 50)));
        assert!(!check(r, blue, (960, 600, 50), FOURCC_MJPG, (1, 50)));
        assert!(!check(r, ScanMode::BlueLaserCrossLines, full, FOURCC_MJPG, (1, 50)));
        assert!(!check("other", blue, full, FOURCC_MJPG, (1, 50)));
    }

    #[test]
    fn p7_ir2_fragment_is_not_reported_as_corrupt_ir1_rle() {
        use crate::transport::v4l2::{CapturedFrame, StreamFormat};
        let mut frame = CapturedFrame {
            uvc_pts: None,
            format: StreamFormat { width: 1920, height: 1200, pixelformat: FOURCC_MJPG,
                bytesperline: 0, sizeimage: 128 },
            sequence: 2, timestamp_us: 4000, host_receipt_us: 4125, transport_flags: 0,
            data: vec![0x8a, 0x72, 0xfd, 0xda, 0x43, 0xc9],
        };
        let sink: SharedSink = Arc::new(Mutex::new(None));
        let health = Mutex::new(SessionHealth::default());
        assert!(decode_camera_gray(&sink, &health, 2, &mut frame).is_none());
        let h = health.lock().unwrap();
        assert_eq!(h.rejected_frames, 1);
        assert!(h.last_decode_error.as_deref().unwrap().contains("IR2 #2: missing JPEG"));
    }

    #[test]
    fn short_ir1_fragment_is_archived_then_rejection_is_reported() {
        use crate::transport::v4l2::{CapturedFrame, StreamFormat};
        let mut frame = CapturedFrame {
            uvc_pts: None,
            format: StreamFormat {
                width: 1920,
                height: 1200,
                pixelformat: FOURCC_MJPG,
                bytesperline: 0,
                sizeimage: 128,
            },
            sequence: 92,
            timestamp_us: 4_000,
            host_receipt_us: 4_125,
            transport_flags: 0,
            data: vec![0x01, 0x02, 0x03],
        };
        let captured = Arc::new(Mutex::new(Vec::new()));
        let copy = captured.clone();
        let sink: SharedSink = Arc::new(Mutex::new(Some(Box::new(move |r| {
            copy.lock().unwrap().extend(r);
            Ok(())
        }))));
        let health = Mutex::new(SessionHealth::default());
        let original = frame.data.clone();
        assert!(decode_camera_gray(&sink, &health, 1, &mut frame).is_none());
        let records = captured.lock().unwrap();
        assert_eq!(records[0].payload, original);
        assert_eq!(records[2].kind, 12);
        assert_eq!(&records[2].payload[..1], &[1]);
        let h = health.lock().unwrap();
        assert_eq!((h.rejected_frames, h.decode_errors, h.ir1_missing_estimate), (1, 1, 0));
        let detail = h.last_decode_error.as_deref().unwrap();
        assert!(detail.contains("3 wire bytes, minimum 63498"));
        assert!(detail.contains("v4l2_us=4000 receipt_us=4125 flags=0x00000000"), "{detail}");
    }

    #[test]
    fn original_camera_bytes_and_honest_timing_survive_before_preview_drop() {
        use crate::transport::v4l2::{CapturedFrame, StreamFormat};
        let mut frame = CapturedFrame {
            uvc_pts: None,
            format: StreamFormat {
                width: 1920,
                height: 1200,
                pixelformat: FOURCC_MJPG,
                bytesperline: 0,
                sizeimage: 128,
            },
            sequence: 91,
            timestamp_us: 4_000,
            host_receipt_us: 4_125,
            transport_flags: 0x2040,
            data: vec![0x52, 0x4c, 0x45, 0, 0xff],
        };
        let captured = Arc::new(Mutex::new(Vec::new()));
        let copy = captured.clone();
        let sink: SharedSink = Arc::new(Mutex::new(Some(Box::new(move |r| {
            copy.lock().unwrap().extend(r);
            Ok(())
        }))));
        let health = Mutex::new(SessionHealth::default());
        let original = frame.data.clone();
        assert!(decode_camera_gray(&sink, &health, 1, &mut frame).is_none());
        let records = captured.lock().unwrap();
        assert_eq!(records[0].kind, 1);
        assert_eq!(records[0].payload, original);
        assert_eq!(records[0].timestamp_us, 4_000);
        assert_eq!(records[1].kind, 13);
        assert_eq!(&records[1].payload[..4], &[1, 1, 1, 0]);
        assert_eq!(&records[1].payload[8..16], &4_125i64.to_le_bytes());
        assert_eq!(&records[1].payload[16..24], &4_000i64.to_le_bytes());
        assert_eq!(&records[1].payload[24..28], &0x2040u32.to_le_bytes());
        assert_eq!(records[2].kind, 12);
        assert_eq!(health.lock().unwrap().rejected_frames, 1);
    }

    #[test]
    fn ir_watchdog_only_advances_on_decoded_frames_of_its_own_stream() {
        use crate::v4l2::{CapturedFrame, StreamFormat};
        let (session, _) = offline_session(WorkMode::LaserLines);
        let mut frame = CapturedFrame {
            uvc_pts: None,
            format: StreamFormat { width: 2, height: 1, pixelformat: FOURCC_GREY,
                bytesperline: 2, sizeimage: 2 },
            sequence: 1, timestamp_us: 4000, host_receipt_us: 4125,
            transport_flags: 0, data: vec![5, 6],
        };
        let decode = |stream, frame: &mut CapturedFrame| {
            decode_camera_gray(&session.recorder, &session.health, stream, frame)
        };
        assert!(decode(1, &mut frame).is_some());
        frame.host_receipt_us += 800_000;
        frame.data = vec![1];
        assert!(decode(1, &mut frame).is_none());
        frame.data = vec![1, 2];
        frame.transport_flags = 0x40;
        assert!(decode(1, &mut frame).is_none());
        frame.transport_flags = 0;
        assert!(decode(2, &mut frame).is_some());
        assert_eq!(session.health().last_decoded_ir_us, [4125, 804125]);
    }

    #[test]
    fn camera_batch_is_indivisible_and_either_setter_detaches() {
        use crate::v4l2::{CapturedFrame, StreamFormat};
        let (session, _) = offline_session(WorkMode::LaserLines);
        let mut frame = CapturedFrame {
            uvc_pts: None,
            format: StreamFormat { width: 2, height: 1, pixelformat: FOURCC_GREY,
                bytesperline: 2, sizeimage: 2 },
            sequence: 42, timestamp_us: 4000, host_receipt_us: 4125,
            transport_flags: 0, data: vec![5, 6],
        };
        let (tx, rx) = mpsc::channel();
        session.set_record_batch_sink(Some(Box::new(move |batch| {
            tx.send(batch).unwrap();
            Ok(())
        })));
        assert_eq!(decode_camera_gray(&session.recorder, &session.health, 1, &mut frame).unwrap(), [5, 6]);
        let batch = rx.try_recv().unwrap();
        assert_eq!(batch.iter().map(|r| (r.kind, r.sequence)).collect::<Vec<_>>(), [(1, 42), (13, 42)]);
        session.set_record_sink(None);
        assert!(matches!(rx.try_recv(), Err(mpsc::TryRecvError::Disconnected)));
        let (tx, rx) = mpsc::channel();
        session.set_record_sink(Some(Box::new(move |r| {
            tx.send(r.kind).unwrap();
            Ok(())
        })));
        frame.data = vec![5, 6];
        assert_eq!(decode_camera_gray(&session.recorder, &session.health, 1, &mut frame).unwrap(), [5, 6]);
        session.set_record_batch_sink(None);
        assert_eq!(rx.try_iter().collect::<Vec<_>>(), [1, 13]);
        assert!(matches!(rx.try_recv(), Err(mpsc::TryRecvError::Disconnected)));
    }

    #[test]
    fn camera_ownership_moves_wire_to_archive_or_grey_to_preview() {
        use crate::v4l2::{CapturedFrame, StreamFormat};
        let (session, _) = offline_session(WorkMode::LaserLines);
        let mut frame = CapturedFrame {
            uvc_pts: None,
            format: StreamFormat { width: 16, height: 8, pixelformat: FOURCC_GREY,
                bytesperline: 16, sizeimage: 128 },
            sequence: 42, timestamp_us: 4000, host_receipt_us: 4125,
            transport_flags: 0, data: vec![5; 128],
        };
        let wire = frame.data.as_ptr();
        let gray = decode_camera_gray(&session.recorder, &session.health, 1, &mut frame).unwrap();
        assert_eq!(gray.as_ptr(), wire);
        let (tx, rx) = mpsc::channel();
        session.set_record_batch_sink(Some(Box::new(move |batch| {
            tx.send(batch).unwrap();
            Ok(())
        })));
        frame.format.pixelformat = FOURCC_MJPG;
        frame.data = vec![70, 255, 70, 225, 0, 0];
        let wire = frame.data.as_ptr();
        let gray = decode_camera_gray(&session.recorder, &session.health, 1, &mut frame).unwrap();
        assert_eq!(gray, [70; 128]);
        let batch = rx.try_recv().unwrap();
        assert_eq!(batch[0].payload.as_ptr(), wire);
        assert_eq!(batch[1].kind, 13);
    }

    #[test]
    fn bad_grey_buffers_are_archived_without_poisoning_next_preview() {
        use crate::v4l2::{CapturedFrame, StreamFormat};
        let (session, _) = offline_session(WorkMode::LaserLines);
        let (tx, rx) = mpsc::channel();
        session.set_record_batch_sink(Some(Box::new(move |batch| {
            tx.send(batch).unwrap();
            Ok(())
        })));
        for (sequence, (len, flags, stride)) in
            [(3, 0, 2), (5, 0, 2), (4, 0x40, 2), (0, 0, 2), (4, 0, 3), (4, 0, 2)]
                .into_iter().enumerate()
        {
            let mut frame = CapturedFrame {
                uvc_pts: None,
                format: StreamFormat { width: 2, height: 2, pixelformat: FOURCC_GREY,
                    bytesperline: stride, sizeimage: 6 },
                sequence: sequence as u32, timestamp_us: 4000, host_receipt_us: 4125,
                transport_flags: flags, data: vec![sequence as u8; len],
            };
            let preview = decode_camera_gray(&session.recorder, &session.health, 1, &mut frame);
            let batch = rx.try_recv().unwrap();
            assert_eq!(batch[0].payload, vec![sequence as u8; len]);
            assert_eq!(batch[1].kind, 13);
            if sequence == 5 {
                assert_eq!(preview.unwrap(), [5; 4]);
            } else {
                assert!(preview.is_none(), "bad frame {sequence}");
                assert_eq!(rx.try_recv().unwrap()[0].kind, 12);
            }
        }
        let h = session.health();
        assert_eq!((h.rejected_frames, h.decode_errors), (5, 3));
    }

    #[test]
    fn queued_packets_keep_host_enqueue_time() {
        let (tx, rx) = mpsc::sync_channel(1);
        let health = Mutex::new(SessionHealth::default());
        let before = Instant::now();
        send_packet(&tx, &health, SessionPacket::Imu(ImuSample::default()), None);
        let (packet, queued) = rx.try_recv().unwrap();
        assert!(matches!(packet, SessionPacket::Imu(_)));
        assert!(queued >= before && queued <= Instant::now());
    }

    #[test]
    fn packet_overflow_is_counted() {
        let (tx, _rx) = mpsc::sync_channel(1);
        let health = Mutex::new(SessionHealth::default());
        let captured = Arc::new(Mutex::new(Vec::new()));
        let copy = captured.clone();
        let sink: SharedSink = Arc::new(Mutex::new(Some(Box::new(move |r| {
            copy.lock().unwrap().extend(r);
            Ok(())
        }))));
        send_packet(&tx, &health, SessionPacket::Imu(ImuSample::default()), Some((&sink, 4, 17, 1000)));
        send_packet(&tx, &health, SessionPacket::Imu(ImuSample::default()), Some((&sink, 4, 18, 2000)));
        assert_eq!(health.lock().unwrap().dropped_packets, 1);
        let records = captured.lock().unwrap();
        assert_eq!(records.len(), 1, "queue rejection must be archived, not merely logged to the UI");
        assert_eq!(records[0].kind, 12);
        assert_eq!(records[0].payload, vec![4, 18, 0, 0, 0, 3, 0]);
        assert_eq!(records[0].timestamp_us, 2000);
    }

    #[test]
    fn recording_failure_is_latched_and_sink_disabled() {
        let sink: SharedSink = Arc::new(Mutex::new(Some(Box::new(|_| {
            Err(io::Error::other("disk failure"))
        }))));
        let health = Mutex::new(SessionHealth::default());
        record(
            &sink,
            &health,
            CaptureRecord {
                kind: 1,
                width: 1,
                height: 1,
                fourcc: 0,
                sequence: 0,
                timestamp_us: 0,
                payload: vec![0],
            },
        );
        assert!(
            health
                .lock()
                .unwrap()
                .recording_error
                .as_ref()
                .unwrap()
                .contains("disk failure")
        );
        assert!(health.lock().unwrap().fatal_error.is_none());
        assert!(sink.lock().unwrap().is_none());
    }
}