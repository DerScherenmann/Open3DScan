//! Declarative driver & live session implementation for the Orbbec / Creality UVC-XU scanner family.
//!
//! Each scanner model (CR-Scan Raptor, Raptor Pro, Raptor X, Otter, Ferret) is described by an
//! [`OrbbecScannerSpec`]. Unverified models (`verified: false`) allow read-only USB discovery
//! and probing, while refusing active emitter/mode writes until their XU protocol is verified.

use std::io;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicI64, Ordering};
use std::sync::mpsc::{self, Receiver};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Instant;

use scan_api::{DiscoveredScannerInfo, ScanMode, ScannerCapabilities, ScannerId, TrackingMode};
use scan_cal::ScannerCalibration;
use scan_cal::orbbec_flash::{nir_stereo_calibration, parse_imu_calib_blob, parse_laser_flash_blob};

use crate::traits::{
    CameraNode, CameraRole, CaptureRecord, DiscoveredScanner, EmitterState, RecordSink,
    ScannerComputeOverrides, ScannerDriver, ScannerSession, SessionConfig, SessionHealth,
    SessionPacket, monotonic_us,
};
use crate::transport::hid::{ButtonEvent, HidImu, ImuSample};
use crate::transport::orbbec_xu::{
    OrbbecXuClient, PROP_ACCEL_FULL_SCALE, PROP_ACCEL_ODR, PROP_ACCEL_SWITCH, PROP_AUX_ENABLE,
    PROP_BLUE_LASER_MODE, PROP_BUTTON_LED, PROP_EMITTER_DRIVE_MIN, PROP_EMITTER_ENABLE,
    PROP_LASER_ENABLE_V14, PROP_LASER_EXPOSURE, PROP_LASER_STROBE, PROP_LED_LEVEL,
    PROP_RAW_BASELINE, PROP_RAW_CALIB_TABLE, PROP_RAW_IMU_CALIB, PROP_SYNC_CONFIG,
    PROP_VERSION_INFO, RingLedState, WorkMode,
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

    fn matches(&self, usb: &UsbDeviceInfo) -> bool {
        usb.vid == self.spec.vid && self.spec.pids.contains(&usb.pid)
    }

    fn probe(&self, usb: &UsbDeviceInfo) -> io::Result<DiscoveredScanner> {
        let cameras = self.map_cameras(usb);
        let hidraw_path = self
            .spec
            .hid_interface
            .and_then(|iface| usb.hid_for_interface(iface))
            .map(|h| h.dev_path.clone());

        let mut firmware_version = "—".to_string();
        let mut hardware_version = "—".to_string();
        let mut sdk_version = "—".to_string();

        if let Some(ir1) = cameras.iter().find(|c| c.role == CameraRole::Ir1)
            && let Ok(xu) = XuHandle::open(&ir1.dev_path)
        {
            let client = OrbbecXuClient::with_unit(&xu, self.spec.xu_unit_id);
            if let Ok(ver) = client.get_struct(PROP_VERSION_INFO) {
                firmware_version = cstr(&ver[..ver.len().min(16)]);
                if ver.len() >= 32 {
                    hardware_version = cstr(&ver[16..32]);
                }
                if ver.len() >= 48 {
                    sdk_version = cstr(&ver[32..48]);
                }
            }
        }

        let product_name = if usb.product.is_empty() {
            self.spec.display_name.to_string()
        } else if usb.manufacturer.is_empty() {
            usb.product.clone()
        } else {
            format!("{} {}", usb.manufacturer, usb.product)
        };

        Ok(DiscoveredScanner {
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
            firmware_version,
            hardware_version,
            sdk_version,
        })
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
        let session = OrbbecSession::start(dev, &self.spec, mode_spec, cfg)?;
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

type SharedSink = Arc<Mutex<Option<RecordSink>>>;

enum UsbCtrlCmd {
    ExposureUs(u32),
    Gain(u32),
    LedLevel(u8),
    Stop,
}

struct OrbbecSession {
    stop: Arc<AtomicBool>,
    ir1_dev_path: PathBuf,
    xu_unit_id: u8,
    work_mode: WorkMode,
    imu_rx: Receiver<(SessionPacket, Instant)>,
    rx: Receiver<(SessionPacket, Instant)>,
    buttons: Receiver<(ButtonEvent, Instant)>,
    ctrl_tx: mpsc::SyncSender<UsbCtrlCmd>,
    ctrl_settle_until_us: Arc<AtomicI64>,
    workers: Vec<JoinHandle<()>>,
    health: Arc<Mutex<SessionHealth>>,
    recorder: SharedSink,
}

fn send_packet(
    tx: &mpsc::SyncSender<(SessionPacket, Instant)>,
    health: &Mutex<SessionHealth>,
    packet: SessionPacket,
) {
    if tx.try_send((packet, Instant::now())).is_err() {
        health.lock().unwrap().dropped_packets += 1;
    }
}

fn record(sink: &SharedSink, health: &Mutex<SessionHealth>, rec: CaptureRecord) {
    let mut sink = sink.lock().unwrap();
    if let Some(writer) = sink.as_mut()
        && let Err(e) = writer(rec)
    {
        health.lock().unwrap().recording_error = Some(format!("Raw recording stopped: {e}"));
        *sink = None;
    }
}

impl OrbbecSession {
    fn start(
        dev: &DiscoveredScanner,
        spec: &OrbbecScannerSpec,
        mode_spec: ModeSpec,
        cfg: SessionConfig,
    ) -> io::Result<Self> {
        let ir1_path = dev
            .camera(CameraRole::Ir1)
            .ok_or_else(|| io::Error::other("IR1 camera missing"))?
            .dev_path
            .clone();
        let xu = XuHandle::open(&ir1_path)?;
        let client = OrbbecXuClient::with_unit(&xu, spec.xu_unit_id);
        let stop = Arc::new(AtomicBool::new(false));
        let (imu_tx, imu_rx) = mpsc::sync_channel(2048);
        // Keep the camera packet queue tightly bounded (~240 ms max at 50 fps) so slow
        // reconstruction frames never build a multi-second / gigabyte FIFO backlog.
        let (tx, rx) = mpsc::sync_channel(24);
        let (button_tx, buttons) = mpsc::channel();
        let (ctrl_tx, ctrl_rx) = mpsc::sync_channel::<UsbCtrlCmd>(32);
        let ctrl_settle_until_us = Arc::new(AtomicI64::new(0));

        let enable_white_leds = cfg.enable_rgb || cfg.tracking_mode == TrackingMode::Texture;
        let stream_rgb =
            enable_white_leds && spec.capabilities.has_rgb && dev.camera(CameraRole::Rgb).is_some();

        let ir2_path = dev
            .camera(CameraRole::Ir2)
            .ok_or_else(|| io::Error::other("Stereo capture requires IR2"))?
            .dev_path
            .clone();

        let mut session = Self {
            stop,
            ir1_dev_path: ir1_path.clone(),
            xu_unit_id: spec.xu_unit_id,
            work_mode: mode_spec.work_mode,
            imu_rx,
            rx,
            buttons,
            ctrl_tx,
            ctrl_settle_until_us: Arc::clone(&ctrl_settle_until_us),
            workers: Vec::new(),
            health: Arc::new(Mutex::new(SessionHealth::default())),
            recorder: Arc::new(Mutex::new(None)),
        };

        let laser_mode = mode_spec.work_mode == WorkMode::LaserLines;

        // Dedicated async USB control worker so exposure/gain XU/V4L2 ioctls never block tracking.
        // Keeps device handles open and stamps `ctrl_settle_until_us` AFTER each ioctl completes
        // so torn sensor/V4L2 ring transition frames are reliably skipped from preview and fusion.
        {
            let ir1_ctrl = ir1_path.clone();
            let ir2_ctrl = ir2_path.clone();
            let unit_id = spec.xu_unit_id;
            let settle_us: i64 = if mode_spec.fps <= 30 { 140_000 } else { 90_000 };
            session.workers.push(
                thread::Builder::new()
                    .name("raptor-usb-ctrl".into())
                    .spawn(move || {
                        let mut xu_handle: Option<XuHandle> = None;
                        let mut ir1_cam: Option<V4l2Camera> = None;
                        let mut ir2_cam: Option<V4l2Camera> = None;
                        while let Ok(first) = ctrl_rx.recv() {
                            let mut latest_exp = None;
                            let mut latest_gain = None;
                            let mut latest_led = None;
                            let mut stop_now = false;
                            let mut apply = |cmd: UsbCtrlCmd| match cmd {
                                UsbCtrlCmd::ExposureUs(us) => latest_exp = Some(us),
                                UsbCtrlCmd::Gain(g) => latest_gain = Some(g),
                                UsbCtrlCmd::LedLevel(lvl) => latest_led = Some(lvl),
                                UsbCtrlCmd::Stop => stop_now = true,
                            };
                            apply(first);
                            while let Ok(next) = ctrl_rx.try_recv() {
                                apply(next);
                            }
                            if stop_now {
                                break;
                            }
                            let mut exp_wrote = false;
                            if let Some(us) = latest_exp {
                                if laser_mode {
                                    // Laser mode: exposure == combined emitter drive
                                    // (prop 2026). Mid-session writes re-latch the
                                    // emitter subsystem and permanently dim the laser
                                    // to ~22% (sweep Q1-Q3/R1q/R2q 2026-12-08), so
                                    // auto-exposure never sends these in laser mode;
                                    // only explicit user writes (brightness keys)
                                    // reach here. Clamp to the firing floor.
                                    if xu_handle.is_none() {
                                        xu_handle = XuHandle::open(&ir1_ctrl).ok();
                                    }
                                    if let Some(ref xu) = xu_handle {
                                        let c = OrbbecXuClient::with_unit(xu, unit_id);
                                        let drive = us.max(PROP_EMITTER_DRIVE_MIN);
                                        if c.set_int(PROP_LASER_EXPOSURE, drive as i32).is_ok() {
                                            exp_wrote = true;
                                        } else {
                                            xu_handle = None;
                                        }
                                    }
                                } else {
                                    // NIR speckle modes expose sensor exposure via
                                    // V4L2 `exposure_time_absolute` (100..=3000 µs)
                                    // on IR1; IR2 slaves. Prop 2026 (emitter drive)
                                    // is written once at session init only — the
                                    // same mid-session re-latch hazard applies.
                                    if ir1_cam.is_none() {
                                        ir1_cam = V4l2Camera::open(&ir1_ctrl).ok();
                                    }
                                    if let Some(ref c1) = ir1_cam {
                                        if c1.set_exposure_absolute(us.clamp(100, 3000)).is_ok() {
                                            exp_wrote = true;
                                        } else {
                                            ir1_cam = None;
                                        }
                                    }
                                }
                            }
                            if let Some(g) = latest_gain {
                                if ir1_cam.is_none() {
                                    ir1_cam = V4l2Camera::open(&ir1_ctrl).ok();
                                }
                                if let Some(ref c1) = ir1_cam
                                    && c1.set_gain(g).is_err()
                                {
                                    ir1_cam = None;
                                }
                                if ir2_cam.is_none() {
                                    ir2_cam = V4l2Camera::open(&ir2_ctrl).ok();
                                }
                                if let Some(ref c2) = ir2_cam
                                    && c2.set_gain(g).is_err()
                                {
                                    ir2_cam = None;
                                }
                            }
                            if let Some(lvl) = latest_led {
                                if xu_handle.is_none() {
                                    xu_handle = XuHandle::open(&ir1_ctrl).ok();
                                }
                                if let Some(ref xu) = xu_handle {
                                    let c = OrbbecXuClient::with_unit(xu, unit_id);
                                    if c.set_int(PROP_LED_LEVEL, i32::from(lvl.min(6))).is_err() {
                                        xu_handle = None;
                                    }
                                }
                            }
                            if exp_wrote {
                                ctrl_settle_until_us
                                    .fetch_max(monotonic_us() + settle_us, Ordering::Release);
                            }
                        }
                    })
                    .expect("failed to spawn raptor-usb-ctrl thread"),
            );
        }

        // The firmware re-initialises its emitter subsystem only on a REAL
        // work-mode transition (live-verified 2026-12-08: same-mode arming
        // after an emitter teardown leaves the laser dark, while a mode hop
        // restores projection; once healthy, same-mode writes work again).
        // If the device already reports the target mode — or the read fails —
        // hop via a different mode first so the final switch is a real
        // transition and the emitters always re-arm.
        let at_target = client
            .current_work_mode_name()
            .map(|name| name == mode_spec.work_mode.as_str())
            .unwrap_or(true);
        if at_target {
            let hop = if mode_spec.work_mode == WorkMode::LaserLines {
                WorkMode::ChipScaleSpeckle
            } else {
                WorkMode::LaserLines
            };
            client.set_work_mode_by_name(hop.as_str(), hop)?;
            thread::sleep(std::time::Duration::from_millis(spec.mode_switch_settle_ms));
        }
        // Combined emitter drive (prop 2026) is written ONCE per session, here,
        // strictly BEFORE the final work-mode switch. Live sweeps (2026-12-08,
        // Q1-Q3/R1q/R2q/S1q/S2q) showed any 2026 write after the base props are
        // applied re-latches the emitter subsystem and permanently dims the
        // laser to ~22%, no matter the value or re-arm toggles; written before a
        // real transition it latches cleanly at full output. Sub-1600 values
        // latch the emitters fully dead until the next transition (R3q/R6q),
        // hence the PROP_EMITTER_DRIVE_MIN clamp.
        client.set_int(
            PROP_LASER_EXPOSURE,
            cfg.exposure_us.max(PROP_EMITTER_DRIVE_MIN) as i32,
        )?;
        client.set_work_mode_by_name(&mode_spec.work_mode_name, mode_spec.work_mode)?;
        thread::sleep(std::time::Duration::from_millis(spec.mode_switch_settle_ms));

        for (prop, value) in [
            (85, 0),
            (81, 0),
            (PROP_SYNC_CONFIG, 0x4743_5000),
            (160, 25),
            (161, 20),
        ] {
            client.set_int(prop, value)?;
        }
        // IMU configuration (official-app wire sequence): set ODR/full-scale while
        // the accel is still OFF (2020=0 from the work-mode switch above), then
        // enable it via `emitter_led_props` below. Configuring after enable leaves
        // the sensor running at firmware defaults for the camera-startup window.
        client.set_int(PROP_ACCEL_ODR, 8)?;
        client.set_int(PROP_ACCEL_FULL_SCALE, 2)?;
        // Per-work-mode illumination policy (official-app wire trace; see
        // `emitter_led_props`). Ring starts pulsating-green standby like CrealityScan.
        for (prop, value) in emitter_led_props(true, laser_mode, RingLedState::PulsatingGreen) {
            client.set_int(prop, value)?;
        }

        let paths = vec![(true, ir1_path), (false, ir2_path)];
        let (ready_tx, ready_rx) = mpsc::channel();

        for (ir1, path) in paths {
            let cam = V4l2Camera::open(&path)?;
            if !laser_mode && ir1 {
                let _ = cam.set_exposure_absolute(cfg.exposure_us.clamp(100, 3000));
            }
            if cfg.gain > 0 {
                let _ = cam.set_gain(cfg.gain);
            }
            // LaserLines 1920x1200 @ 50 fps: uncompressed GREY on both IR sensors.
            // Evidence (captures/black_test.raptor-raw, 2026-12-07): GREY streams
            // 50 fps on IR1 AND IR2 with |dt| p50 = 0.03 ms — every frame pairs
            // inside the 5 ms stereo tolerance. Hardware MJPG instead delivers
            // IR2 at only 25 fps with a ~5.6 ms phase offset (captures/
            // laser-fps-test.raptor-raw, 2026-12-08: 0/151 frames pairable),
            // collapsing stereo pairing to a few fps. The old "~2 MB/s MJPG"
            // rationale was wrong: IR1 RLE alone is ~1.6 MB/frame (~80 MB/s),
            // and USB3 (5 Gbps) carries the 230 MB/s GREY dual-IR load fine.
            let fourcc = FOURCC_GREY;
            let actual = cam.set_format(mode_spec.width, mode_spec.height, fourcc)?;
            if actual.width != mode_spec.width
                || actual.height != mode_spec.height
                || actual.pixelformat != fourcc
            {
                return Err(io::Error::other(
                    "Camera negotiated a different format than calibration requires",
                ));
            }
            cam.set_fps(mode_spec.fps)?;
            let stop = Arc::clone(&session.stop);
            let health = Arc::clone(&session.health);
            let recorder = Arc::clone(&session.recorder);
            let tx = tx.clone();
            let ready = ready_tx.clone();
            let (w, h) = (mode_spec.width, mode_spec.height);
            session.workers.push(thread::spawn(move || {
                let mut first = true;
                let result = cam.stream_loop(&stop, |frame| {
                    if first {
                        let _ = ready.send(());
                        first = false;
                    }
                    if recorder.lock().unwrap().is_some() {
                        record(
                            &recorder,
                            &health,
                            CaptureRecord {
                                kind: if ir1 { 1 } else { 2 },
                                width: w as u16,
                                height: h as u16,
                                fourcc,
                                sequence: frame.sequence,
                                timestamp_us: frame.timestamp_us,
                                payload: frame.data.clone(),
                            },
                        );
                    }
                    let gray8 = if fourcc == FOURCC_MJPG {
                        match decode_mjpg_gray(&frame.data, w as usize, h as usize) {
                            Ok(g) => g,
                            Err(err) => {
                                // Linux uvcvideo bulk mode occasionally emits short 12/24 KB RLE
                                // split fragments on IR1 between complete 50 fps frames; skip them
                                // silently and only count real JPEG or non-fragment decode errors.
                                if !ir1 || frame.data.starts_with(&[0xff, 0xd8, 0xff]) {
                                    let mut health = health.lock().unwrap();
                                    health.rejected_frames += 1;
                                    health.decode_errors += 1;
                                    health.last_decode_error =
                                        Some(format!("{}: {err}", path.display()));
                                }
                                return;
                            }
                        }
                    } else {
                        if frame.data.len() != (w * h) as usize {
                            let mut health = health.lock().unwrap();
                            health.rejected_frames += 1;
                            health.decode_errors += 1;
                            health.last_decode_error =
                                Some(format!("{}: incorrect GREY frame length", path.display()));
                            return;
                        }
                        frame.data
                    };
                    let packet = if ir1 {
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
                    send_packet(&tx, &health, packet);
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
            let cam = V4l2Camera::open(&path)?;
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
                let result = cam.stream_loop(&stop, |frame| {
                    if first {
                        let _ = ready.send(());
                        first = false;
                    }
                    if recorder.lock().unwrap().is_some() {
                        record(
                            &recorder,
                            &health,
                            CaptureRecord {
                                kind: 3,
                                width: 1280,
                                height: 800,
                                fourcc: FOURCC_YUYV,
                                sequence: frame.sequence,
                                timestamp_us: frame.timestamp_us,
                                payload: frame.data.clone(),
                            },
                        );
                    }
                    if frame.data.len() != 1280 * 800 * 2 {
                        health.lock().unwrap().rejected_frames += 1;
                        return;
                    }
                    send_packet(
                        &tx,
                        &health,
                        SessionPacket::Rgb(RgbKeyframe {
                            width: 1280,
                            height: 800,
                            timestamp_us: frame.timestamp_us,
                            rgb8: yuyv_to_rgb8(&frame.data, 1280, 800),
                        }),
                    );
                });
                if let Err(e) = result {
                    health.lock().unwrap().fatal_error = Some(format!("RGB capture: {e}"));
                }
            }));
        }

        let expected_cams = 2 + usize::from(stream_rgb);
        for got in 0..expected_cams {
            if ready_rx
                .recv_timeout(std::time::Duration::from_secs(5))
                .is_err()
            {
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

        if cfg.gain > 0 {
            let _ = session.set_gain(cfg.gain);
        }

        if cfg.enable_imu && spec.capabilities.has_imu {
            let path = dev
                .hidraw_path
                .as_ref()
                .ok_or_else(|| io::Error::other("HID IMU/buttons missing"))?;
            let mut hid = HidImu::open_readonly(path)?;
            let stop = Arc::clone(&session.stop);
            let health = Arc::clone(&session.health);
            let recorder = Arc::clone(&session.recorder);
            session.workers.push(thread::spawn(move || {
                let mut buf = [0u8; 256];
                let mut sequence = 0u32;
                while !stop.load(Ordering::Relaxed) {
                    match hid.read_packet_timeout(&mut buf, 50) {
                        Ok(Some(n)) => {
                            record(
                                &recorder,
                                &health,
                                CaptureRecord {
                                    kind: 4,
                                    width: 0,
                                    height: 0,
                                    fourcc: u32::from_le_bytes(*b"HID1"),
                                    sequence,
                                    timestamp_us: monotonic_us(),
                                    payload: buf[..n].to_vec(),
                                },
                            );
                            sequence = sequence.wrapping_add(1);
                            if let Some(ev) = ButtonEvent::decode_raw(&buf[..n]) {
                                let _ = button_tx.send((ev, Instant::now()));
                            }
                            for sample in ImuSample::decode_batch(&buf[..n]) {
                                send_packet(&imu_tx, &health, SessionPacket::Imu(sample));
                            }
                        }
                        Ok(None) => {}
                        Err(e) => {
                            health.lock().unwrap().fatal_error = Some(format!("HID capture: {e}"));
                            break;
                        }
                    }
                }
            }));
        }

        session.set_emitter_state(if cfg.start_armed {
            EmitterState::ArmedPreview
        } else {
            EmitterState::Scanning
        })?;
        Ok(session)
    }

    fn with_xu<T>(&self, f: impl FnOnce(&OrbbecXuClient<'_>) -> io::Result<T>) -> io::Result<T> {
        let xu = XuHandle::open(&self.ir1_dev_path)?;
        let client = OrbbecXuClient::with_unit(&xu, self.xu_unit_id);
        f(&client)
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
    fn try_recv_timed(&self) -> Option<(SessionPacket, Instant)> {
        if let Ok((button, queued)) = self.buttons.try_recv() {
            return Some((SessionPacket::Button(button), queued));
        }
        if let Ok(imu) = self.imu_rx.try_recv() {
            return Some(imu);
        }
        self.rx.try_recv().ok()
    }

    fn set_emitter_state(&self, state: EmitterState) -> io::Result<()> {
        let active = state != EmitterState::PausedOff;
        let laser = active && self.work_mode == WorkMode::LaserLines;
        let ring = match state {
            EmitterState::Scanning if laser => RingLedState::StaticBlue,
            EmitterState::Scanning => RingLedState::StaticLightBlue,
            _ => RingLedState::StaticGreen,
        };
        self.with_xu(|client| {
            for (prop, value) in emitter_led_props(active, laser, ring) {
                if let Err(e) = client.set_int(prop, value) {
                    if (prop == PROP_AUX_ENABLE || prop == PROP_LASER_ENABLE_V14)
                        && e.to_string().contains("status=0x0002")
                    {
                        continue;
                    }
                    client.stop_emitters();
                    return Err(e);
                }
            }
            // FW 1.4.8 uses prop 152 as the blue laser diode enable; ignore
            // status=0x0002 on firmware revisions that do not expose it.
            if let Err(e) = client.set_int(PROP_LASER_ENABLE_V14, i32::from(laser))
                && !e.to_string().contains("status=0x0002")
            {
                client.stop_emitters();
                return Err(e);
            }
            Ok(())
        })
    }

    fn set_exposure_us(&self, exposure_us: u32) -> io::Result<()> {
        let _ = self.ctrl_tx.try_send(UsbCtrlCmd::ExposureUs(exposure_us));
        Ok(())
    }

    fn set_gain(&self, gain: u32) -> io::Result<()> {
        let _ = self.ctrl_tx.try_send(UsbCtrlCmd::Gain(gain));
        Ok(())
    }

    fn control_settle_until_us(&self) -> i64 {
        self.ctrl_settle_until_us.load(Ordering::Acquire)
    }

    fn set_laser_enabled(&self, enabled: bool) -> io::Result<()> {
        // Prop 158 gates the 7-line blue laser pattern on FW 1.5.7; FW 1.4.8
        // also requires prop 152 (ignore status=0x0002 when unsupported).
        // Prop 239 is the aux enable (handled by `emitter_led_props`).
        self.with_xu(|c| {
            let _ = c.set_int(PROP_LASER_ENABLE_V14, i32::from(enabled));
            c.set_int(PROP_BLUE_LASER_MODE, i32::from(enabled))
        })
    }

    fn set_led_level(&self, level: u8) -> io::Result<()> {
        let _ = self.ctrl_tx.try_send(UsbCtrlCmd::LedLevel(level.min(6)));
        Ok(())
    }

    fn set_record_sink(&self, sink: Option<RecordSink>) {
        *self.recorder.lock().unwrap() = sink;
    }

    fn health(&self) -> SessionHealth {
        self.health.lock().unwrap().clone()
    }

    fn stop(&mut self) {
        if self.stop.swap(true, Ordering::Relaxed) {
            return;
        }
        let _ = self.ctrl_tx.send(UsbCtrlCmd::Stop);
        let shutdown = XuHandle::open(&self.ir1_dev_path)
            .and_then(|xu| OrbbecXuClient::with_unit(&xu, self.xu_unit_id).try_stop_emitters());
        if let Err(e) = shutdown {
            self.health.lock().unwrap().fatal_error =
                Some(format!("Emitter shutdown not confirmed: {e}"));
        }
        for handle in self.workers.drain(..) {
            if handle.join().is_err() {
                self.health.lock().unwrap().fatal_error = Some("Capture worker panicked".into());
            }
        }
        self.set_record_sink(None);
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

#[cfg(test)]
mod tests {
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
    fn queued_packets_keep_host_enqueue_time() {
        let (tx, rx) = mpsc::sync_channel(1);
        let health = Mutex::new(SessionHealth::default());
        let before = Instant::now();
        send_packet(&tx, &health, SessionPacket::Imu(ImuSample::default()));
        let (packet, queued) = rx.try_recv().unwrap();
        assert!(matches!(packet, SessionPacket::Imu(_)));
        assert!(queued >= before && queued <= Instant::now());
    }

    #[test]
    fn packet_overflow_is_counted() {
        let (tx, _rx) = mpsc::sync_channel(1);
        let health = Mutex::new(SessionHealth::default());
        send_packet(&tx, &health, SessionPacket::Imu(ImuSample::default()));
        send_packet(&tx, &health, SessionPacket::Imu(ImuSample::default()));
        assert_eq!(health.lock().unwrap().dropped_packets, 1);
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
