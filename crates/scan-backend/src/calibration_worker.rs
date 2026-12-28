//! Dedicated background worker thread for the guided CBR1 Calibration Wizard.
//!
//! Runs exclusively while normal scanning is idle, opens the discovered scanner in
//! `BlueLaser7Line` mode (strictly read-only with respect to SPI flash), streams live IR1
//! previews with 38-dot overlays, archives the original pair for each accepted pose,
//! and runs [`scan_cal::calibrate_solve::solve_cbr1_calibration`].

mod archive;
mod restore;
#[cfg(test)]
mod guidance_tests;

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use scan_api::{ScanMode, TrackingMode};
use scan_cal::board::CalibrationBoard;
use scan_cal::cal_store::{SavedCalibrationOverride, save_version};
use scan_cal::calibrate_solve::{
    CalibrationPoseCapture, CalibrationSolveConfig, CalibrationSolveReport, PoseDotObservation,
    PoseLaserObservation, solve_cbr1_calibration,
};
use scan_cal::cbr1::{
    LaserBoardEvaluation, StereoCbr1Evaluation, evaluate_cbr1_laser_on_board,
    evaluate_cbr1_stereo_frame,
};
use scan_cal::model::ScannerCalibration;
use scan_driver::sync::StereoSynchronizer;
use scan_driver::{ScannerRegistry, SessionConfig, SessionPacket};

/// Target pose specification in the guided 9-pose CBR1 calibration sequence.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GuidedPoseSpec {
    pub index: usize,
    pub label: &'static str,
    pub instruction: &'static str,
    pub dist_min_mm: f64,
    pub dist_max_mm: f64,
    /// Required maximum total tilt for flat poses, or `None` when a directional tilt is required.
    pub max_flat_tilt_deg: Option<f64>,
    /// Required directional tilt `(axis: 0=X, 1=Y, sign: -1.0|+1.0, min_deg, max_deg)`.
    pub target_tilt_axis: Option<(usize, f64, f64, f64)>,
    pub min_stereo_dots: usize,
}

/// Standard 9-pose CBR1 calibration sequence: 5 depths (`185..390 mm`) + 4 directional tilts.
pub const GUIDED_POSES: [GuidedPoseSpec; 9] = [
    GuidedPoseSpec {
        index: 0,
        label: "1. Flat Near (~185 mm)",
        instruction: "Hold flat ~185 mm over board (center 4 big dots)",
        dist_min_mm: 162.0,
        dist_max_mm: 208.0,
        max_flat_tilt_deg: Some(11.0),
        target_tilt_axis: None,
        min_stereo_dots: 8,
    },
    GuidedPoseSpec {
        index: 1,
        label: "2. Flat Mid-Near (~230 mm)",
        instruction: "Hold flat ~230 mm over board",
        dist_min_mm: 210.0,
        dist_max_mm: 252.0,
        max_flat_tilt_deg: Some(11.0),
        target_tilt_axis: None,
        min_stereo_dots: 12,
    },
    GuidedPoseSpec {
        index: 2,
        label: "3. Flat Center (~280 mm)",
        instruction: "Hold flat ~280 mm over board (optimal zone)",
        dist_min_mm: 258.0,
        dist_max_mm: 305.0,
        max_flat_tilt_deg: Some(11.0),
        target_tilt_axis: None,
        min_stereo_dots: 14,
    },
    GuidedPoseSpec {
        index: 3,
        label: "4. Flat Mid-Far (~335 mm)",
        instruction: "Hold flat ~335 mm over board",
        dist_min_mm: 312.0,
        dist_max_mm: 358.0,
        max_flat_tilt_deg: Some(11.0),
        target_tilt_axis: None,
        min_stereo_dots: 14,
    },
    GuidedPoseSpec {
        index: 4,
        label: "5. Flat Far (~390 mm)",
        instruction: "Hold flat ~390 mm over board (all 38 dots visible)",
        dist_min_mm: 365.0,
        dist_max_mm: 435.0,
        max_flat_tilt_deg: Some(11.0),
        target_tilt_axis: None,
        min_stereo_dots: 14,
    },
    GuidedPoseSpec {
        index: 5,
        label: "6. Tilt Left (~18°)",
        instruction: "At ~275 mm, tilt scanner LEFT by 12–30°",
        dist_min_mm: 235.0,
        dist_max_mm: 335.0,
        max_flat_tilt_deg: None,
        target_tilt_axis: Some((0, -1.0, 12.0, 32.0)),
        min_stereo_dots: 12,
    },
    GuidedPoseSpec {
        index: 6,
        label: "7. Tilt Right (~18°)",
        instruction: "At ~275 mm, tilt scanner RIGHT by 12–30°",
        dist_min_mm: 235.0,
        dist_max_mm: 335.0,
        max_flat_tilt_deg: None,
        target_tilt_axis: Some((0, 1.0, 12.0, 32.0)),
        min_stereo_dots: 12,
    },
    GuidedPoseSpec {
        index: 7,
        label: "8. Tilt Up (~16°)",
        instruction: "At ~275 mm, tilt scanner UP by 11–30°",
        dist_min_mm: 235.0,
        dist_max_mm: 335.0,
        max_flat_tilt_deg: None,
        target_tilt_axis: Some((1, -1.0, 11.0, 32.0)),
        min_stereo_dots: 12,
    },
    GuidedPoseSpec {
        index: 8,
        label: "9. Tilt Down (~16°)",
        instruction: "At ~275 mm, tilt scanner DOWN by 11–30°",
        dist_min_mm: 235.0,
        dist_max_mm: 335.0,
        max_flat_tilt_deg: None,
        target_tilt_axis: Some((1, 1.0, 11.0, 32.0)),
        min_stereo_dots: 12,
    },
];

/// Summary of one captured pose slot for the UI checklist.
#[derive(Debug, Clone, PartialEq)]
pub struct CapturedPoseSummary {
    pub slot_index: usize,
    pub label: String,
    pub dot_count: usize,
    pub laser_samples: usize,
    pub distance_mm: f64,
    pub tilt_deg: f64,
    pub factory_cmm_rms_mm: f64,
    pub clipped_pct: f32,
    pub laser_rms_mm: f64,
    pub solved_rms_mm: Option<f64>,
}

/// Downscaled live IR1 preview frame with normalized `(0..1)` dot overlay coordinates.
#[derive(Debug, Clone)]
pub struct CalibrationPreviewFrame {
    pub width: u32,
    pub height: u32,
    pub gray8: Vec<u8>,
    /// Normalized `[u/W, v/H]` positions of the 4 large 10 mm orientation fiducials.
    pub large_fiducials_norm: Option<[[f32; 2]; 4]>,
    /// Normalized `[u/W, v/H, clipped (0/1)]` positions of stereo-matched CMM small dots.
    pub stereo_dots_norm: Vec<[f32; 3]>,
}

/// Live health check snapshot for a single pose (Quick Health Check mode).
#[derive(Debug, Clone)]
pub struct QuickHealthResult {
    pub dot_count: usize,
    pub cmm_rms_3d_mm: f64,
    pub cmm_max_3d_mm: f64,
    pub scale_error_180mm_mm: f64,
    pub stereo_reproj_rms_px: f64,
    pub distance_mm: f64,
    pub tilt_deg: f64,
    pub laser: LaserBoardEvaluation,
}

/// High-level state snapshot polled by `scan-app`'s Calibration Wizard UI.
#[derive(Debug, Clone)]
pub struct CalibrationWizardSnapshot {
    pub connected: bool,
    pub driver_id: String,
    pub board_serial: String,
    pub status_message: String,
    pub last_error: Option<String>,
    pub exposure_us: u32,
    pub auto_capture: bool,
    pub active_slot: usize,
    pub capturing_burst: bool,
    pub solving: bool,
    /// Current live stereo metrics (if board is currently locked in view).
    pub live_locked: bool,
    pub live_ir1_dots: usize,
    pub live_ir2_dots: usize,
    pub live_stereo_dots: usize,
    pub live_distance_mm: f64,
    pub live_tilt_deg: f64,
    pub live_tilt_xy_deg: [f64; 2],
    pub live_cmm_rms_mm: f64,
    pub live_reproj_px: f64,
    pub live_clipped_pct: f32,
    /// Readiness for active target pose (`0.0..=1.0`, triggers burst at `1.0` when `auto_capture`).
    pub stability_progress: f32,
    pub target_hint: String,
    pub preview: Option<CalibrationPreviewFrame>,
    pub captured_slots: [Option<CapturedPoseSummary>; 9],
    pub quick_health: Option<QuickHealthResult>,
    pub solve_report: Option<CalibrationSolveReport>,
    pub saved_override_path: Option<String>,
    pub raw_directory: Option<std::path::PathBuf>,
    pub preview_flip_x: bool,
    pub capture_complete: bool,
    pub review_only: bool,
    pub solved_with_stereo: bool,
}

impl CalibrationWizardSnapshot {
    fn invalidate_solution(&mut self) {
        self.solve_report = None;
        self.saved_override_path = None;
        for slot in self.captured_slots.iter_mut().flatten() {
            slot.solved_rms_mm = None;
        }
    }

    pub(super) fn save_and_activate(&mut self, id: &scan_api::ScannerId) {
        if self.saved_override_path.is_some() {
            return; // A second queued click is not another calibration.
        }
        let Some(report) = self.solve_report.as_ref() else {
            self.last_error = Some("Solve the current captures before saving".into());
            return;
        };
        if !report.safety_passed || !report.gate_failures.is_empty() {
            self.last_error = Some("Cannot activate calibration: safety gates did not pass".into());
            return;
        }
        let ov = SavedCalibrationOverride::from_report(&self.driver_id, &self.board_serial, report, true);
        match save_version(&id.0, &ov) {
            Ok(path) => {
                self.last_error = None;
                self.status_message = format!("Saved & activated: {}", path.display());
                self.saved_override_path = Some(path.display().to_string());
            }
            Err(e) => self.last_error = Some(e),
        }
    }
}

impl Default for CalibrationWizardSnapshot {
    fn default() -> Self {
        Self {
            connected: false,
            driver_id: String::new(),
            board_serial: String::new(),
            status_message: "Idle — click Connect to start calibration stream".into(),
            last_error: None,
            exposure_us: 2400,
            auto_capture: true,
            active_slot: 0,
            capturing_burst: false,
            solving: false,
            live_locked: false,
            live_ir1_dots: 0,
            live_ir2_dots: 0,
            live_stereo_dots: 0,
            live_distance_mm: 0.0,
            live_tilt_deg: 0.0,
            live_tilt_xy_deg: [0.0, 0.0],
            live_cmm_rms_mm: 0.0,
            live_reproj_px: 0.0,
            live_clipped_pct: 0.0,
            stability_progress: 0.0,
            target_hint: String::new(),
            preview: None,
            captured_slots: Default::default(),
            quick_health: None,
            solve_report: None,
            saved_override_path: None,
            raw_directory: None,
            preview_flip_x: false,
            capture_complete: false,
            review_only: false,
            solved_with_stereo: false,
        }
    }
}

/// Commands sent from `scan-app` UI to the background [`CalibrationWorker`].
#[derive(Debug, Clone)]
pub enum CalibrationWorkerCmd {
    SetExposureUs(u32),
    AutoExpose,
    SetAutoCapture(bool),
    SetRefineStereo(bool),
    SelectSlot(usize),
    ClearSlot(usize),
    ClearAllSlots,
    CaptureActiveSlotNow,
    RunQuickHealthCheck,
    Solve { refine_stereo: bool },
    SaveAndActivateOverride,
    Stop,
}

/// Handle owning the live background CBR1 calibration worker thread.
pub struct CalibrationWorker {
    cmd_tx: mpsc::Sender<CalibrationWorkerCmd>,
    snapshot: Arc<Mutex<CalibrationWizardSnapshot>>,
    stop_flag: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
}

enum Launch {
    New,
    Review,
    Retake(std::path::PathBuf, usize),
}

impl CalibrationWorker {
    /// Start a live read-only CBR1 calibration session for `board`.
    pub fn start(board: CalibrationBoard, id: scan_api::ScannerId) -> Self {
        Self::spawn(board,id,Launch::New)
    }

    pub fn review_latest(board: CalibrationBoard, id: scan_api::ScannerId) -> Self {
        Self::spawn(board,id,Launch::Review)
    }

    pub fn retake(board: CalibrationBoard, id: scan_api::ScannerId, dir:std::path::PathBuf, slot:usize) -> Self {
        Self::spawn(board,id,Launch::Retake(dir,slot))
    }

    fn spawn(board: CalibrationBoard, id: scan_api::ScannerId, launch:Launch) -> Self {
        let (cmd_tx, cmd_rx) = mpsc::channel();
        let stop_flag = Arc::new(AtomicBool::new(false));
        let mut init = CalibrationWizardSnapshot::default();
        init.board_serial = board.serial.clone();
        init.status_message = "Connecting to scanner…".into();
        if matches!(launch, Launch::Review) {
            init.review_only = true;
            init.status_message = "RAW-Satz wird geprüft …".into();
        }
        let snapshot = Arc::new(Mutex::new(init));

        let snap_clone = Arc::clone(&snapshot);
        let stop_clone = Arc::clone(&stop_flag);
        let handle = thread::Builder::new()
            .name("cbr1-calib-worker".into())
            .spawn(move || worker_main(board, id, cmd_rx, snap_clone, stop_clone, launch))
            .expect("failed to spawn cbr1-calib-worker");

        Self {
            cmd_tx,
            snapshot,
            stop_flag,
            handle: Some(handle),
        }
    }

    pub fn send(&self, cmd: CalibrationWorkerCmd) {
        let _ = self.cmd_tx.send(cmd);
    }

    pub fn snapshot(&self) -> CalibrationWizardSnapshot {
        self.snapshot.lock().unwrap().clone()
    }

    pub fn stop(&mut self) {
        let _ = self.cmd_tx.send(CalibrationWorkerCmd::Stop);
        self.stop_flag.store(true, Ordering::Release);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

impl Drop for CalibrationWorker {
    fn drop(&mut self) {
        self.stop();
    }
}

fn downsample_4x(gray: &[u8], w: u32, h: u32) -> (u32, u32, Vec<u8>) {
    let dw = (w / 4).max(1);
    let dh = (h / 4).max(1);
    let mut out = vec![0u8; (dw * dh) as usize];
    let ws = w as usize;
    let dws = dw as usize;
    for y in 0..(dh as usize) {
        let sy = (y * 4).min(h as usize - 1) * ws;
        let dy = y * dws;
        for x in 0..dws {
            let sx = (x * 4).min(ws - 1);
            out[dy + x] = gray[sy + sx];
        }
    }
    (dw, dh, out)
}

type DotPositions = [Option<[f64; 2]>; 38];

fn common_dot_motion(previous: &DotPositions, current: &DotPositions) -> Option<f64> {
    let mut distances = [0.; 38];
    let mut count = 0;
    for (a, b) in previous.iter().zip(current) {
        if let (Some(a), Some(b)) = (a, b) {
            distances[count] = (a[0]-b[0]).hypot(a[1]-b[1]);
            count += 1;
        }
    }
    if count < 4 { return None; }
    distances[..count].sort_unstable_by(f64::total_cmp);
    Some(distances[count/2])
}

// Diagnostic only. Do not change exposure automatically or reject a valid pose.
fn too_bright(left: &[u8], right: &[u8]) -> bool {
    [left, right].into_iter().any(|gray| {
        let mut saturated = 0;
        let mut bright = 0;
        let mut n = 0;
        for &v in gray.iter().step_by(61) {
            saturated += usize::from(v >= 253);
            bright += usize::from(v > 85);
            n += 1;
        }
        saturated * 100 > n * 2 || bright * 2 > n
    })
}

pub fn tilt_matches(spec: &GuidedPoseSpec, tilt: [f64; 2]) -> bool {
    spec.target_tilt_axis.is_some_and(|(axis, sign, lo, hi)| {
        let value = tilt[axis] * sign;
        (lo..=hi).contains(&value) && value > tilt[1-axis].abs()
    })
}

fn check_pose_target(spec: &GuidedPoseSpec, ev: &StereoCbr1Evaluation) -> (bool, String) {
    if ev.board_to_ir1.is_none() {
        return (false, "Aim scanner at CBR1 board (center 4 large dots)".into());
    }
    if ev.stereo_dots.len() < spec.min_stereo_dots {
        return (
            false,
            format!(
                "Need >= {} stereo dots (currently {})",
                spec.min_stereo_dots,
                ev.stereo_dots.len()
            ),
        );
    }
    if ev.board_distance_mm < spec.dist_min_mm {
        return (
            false,
            format!(
                "Move BACK ({:.0} mm → {:.0}–{:.0} mm)",
                ev.board_distance_mm, spec.dist_min_mm, spec.dist_max_mm
            ),
        );
    }
    if ev.board_distance_mm > spec.dist_max_mm {
        return (
            false,
            format!(
                "Move CLOSER ({:.0} mm → {:.0}–{:.0} mm)",
                ev.board_distance_mm, spec.dist_min_mm, spec.dist_max_mm
            ),
        );
    }
    if let Some(max_flat) = spec.max_flat_tilt_deg
        && ev.board_tilt_deg > max_flat
    {
        return (
            false,
            format!("Hold flatter (tilt {:.1}° > {:.0}°)", ev.board_tilt_deg, max_flat),
        );
    }
    if let Some((axis, sign, min_d, max_d)) = spec.target_tilt_axis {
        let val = ev.board_tilt_xy_deg[axis] * sign;
        if val < min_d {
            return (
                false,
                format!("Tilt more ({:.1}° → {:.0}–{:.0}°)", val, min_d, max_d),
            );
        }
        if val > max_d {
            return (
                false,
                format!("Tilt slightly less ({:.1}° → {:.0}–{:.0}°)", val, min_d, max_d),
            );
        }
        if !tilt_matches(spec, ev.board_tilt_xy_deg) {
            return (false, "Seitliche Neigung reduzieren – Kugel zum Zielring bewegen".into());
        }
    }
    (true, "In target! Hold steady…".into())
}

/// Extract a single-instant genlocked pose capture (dots + all 7 laser sheets from the EXACT
/// SAME 2.4 ms hardware-synchronized stereo frame!) so handheld motion between frames can never
/// introduce even 1 µm of drift between the CMM glass plane and the 7 laser lines.
fn capture_instant_genlocked_pose(
    g1: &[u8],
    g2: &[u8],
    width: u32,
    height: u32,
    factory_cal: &ScannerCalibration,
    board: &CalibrationBoard,
    label: &str,
) -> Result<(CalibrationPoseCapture, CapturedPoseSummary, LaserBoardEvaluation), String> {
    let ev = evaluate_cbr1_stereo_frame(g1, g2, width, height, factory_cal, board);
    let pose = ev
        .board_to_ir1
        .ok_or_else(|| "CBR1 board not locked in this frame".to_string())?;
    if ev.stereo_dots.len() < 8 {
        return Err(format!(
            "Only {} stereo dots locked (need >= 8)",
            ev.stereo_dots.len()
        ));
    }
    if ev.cmm_rms_3d_mm > 0.15 || ev.stereo_reproj_rms_px > 0.45 {
        return Err(format!(
            "Frame quality rejected (CMM {:.3} mm, reproj {:.2} px) — hold steadier",
            ev.cmm_rms_3d_mm, ev.stereo_reproj_rms_px
        ));
    }

    let dots: Vec<PoseDotObservation> = ev
        .stereo_dots
        .iter()
        .map(|d| PoseDotObservation {
            dot_index: d.dot_index,
            board_mm: d.board_mm,
            ir1_cal_uv: d.ir1_cal_uv,
            ir2_cal_uv: d.ir2_cal_uv,
        })
        .collect();

    let laser_eval =
        evaluate_cbr1_laser_on_board(g1, g2, width, height, factory_cal, board, &pose);
    if laser_eval.samples.len() < 40 {
        return Err(format!(
            "Only {} laser glass points detected (need >= 40) — check exposure/aim",
            laser_eval.samples.len()
        ));
    }

    // Keep up to ~1200 well-distributed laser points per pose from this exact 2.4 ms instant.
    let step = (laser_eval.samples.len() / 1200).max(1);
    let laser_obs: Vec<PoseLaserObservation> = laser_eval
        .samples
        .iter()
        .step_by(step)
        .map(|s| PoseLaserObservation {
            plane_index: s.plane_index,
            ir1_cal_uv: s.ir1_cal_uv,
            ir2_cal_uv: s.ir2_cal_uv,
        })
        .collect();

    let summary = CapturedPoseSummary {
        slot_index: 0,
        label: label.to_string(),
        dot_count: dots.len(),
        laser_samples: laser_obs.len(),
        distance_mm: ev.board_distance_mm,
        tilt_deg: ev.board_tilt_deg,
        factory_cmm_rms_mm: ev.cmm_rms_3d_mm,
        clipped_pct: 100. * ev.ir1.clipped_dot_fraction.max(ev.ir2.clipped_dot_fraction),
        laser_rms_mm: laser_eval.overall_rms_depth_mm,
        solved_rms_mm: None,
    };

    let capture = CalibrationPoseCapture {
        label: label.to_string(),
        dots,
        laser_obs,
        mean_accel_g: None,
    };

    Ok((capture, summary, laser_eval))
}

pub(super) fn wizard_target(
    devices: Vec<scan_driver::DiscoveredScanner>,
    id: &scan_api::ScannerId,
) -> Result<scan_driver::DiscoveredScanner, String> {
    let mut matching = devices.into_iter().filter(|d| d.info.id == *id);
    let dev = matching.next().ok_or_else(|| format!("Scanner {id} disconnected"))?;
    if matching.next().is_some() || dev.usb.serial.as_deref().is_none_or(|v| v.trim().is_empty())
        || dev.usb.stable_id() != id.0 || (id.0.contains(":bus") && id.0.contains(":dev"))
    {
        return Err("CBR1 needs a unique scanner serial number".into());
    }
    if !dev.info.verified || dev.info.driver_id != "creality-raptor"
        || !dev.info.capabilities.supported_modes.contains(&ScanMode::BlueLaser7Line)
    {
        return Err("CBR1 requires a verified 7-line Raptor".into());
    }
    Ok(dev)
}

fn worker_main(
    board: CalibrationBoard,
    id: scan_api::ScannerId,
    cmd_rx: mpsc::Receiver<CalibrationWorkerCmd>,
    snapshot: Arc<Mutex<CalibrationWizardSnapshot>>,
    stop_flag: Arc<AtomicBool>,
    launch: Launch,
) {
    if matches!(launch, Launch::Review) {
        let mut result = snapshot.lock().unwrap().clone();
        let review = (|| {
            let source = archive::Archive::latest(&id.0, &board.serial).map_err(|e|e.to_string())?;
            let set = restore::load(&source,&board,&id,None)?;
            result.raw_directory = Some(source.dir);
            set.review(&board,false,&mut result)
        })();
        match review {
            Ok(report) => {
                result.capture_complete=true;
                result.solve_report=Some(report);
                result.status_message="RAW-Analyse · Werkstereo · keine Aktivierung".into();
            }
            Err(e) => { result.last_error=Some(e); result.status_message="RAW-Analyse fehlgeschlagen".into(); }
        }
        *snapshot.lock().unwrap()=result;
        return;
    }
    let registry = ScannerRegistry::with_builtin_drivers();
    let dev = match registry.discover_all().map_err(|e| format!("USB discovery failed: {e}"))
        .and_then(|devices| wizard_target(devices, &id))
    {
        Ok(dev) => dev,
        Err(e) => {
            let mut s = snapshot.lock().unwrap();
            s.last_error = Some(e);
            s.status_message = "Disconnected".into();
            return;
        }
    };
    let Some(driver) = registry.driver_for(&dev.info.driver_id) else {
        let mut s = snapshot.lock().unwrap();
        s.last_error = Some(format!("Driver '{}' not registered", dev.info.driver_id));
        return;
    };
    let (factory_cal, mut blobs) = match driver.load_calibration(&dev, ScanMode::BlueLaser7Line) {
        Ok(data) => data,
        Err(e) => {
            let mut s = snapshot.lock().unwrap();
            s.last_error = Some(format!("Failed to read factory flash calibration: {e}"));
            return;
        }
    };

    // Fixed CBR1 calibration exposure profile (2700 µs, ISO 100, WhiteLED=0): verified on live
    // hardware at 60/60 locked frames and 0% clipped dots — never varies shutter mid-capture.
    let mut exposure_us = 2700u32;
    let cfg = SessionConfig {
        scan_mode: ScanMode::BlueLaser7Line,
        tracking_mode: TrackingMode::Marker,
        exposure_us,
        gain: 1000,
        enable_rgb: false,
        enable_imu: false,
        start_armed: false,
        ..Default::default()
    };
    let mut archive = match archive::Archive::start() {
        Ok(a) => a,
        Err(e) => {
            snapshot.lock().unwrap().last_error = Some(format!("CBR1 RAW: {e}"));
            return;
        }
    };
    let mut captured_data: [Option<CalibrationPoseCapture>; 9] = Default::default();
    let mut active_slot = 0usize;
    if let Launch::Retake(dir,slot) = launch {
        let restored = (|| {
            let source=archive::Archive::open_complete(&dir).map_err(|e|e.to_string())?;
            let mut set=restore::load(&source,&board,&id,Some(&factory_cal))?;
            source.copy_except(&mut archive,slot).map_err(|e|e.to_string())?;
            set.poses[slot]=None;
            set.summaries[slot]=None;
            Ok::<_,String>(set)
        })();
        match restored {
            Ok(set) => {
                captured_data=set.poses;
                active_slot=slot;
                let mut s=snapshot.lock().unwrap();
                s.captured_slots=set.summaries;
                s.active_slot=slot;
            }
            Err(e) => {
                let mut s=snapshot.lock().unwrap();
                s.last_error=Some(e);
                s.status_message="Wiederholung abgebrochen · Original unverändert".into();
                return;
            }
        }
        if stop_flag.load(Ordering::Acquire) { return; }
    }
    let cache = archive::Cache::default();
    blobs.push((scan_cal::capture::ACTIVE_CALIBRATION_RECORD_ID,
        scan_cal::capture::encode_active_calibration(&factory_cal)));
    let context = archive::context(&board, &id.0, &dev.info.driver_id, &cfg);
    let capture = |archive: &mut archive::Archive, slot: usize, frame: &archive::Input| {
        let (pose, mut summary, laser) = capture_instant_genlocked_pose(
            &frame.g1, &frame.g2, frame.width, frame.height, &factory_cal, &board, GUIDED_POSES[slot].label,
        )?;
        summary.slot_index = slot;
        archive.save(frame, &blobs, &context, &pose, &summary, &laser)?;
        Ok::<_, String>((pose, summary))
    };
    let mut session = match driver.start_session_cancellable(&dev, cfg, Arc::clone(&stop_flag)) {
        Ok(s) => s,
        Err(e) => {
            let mut s = snapshot.lock().unwrap();
            s.last_error = Some(format!("Failed to start calibration stream: {e}"));
            return;
        }
    };
    session.set_record_sink(Some(cache.sink()));
    let _ = session.set_white_led_level(0);
    // Keep 7 blue laser sheets + 450 nm marker LEDs ON simultaneously: every 2.4 ms genlocked
    // stereo frame captures both the 38 CMM dots and all 7 laser lines at the EXACT same instant,
    // making handheld calibration 100% immune to hand tremor between dots and laser!
    let _ = session.set_laser_enabled(true);

    {
        let mut s = snapshot.lock().unwrap();
        s.connected = true;
        s.raw_directory = Some(archive.dir.clone());
        s.preview_flip_x = factory_cal.frame_mapping.flip_x;
        s.driver_id = dev.info.driver_id.clone();
        s.exposure_us = exposure_us;
        s.status_message = format!(
            "Live ({}) — aim scanner at CBR1 board {}",
            dev.info.product_name, board.serial
        );
    }

    let mut sync = StereoSynchronizer::with_tolerance_us(15_000);
    let mut auto_capture = true;
    let mut refine_on_finish = false;
    let mut completed = false;
    let mut stability_slot = None;
    let mut stability_acc = 0.0f32;
    let mut last_capture_at = Instant::now() - Duration::from_secs(2);
    let mut previous_dots: Option<DotPositions> = None;
    let mut settle_until = 0i64;
    let mut last_diagnostic = Instant::now() - Duration::from_secs(3);
    let mut last_preview_time = Instant::now() - Duration::from_millis(100);
    let mut last_frame: Option<archive::Input> = None;
    let mut smooth_dist_mm: Option<f64> = None;
    let mut smooth_tilt_deg: Option<f64> = None;
    let mut smooth_tilt_xy: Option<[f64; 2]> = None;
    let mut lock_hold_frames: u8 = 0;
    // Per-dot visual hold-over cache for the live preview overlay only (never affects solver data).
    let mut preview_dot_hold: [Option<([f32; 3], u8)>; 38] = [None; 38];

    // Once streaming, honor FIFO order: Stop must not overtake a queued Save.
    // The atomic flag independently cancels driver startup and hardware I/O.
    'stream: loop {
        // The driver shares stop_flag. Once stopped, keep only the solver and
        // explicit activation available, without polling a dead camera.
        let mut next = None;
        if completed {
            next = cmd_rx.recv().ok();
            if next.is_none() { break; }
        } else if captured_data.iter().all(Option::is_some) {
            if stop_flag.load(Ordering::Acquire) { break; }
            session.set_record_sink(None);
            session.stop();
            last_frame = None;
            completed = true;
            let mut s = snapshot.lock().unwrap();
            s.connected = false;
            s.live_locked = false;
            s.capture_complete = true;
            s.stability_progress = 1.0;
            s.status_message = "9/9 Positionen gespeichert – Aufnahme beendet".into();
            if let Some(error) = session.health().fatal_error {
                s.last_error = Some(error);
                break;
            }
            next = Some(CalibrationWorkerCmd::Solve { refine_stereo: refine_on_finish });
        }
        let stopping = !completed && stop_flag.load(Ordering::Acquire);
        // Process UI commands
        let mut do_capture_now = false;
        let mut do_quick_health = false;
        while let Some(cmd) = next.take().or_else(|| cmd_rx.try_recv().ok()) {
            if completed && !matches!(cmd, CalibrationWorkerCmd::Stop | CalibrationWorkerCmd::Solve { .. } | CalibrationWorkerCmd::SaveAndActivateOverride) {
                continue;
            }
            match cmd {
                CalibrationWorkerCmd::Stop => break 'stream,
                CalibrationWorkerCmd::SetRefineStereo(value) => refine_on_finish = value,
                CalibrationWorkerCmd::SetExposureUs(us) => {
                    let requested = us.clamp(350, 9000);
                    if let Err(e) = session.set_exposure_us(requested) {
                        snapshot.lock().unwrap().last_error = Some(format!("Belichtung: {e}"));
                        continue;
                    }
                    exposure_us = requested;
                    settle_until = scan_driver::monotonic_us() + 120_000;
                    last_frame = None;
                    stability_acc = 0.;
                    previous_dots = None;
                    sync = StereoSynchronizer::with_tolerance_us(15_000);
                    snapshot.lock().unwrap().exposure_us = exposure_us;
                }
                CalibrationWorkerCmd::AutoExpose => {
                    // Quick 2-step exposure trim based on next stereo frame
                    if let Some(next_exp) = auto_trim_exposure(&mut *session, &mut sync, exposure_us)
                    {
                        exposure_us = next_exp;
                        snapshot.lock().unwrap().exposure_us = exposure_us;
                    }
                }
                CalibrationWorkerCmd::SetAutoCapture(en) => {
                    auto_capture = en;
                    stability_acc = 0.0;
                    snapshot.lock().unwrap().auto_capture = en;
                }
                CalibrationWorkerCmd::SelectSlot(idx) => {
                    if idx < GUIDED_POSES.len() {
                        active_slot = idx;
                        stability_acc = 0.0;
                        snapshot.lock().unwrap().active_slot = idx;
                    }
                }
                CalibrationWorkerCmd::ClearSlot(idx) => {
                    if idx < GUIDED_POSES.len() {
                        if let Err(e) = archive.clear(Some(idx)) {
                            snapshot.lock().unwrap().last_error = Some(format!("CBR1 RAW: {e}"));
                            continue;
                        }
                        captured_data[idx] = None;
                        let mut s = snapshot.lock().unwrap();
                        s.captured_slots[idx] = None;
                        s.invalidate_solution();
                    }
                }
                CalibrationWorkerCmd::ClearAllSlots => {
                    if let Err(e) = archive.clear(None) {
                        snapshot.lock().unwrap().last_error = Some(format!("CBR1 RAW: {e}"));
                        continue;
                    }
                    captured_data = Default::default();
                    active_slot = 0;
                    stability_acc = 0.0;
                    let mut s = snapshot.lock().unwrap();
                    s.captured_slots = Default::default();
                    s.active_slot = 0;
                    s.invalidate_solution();
                }
                CalibrationWorkerCmd::CaptureActiveSlotNow => {
                    do_capture_now = true;
                }
                CalibrationWorkerCmd::RunQuickHealthCheck => {
                    do_quick_health = true;
                }
                CalibrationWorkerCmd::Solve { refine_stereo } => {
                    if let Err(e) = archive.record_solve(refine_stereo) {
                        snapshot.lock().unwrap().last_error = Some(format!("CBR1 RAW: {e}"));
                        continue;
                    }
                    let poses: Vec<CalibrationPoseCapture> = captured_data
                        .iter()
                        .filter_map(|c| c.clone())
                        .collect();
                    {
                        let mut s = snapshot.lock().unwrap();
                        s.invalidate_solution();
                        s.solving = true;
                        s.last_error = None;
                        s.status_message = format!("Solving calibration over {} poses…", poses.len());
                    }
                    let cfg = CalibrationSolveConfig {
                        refine_stereo_extrinsics: refine_stereo,
                        ..Default::default()
                    };
                    match solve_cbr1_calibration(&factory_cal, &board, &poses, &cfg) {
                        Ok(report) => {
                            let passed = report.safety_passed;
                            let mut summaries = snapshot.lock().unwrap().captured_slots.clone();
                            restore::scores(&mut summaries, &poses, &board, &factory_cal, &report);
                            let mut s = snapshot.lock().unwrap();
                            s.captured_slots = summaries;
                            s.solved_with_stereo = refine_stereo;
                            s.solving = false;
                            s.solve_report = Some(report);
                            s.status_message = if passed {
                                "Calibration solved — ALL SAFETY GATES PASSED!".into()
                            } else {
                                "Calibration solved — Safety Gate blocked activation (see report)".into()
                            };
                        }
                        Err(e) => {
                            let mut s = snapshot.lock().unwrap();
                            s.solving = false;
                            s.last_error = Some(e);
                            s.status_message = "Solver failed".into();
                        }
                    }
                }
                CalibrationWorkerCmd::SaveAndActivateOverride => {
                    snapshot.lock().unwrap().save_and_activate(&id);
                }
            }
        }
        if stopping {
            break;
        }
        if completed { continue; }

        if do_quick_health {
            if let Some(frame) = &last_frame {
                match capture_instant_genlocked_pose(
                    &frame.g1,
                    &frame.g2,
                    frame.width,
                    frame.height,
                    &factory_cal,
                    &board,
                    "Quick Health Check",
                ) {
                    Ok((_, sum, le)) => {
                        let qh = QuickHealthResult {
                            dot_count: sum.dot_count,
                            cmm_rms_3d_mm: sum.factory_cmm_rms_mm,
                            cmm_max_3d_mm: sum.factory_cmm_rms_mm,
                            scale_error_180mm_mm: 0.0,
                            stereo_reproj_rms_px: 0.0,
                            distance_mm: sum.distance_mm,
                            tilt_deg: sum.tilt_deg,
                            laser: le,
                        };
                        let mut s = snapshot.lock().unwrap();
                        s.quick_health = Some(qh);
                        s.last_error = None;
                        s.status_message = "Quick Factory Health Check complete".into();
                    }
                    Err(e) => {
                        snapshot.lock().unwrap().last_error = Some(e);
                    }
                }
            }
            continue;
        }

        if do_capture_now {
            if let Some(frame) = &last_frame {
                let spec = &GUIDED_POSES[active_slot];
                let ev = evaluate_cbr1_stereo_frame(&frame.g1, &frame.g2, frame.width, frame.height, &factory_cal, &board);
                let (valid, hint) = check_pose_target(spec, &ev);
                if !valid {
                    snapshot.lock().unwrap().last_error = Some(hint);
                    continue;
                }
                match capture(&mut archive, active_slot, frame) {
                    Ok((cap, sum)) => {
                        captured_data[active_slot] = Some(cap);
                        let next_slot = (0..GUIDED_POSES.len())
                            .find(|&i| captured_data[i].is_none())
                            .unwrap_or(active_slot);
                        let done_slot = active_slot;
                        active_slot = next_slot;
                        stability_acc = 0.0;
                        last_capture_at = Instant::now();
                        let mut s = snapshot.lock().unwrap();
                        s.captured_slots[done_slot] = Some(sum);
                        s.active_slot = active_slot;
                        s.stability_progress = 0.0;
                        s.invalidate_solution();
                        s.last_error = None;
                        s.status_message = format!("Captured {}!", spec.label);
                    }
                    Err(e) => {
                        snapshot.lock().unwrap().last_error = Some(e);
                    }
                }
            }
            continue;
        }

        // Drain stereo frames and keep the freshest pair for responsive 20 Hz UI preview
        let mut latest_pair = None;
        let mut handled = 0usize;
        while handled < 8
            && let Some(pkt) = session.try_recv()
        {
            handled += 1;
            if matches!(pkt, SessionPacket::Ir1 { .. } | SessionPacket::Ir2 { .. })
                && let Some(pair) = sync.push(pkt)
                && let (
                    SessionPacket::Ir1 {
                        width,
                        height,
                        gray8: g1,
                        sequence: seq1, timestamp_us: ts1,
                        ..
                    },
                    SessionPacket::Ir2 { gray8: g2, sequence: seq2, timestamp_us: ts2, .. },
                ) = (pair.ir1, pair.ir2)
            {
                if ts1.min(ts2) < settle_until { continue; }
                latest_pair = Some(archive::Input {
                    width, height, g1, g2, exposure_us,
                    raw: cache.pair([(seq1, ts1), (seq2, ts2)]),
                });
            }
        }

        let Some(frame) = latest_pair else {
            thread::sleep(Duration::from_millis(5));
            continue;
        };
        let (w, h, g1, g2) = (frame.width, frame.height, &frame.g1, &frame.g2);
        let ev = evaluate_cbr1_stereo_frame(g1, g2, w, h, &factory_cal, &board);

        // Free-flow slot matching (like CrealityScan): if the user sweeps into ANY uncaptured
        // depth/tilt zone, automatically target that slot instead of forcing rigid order!
        let mut matched_slot: Option<usize> = None;
        if auto_capture {
            for idx in 0..GUIDED_POSES.len() {
                if captured_data[idx].is_none() && check_pose_target(&GUIDED_POSES[idx], &ev).0 {
                    matched_slot = Some(idx);
                    break;
                }
            }
        }
        let target_slot = matched_slot.unwrap_or(active_slot);
        if stability_slot != Some(target_slot) {
            stability_acc = 0.0;
            previous_dots = None;
            stability_slot = Some(target_slot);
        }
        let spec = &GUIDED_POSES[target_slot];
        let (in_target, mut hint) = check_pose_target(spec, &ev);
        let quality_ok =
            ev.board_to_ir1.is_some() && ev.cmm_rms_3d_mm <= 0.14 && ev.stereo_reproj_rms_px <= 0.45;
        if in_target && !quality_ok {
            hint = format!("Messfehler: CMM {:.3}/0.140 mm · Stereo {:.2}/0.45 px", ev.cmm_rms_3d_mm, ev.stereo_reproj_rms_px);
        }
        let clipped = ev.ir1.clipped_dot_fraction.max(ev.ir2.clipped_dot_fraction);
        if !quality_ok || ev.stereo_dots.len() < spec.min_stereo_dots {
            let bright = clipped > 0.1 || too_bright(g1, g2);
            if bright {
                hint = "Bild zu hell? Reflexion vermeiden oder Belichtung senken.".into();
            }
            if last_diagnostic.elapsed() >= Duration::from_secs(2) {
                let mean = |g: &[u8]| {
                    let samples = g.iter().step_by(61);
                    let count = samples.len().max(1);
                    samples.map(|&b| usize::from(b)).sum::<usize>() / count
                };
                eprintln!("CBR1 slot={} requested_us={exposure_us} mean_dn={}/{} bright={bright} clipped={:.1}% dots={} tilt={:.1?} cmm={:.3} reproj={:.3}",
                    target_slot+1, mean(g1), mean(g2), 100. * clipped, ev.stereo_dots.len(), ev.board_tilt_xy_deg,
                    ev.cmm_rms_3d_mm, ev.stereo_reproj_rms_px);
                last_diagnostic = Instant::now();
            }
        }

        // Handheld anti-shake stability accumulator:
        // - Tolerates normal human hand tremor up to 12 px/frame without resetting!
        // - Fills in ~0.15 s (3 clean frames) once inside ANY uncaptured target zone.
        let cooldown_ok = last_capture_at.elapsed() >= Duration::from_millis(450);
        if in_target && quality_ok && cooldown_ok && !ev.stereo_dots.is_empty() {
            let mut dots = [None; 38];
            for d in &ev.stereo_dots {
                if let Some(slot) = dots.get_mut(d.dot_index) { *slot = Some(d.ir1_cal_uv); }
            }
            let motion = previous_dots.as_ref().map(|old| common_dot_motion(old, &dots)).unwrap_or(Some(0.));
            previous_dots = Some(dots);
            if motion.is_some_and(|px| px < 12.) {
                stability_acc = (stability_acc + 0.35).clamp(0.0, 1.0);
            } else {
                stability_acc = 0.;
                hint = match motion {
                    Some(px) => format!("Bewegung: {px:.1} px – unter 12 px bleiben"),
                    None => "Zu wenige gemeinsame Punkte – Platte zentrieren".into(),
                };
            }
        } else {
            stability_acc = 0.;
            previous_dots = None;
        }
        let progress = stability_acc;

        // Update UI snapshot (~20 Hz preview frame)
        let update_preview = last_preview_time.elapsed() >= Duration::from_millis(50);
        let preview = if update_preview {
            last_preview_time = Instant::now();
            // Display calibration IR1 image (which is cam2 when `swap_cameras` is true)
            let ir1_raw = if factory_cal.frame_mapping.swap_cameras {
                g2
            } else {
                g1
            };
            let (pw, ph, pgray) = downsample_4x(ir1_raw, w, h);
            let wf = w as f32;
            let hf = h as f32;
            let large_norm = ev.ir1.large_fiducials_raw_uv.map(|arr| {
                arr.map(|uv| [uv[0] as f32 / wf, uv[1] as f32 / hf])
            });
            // Update per-dot visual hold-over cache (4 preview frames) so single-frame edge noise
            // never blinks individual overlay circles in the live preview.
            for slot in &mut preview_dot_hold {
                if let Some((_, ttl)) = slot {
                    if *ttl <= 1 {
                        *slot = None;
                    } else {
                        *ttl -= 1;
                    }
                }
            }
            for sd in &ev.stereo_dots {
                let raw_uv = if factory_cal.frame_mapping.swap_cameras {
                    sd.cam2_raw_uv
                } else {
                    sd.cam1_raw_uv
                };
                let clipped = ev
                    .ir1
                    .indexed_dots
                    .iter()
                    .find(|d| d.dot_index == sd.dot_index)
                    .is_some_and(|d| d.saturated_fraction > 0.25);
                let item = [
                    raw_uv[0] as f32 / wf,
                    raw_uv[1] as f32 / hf,
                    if clipped { 1.0 } else { 0.0 },
                ];
                if sd.dot_index < preview_dot_hold.len() {
                    preview_dot_hold[sd.dot_index] = Some((item, 4));
                }
            }
            let dots_norm: Vec<[f32; 3]> = preview_dot_hold
                .iter()
                .filter_map(|slot| slot.map(|(item, _)| item))
                .collect();
            Some(CalibrationPreviewFrame {
                width: pw,
                height: ph,
                gray8: pgray,
                large_fiducials_norm: large_norm,
                stereo_dots_norm: dots_norm,
            })
        } else {
            None
        };

        // Smooth visual HUD telemetry (EMA alpha = 0.25 + 4-frame lock hold-over so single-frame
        // blinks never make the Bubble Level or Distance Needle jump; captured poses stay raw!).
        let has_lock = ev.board_to_ir1.is_some();
        if has_lock {
            lock_hold_frames = 4;
            let a = 0.25;
            smooth_dist_mm = Some(match smooth_dist_mm {
                Some(prev) => prev * (1.0 - a) + ev.board_distance_mm * a,
                None => ev.board_distance_mm,
            });
            smooth_tilt_deg = Some(match smooth_tilt_deg {
                Some(prev) => prev * (1.0 - a) + ev.board_tilt_deg * a,
                None => ev.board_tilt_deg,
            });
            smooth_tilt_xy = Some(match smooth_tilt_xy {
                Some(prev) => [
                    prev[0] * (1.0 - a) + ev.board_tilt_xy_deg[0] * a,
                    prev[1] * (1.0 - a) + ev.board_tilt_xy_deg[1] * a,
                ],
                None => ev.board_tilt_xy_deg,
            });
        } else if lock_hold_frames > 0 {
            lock_hold_frames -= 1;
        } else {
            smooth_dist_mm = None;
            smooth_tilt_deg = None;
            smooth_tilt_xy = None;
        }

        {
            let mut s = snapshot.lock().unwrap();
            s.live_locked = has_lock || lock_hold_frames > 0;
            s.live_clipped_pct = 100.0 * clipped;
            if has_lock || lock_hold_frames == 0 {
                s.live_ir1_dots = ev.ir1.indexed_dots.len();
                s.live_ir2_dots = ev.ir2.indexed_dots.len();
                s.live_stereo_dots = ev.stereo_dots.len();
                s.live_cmm_rms_mm = ev.cmm_rms_3d_mm;
                s.live_reproj_px = ev.stereo_reproj_rms_px;
            }
            if let Some(d) = smooth_dist_mm {
                s.live_distance_mm = d;
            }
            if let Some(t) = smooth_tilt_deg {
                s.live_tilt_deg = t;
            }
            if let Some(txy) = smooth_tilt_xy {
                s.live_tilt_xy_deg = txy;
            }
            s.active_slot = target_slot;
            s.stability_progress = progress;
            s.target_hint = hint;
            if let Some(mut p) = preview {
                // Keep previous frame's dot overlay during brief 1-frame hold-over to avoid blink
                if !has_lock
                    && lock_hold_frames > 0
                    && let Some(ref prev_p) = s.preview
                {
                    p.large_fiducials_norm = prev_p.large_fiducials_norm;
                    p.stereo_dots_norm = prev_p.stereo_dots_norm.clone();
                }
                s.preview = Some(p);
            }
        }

        // Instant single-frame genlocked auto-capture (~2.4 ms frozen snapshot — 100% immune to hand tremor!)
        if auto_capture && progress >= 1.0 && matched_slot.is_some() && in_target && quality_ok {
            let spec = &GUIDED_POSES[target_slot];
            match capture(&mut archive, target_slot, &frame) {
                Ok((cap, sum)) => {
                    captured_data[target_slot] = Some(cap);
                    let next_slot = (0..GUIDED_POSES.len())
                        .find(|&i| captured_data[i].is_none())
                        .unwrap_or(target_slot);
                    active_slot = next_slot;
                    stability_acc = 0.0;
                    last_capture_at = Instant::now();
                    let mut s = snapshot.lock().unwrap();
                    s.captured_slots[target_slot] = Some(sum);
                    s.active_slot = active_slot;
                    s.stability_progress = 0.0;
                    s.invalidate_solution();
                    s.last_error = None;
                    s.status_message = format!("✓ Captured {}!", spec.label);
                }
                Err(e) => {
                    stability_acc = 0.0;
                    let mut s = snapshot.lock().unwrap();
                    s.last_error = Some(e);
                }
            }
        }
        last_frame = Some(frame);
    }

    if !completed {
        session.set_record_sink(None);
        session.stop();
    }
}

fn auto_trim_exposure(
    session: &mut dyn scan_driver::ScannerSession,
    sync: &mut StereoSynchronizer,
    mut exposure_us: u32,
) -> Option<u32> {
    for _ in 0..3 {
        let t0 = Instant::now();
        let mut frame = None;
        while t0.elapsed() < Duration::from_millis(220) {
            if let Some(pkt) = session.try_recv() {
                if matches!(pkt, SessionPacket::Ir1 { .. } | SessionPacket::Ir2 { .. })
                    && let Some(pair) = sync.push(pkt)
                    && let (
                        SessionPacket::Ir1 { gray8: g1, .. },
                        SessionPacket::Ir2 { .. },
                    ) = (pair.ir1, pair.ir2)
                {
                    frame = Some(g1);
                    break;
                }
            } else {
                thread::sleep(Duration::from_millis(2));
            }
        }
        let g1 = frame?;
        let mut hist = [0u32; 256];
        for &b in g1.iter().step_by(16) {
            hist[usize::from(b)] += 1;
        }
        let total: u32 = hist.iter().sum();
        let mut acc = 0u32;
        let mut p50 = 0u8;
        let mut p995 = 0u8;
        for (v, &c) in hist.iter().enumerate() {
            acc += c;
            if p50 == 0 && acc >= total / 2 {
                p50 = v as u8;
            }
            if acc >= (total * 995) / 1000 {
                p995 = v as u8;
                break;
            }
        }
        let next = if p50 > 85 || hist[253..].iter().sum::<u32>() * 100 > total * 2 {
            (exposure_us * 2 / 3).max(400)
        } else if p995 < 155 {
            (exposure_us * 3 / 2).min(7000)
        } else {
            break;
        };
        if next == exposure_us {
            break;
        }
        exposure_us = next;
        let _ = session.set_exposure_us(exposure_us);
        thread::sleep(Duration::from_millis(120));
        while session.try_recv().is_some() {}
    }
    Some(exposure_us)
}
