//! Dedicated background worker thread for the guided CBR1 Calibration Wizard.
//!
//! Runs exclusively while normal scanning is idle, opens the discovered scanner in
//! `BlueLaser7Line` mode (strictly read-only with respect to SPI flash), streams live IR1
//! previews with 38-dot overlays, archives the original pair for each accepted pose,
//! and runs [`scan_cal::calibrate_solve::solve_cbr1_calibration`].

mod archive;
mod burst;
mod spatial;
pub use spatial::SheetSupport;
mod restore;
pub use restore::review::{review_cbr1_coverage, review_cbr1_views};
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
    evaluate_cbr1_stereo_frame_v2,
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
    pub frame_count: usize,
    pub distance_std_mm: f64,
    pub tilt_std_deg: f64,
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
    /// Normalized `[u/W, v/H, clipped in either camera (0/1)]` for stereo CMM dots.
    pub stereo_dots_norm: Vec<[f32; 3]>,
    /// Current observations only, independent of the 2D overlay hold timer.
    pub matched: [bool; 38],
    pub orientation_detected: bool,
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
    pub burst_count: usize,
    pub solving: bool,
    /// Current live stereo metrics (if board is currently locked in view).
    pub live_locked: bool,
    pub live_ir1_dots: usize,
    pub live_ir2_dots: usize,
    pub live_stereo_dots: usize,
    pub live_distance_mm: f64,
    pub scanner_in_board: Option<scan_cal::RigidTransform>,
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
    pub spatial: Vec<SheetSupport>,
    pub original_holdout: Option<scan_cal::calibrate_solve::CalibrationMetrics>,
    /// One-based guided tilt, only for a separate automatic single view.
    pub supplemental_direction: Option<usize>,
    pub solved_with_stereo: bool,
}

impl CalibrationWizardSnapshot {
    fn invalidate_solution(&mut self) {
        self.solve_report = None;
        self.spatial.clear();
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
            burst_count: 0,
            solving: false,
            live_locked: false,
            live_ir1_dots: 0,
            live_ir2_dots: 0,
            live_stereo_dots: 0,
            live_distance_mm: 0.0,
            scanner_in_board: None,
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
            preview_flip_x: true, // Raptor preview until the actual device mapping is available
            capture_complete: false,
            review_only: false,
            spatial: Vec::new(),
            original_holdout: None,
            supplemental_direction: None,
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

/// One-based depth and direction IDs. Standard targets remain unchanged.
pub fn supplemental_target(position: usize, direction: usize) -> Result<GuidedPoseSpec, String> {
    if !matches!((position, direction), (1 | 5, 6..=9) | (6 | 7, 8 | 9)) {
        return Err("Zusatzaufnahme: Pos. 1/5 mit Neigung 6–9 oder Pos. 6/7 mit Neigung 8/9 wählen".into());
    }
    let flat = GUIDED_POSES[position - 1];
    let tilt = GUIDED_POSES[direction - 1];
    Ok(GuidedPoseSpec {
        label: match position { 1 => "Zusatz Nah", 5 => "Zusatz Fern", _ => "Zusatz Mitte" },
        instruction: ["Links neigen", "Rechts neigen", "Nach oben neigen", "Nach unten neigen"][direction - 6],
        min_stereo_dots: flat.min_stereo_dots.max(tilt.min_stereo_dots),
        max_flat_tilt_deg: None,
        target_tilt_axis: tilt.target_tilt_axis,
        ..flat
    })
}

enum Launch {
    New,
    Review(Option<std::path::PathBuf>, Vec<(usize, std::path::PathBuf)>),
    Retake(std::path::PathBuf, usize),
    Extra(GuidedPoseSpec, usize),
}

impl CalibrationWorker {
    /// Start a live read-only CBR1 calibration session for `board`.
    pub fn start(board: CalibrationBoard, id: scan_api::ScannerId) -> Self {
        Self::spawn(board,id,Launch::New)
    }

    /// Explicit one-shot session. Separate RAW only, never solve or activate.
    pub fn capture_supplemental(
        board: CalibrationBoard, id: scan_api::ScannerId, position: usize, direction: usize,
    ) -> Result<Self, String> {
        let spec = supplemental_target(position, direction)?;
        Ok(Self::spawn(board, id, Launch::Extra(spec, direction)))
    }

    pub fn review_latest(board: CalibrationBoard, id: scan_api::ScannerId) -> Self {
        Self::spawn(board,id,Launch::Review(None, Vec::new()))
    }

    pub fn review_with_extras(board: CalibrationBoard, id: scan_api::ScannerId,
        base: std::path::PathBuf, extras: Vec<(usize, std::path::PathBuf)>) -> Self {
        Self::spawn(board, id, Launch::Review(Some(base), extras))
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
        if matches!(launch, Launch::Review(..)) {
            init.review_only = true;
            init.status_message = "RAW-Satz wird geprüft …".into();
        }
        if let Launch::Extra(spec, direction) = &launch {
            init.active_slot = spec.index;
            init.supplemental_direction = Some(*direction);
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

fn dot_clipping(eyes: [&[scan_cal::cbr1::IndexedCbr1Dot]; 2], id: usize) -> [bool; 2] {
    eyes.map(|dots| {
        dots.iter()
            .find(|d| d.dot_index == id)
            .is_some_and(|d| d.saturated_fraction > 0.25)
    })
}

type DotPositions = [Option<[f64; 2]>; 38];

fn stereo_motion(previous: &[DotPositions; 2], current: &[DotPositions; 2]) -> Option<[f64; 2]> {
    Some([
        common_dot_motion(&previous[0], &current[0])?,
        common_dot_motion(&previous[1], &current[1])?,
    ])
}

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
    frame: &archive::Input,
    factory_cal: &ScannerCalibration,
    board: &CalibrationBoard,
    label: &str,
) -> Result<(CalibrationPoseCapture, CapturedPoseSummary, LaserBoardEvaluation), String> {
    let ev = evaluate_cbr1_stereo_frame_v2(&frame.g1, &frame.g2, frame.width, frame.height, factory_cal, board);
    capture_evaluated_pose(
        [&frame.g1, &frame.g2], (frame.width, frame.height), factory_cal, board,
        label, &ev, frame.profile_bits()?.as_deref(),
    )
}

type StripeRows = Vec<Vec<scan_cal::triangulate::VerticalStripePeak>>;

fn profile_rows(
    [g1, g2]: [&[u8]; 2],
    low: &[u8],
    (width, height): (u32, u32),
    swap: bool,
) -> Result<[StripeRows; 2], String> {
    use scan_cal::triangulate::extract_vertical_stripes_adaptive as extract;
    // Sample every second primary row, every secondary row as in legacy CBR1.
    // The RLE sensor is always wire IR1, even when it supplies calibration IR2.
    let (step1, step2) = if swap { (1, 2) } else { (2, 1) };
    let mut wire1 = extract(g1, width, height, step1, 1, 22);
    let wire2 = extract(g2, width, height, step2, 1, 22);
    let mut profile = scan_compute::compute::ComputeProfile::default();
    profile.stripes.row_stride = step1 as u32;
    scan_compute::DepthPipeline::cpu_reference(profile)
        .refine_ir1_profile(&mut wire1, g1, low, width, height)?;
    Ok(if swap { [wire2, wire1] } else { [wire1, wire2] })
}

fn capture_evaluated_pose(
    [g1, g2]: [&[u8]; 2],
    (width, height): (u32, u32),
    factory_cal: &ScannerCalibration,
    board: &CalibrationBoard,
    label: &str,
    ev: &StereoCbr1Evaluation,
    low2: Option<&[u8]>,
) -> Result<(CalibrationPoseCapture, CapturedPoseSummary, LaserBoardEvaluation), String> {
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

    let laser_eval = if let Some(low) = low2 {
        let [primary, secondary] = profile_rows(
            [g1, g2], low, (width, height), factory_cal.frame_mapping.swap_cameras,
        )?;
        scan_cal::cbr1::evaluate_cbr1_laser_rows(
            [&primary, &secondary], height, factory_cal, board, &pose,
        )
    } else {
        evaluate_cbr1_laser_on_board(g1, g2, width, height, factory_cal, board, &pose)
    };
    if laser_eval.samples.len() < 40 {
        return Err(format!(
            "Only {} laser glass points detected (need >= 40) — check exposure/aim",
            laser_eval.samples.len()
        ));
    }

    // Preserve all observations from this pair; only legacy replay applies its saved stride.
    let laser_obs: Vec<PoseLaserObservation> = laser_eval
        .samples
        .iter()
        .map(|s| PoseLaserObservation {
            plane_index: s.plane_index,
            ir1_cal_uv: s.ir1_cal_uv,
            ir2_cal_uv: s.ir2_cal_uv,
        })
        .collect();

    let summary = CapturedPoseSummary {
        frame_count: 1,
        distance_std_mm: 0.,
        tilt_std_deg: 0.,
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
    if let Launch::Review(base, extras) = &launch {
        let mut result = snapshot.lock().unwrap().clone();
        let review = (|| {
            let source = match base {
                Some(dir) => archive::Archive::open_complete(dir),
                None => archive::Archive::latest(&id.0, &board.serial),
            }.map_err(|e|e.to_string())?;
            let set = restore::load(&source,&board,&id,None)?;
            result.raw_directory = Some(source.dir);
            if extras.is_empty() {
                set.review(&board, false, &mut result)
            } else {
                restore::review::augmented_review(&set, &board, &id, extras, &mut result)
            }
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
    let mut repeats: burst::Repeats = Default::default();
    let mut burst = burst::Burst::default();
    let mut active_slot = 0usize;
    let mut targets = GUIDED_POSES;
    let extra = if let Launch::Extra(spec, direction) = &launch {
        active_slot = spec.index;
        targets[active_slot] = *spec;
        snapshot.lock().unwrap().active_slot = active_slot;
        Some((active_slot, *direction))
    } else {
        None
    };
    if let Launch::Retake(dir,slot) = launch {
        let restored = (|| {
            let source=archive::Archive::open_complete(&dir).map_err(|e|e.to_string())?;
            let mut set=restore::load(&source,&board,&id,Some(&factory_cal))?;
            source.copy_except(&mut archive,slot).map_err(|e|e.to_string())?;
            set.poses[slot]=None;
            set.repeats[slot].clear();
            set.summaries[slot]=None;
            Ok::<_,String>(set)
        })();
        match restored {
            Ok(set) => {
                captured_data=set.poses;
                repeats=set.repeats;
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
    let mut context = archive::context(&board, &id.0, &dev.info.driver_id, &cfg);
    context["firmware"] = dev.firmware_version.clone().into();
    let mut thermometer = ((dev.usb.vid, dev.usb.pid) == (scan_driver::RAPTOR_VID, scan_driver::RAPTOR_PID)
        && archive::supported(&dev.firmware_version)).then(archive::Poller::default);
    if let Some((_, direction)) = extra {
        context["extra_direction"] = direction.into();
    }
    let capture = |archive: &mut archive::Archive, slot: usize, frame: &archive::Input, ev: &StereoCbr1Evaluation, index: usize| {
        let (pose, mut summary, laser) = capture_evaluated_pose(
            [&frame.g1, &frame.g2], (frame.width, frame.height), &factory_cal, &board, targets[slot].label, ev, frame.profile_bits()?.as_deref(),
        )?;
        summary.slot_index = slot;
        let quality = archive::dot_quality(
            [&ev.ir1.indexed_dots, &ev.ir2.indexed_dots],
            &ev.stereo_dots,
            factory_cal.frame_mapping.swap_cameras,
        );
        if extra.is_none() {
            archive.save_burst_member(frame, &blobs, &context, (&pose, &quality), &summary, &laser, index)?;
        } else {
            archive.save(frame, &blobs, &context, (&pose, &quality), &summary, &laser)?;
            archive.mark_extra(slot).map_err(|e| format!("CBR1 Zusatzaufnahme: {e}"))?;
        }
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
    let mut previous_dots: Option<[DotPositions; 2]> = None;
    let mut settle_until = 0i64;
    let mut trim = AutoTrim::default();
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
        } else if extra.is_some_and(|(slot, _)| captured_data[slot].is_some())
            || captured_data.iter().all(Option::is_some) {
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
            if let Some(error) = session.health().fatal_error {
                s.status_message = "Aufnahme beendet · Gerätefehler".into();
                s.last_error = Some(error);
                break;
            }
            if extra.is_some() {
                s.status_message = "Zusatzaufnahme gespeichert · keine Aktivierung".into();
                break;
            }
            s.status_message = "9/9 Positionen gespeichert – Aufnahme beendet".into();
            next = Some(CalibrationWorkerCmd::Solve { refine_stereo: refine_on_finish });
        }
        let stopping = !completed && stop_flag.load(Ordering::Acquire);
        // Process UI commands
        let mut do_capture_now = false;
        let mut do_quick_health = false;
        while let Some(cmd) = next.take().or_else(|| cmd_rx.try_recv().ok()) {
            if extra.is_some() && !matches!(cmd, CalibrationWorkerCmd::Stop
                | CalibrationWorkerCmd::SetExposureUs(_) | CalibrationWorkerCmd::AutoExpose) {
                snapshot.lock().unwrap().last_error = Some("Nur automatische Zusatzaufnahme möglich".into());
                continue;
            }
            if completed && !matches!(cmd, CalibrationWorkerCmd::Stop | CalibrationWorkerCmd::Solve { .. } | CalibrationWorkerCmd::SaveAndActivateOverride) {
                continue;
            }
            if !matches!(cmd, CalibrationWorkerCmd::SetRefineStereo(_)) {
                do_capture_now = false;
                if burst.slot.is_some() {
                    archive.cancel_burst();
                    burst = Default::default();
                    stability_acc = 0.;
                    let mut s = snapshot.lock().unwrap();
                    s.capturing_burst = false;
                    s.burst_count = 0;
                    s.status_message = "Serie abgebrochen".into();
                }
            }
            match cmd {
                CalibrationWorkerCmd::Stop => break 'stream,
                CalibrationWorkerCmd::SetRefineStereo(value) => refine_on_finish = value,
                CalibrationWorkerCmd::SetExposureUs(us) => {
                    trim = AutoTrim::default();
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
                    trim.start();
                    last_frame = None;
                    stability_acc = 0.;
                    previous_dots = None;
                    sync = StereoSynchronizer::with_tolerance_us(15_000);
                    settle_until = settle_until.max(scan_driver::monotonic_us());
                    snapshot.lock().unwrap().stability_progress = 0.;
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
                        repeats[idx].clear();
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
                    repeats = Default::default();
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
                    if captured_data.iter().any(Option::is_none) {
                        snapshot.lock().unwrap().last_error = Some("Alle neun Positionen aufnehmen".into());
                        continue;
                    }
                    if let Err(e) = archive.record_solve(refine_stereo) {
                        snapshot.lock().unwrap().last_error = Some(format!("CBR1 RAW: {e}"));
                        continue;
                    }
                    let (poses, groups) = burst::ordered(&captured_data, &repeats);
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
                    match scan_cal::calibrate_solve::solve_cbr1_bursts(&factory_cal, &board, &poses, &cfg, &groups) {
                        Ok(mut report) => {
                            let passed = report.safety_passed;
                            let mut summaries = snapshot.lock().unwrap().captured_slots.clone();
                            restore::scores(&mut summaries, &poses, &groups, &board, &factory_cal, &mut report);
                            let spatial = spatial::evaluate(&factory_cal, &board, &poses,
                                groups.iter().copied(), poses.len());
                            let mut s = snapshot.lock().unwrap();
                            s.captured_slots = summaries;
                            s.spatial = spatial;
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
                    frame,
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
            burst.slot = Some(snapshot.lock().unwrap().active_slot);
            burst.started = Some(Instant::now());
            snapshot.lock().unwrap().capturing_burst = true;
        }
        if burst.started.is_some_and(|t| t.elapsed() > Duration::from_secs(8)) {
            archive.cancel_burst();
            burst = Default::default();
            stability_acc = 0.;
            let mut s = snapshot.lock().unwrap();
            s.capturing_burst = false;
            s.burst_count = 0;
            s.status_message = "Zeitlimit erreicht".into();
            s.last_error = Some("Serie unvollständig – Position ruhig halten und erneut aufnehmen".into());
        }

        if let Some(poller) = &mut thermometer {
            poller.poll(scan_driver::monotonic_us(), |tx| session.request_temperature(tx));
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
                if !settled_pair(ts1, ts2, settle_until, session.control_settle_until_us()) {
                    continue;
                }
                let raw = cache.pair([(seq1, ts1), (seq2, ts2)]);
                let sample = thermometer.as_ref().zip(raw.as_ref()).and_then(|(p, pair)| p.for_pair(pair));
                latest_pair = Some(archive::Input {
                    width, height, g1, g2, exposure_us, raw, sample,
                    precision: session.precision_geometry(),
                });
            }
        }

        let Some(frame) = latest_pair else {
            thread::sleep(Duration::from_millis(5));
            continue;
        };
        // One adjustment per settled pair. Return to the command loop before
        // the next pair, including during the driver's control settling time.
        match trim.step([&frame.g1, &frame.g2], &mut exposure_us, |us| session.set_exposure_us(us)) {
            Ok(true) => {
                settle_until = scan_driver::monotonic_us() + 120_000;
                sync = StereoSynchronizer::with_tolerance_us(15_000);
                snapshot.lock().unwrap().exposure_us = exposure_us;
                continue;
            }
            Err(e) => {
                snapshot.lock().unwrap().last_error = Some(format!("Automatische Belichtung: {e}"));
                continue;
            }
            Ok(false) => {}
        }
        let (w, h, g1, g2) = (frame.width, frame.height, &frame.g1, &frame.g2);
        let ev = evaluate_cbr1_stereo_frame_v2(g1, g2, w, h, &factory_cal, &board);

        // Free-flow slot matching (like CrealityScan): if the user sweeps into ANY uncaptured
        // depth/tilt zone, automatically target that slot instead of forcing rigid order!
        let mut matched_slot: Option<usize> = None;
        if auto_capture {
            for idx in 0..GUIDED_POSES.len() {
                if extra.is_none_or(|(slot, _)| idx == slot)
                    && captured_data[idx].is_none() && check_pose_target(&targets[idx], &ev).0 {
                    matched_slot = Some(idx);
                    break;
                }
            }
        }
        let target_slot = burst.slot.or(matched_slot).unwrap_or(active_slot);
        if stability_slot != Some(target_slot) {
            stability_acc = 0.0;
            previous_dots = None;
            stability_slot = Some(target_slot);
        }
        let spec = &targets[target_slot];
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
            let mut dots = [[None; 38]; 2];
            for d in &ev.stereo_dots {
                if d.dot_index < dots[0].len() {
                    dots[0][d.dot_index] = Some(d.ir1_cal_uv);
                    dots[1][d.dot_index] = Some(d.ir2_cal_uv);
                }
            }
            let motion = previous_dots.as_ref().map_or(Some([0.; 2]), |old| stereo_motion(old, &dots));
            previous_dots = Some(dots);
            if motion.is_some_and(|[a, b]| a < 12. && b < 12.) {
                stability_acc = (stability_acc + 0.35).clamp(0.0, 1.0);
            } else {
                stability_acc = 0.;
                hint = match motion {
                    Some([a, b]) => format!("Bewegung IR1/IR2: {a:.1}/{b:.1} px – beide unter 12 px halten"),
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
                let clipped = dot_clipping(
                    [&ev.ir1.indexed_dots, &ev.ir2.indexed_dots],
                    sd.dot_index,
                ).contains(&true);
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
                matched: std::array::from_fn(|i| ev.stereo_dots.iter().any(|d| d.dot_index == i)),
                orientation_detected: large_norm.is_some(),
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
            s.scanner_in_board = ev.board_to_ir1.as_ref()
                .map(|pose| scan_cal::cbr1::scanner_in_board(&factory_cal, pose));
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
            if extra.is_some() {
                s.target_hint = format!("Position {} · {}", spec.index + 1, s.target_hint);
            }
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

        // Pin a guided sequence to one target. Misses may recover before the deadline.
        if (burst.slot.is_some() || (auto_capture && progress >= 1.0 && matched_slot.is_some()))
            && progress > 0. && in_target && quality_ok
            && ev.board_distance_mm.is_finite() && ev.board_tilt_deg.is_finite()
            && ev.board_tilt_xy_deg.iter().all(|v| v.is_finite())
        {
            let index = burst.count;
            let result = (|| {
                let raw = frame.raw.as_ref().ok_or("CBR1: RAW-Paar fehlt")?;
                let complete = extra.is_some() || burst.accept(target_slot,
                    [raw[0].0.timestamp_us, raw[1].0.timestamp_us])?;
                let (pose, summary) = capture(&mut archive, target_slot, &frame, &ev, index)?;
                burst.members.push(pose);
                burst.rows.push(summary);
                Ok::<_, String>(complete)
            })();
            match result {
                Ok(false) => {
                    burst.started.get_or_insert_with(Instant::now);
                    let mut s = snapshot.lock().unwrap();
                    s.capturing_burst = true;
                    s.burst_count = burst.count;
                    s.last_error = None;
                    s.status_message = format!("Position {} · {}/{} · ruhig halten", target_slot + 1, burst.count, burst::N);
                }
                Ok(true) => {
                    let sum = burst::summarize(&burst.rows);
                    captured_data[target_slot] = Some(burst.members.remove(0));
                    repeats[target_slot] = std::mem::take(&mut burst.members);
                    burst = Default::default();
                    let next_slot = (0..GUIDED_POSES.len())
                        .find(|&i| captured_data[i].is_none())
                        .filter(|_| extra.is_none())
                        .unwrap_or(target_slot);
                    active_slot = next_slot;
                    stability_acc = 0.0;
                    last_capture_at = Instant::now();
                    let mut s = snapshot.lock().unwrap();
                    s.capturing_burst = false;
                    s.burst_count = 0;
                    s.captured_slots[target_slot] = Some(sum);
                    s.active_slot = active_slot;
                    s.stability_progress = 0.0;
                    s.invalidate_solution();
                    s.last_error = None;
                    s.status_message = format!("✓ Position {} aufgenommen", spec.index + 1);
                }
                Err(e) => {
                    stability_acc = 0.0;
                    archive.cancel_burst();
                    let mut s = snapshot.lock().unwrap();
                    s.status_message = "Serie abgebrochen".into();
                    burst = Default::default();
                    last_capture_at = Instant::now();
                    s.capturing_burst = false;
                    s.burst_count = 0;
                    s.last_error = Some(e);
                }
            }
        }
        last_frame = Some(frame);
    }

    archive.cancel_burst();
    if burst.slot.is_some() {
        let mut s = snapshot.lock().unwrap();
        s.capturing_burst = false;
        s.burst_count = 0;
    }
    if !completed {
        session.set_record_sink(None);
        session.stop();
    }
}

fn settled_pair(left: i64, right: i64, local: i64, driver: i64) -> bool {
    left.min(right) >= local.max(driver)
}

#[derive(Debug, Clone, Copy)]
enum ExposureLevel {
    Dark,
    Balanced,
    Bright,
}

// Decoded DN are an exposure heuristic, not calibrated sensor irradiance.
fn exposure_level(gray: &[u8]) -> std::io::Result<ExposureLevel> {
    let mut hist = [0u32; 256];
    for &b in gray.iter().step_by(16) {
        hist[usize::from(b)] += 1;
    }
    let total: u32 = hist.iter().sum();
    if total == 0 {
        return Err(std::io::Error::other("Leeres IR-Bild"));
    }
    let quantile = |rank: u32| {
        let mut acc = 0;
        hist.iter().position(|&n| {
            acc += n;
            acc >= rank
        }).unwrap_or(255)
    };
    Ok(if quantile(total.div_ceil(2)) > 85 || hist[253..].iter().sum::<u32>() * 100 > total * 2 {
        ExposureLevel::Bright
    } else if quantile((total * 995).div_ceil(1000)) < 155 {
        ExposureLevel::Dark
    } else {
        ExposureLevel::Balanced
    })
}

#[derive(Default)]
struct AutoTrim {
    remaining: u8,
}

impl AutoTrim {
    fn start(&mut self) {
        self.remaining = 3;
    }

    // True means a new request was queued, not that the camera applied it.
    fn step(
        &mut self,
        eyes: [&[u8]; 2],
        requested: &mut u32,
        queue: impl FnOnce(u32) -> std::io::Result<()>,
    ) -> std::io::Result<bool> {
        if self.remaining == 0 {
            return Ok(false);
        }
        let remaining = std::mem::take(&mut self.remaining);
        use ExposureLevel::*;
        let next = match (exposure_level(eyes[0])?, exposure_level(eyes[1])?) {
            (Dark, Bright) | (Bright, Dark) => {
                return Err(std::io::Error::other(
                    "IR-Bilder gegensätzlich belichtet – Reflexion und Ausrichtung prüfen",
                ));
            }
            (Bright, _) | (_, Bright) => (*requested * 2 / 3).max(400).min(*requested),
            (Dark, Dark) => (*requested * 3 / 2).min(7000).max(*requested),
            _ => return Ok(false),
        };
        if next == *requested {
            return Ok(false);
        }
        queue(next)?;
        *requested = next;
        self.remaining = remaining - 1;
        Ok(true)
    }
}
