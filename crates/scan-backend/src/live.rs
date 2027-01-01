//! Live multi-scanner backend adapter bridging [`ScannerBackend`] to `scan-driver`, `scan-cal`,
//! `scan-compute`, `scan-slam`, `scan-geom`, and `scan-io`.
//!
//! Safety & ergonomics:
//! - UI `StartScan` **arms** the scanner (`start_armed = true`, illuminated preview, green ring, live camera
//!   preview + HID button listener active) and enters `ScanSessionState::Paused`.
//! - Scanning and resuming are triggered by the physical Start/Pause button on the scanner
//!   (when supported by the driver's capabilities).

pub(crate) mod history;
mod ir2_guard;
pub(crate) mod pose_guard;
mod thermal;
pub(crate) mod scan_markers;
pub(crate) mod recovery;
#[cfg(test)]
mod history_tests;

use std::sync::Arc;
use scan_api::scanner_profile::ScannerProfile;
use scan_api::{DeviceStatus, DiscoveredScannerInfo, LiveAdaptiveStats, ResolutionMode};
use scan_slam::tsdf::live_adaptive::LiveAdaptiveConfig;
use std::sync::atomic::{AtomicU8, Ordering};
use std::time::{Duration, Instant};

use scan_api::{
    AppStateSnapshot, BackendEvent, ButtonMappingConfig, CameraPreviewFrame, CaptureCmd,
    DetectedMarker, LaserLineSegment, LogLevel, MeshBuffer, PointCloudBuffer, PreviewCamera,
    ScanMode, ScanSessionState, ScannerBackend, ScannerButtonAction, ScannerCameraPose, ScannerId,
    SceneCmd, SceneNode, SceneNodeId, SceneNodeKind, TrackingHealth, TrackingMode, UiCommand,
    MarkerDistanceAdvice, MeshCmd, TrackingIssue, MarkerMode, MarkerRole,
};
use scan_cal::ScannerCalibration;
use scan_cal::board::DetectedBlob;
use scan_cal::geometry::undistort_pixel;
use scan_cal::triangulate::TriangulatedLaserPoint;
use scan_compute::compute::{
    ComputeContext, ComputeProfile, DepthPipeline, MarkerConfig, NirStereoConfig, ScannerQuirks,
    StripeConfig, StripeOrientation, TsdfConfig,
};
use scan_driver::hid::{ButtonEvent, HidImu, RaptorButton};
use scan_driver::sync::{StereoPair, StereoSynchronizer};
use scan_driver::traits::PrecisionGeometry;
use scan_driver::{
    DiscoveredScanner, EmitterState, ScannerComputeOverrides, ScannerRegistry, ScannerSession,
    SessionConfig, SessionPacket, monotonic_us,
};
use scan_io::raw_recording::{
    GapTracker, RawRecord, RawRecorder, SessionEventRecord, SessionPhase,
    SessionReason, SettingsEvent, SettingsField, SettingsValue, StreamKind,
};
use scan_slam::live::{LiveRegistration, RegistrationFailure};
use scan_slam::{
    BlobTrackSet, GlobalMarkerMap, ImuIntegrator, MarkerHole, MarkerMapMatch, Pose3, RelocTracker,
    RelocTuning, TextureKeypointTracker, evaluate_distance_z_range, rotation_align_to_plus_y,
};

use super::auto_exposure::{AeInput, AutoExposureController, classify_exposure_hint};
use super::fusion_worker::{FinalSurface, FusionWorker, IntegrateJob};
use super::mesh_job::{JobCompletion, MeshJobRunner};
use super::ops::{
    SceneStore, compute_bounds, handle_edit_cmd, handle_mesh_cmd, handle_metrology_cmd,
    handle_project_cmd, identity_mat4, push_log,
};
use super::performance::{Performance, Stage};

const PREVIEW_W: u32 = 320;
const PREVIEW_H: u32 = 200;

pub(super) fn apply_initial_profile(
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    info: &DiscoveredScannerInfo,
) {
    let profile = match ScannerProfile::load(info) {
        Ok(Some(profile)) => profile,
        Ok(None) => ScannerProfile::defaults(info),
        Err(error) => {
            push_log(state, events, LogLevel::Warn, format!("Scanner profile: {error}; using defaults"));
            ScannerProfile::defaults(info)
        }
    };
    profile.apply(&mut state.device);
}

pub(super) fn reload_scanner_profile(
    device: &mut DeviceStatus,
    info: &DiscoveredScannerInfo,
    id: &ScannerId,
) -> Result<(), String> {
    if !device.connected || device.session_state != ScanSessionState::Ready
        || device.active_scanner_id.as_ref() != Some(id)
        || &info.id != id || device.driver_id != info.driver_id
    {
        return Err("Scanner profile requires the active, disarmed scanner".into());
    }
    let profile = ScannerProfile::load(info)?
        .ok_or_else(|| format!("No saved profile for scanner '{id}'"))?;
    if profile.mode != device.scan_mode {
        device.factory_calibration_text.clear();
    }
    profile.apply(device);
    Ok(())
}

/// The tracker/IMU uses a Y-up intermediate frame after optical (x, -y, -z).
/// Rotate +90° about X exactly once at the world boundary: optical (x, z, -y).
/// This is a proper rotation, shared by camera, markers, normals, TSDF and history.
const Z_UP: [[f64; 3]; 3] = [[1., 0., 0.], [0., 0., -1.], [0., 1., 0.]];

/// Gravity-consistency check for a candidate optical-frame camera pose given a precomputed
/// IMU gravity-up prior `(cam_up_opt, world_up_opt, min_cos_angle)`. Free function so
/// relocalization closures can filter hypotheses without borrowing the backend.
fn pose_matches_gravity_with(prior: Option<([f64; 3], [f64; 3], f64)>, pose: &Pose3) -> bool {
    let Some((cam_up_opt, world_up_opt, min_cos)) = prior else {
        return true;
    };
    let mapped = mat3_mul_vec(&pose.r, cam_up_opt);
    let dot =
        mapped[0] * world_up_opt[0] + mapped[1] * world_up_opt[1] + mapped[2] * world_up_opt[2];
    dot >= min_cos
}

pub(super) fn set_hybrid(d: &mut DeviceStatus, on: bool) -> Result<(), String> {
    if matches!(d.session_state, ScanSessionState::Scanning | ScanSessionState::Paused)
        || (on && (d.scan_mode != ScanMode::BlueLaser7Line || d.tracking_mode != TrackingMode::Marker
            || d.driver_id != "creality-raptor"))
    {
        return Err("Hybrid requires disarmed Raptor 7-line marker tracking".into());
    }
    d.hybrid_tracking = on;
    Ok(())
}

fn profile_from_overrides(o: &ScannerComputeOverrides) -> ComputeProfile {
    ComputeProfile {
        stripes: StripeConfig {
            row_stride: o.stripe_row_stride,
            threshold_offset: o.stripe_threshold_offset,
            threshold_min: o.stripe_threshold_min,
            threshold_max: o.stripe_threshold_max,
            min_width_px: o.stripe_min_width_px,
            max_width_px: o.stripe_max_width_px,
            max_peaks_per_row: 32,
            orientation: if o.stripe_cross_lines {
                StripeOrientation::CrossGrid
            } else {
                StripeOrientation::Vertical
            },
        },
        nir: NirStereoConfig {
            stride: o.nir_stride,
            z_min_mm: o.nir_z_min_mm,
            z_max_mm: o.nir_z_max_mm,
            min_zncc: o.nir_min_zncc,
            min_separation: o.nir_min_separation,
            ..Default::default()
        },
        markers: MarkerConfig {
            use_nir_detector: o.marker_use_nir_detector,
            z_min_mm: o.marker_z_min_mm,
            z_max_mm: o.marker_z_max_mm,
            map_tol_mm: 2.5,
            ..Default::default()
        },
        tsdf: TsdfConfig::default(),
        quirks: ScannerQuirks {
            world_origin_mm: o.world_origin_mm,
            stereo_pair_tolerance_us: o.stereo_pair_tolerance_us,
            marker_pose_max_age_us: o.marker_pose_max_age_us,
            rgb_max_age_us: o.rgb_max_age_us,
            imu_invert_y: o.imu_invert_y,
        },
    }
}

// This is an upper bound, not an up-front allocation. Leave room for TSDF and UI.
fn recording_budget_mib(requested: u32, available: Option<u64>) -> u64 {
    let target = if requested == 0 { 2048 } else { u64::from(requested) };
    target.min(available.map_or(256, |mib| mib / 8))
}

pub struct LiveScannerBackend {
    hybrid: scan_slam::tracker::HybridReference,
    recovery_round: usize,
    state: AppStateSnapshot,
    events: Vec<BackendEvent>,
    store: SceneStore,
    pub(crate) recovery: recovery::Recovery,
    registry: ScannerRegistry,
    discovered: Vec<DiscoveredScanner>,
    device: Option<DiscoveredScanner>,
    idle_hid: Option<HidImu>,
    quiet_fan: Option<scan_driver::raptor_fan::QuietFan>,
    idle_buttons_suspended: bool,
    session: Option<Box<dyn ScannerSession>>,
    calibration: Option<ScannerCalibration>,
    marker_setup: scan_markers::MarkerSetup,
    marker_map: GlobalMarkerMap,
    marker_curvatures_cad: Vec<[f32; 3]>,
    /// Fixed frame for a template or continuation, not a growth policy.
    marker_map_preloaded: bool,
    visible_marker_indices: Vec<usize>,
    observed_marker_holes: Vec<MarkerHole>,
    current_marker_pose: Option<Pose3>,
    /// Relocalization confirmation protocol (hit counting, throttle, continuity limits);
    /// see `scan_slam::RelocTracker`.
    reloc: RelocTracker<MarkerMapMatch>,
    last_ir2_blobs: Vec<DetectedBlob>,
    /// Per-camera 2D blob track continuity for marker pairing (see `scan_slam::BlobTrackSet`).
    ir1_tracks: BlobTrackSet,
    ir2_tracks: BlobTrackSet,
    /// Track IDs of `last_ir2_blobs`, parallel to it.
    last_ir2_ids: Vec<u32>,
    /// Previous frame's accepted stereo pairs as (IR1, IR2) track IDs; the triangulation
    /// continuity bonus rewards pairs that reproduce it.
    marker_pairing: Vec<(u32, u32)>,
    last_ir2_gray: Option<(u32, u32, Vec<u8>)>,
    ir1_wrap_check_counter: u32,
    ir1_wrap_streak: u8,
    ir2_guard: ir2_guard::Guard,
    #[cfg(test)]
    joint_stats: (usize, usize),
    last_ir1_resync_at: Option<Instant>,
    ir_restart_used: bool,
    compute_ctx: Option<Arc<ComputeContext>>,
    pipeline: DepthPipeline,
    synchronizer: StereoSynchronizer,
    registration: LiveRegistration,
    fusion: FusionWorker,
    performance: Performance,
    pub(super) capture_yielded: bool,
    pub(super) capture_stop: Arc<super::worker::CaptureStop>,
    emitter_shutdown_unconfirmed: bool,
    performance_capture_counts: (u64, u64),
    recorder: Option<RawRecorder>,
    capture_raw_path: Option<std::path::PathBuf>,
    derived_archive: Option<super::capture_session::DerivedArchive>,
    capture_finish: Option<std::thread::JoinHandle<CaptureFinish>>,
    pub(super) async_capture_finish: bool,
    capture_failure: Option<String>,
    last_capture_config: Option<Vec<u8>>,
    /// Direct submit handle for context records (settings/session events) into the
    /// active `.raptor-raw` recording — bypasses the frame-level driver sink.
    raw_sink: Option<scan_io::raw_recording::RawRecordSink>,
    calibration_records: Vec<(u32, Vec<u8>)>,
    thermal: Option<thermal::Controller>,
    last_marker_timestamp: Option<i64>,
    capture_after_us: i64,
    last_health_counts: (u64, u64, u64),
    closed_transport: (u64, u64, u64, u64),

    /// Emitter self-heal throttle: last `elapsed_secs`-style re-assert (device µs).
    last_emitter_reassert_us: i64,
    empty_laser_window: Option<(i64, i64)>,
    /// True while the latest accepted marker fit is low-confidence (minority match or
    /// inflated RMS): TSDF fusion is held back so a wrong pose cannot double-image the
    /// object in the volume.
    last_marker_fit_weak: bool,
    /// Throttle for the adaptive-volume capacity warning (10 s).
    last_capacity_warn: Option<std::time::Instant>,
    is_armed_preview: bool,
    stereo_after_us: i64,
    imu: ImuIntegrator,
    last_imu_ts_us: Option<u64>,
    ref_imu_rot: Option<[[f64; 3]; 3]>,
    /// Fixed rotation aligning initial scanner gravity-up vector to CAD world `+Z`.
    gravity_rot: [[f64; 3]; 3],
    gravity_locked: bool,
    /// Most recent 1g accelerometer vector in tracker coords so `gravity_rot` locks to the
    /// exact scanner pose when frame-0 of a scan starts (not an earlier desk/arming pose).
    latest_accel_cad: Option<[f64; 3]>,
    /// Relative IMU rotation frozen when the scan locks its first world pose, keeping
    /// the 3D viewport camera continuous across Armed -> Scanning.
    scan_start_rot: Option<[[f64; 3]; 3]>,
    consecutive_reg_failures: u32,
    /// Points the last processed pair handed to registration (post z-filter); diagnostic
    /// visibility into why registration fails on sparse NIR scenes.
    last_reg_points: usize,
    frames_without_distance: u32,
    laser_profile: LaserProfileState,
    world_origin_mm: Option<[f64; 3]>,
    last_button_seq: Option<u32>,
    memory_baseline: Option<u64>,
    memory_seen: bool,
    fixed_required_mib: u64,
    memory_sample: Option<Instant>,
    volume_limited: bool,
    last_center_press: Option<Instant>,
    active_scan_node: Option<SceneNodeId>,
    pending_resume: Option<history::Pending>,
    resuming: bool,
    stopped_scan: Option<(u64, SceneNodeId)>,
    scan_used_adaptive: bool,
    final_surface: Option<(SceneNodeId, std::sync::mpsc::Receiver<FinalSurface>)>,
    deferred_fatal_surface: Option<(u64, SceneNodeId)>,
    ir1_preview: Option<CameraPreviewFrame>,
    ir2_preview: Option<CameraPreviewFrame>,
    rgb_preview: Option<CameraPreviewFrame>,
    active_preview_cam: Arc<AtomicU8>,
    rgb_keyframe: Option<scan_driver::texture::RgbKeyframe>,
    frame_index: u64,
    capture_pair: Option<(u32, u32, i64)>,
    elapsed_secs: f64,
    last_marker_seen_secs: f64,
    fps_accum: f32,
    fps_frames: u32,
    usb_poll_accum: f32,
    auto_exposure: AutoExposureController,
    pending_auto_expose_once: bool,
    /// Monotonic timestamp (us) until which frames are skipped from preview/tracking/fusion
    /// while the sensor/strobe settles after an exposure or gain hardware write.
    ae_settle_until_us: i64,
    /// IMU relative rotation at the last accepted registration frame, used to predict
    /// frame-to-frame rotation for geometry-only ICP in NIR mode.
    last_reg_imu_rot: Option<[[f64; 3]; 3]>,
    /// 2D+3D visual texture keypoint tracker used as a pose prior in `TrackingMode::Texture`.
    texture_tracker: TextureKeypointTracker,
    /// Single-slot cancellable runner for heavy mesh operations (fuse/smooth/decimate).
    mesh_jobs: MeshJobRunner,
}

struct CaptureFinish {
    errors: Vec<String>,
    report: Option<(std::path::PathBuf, Option<std::path::PathBuf>, String, bool)>,
}

impl Drop for LiveScannerBackend {
    fn drop(&mut self) {
        // Stop/join producers while their sink is still attached, then drain and seal.
        if let Some(mut session) = self.session.take() {
            session.stop();
            let health=session.health();
            if let Some(error)=health.fatal_error.or(health.recording_error) { self.capture_failure=Some(error); }
            session.set_record_sink(None);
        }
        if std::thread::panicking() { self.capture_failure=Some("backend panicked during capture".into()); }
        let _=self.stop_recording();
        if let Some(worker) = self.capture_finish.take() { let _ = worker.join(); }
    }
}

impl Default for LiveScannerBackend {
    fn default() -> Self {
        Self::new()
    }
}

impl LiveScannerBackend {
    pub(super) fn for_dashboard() -> Self {
        let mut this = Self::disconnected();
        this.idle_buttons_suspended = true;
        // Discover on the first tick in Scan, not while browsing projects.
        this.usb_poll_accum = 1.5;
        this
    }

    pub fn new() -> Self {
        let mut this = Self::disconnected();
        if let Err(error) = this.refresh_presence() {
            this.report_error(error);
        }
        this
    }

    #[cfg(test)]
    pub(super) fn offline() -> Self {
        let mut this = Self::disconnected();
        // Worker tests must not discover hardware, even if a slow test ticks
        // past the normal 1.5-second idle rediscovery interval.
        this.usb_poll_accum = f32::NEG_INFINITY;
        this
    }

    fn disconnected() -> Self {
        Self {
            state: AppStateSnapshot::default(),
            events: Vec::new(),
            store: SceneStore::new(),
            recovery: recovery::Recovery::default(),
            registry: ScannerRegistry::with_builtin_drivers(),
            discovered: Vec::new(),
            device: None,
            idle_hid: None,
            quiet_fan: None,
            idle_buttons_suspended: false,
            session: None,
            calibration: None,
            marker_setup: Default::default(),
            marker_map: GlobalMarkerMap::new(),
            marker_curvatures_cad: Vec::new(),
            marker_map_preloaded: false,
            visible_marker_indices: Vec::new(),
            observed_marker_holes: Vec::new(),
            current_marker_pose: None,
            hybrid: Default::default(),
            recovery_round: 0,
            reloc: RelocTracker::new(RelocTuning {
                confirm_hits: 2,
                max_dt_mm: 25.0,
                max_ang_deg: 12.0,
                global_interval_us: 140_000,
            }),
            last_ir2_blobs: Vec::new(),
            ir1_tracks: BlobTrackSet::new(),
            ir2_tracks: BlobTrackSet::new(),
            last_ir2_ids: Vec::new(),
            marker_pairing: Vec::new(),
            last_ir2_gray: None,
            compute_ctx: None,
            pipeline: DepthPipeline::cpu_reference(ComputeProfile::default()),
            synchronizer: StereoSynchronizer::default(),
            registration: LiveRegistration::default(),
            fusion: FusionWorker::new(1.0),
            performance: Default::default(),
            capture_yielded: false,
            capture_stop: Default::default(),
            emitter_shutdown_unconfirmed: false,
            performance_capture_counts: (0, 0),
            recorder: None,
            capture_raw_path: None,
            derived_archive: None,
            capture_finish: None,
            async_capture_finish: false,
            capture_failure: None,
            last_capture_config: None,
            raw_sink: None,
            calibration_records: Vec::new(),
            thermal: None,
            last_marker_timestamp: None,
            ir1_wrap_check_counter: 0,
            ir1_wrap_streak: 0,
            ir2_guard: Default::default(),
            #[cfg(test)]
            joint_stats: (0, 0),
            last_ir1_resync_at: None,
            ir_restart_used: false,
            capture_after_us: i64::MAX,
            last_health_counts: (0, 0, 0),
            closed_transport: (0, 0, 0, 0),

            last_emitter_reassert_us: 0,
            empty_laser_window: None,
            last_marker_fit_weak: false,
            last_capacity_warn: None,
            is_armed_preview: false,
            stereo_after_us: 0,
            imu: ImuIntegrator::default(),
            last_imu_ts_us: None,
            ref_imu_rot: None,
            gravity_rot: Z_UP,
            gravity_locked: false,
            latest_accel_cad: None,
            scan_start_rot: None,
            consecutive_reg_failures: 0,
            last_reg_points: 0,
            frames_without_distance: 0,
            laser_profile: LaserProfileState::default(),
            world_origin_mm: None,
            last_button_seq: None,
            memory_baseline: None,
            memory_seen: false,
            fixed_required_mib: 0,
            memory_sample: None,
            volume_limited: false,
            last_center_press: None,
            active_scan_node: None,
            pending_resume: None,
            resuming: false,
            stopped_scan: None,
            scan_used_adaptive: false,
            final_surface: None,
            deferred_fatal_surface: None,
            ir1_preview: None,
            ir2_preview: None,
            rgb_preview: None,
            active_preview_cam: Arc::new(AtomicU8::new(0)),
            rgb_keyframe: None,
            frame_index: 0,
            capture_pair: None,
            elapsed_secs: 0.0,
            last_marker_seen_secs: -10.0,
            fps_accum: 0.0,
            fps_frames: 0,
            usb_poll_accum: 0.0,
            auto_exposure: AutoExposureController::new(),
            pending_auto_expose_once: false,
            ae_settle_until_us: 0,
            last_reg_imu_rot: None,
            texture_tracker: TextureKeypointTracker::default(),
            mesh_jobs: MeshJobRunner::new(),
        }
    }

    pub fn report_error(&mut self, message: String) {
        push_log(&mut self.state, &mut self.events, LogLevel::Error, message);
    }

    pub(super) fn report_info(&mut self, message: String) {
        push_log(&mut self.state, &mut self.events, LogLevel::Info, message);
    }

    pub(super) fn record_timing(&mut self, stage: Stage, elapsed: Duration) {
        self.performance.record(stage, elapsed);
    }

    // Driver counters restart with each USB session. Fold a segment exactly once,
    // after its workers have joined, including rejections in the final partial second.
    fn update_capture_totals(&mut self, h: &scan_driver::SessionHealth, closed: bool, report: bool) {
        let (d, r, e, m) = self.closed_transport;
        let missing = m.saturating_add(h.ir1_missing_estimate);
        self.state.device.ir1_missing_estimate = missing;
        let dropped = d.saturating_add(h.dropped_packets);
        let rejected = r.saturating_add(h.rejected_frames);
        let errors = e.saturating_add(h.decode_errors);
        if closed {
            self.closed_transport = (dropped, rejected, errors, missing);
            if h.startup_pairs > 0 || h.live_queue_dropped_pairs > 0 || h.usb_payload_faults > 0
                || h.usb_handoff_drops > 0 || h.unmatched_ir_frames > 0
            {
                push_log(&mut self.state, &mut self.events, LogLevel::Info, format!(
                    "USB stereo: warmup pairs={}, live queue lost pairs={}, payload faults={}, handoff drops={}, unmatched frames={}",
                    h.startup_pairs, h.live_queue_dropped_pairs, h.usb_payload_faults,
                    h.usb_handoff_drops, h.unmatched_ir_frames,
                ));
            }
        }
        self.performance_capture_counts = (dropped, rejected);
        self.state.device.dropped_packets = dropped;
        self.state.device.rejected_frames = rejected;
        let counts = (dropped, rejected, errors);
        if report && counts != self.last_health_counts {
            let new_errors = errors.saturating_sub(self.last_health_counts.2);
            self.last_health_counts = counts;
            let mut msg = format!("Capture totals: {dropped} dropped packets, {rejected} rejected buffers ({errors} decode errors); estimated missing IR1 frames: {missing}");
            msg.push_str(&format!("; {new_errors} new decode errors since previous report"));
            if new_errors > 0 && let Some(detail) = &h.last_decode_error {
                msg.push_str("; latest: ");
                msg.push_str(detail);
            }
            push_log(&mut self.state, &mut self.events, LogLevel::Warn, msg);
        }
    }

    pub(super) fn report_performance(&mut self) {
        if let Some(mut message) = self.performance.report(Instant::now()) {
            use std::fmt::Write;
            let (dropped, rejected) = self.performance_capture_counts;
            let _ = write!(
                message,
                "; capture totals dropped={dropped} rejected={rejected}; stereo discarded={}; fusion skipped={}",
                self.state.device.unpaired_frames, self.state.device.skipped_fusion
            );
            push_log(&mut self.state, &mut self.events, LogLevel::Info, message);
        }
    }

    fn reset_capture_diagnostics(&mut self) {
        self.fps_frames = 0;
        self.fps_accum = 0.;
        self.last_health_counts = (0, 0, 0);
        self.closed_transport = (0, 0, 0, 0);
        self.performance_capture_counts = (0, 0);
        let d = &mut self.state.device;
        d.fps = 0.;
        d.ir1_missing_estimate = 0;
        d.dropped_packets = 0;
        d.rejected_frames = 0;
        d.skipped_fusion = 0;
        d.unpaired_frames = 0;
    }

    fn try_activate_discovered(&mut self, dev: DiscoveredScanner) -> Result<(), String> {
        if self.device.as_ref().is_none_or(|old| {
            old.info.id != dev.info.id || old.info.driver_id != dev.info.driver_id || old.usb != dev.usb
        }) {
            self.restore_fan()?;
            self.reset_capture_diagnostics();
        }
        self.activate_discovered(dev);
        Ok(())
    }

    fn activate_discovered(&mut self, dev: DiscoveredScanner) {
        let changed = self.state.device.active_scanner_id.as_ref() != Some(&dev.info.id)
            || self.state.device.driver_id != dev.info.driver_id;
        if changed {
            self.last_button_seq = None;
            self.last_center_press = None;
            let d = &mut self.state.device;
            d.white_led_level = 0;
            d.led_level = 0;
            d.color_mapping = false;
            d.laser_power = DeviceStatus::default().laser_power;
            d.blue_line_mask = 0x7f;
            d.blue_marker_light = None;
            d.hybrid_tracking = false;
            if !self.emitter_shutdown_unconfirmed {
                d.laser_enabled = false;
            }
            self.pending_auto_expose_once = false;
        }
        self.state.device.connected = true;
        self.state.device.active_scanner_id = Some(dev.info.id.clone());
        self.state.device.driver_id = dev.info.driver_id.clone();
        self.state.device.product_name = dev.info.product_name.clone();
        self.state.device.usb_speed_mbps = dev.info.usb_speed_mbps.clone();
        self.state.device.firmware_version = dev.firmware_version.clone();
        self.state.device.hardware_version = dev.hardware_version.clone();
        self.state.device.sdk_version = dev.sdk_version.clone();
        self.state.device.capabilities = dev.info.capabilities.clone();
        self.state.device.detail_active = false;
        self.state.device.session_state = ScanSessionState::Ready;

        if changed {
            apply_initial_profile(&mut self.state, &mut self.events, &dev.info);
        } else {
            // Revalidate unsaved edits against refreshed capabilities, not the file.
            ScannerProfile::from_device(&self.state.device)
                .validated(&dev.info)
                .apply(&mut self.state.device);
        }

        self.calibration = None;
        self.state.device.factory_calibration_text.clear();
        self.calibration_records.clear();

        let msg = format!(
            "Detected {} [{}] (USB {} Mbps)",
            self.state.device.product_name,
            self.state.device.driver_id,
            self.state.device.usb_speed_mbps
        );
        self.device = Some(dev);
        self.idle_hid = None;
        push_log(&mut self.state, &mut self.events, LogLevel::Info, msg);
    }

    fn calibration_geometry(cal: &ScannerCalibration) -> String {
        use std::fmt::Write;
        let t = cal.ir1_to_ir2.translation;
        let mut out = format!("IR1 → IR2: T = {t:?} mm · |T| = {:.6} mm\nR = {:?}\n",
            t[0].hypot(t[1]).hypot(t[2]), cal.ir1_to_ir2.rotation);
        if !cal.laser_planes.is_empty() {
            out.push_str("Laser: ax + by + cz + d + cy2·y² = 0 (IR1, mm)\n");
            for p in &cal.laser_planes {
                let _ = writeln!(out, "#{} a={} b={} c={} d={} mm cy2={} mm⁻¹",
                    p.index, p.a, p.b, p.c, p.d, p.cy2);
            }
        }
        out
    }

    fn apply_host_cal_override(
        driver_id: &str,
        mode: ScanMode,
        factory: ScannerCalibration,
        state: &mut AppStateSnapshot,
        events: &mut Vec<BackendEvent>,
    ) -> (ScannerCalibration, bool) {
        use std::fmt::Write;
        let mut text = format!("Device · {mode:?}\n");
        for (name, k) in [("IR1", factory.ir1_intrinsics), ("IR2", factory.ir2_intrinsics), ("RGB", factory.rgb_intrinsics)] {
            if k.width > 0 && k.height > 0 && k.fx > 0. && k.fy > 0. {
                let _ = writeln!(text, "{name}: {}×{} px · fx={} fy={} cx={} cy={} px",
                    k.width, k.height, k.fx, k.fy, k.cx, k.cy);
            }
        }
        text.push_str(&Self::calibration_geometry(&factory));
        state.device.factory_calibration_text = text;
        let selection = match &state.device.active_scanner_id {
            Some(id) if mode == ScanMode::BlueLaser7Line && state.device.driver_id == driver_id
                && state.available_scanners.iter().filter(|d| d.id == *id).count() <= 1 => {
                scan_cal::cal_store::selected_override(driver_id, &id.0)
            }
            _ => Ok(None),
        };
        match selection {
            Ok(Some((id, ov))) => {
                let applied = ov.apply_to_factory(&factory);
                let kind = if ov.snapshot.is_some() { "full snapshot" } else { "legacy stereo + planes" };
                let _ = write!(state.device.factory_calibration_text, "Effective · CBR1 {id} ({kind})\n{}",
                    Self::calibration_geometry(&applied));
                push_log(
                    state,
                    events,
                    LogLevel::Info,
                    format!(
                        "Active calibration: Custom CBR1 override (board {}, {} poses, CMM {:.4} mm, laser Z RMS {:.4} mm vs factory {:.4} mm)",
                        ov.board_serial,
                        ov.pose_count,
                        ov.cmm_rms_3d_mm,
                        ov.laser_depth_rms_mm,
                        ov.factory_laser_depth_rms_mm
                    ),
                );
                return (applied, true);
            }
            Ok(_) => (),
            Err(e) => {
                push_log(
                    state,
                    events,
                    LogLevel::Warn,
                    format!("Ignoring invalid host calibration override for {driver_id}: {e}"),
                );
            }
        }
        state.device.factory_calibration_text.push_str("Effective · Device");
        (factory, false)
    }

    fn select_scanner(&mut self, id: &ScannerId) -> Result<(), String> {
        if self.idle_buttons_suspended {
            return Err("Finish calibration before accessing the scanner".into());
        }
        if self.session.is_some() {
            return Err("Stop scanning before switching scanners".into());
        }
        let dev = self
            .discovered
            .iter()
            .find(|d| &d.info.id == id)
            .cloned()
            .ok_or_else(|| format!("Scanner '{id}' not found; refresh devices first"))?;
        self.try_activate_discovered(dev)
    }

    fn refresh_presence(&mut self) -> Result<(), String> {
        if self.idle_buttons_suspended {
            return Err("Finish calibration before accessing the scanner".into());
        }
        if self.session.is_some() {
            return Err("Stop scanning before refreshing the device".into());
        }
        let found = self
            .registry
            .list_attached()
            .map_err(|e| format!("USB discovery failed: {e}"))?;
        self.update_discovery(found, true);
        Ok(())
    }

    // Keep version-dependent session setup and stream resync on the same active probe.
    fn probe_selected(&mut self) -> Result<DiscoveredScanner, String> {
        let selected = self.device.as_ref().ok_or("No 3D scanner connected")?;
        let driver = self.registry.driver_for(&selected.info.driver_id).ok_or("Scanner driver missing")?;
        let dev = driver.probe(&selected.usb).map_err(|e| format!("Scanner probe: {e}"))?;
        self.state.device.firmware_version.clone_from(&dev.firmware_version);
        self.state.device.hardware_version.clone_from(&dev.hardware_version);
        self.state.device.sdk_version.clone_from(&dev.sdk_version);
        self.device = Some(dev.clone());
        Ok(dev)
    }

    fn refresh_device(&mut self) -> Result<(), String> {
        self.refresh_presence()?;
        if self.device.is_none() { return Ok(()); }
        let dev = self.probe_selected()?;
        let mode = self.state.device.scan_mode;
        let driver = self.registry.driver_for(&dev.info.driver_id).ok_or("Scanner driver missing")?;
        let (cal, records) = driver.load_calibration(&dev, mode)?;
        self.calibration = Some(Self::apply_host_cal_override(
            &dev.info.driver_id, mode, cal, &mut self.state, &mut self.events,
        ).0);
        self.calibration_records = records;
        Ok(())
    }

    fn update_discovery(&mut self, found: Vec<DiscoveredScanner>, force: bool) {
        if self.idle_buttons_suspended { return; }
        if !force
            && self.state.device.connected != found.is_empty()
            && found.len() == self.discovered.len()
            && found.iter().all(|new| {
                self.discovered.iter().any(|old| {
                    old.info == new.info
                        && old.usb.bus_num == new.usb.bus_num
                        && old.usb.dev_num == new.usb.dev_num
                        && old.hidraw_path == new.hidraw_path
                        && old.cameras == new.cameras
                })
            })
        {
            return;
        }
        self.calibration = None;
        self.state.device.factory_calibration_text.clear();
        self.calibration_records.clear();
        self.state.available_scanners = found.iter().map(|d| d.info.clone()).collect();
        self.discovered = found;

        // Camera metadata can change while the original USB instance is present.
        if self.quiet_fan.is_some() && self.device.as_ref().is_some_and(|old| {
            !self.discovered.iter().any(|d| {
                d.usb.bus_num == old.usb.bus_num && d.usb.dev_num == old.usb.dev_num
                    && d.usb.sysfs_dir == old.usb.sysfs_dir
            })
        }) && let Err(e) = scan_driver::raptor_fan::QuietFan::release(&mut self.quiet_fan, true) {
            self.report_error(format!("Raptor cooling: {e}"));
        }

        let preferred = self
            .state
            .device
            .active_scanner_id
            .as_ref()
            .and_then(|id| self.discovered.iter().find(|d| &d.info.id == id))
            .or_else(|| self.discovered.first())
            .cloned();

        let Some(dev) = preferred else {
            self.reset_capture_diagnostics();
            self.session = None;
            self.idle_hid = None;
            self.device = None;
            // Missing UVC nodes during driver rebind do not prove physical disconnection.
            if !self.emitter_shutdown_unconfirmed { self.state.device.laser_enabled = false; }
            self.state.device.connected = false;
            self.last_button_seq = None;
            self.last_center_press = None;
            self.state.device.active_scanner_id = None;
            self.state.device.detail_active = false;
            self.state.device.session_state = ScanSessionState::Disconnected;
            self.state.device.tracking_health = TrackingHealth::Idle;
            self.state.device.tracking_issue = None;
            self.state.device.marker_distance_advice = MarkerDistanceAdvice::Unknown;
            push_log(
                &mut self.state,
                &mut self.events,
                LogLevel::Warn,
                "No supported 3D scanner detected on USB",
            );
            return;
        };

        if let Err(e) = self.try_activate_discovered(dev) { self.report_error(e); }
    }

    pub(super) fn finish_idle_fan(&mut self) {
        if self.session.is_none() && self.recorder.is_none()
            && !self.emitter_shutdown_unconfirmed && !self.state.device.laser_enabled
            && let Some(fan) = self.quiet_fan.take()
            && let Err(e) = fan.close_idle()
        {
            eprintln!("Raptor idle shutdown: {e}");
        }
    }

    fn restore_fan(&mut self) -> Result<(), String> {
        scan_driver::raptor_fan::QuietFan::release(&mut self.quiet_fan, false)
            .map_err(|e| format!("Raptor cooling: {e}"))
    }

    fn set_quiet_fan(&mut self, id: &ScannerId, quiet: bool) -> Result<(), String> {
        if self.idle_buttons_suspended || self.session.is_some() || self.recorder.is_some()
            || self.emitter_shutdown_unconfirmed || self.state.device.laser_enabled
            || self.state.device.session_state != ScanSessionState::Ready
            || self.state.device.active_scanner_id.as_ref() != Some(id)
        {
            return Err("Stop scanning before changing cooling".into());
        }
        if !quiet { return self.restore_fan(); }
        if self.quiet_fan.is_none() {
            let dev = self.device.as_ref().filter(|d| &d.info.id == id)
                .ok_or("Selected scanner changed")?;
            scan_driver::raptor_fan::QuietFan::start(dev, &mut self.quiet_fan)
                .map_err(|e| format!("Raptor cooling: {e}"))?;
        }
        Ok(())
    }

    fn listen_for_start(&mut self, id: &ScannerId) -> Result<(), String> {
        if self.idle_buttons_suspended || self.session.is_some() || self.emitter_shutdown_unconfirmed
            || self.state.device.session_state != ScanSessionState::Ready
        {
            return Err("Scanner not ready for physical Start".into());
        }
        let path = self.device.as_ref().filter(|d| &d.info.id == id)
            .and_then(|d| d.hidraw_path.as_deref()).ok_or("Scanner Start key unavailable")?;
        let hid = HidImu::open_readonly(path).map_err(|e| format!("Scanner Start: {e}"))?;
        self.idle_hid = Some(hid);
        Ok(())
    }

    fn poll_idle_buttons(&mut self) {
        if self.idle_buttons_suspended {
            return;
        }
        let mut trigger_arm = false;
        let mut drop_hid = false;
        if let Some(hid) = self.idle_hid.as_mut() {
            let mut buf = [0u8; 256];
            for _ in 0..64 {
                match hid.read_packet_timeout(&mut buf, 0) {
                    Ok(Some(n)) => {
                        if let Some(ev) = ButtonEvent::decode_raw(&buf[..n])
                            && self.last_button_seq != Some(ev.sequence)
                        {
                            self.last_button_seq = Some(ev.sequence);
                            if ev.action == 1 && ev.button == RaptorButton::StartPause {
                                trigger_arm = true;
                                break;
                            }
                        }
                    }
                    Ok(None) => break,
                    Err(_) => {
                        drop_hid = true;
                        break;
                    }
                }
            }
        }
        if drop_hid {
            self.idle_hid = None;
        }
        if trigger_arm && let Err(e) = self.arm_scanner() {
            self.report_error(e);
        }
    }

    fn current_imu_rel_rot(&mut self) -> [[f64; 3]; 3] {
        if !self.imu.is_initialized() {
            return Pose3::identity().r;
        }
        let r_ref = *self
            .ref_imu_rot
            .get_or_insert_with(|| self.imu.rotation_matrix());
        let r_cur = self.imu.rotation_matrix();
        // Body-frame relative rotation R_ref^T * R_cur (maps current body coords -> t0 body coords)
        // so `gravity_rot * r_rel` always maps real-world gravity Up to CAD +Z.
        mat3_transpose_mul(&r_ref, &r_cur)
    }

    fn world_rot(&self) -> [[f64; 3]; 3] {
        match self.scan_start_rot {
            Some(r_start) => mat3_mul(&self.gravity_rot, &r_start),
            None => self.gravity_rot,
        }
    }

    /// IMU gravity-up prior `(cam_up_opt, world_up_opt, min_cos_angle)` in optical coords
    /// for filtering global marker relocalization hypotheses inside `auto_align_by_markers_constrained`.
    fn reloc_gravity_prior(&self) -> Option<([f64; 3], [f64; 3], f64)> {
        if !self.gravity_locked || self.marker_map_preloaded {
            return None;
        }
        let a_cad = self.latest_accel_cad?;
        let cam_raw = [a_cad[0], -a_cad[1], -a_cad[2]];
        let cam_len =
            (cam_raw[0] * cam_raw[0] + cam_raw[1] * cam_raw[1] + cam_raw[2] * cam_raw[2]).sqrt();
        if cam_len < 1e-3 {
            return None;
        }
        let cam_up_opt = [
            cam_raw[0] / cam_len,
            cam_raw[1] / cam_len,
            cam_raw[2] / cam_len,
        ];
        let wr = self.world_rot();
        let world_raw = [wr[2][0], -wr[2][1], -wr[2][2]];
        let world_len = (world_raw[0] * world_raw[0]
            + world_raw[1] * world_raw[1]
            + world_raw[2] * world_raw[2])
            .sqrt();
        if world_len < 1e-3 {
            return None;
        }
        let world_up_opt = [
            world_raw[0] / world_len,
            world_raw[1] / world_len,
            world_raw[2] / world_len,
        ];
        // Hemisphere gravity check (~81 deg) rejects 180 deg inverted/wrong-face locks without
        // blocking handheld tilting or uncalibrated IMU-to-camera mounting offsets.
        Some((cam_up_opt, world_up_opt, 0.15))
    }

    /// Check that a candidate optical-frame camera pose is consistent with the scanner's
    /// live IMU gravity vector relative to the scan's locked world +Z up axis.
    /// Rejects upside-down, sideways, or wrong-face relocalization matches.
    fn pose_matches_gravity(&self, pose: &Pose3) -> bool {
        pose_matches_gravity_with(self.reloc_gravity_prior(), pose)
    }

    pub(crate) fn set_preview_camera_handle(&mut self, handle: Arc<AtomicU8>) {
        self.active_preview_cam = handle;
    }

    fn active_preview_camera(&self) -> PreviewCamera {
        match self.active_preview_cam.load(Ordering::Relaxed) {
            1 => PreviewCamera::Ir2,
            2 => PreviewCamera::Rgb,
            _ => PreviewCamera::Ir1,
        }
    }

    /// Publish persistent world-anchored 3D markers from `GlobalMarkerMap` into `state.markers`
    /// so markers stay rock-solid (zero jitter) and remain visible after pausing/stopping the scan.
    fn sync_persistent_markers_to_state(&mut self) {
        if self.marker_map.is_empty() {
            return;
        }
        let origin = self.world_origin_mm.unwrap_or([66.8, 0.0, 275.0]);
        let world_rot = self.world_rot();
        let eye = self
            .state
            .scanner_pose
            .map(|sp| sp.eye_mm)
            .unwrap_or([0.0, -275.0, 0.0]);
        self.state.markers.clear();
        // Restored landmarks form a frozen prefix. Their manually assigned
        // roles survive continuation; newly learned landmarks follow the mode.
        let default_role = match self.state.scan_marker_mode {
            MarkerMode::Local => MarkerRole::Object,
            MarkerMode::Hybrid => MarkerRole::Local,
            MarkerMode::Reference => MarkerRole::Reference,
        };
        if !self.resuming { self.state.marker_roles.clear(); }
        self.state.marker_roles.resize(self.marker_map.len(), default_role);
        self.state
            .markers
            .reserve(self.marker_map.markers_world.len());
        for (i, m) in self.marker_map.markers_world.iter().enumerate() {
            if self.marker_map.is_reference(i) {
                self.state.marker_roles[i] = MarkerRole::Reference;
            }
            let local = [m[0] - origin[0], -(m[1] - origin[1]), -(m[2] - origin[2])];
            let gw = mat3_mul_vec(&world_rot, local);
            let pos = [gw[0] as f32, gw[1] as f32, gw[2] as f32];
            let n_opt = self
                .marker_map
                .normals_world
                .get(i)
                .copied()
                .unwrap_or([0.0, 0.0, -1.0]);
            let gn = mat3_mul_vec(&world_rot, [n_opt[0], -n_opt[1], -n_opt[2]]);
            let normal = [gn[0] as f32, gn[1] as f32, gn[2] as f32];
            let curvature = self
                .marker_curvatures_cad
                .get(i)
                .copied()
                .unwrap_or([0.0; 3]);
            let dx = pos[0] - eye[0];
            let dy = pos[1] - eye[1];
            let dz = pos[2] - eye[2];
            let dist = (dx * dx + dy * dy + dz * dz).sqrt();
            let diameter_mm = self
                .marker_map
                .diameters_world
                .get(i)
                .copied()
                .unwrap_or(6.0) as f32;
            self.state.markers.push(DetectedMarker {
                image_uv: [0.5, 0.5],
                position_mm: pos,
                normal,
                curvature,
                distance_mm: dist,
                diameter_mm,
                visible: self.visible_marker_indices.contains(&i),
            });
        }
    }

    /// Persist current `state.markers` onto the active scan's stored `PointCloudBuffer`.
    /// Called only on low-frequency lifecycle transitions (stop / final surface), never per-tick,
    /// because `Arc::make_mut` would deep-clone the entire point cloud while UI holds a snapshot.
    fn sync_markers_to_active_cloud(&mut self) {
        if let Some(scan_id) = self.active_scan_node
            && let Some(slot) = self.store.clouds.get_mut(&scan_id)
        {
            let buf = Arc::make_mut(slot);
            buf.markers = self.state.markers.clone();
        }
    }

    fn update_scanner_pose(&mut self) {
        let active_pose = if self.state.device.session_state == ScanSessionState::Scanning {
            self.registration.pose().or(self.current_marker_pose)
        } else {
            self.current_marker_pose
                .or_else(|| self.registration.pose())
        };
        // Freeze the viewport camera while tracking is lost (or before initial lock during scanning)
        // so uncalibrated IMU drift or failed relocalization never relocates/rotates a stationary view.
        if self.state.device.session_state == ScanSessionState::Scanning
            && (self.state.device.tracking_health == TrackingHealth::Lost || active_pose.is_none())
            && self.state.scanner_pose.is_some()
        {
            return;
        }

        let origin = self.world_origin_mm.unwrap_or([0.0, 0.0, 275.0]);
        let r_rel = self.current_imu_rel_rot();

        // Laser emitter sits at x ≈ +66.8 mm in IR1 optical coords, looking along +Z.
        // Keep look_dist fixed during Armed preview so per-frame working-distance noise
        // never jitters the camera target or zoom distance while stationary.
        let look_dist = if active_pose.is_some() {
            self.state
                .device
                .working_distance_mm
                .map(|d| f64::from(d + self.state.device.capabilities.optical_to_front_mm))
                .unwrap_or(275.0)
                .clamp(120.0, 500.0)
        } else {
            275.0
        };
        let (cam_eye, cam_target) = if matches!(
            self.state.device.scan_mode,
            ScanMode::NirStructuredLight | ScanMode::NirBinned
        ) && let Some(ref cal) = self.calibration
        {
            let (x_l, x_r, y_t, y_b) = nir_stereo_overlap_bounds(cal, look_dist);
            let cx_mm = 0.5 * (x_l + x_r);
            let cy_mm = 0.5 * (y_t + y_b);
            // Place the virtual viewport camera along the stereo-overlap centerline (midpoint of
            // both IR cameras projected to the overlap axis) so the NIR scan field stays dead-center.
            ([cx_mm, cy_mm, 0.0], [cx_mm, cy_mm, look_dist])
        } else {
            ([66.8, 0.0, 0.0], [66.8, 0.0, look_dist])
        };

        let world_rot = if active_pose.is_some() {
            let r_start = *self.scan_start_rot.get_or_insert(r_rel);
            mat3_mul(&self.gravity_rot, &r_start)
        } else {
            mat3_mul(&self.gravity_rot, &r_rel)
        };

        let to_world = |p: [f64; 3]| -> [f32; 3] {
            let reg = if let Some(pose) = active_pose {
                pose.transform_point(p)
            } else {
                p
            };
            // Proper right-handed 180° X-rotation from optical (+X right, +Y down, +Z forward)
            // to the tracker frame; world_rot then maps tracker coordinates into Z-up CAD.
            let local = [
                reg[0] - origin[0],
                -(reg[1] - origin[1]),
                -(reg[2] - origin[2]),
            ];
            let w = mat3_mul_vec(&world_rot, local);
            [w[0] as f32, w[1] as f32, w[2] as f32]
        };

        let eye_w = to_world(cam_eye);
        let target_w = to_world(cam_target);
        // Always pass world gravity Up (+Z); OrbitCamera::set_look_at smoothly parallel-transports
        // across zenith/nadir without sudden 180° flips or 270° reverse spins.
        let attach =
            self.state.device.session_state == ScanSessionState::Scanning || self.is_armed_preview;
        self.state.scanner_pose = Some(ScannerCameraPose {
            eye_mm: eye_w,
            target_mm: target_w,
            up_mm: [0.0, 0.0, 1.0],
            attach_viewport: attach,
        });
    }

    fn refresh_memory(&mut self) {
        self.memory_sample = Some(Instant::now());
        self.apply_memory_reading(scan_api::memory::MemoryReading::read());
    }

    fn apply_memory_reading(&mut self, reading: Option<scan_api::memory::MemoryReading>) {
        let dev = &mut self.state.device;
        let manual = (!dev.fusion_ram_auto).then_some(dev.fusion_ram_mb);
        let budget = if let Some(mem) = reading {
            self.memory_seen = true;
            if self.session.is_some() && self.memory_baseline.is_none() {
                self.memory_baseline = Some(mem.rss_mib);
            }
            dev.available_mb = mem.available_mib;
            dev.process_rss_mb = mem.rss_mib;
            mem.budget(manual, dev.reserve_pct)
        } else {
            dev.available_mb = 0;
            dev.process_rss_mb = 0;
            if cfg!(target_os = "linux") || self.memory_seen {
                0
            } else {
                manual.unwrap_or(scan_api::DEFAULT_FUSION_RAM_MB).min(scan_api::DEFAULT_FUSION_RAM_MB)
            }
        };
        dev.volume_budget_mb = budget;
        if u64::from(budget) >= self.fixed_required_mib {
            self.fixed_required_mib = 0;
        }
        let growth = match (self.memory_baseline, reading) {
            (Some(base), Some(mem)) => mem.rss_mib.saturating_sub(base),
            _ => 0,
        };
        // Adaptive mode self-limits by evicting stale cells: block only with no
        // usable memory at all. The fixed volume has no such limiter — its real
        // RSS growth past the budget still blocks. A vanished reading never
        // reopens the fusion once a reading was seen (or on Linux at all).
        dev.memory_blocked = if reading.is_some() {
            if self.scan_used_adaptive {
                budget == 0
            } else {
                growth >= u64::from(budget)
            }
        } else {
            cfg!(target_os = "linux") || self.memory_seen
        } || self.fixed_required_mib != 0;
        self.pipeline.profile.tsdf.max_voxels = scan_api::max_voxels_for_ram_mb(budget);
    }

    fn reset_live_fusion(&mut self, voxel_mm: f32) -> Result<(), String> {
        self.memory_baseline = None;
        self.fixed_required_mib = 0;
        self.last_capacity_warn = None;
        self.volume_limited = false;
        self.refresh_memory();
        self.memory_baseline = (self.state.device.process_rss_mb > 0).then_some(self.state.device.process_rss_mb);
        self.state.device.live_adaptive_stats = None;
        self.state.device.live_voxels = None;
        self.scan_used_adaptive = matches!(self.state.device.live_resolution, ResolutionMode::Adaptive { .. });
        if self.scan_used_adaptive {
            self.fusion.reset_adaptive(LiveAdaptiveConfig::for_volume_mib(
                voxel_mm, self.state.device.volume_budget_mb.max(1),
            ))?;
        } else {
            self.fusion.reset(voxel_mm);
        }
        Ok(())
    }

    /// Arm the scanner in standby mode (`start_armed = true`): V4L2 preview and HID buttons
    /// come online in illuminated aiming preview; the physical button starts accumulation.
    fn arm_scanner(&mut self) -> Result<(), String> {
        self.arm_target(None)
    }

    fn arm_target(&mut self, resume:Option<history::Pending>) -> Result<(),String> {
        self.restore_fan()?;
        self.idle_hid = None;
        if self.idle_buttons_suspended {
            return Err("Finish calibration before accessing the scanner".into());
        }
        if self.capture_finish.is_some() { return Err("The previous capture files are still being finalized".into()); }
        if self.emitter_shutdown_unconfirmed {
            return Err("Emitter shutdown unconfirmed; safely disconnect the scanner before rearming".into());
        }
        if self.final_surface.is_some() {
            return Err("The previous scan is still finishing its surface".into());
        }
        if self.session.is_some() {
            let message = if self.state.device.waiting_for_stereo {
                "Vorschau aktiv – warte auf ein neues IR1/IR2-Bildpaar."
            } else {
                "Scanner is ARMED — press the physical Start button on the scanner to scan"
            };
            push_log(
                &mut self.state,
                &mut self.events,
                LogLevel::Info,
                message,
            );
            return Ok(());
        }

        if resume.is_none() && self.state.marker_mode != MarkerMode::Local
            && (self.state.device.tracking_mode != TrackingMode::Marker || self.state.reference_count < 4)
        {
            return Err("Select marker tracking and load a marker setup first".into());
        }
        let dev = self.probe_selected()?;
        let voxel_mm = match self.state.device.live_resolution {
            ResolutionMode::Fixed { voxel_mm } => voxel_mm,
            ResolutionMode::Adaptive { max_mm, .. } => max_mm,
        };
        self.reset_live_fusion(voxel_mm)?;
        if let Some(p) = &resume { self.fusion.adopt(p.volume.clone())?; }
        let driver = self
            .registry
            .driver_for(&dev.info.driver_id)
            .ok_or_else(|| format!("Driver '{}' is not registered", dev.info.driver_id))?;

        let mode = self.state.device.scan_mode;
        if matches!(mode, ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines) {
            self.state.device.white_led_level = 0;
        }
        let mut profile = profile_from_overrides(&driver.compute_overrides(mode));
        if matches!(mode, ScanMode::NirStructuredLight | ScanMode::NirBinned) {
            profile.tsdf.voxel_size_mm = 1.0;
            if self.state.device.exposure_us > AutoExposureController::NIR_MAX_AE_US {
                self.state.device.exposure_us = AutoExposureController::NIR_MAX_AE_US;
            }
        }
        profile.tsdf.max_voxels = scan_api::max_voxels_for_ram_mb(self.state.device.volume_budget_mb);
        profile.tsdf.prune_noise_voxels = self.state.device.prune_noise_voxels;
        if self.compute_ctx.is_none() {
            self.compute_ctx = match pollster::block_on(ComputeContext::new_live()) {
                Ok(ctx) => ctx.map(Arc::new),
                Err(reason) => {
                    push_log(&mut self.state, &mut self.events, LogLevel::Warn, reason);
                    None
                }
            };
        }
        let tuning = self.state.device.tuning;
        let mut profile = profile;
        profile.markers.retro.threshold_min_dn = tuning.marker_threshold_min;
        profile.markers.retro.threshold_max_dn = profile
            .markers
            .retro
            .threshold_max_dn
            .max(tuning.marker_threshold_min);
        profile.markers.retro.threshold_offset_dn = tuning.marker_threshold_offset;
        profile.stripes.threshold_min = tuning.laser_threshold_min;
        profile.stripes.threshold_max = profile
            .stripes
            .threshold_max
            .max(tuning.laser_threshold_min);
        profile.stripes.threshold_offset = tuning.laser_threshold_offset;
        profile.tsdf.voxel_size_mm = voxel_mm;
        self.pipeline = match &self.compute_ctx {
            Some(ctx) => DepthPipeline::vulkan(Arc::clone(ctx), profile.clone()),
            None => DepthPipeline::cpu_reference(profile.clone()),
        };

        let cfg = self.session_config(dev.info.capabilities.has_rgb, dev.info.capabilities.has_imu, true);

        // Load static SPI flash calibration BEFORE starting 50 fps USB bulk streams in Blue Laser
        // modes so 16 KB of XU flash reads never contend with IR1/IR2 RLE startup.
        let is_blue_mode = matches!(
            mode,
            ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines
        );
        let mut thermal = None;
        let preloaded_cal = if is_blue_mode {
            let (base, mut records) = driver.load_calibration(&dev, mode)?;
            let (mut cal, from_override) = Self::apply_host_cal_override(&dev.info.driver_id, mode, base, &mut self.state, &mut self.events);
            let policy = std::env::var("ODS_RAPTOR_THERMAL").unwrap_or_default();
            if mode == ScanMode::BlueLaser7Line && dev.info.driver_id == "creality-raptor"
                && matches!(policy.as_str(), "SNAPSHOT" | "CONTINUOUS")
            {
                if from_override {
                    return Err("Temperature experiment requires device calibration; disable the CBR1 override first".into());
                }
                let initial = scan_driver::drivers::creality_raptor::temperature_snapshot(&dev, &cal, &mut records)?;
                if policy == "CONTINUOUS" {
                    thermal = Some(thermal::Controller::new(cal));
                }
                cal = initial;
                let summary = format!(
                    "Experimental Raptor temperature {policy}: IR1 fx/fy {:.6}/{:.6}, IR2 fx/fy {:.6}/{:.6} px, Tx {:.6} mm",
                    cal.ir1_intrinsics.fx, cal.ir1_intrinsics.fy, cal.ir2_intrinsics.fx,
                    cal.ir2_intrinsics.fy, cal.ir1_to_ir2.translation[0]);
                self.state.device.factory_calibration_text.push_str(&format!("\n{summary}\n"));
                push_log(&mut self.state, &mut self.events, LogLevel::Info, summary);
            }
            if let Some(p)=&resume {p.compatible(&dev.info.id,&cal,profile.tsdf.truncation_voxels)?;}
            Some((cal,records))
        } else {
            None
        };
        let cancelled = self.capture_stop.begin_session()?;
        let sess = match driver.start_session_cancellable(&dev, cfg, cancelled) {
            Ok(sess) => sess,
            Err(e) => {
                self.emitter_shutdown_unconfirmed |= e.to_string().contains("Emitter shutdown not confirmed");
                return Err(format!("Arm scanner failed: {e}"));
            }
        };
        // Mode changes alter disparity offset and focal length. Always load active-mode calibration.
        let (calibration, cal_records) = match preloaded_cal {
            Some(pair) => pair,
            None => {
                let (cal, records) = driver.load_calibration(&dev, mode)?;
                (Self::apply_host_cal_override(&dev.info.driver_id, mode, cal, &mut self.state, &mut self.events).0,records)
            }
        };
        self.calibration = Some(calibration);
        self.calibration_records = cal_records;
        self.thermal = thermal;
        self.ir_restart_used = false;
        self.note_rgb_restriction(true);
        if sess.v4l2_10bit() {
            if std::env::var("ODS_RAPTOR_RLE_RECOVERY").as_deref() == Ok("1") {
                sess.enable_ir1_recovery();
                push_log(&mut self.state, &mut self.events, LogLevel::Info,
                    "Experiment: IR1-RLE-Zeilenrettung aktiv · Lücken bleiben ungemessen");
            }
            push_log(&mut self.state, &mut self.events, LogLevel::Info,
                "Raptor V4L2: IR1 10 Bit · IR2 JPEG block carry · UVCH if available");
        } else if let Some(geometry) = sess.precision_geometry() {
            push_log(&mut self.state, &mut self.events, LogLevel::Info,
                format!("Experiment: IR1 10 Bit + IR2 JPEG, gemeinsame Lasertriangulation ({})", geometry.raw_tag()));
        }
        self.session = Some(sess);
        let detail = format!("Fusion: {:?}, noise={:?}",
            self.state.device.live_resolution, self.state.device.noise_filter);
        push_log(&mut self.state, &mut self.events, LogLevel::Info, detail);
        if let Err(error) = self.ensure_capture_recording() {
            let mut error = error;
            if let Some(mut sess) = self.session.take() {
                sess.stop();
                if let Some(reason) = sess.health().fatal_error
                    && reason.contains("Emitter shutdown not confirmed")
                {
                    self.emitter_shutdown_unconfirmed = true;
                    error = format!("Scanner sofort von der Stromversorgung trennen! {reason}; {error}");
                }
            }
            self.capture_failure = Some(error.clone());
            let _ = self.stop_recording();
            self.state.recording_stats.incomplete = true;
            self.state.capture_integrity_report = Some(format!("CAPTURE FAILED: {error}"));
            return Err(format!("Capture-first arming refused: {error}"));
        }
        if self.state.device.white_led_level > 0 {
            if let Some(sess) = &self.session {
                let _ = sess.set_white_led_level(self.state.device.white_led_level);
            }
        }
        self.auto_exposure.reset();
        self.empty_laser_window = None;
        self.reset_capture_diagnostics();
        self.visible_marker_indices.clear();
        self.observed_marker_holes.clear();
        self.current_marker_pose = None;
        self.reloc.reset();
        self.synchronizer =
            StereoSynchronizer::with_tolerance_us(profile.quirks.stereo_pair_tolerance_us);
        self.registration = LiveRegistration::default();
        self.clear_tracking_aids();
        self.state.device.hybrid_bridges = 0;
        self.state.device.hybrid_checks = 0;
        self.state.device.hybrid_vetoes = 0;
        self.performance = Performance::default();
        self.ir2_guard = Default::default();
        self.state.device.stereo_integrity = scan_api::StereoIntegrity::Idle;
        self.state.device.ir2_corrected = 0;
        self.state.device.stereo_blocked = 0;
        self.ae_settle_until_us = 0;
        self.last_reg_imu_rot = None;
        self.texture_tracker.reset();
        self.frame_index = 0;
        self.last_marker_timestamp = None;
        self.last_ir2_gray = None;
        self.ir1_wrap_check_counter = 0;
        self.ir1_wrap_streak = 0;
        self.rgb_keyframe = None;
        self.last_ir2_blobs.clear();
        self.last_ir2_ids.clear();
        self.marker_pairing.clear();
        self.ir1_tracks = BlobTrackSet::new();
        self.ir2_tracks = BlobTrackSet::new();
        self.is_armed_preview = true;
        self.wait_for_stereo(monotonic_us());
        self.imu = ImuIntegrator::default();
        self.last_imu_ts_us = None;
        self.ref_imu_rot = None;
        self.gravity_rot = Z_UP;
        self.gravity_locked = false;
        self.latest_accel_cad = None;
        self.scan_start_rot = None;
        self.consecutive_reg_failures = 0;
        self.frames_without_distance = 0;
        self.world_origin_mm = if matches!(mode, ScanMode::NirStructuredLight | ScanMode::NirBinned)
            && let Some(ref cal) = self.calibration
        {
            let (x_l, x_r, y_t, y_b) = nir_stereo_overlap_bounds(cal, 275.0);
            Some([0.5 * (x_l + x_r), 0.5 * (y_t + y_b), 275.0])
        } else {
            Some(profile.quirks.world_origin_mm)
        };

        self.deferred_fatal_surface = None;
        self.stopped_scan = None;
        if let Some(p)=resume {
            let id=p.id;
            self.resume_setup(p);
            self.scan_used_adaptive=false;
            self.state.device.detail_active=false;
            self.state.device.session_state=ScanSessionState::Paused;
            self.state.device.laser_enabled=true;
            self.state.device.tracking_health=TrackingHealth::Idle;
            self.events.push(BackendEvent::NodeUpdated(id));
            push_log(&mut self.state,&mut self.events,LogLevel::Info,"Fortsetzen: mindestens vier bekannte Marker anvisieren. Keine Fusion ohne Positionsbestätigung.");
            return Ok(());
        }
        // Hide previous scan nodes in the viewport so a new scan starts on a clean canvas
        // (previous scans stay preserved in the Scene Outliner for alignment/merging).
        for node in &mut self.state.scene {
            node.visible = false;
        }
        self.state.device.total_points = 0;
        self.state.device.detected_markers = 0;
        self.begin_marker_scan();

        let scan_id = self.store.alloc_id();
        self.store.clouds.insert(
            scan_id,
            Arc::new(PointCloudBuffer {
                positions: Vec::new(),
                normals: Vec::new(),
                colors_rgba: Vec::new(),
                deviation_mm: None,
                quality: None,
                selected: Vec::new(),
                markers: Vec::new(),
                point_spacing_mm: self.fusion.voxel_size_mm(),
                unchanged_prefix_len: 0,
                revision: 1,
            }),
        );
        self.state.scene.push(SceneNode {
            id: scan_id,
            name: format!("LiveScan_{}", scan_id.0),
            kind: SceneNodeKind::PointCloud,
            visible: true,
            locked: false,
            vertex_count: 0,
            triangle_count: 0,
            bounds_mm: [[0.0; 3], [0.0; 3]],
            transform: identity_mat4(),
        });
        self.active_scan_node = Some(scan_id);
        self.state.active_node = Some(scan_id);
        // Retain the scan-time TSDF volume for this node so later meshing reconstructs
        // directly from the live fusion (with all quality fields) instead of rebuilding
        // a fresh volume from the extracted point cloud.
        if matches!(self.state.device.live_resolution, ResolutionMode::Fixed { .. })
            && let Some(volume) = self.fusion.share_volume() {
            self.store.volumes.insert(scan_id, volume);
            self.timeline_start(scan_id);
        }
        self.state.device.detail_active = false;
        self.state.device.session_state = ScanSessionState::Paused;
        self.state.device.laser_enabled = matches!(
            self.state.device.scan_mode,
            ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines
        );
        self.state.device.tracking_health = TrackingHealth::Idle;
        self.state.device.tracking_issue = None;
        self.state.device.marker_distance_advice = MarkerDistanceAdvice::Unknown;
        self.events.push(BackendEvent::NodeCreated(scan_id));
        push_log(
            &mut self.state,
            &mut self.events,
            LogLevel::Info,
            "Vorschau aktiv – warte auf ein neues IR1/IR2-Bildpaar.",
        );
        Ok(())
    }

    /// Return from active scanning to Armed preview: keep cameras, aiming emitters,
    /// distance gauge, and live viewport tracking active without fusing new points.
    fn execute_button_action(&mut self, action: ScannerButtonAction, cfg: ButtonMappingConfig) {
        match action {
            ScannerButtonAction::None => {}
            ScannerButtonAction::ToggleDetail | ScannerButtonAction::DetailOnly | ScannerButtonAction::BaseOnly => {
                let dev = &mut self.state.device;
                if dev.session_state == ScanSessionState::Scanning && matches!(dev.live_resolution, ResolutionMode::Adaptive { .. }) {
                    dev.detail_active = match action {
                        ScannerButtonAction::ToggleDetail => !dev.detail_active,
                        ScannerButtonAction::DetailOnly => true,
                        _ => false,
                    };
                }
            }
            ScannerButtonAction::StartPauseScan => self.toggle_physical_start_pause(),
            ScannerButtonAction::StopScan => {
                let _ = self.send(UiCommand::Capture(CaptureCmd::StopScan));
            }
            ScannerButtonAction::ExposureUp => {
                let hi = self.state.device.capabilities.exposure_range_us.1;
                let next = (self.state.device.exposure_us + cfg.exposure_step_us).min(hi);
                let _ = self.send(UiCommand::Capture(CaptureCmd::SetExposureUs(next)));
            }
            ScannerButtonAction::ExposureDown => {
                let lo = self.state.device.capabilities.exposure_range_us.0;
                let next = self
                    .state
                    .device
                    .exposure_us
                    .saturating_sub(cfg.exposure_step_us)
                    .max(lo);
                let _ = self.send(UiCommand::Capture(CaptureCmd::SetExposureUs(next)));
            }
            ScannerButtonAction::GainUp => {
                let hi = self.state.device.capabilities.gain_range.1;
                let next = (self.state.device.gain + 500).min(hi);
                let _ = self.send(UiCommand::Capture(CaptureCmd::SetGain(next)));
            }
            ScannerButtonAction::GainDown => {
                let lo = self.state.device.capabilities.gain_range.0;
                let next = self.state.device.gain.saturating_sub(500).max(lo);
                let _ = self.send(UiCommand::Capture(CaptureCmd::SetGain(next)));
            }
            ScannerButtonAction::MarkerSensitivityUp => {
                let mut t = self.state.device.tuning;
                t.marker_threshold_min = t.marker_threshold_min.saturating_add(10).min(220);
                let _ = self.send(UiCommand::Capture(CaptureCmd::SetDetectionTuning(t)));
            }
            ScannerButtonAction::MarkerSensitivityDown => {
                let mut t = self.state.device.tuning;
                t.marker_threshold_min = t.marker_threshold_min.saturating_sub(10).max(16);
                let _ = self.send(UiCommand::Capture(CaptureCmd::SetDetectionTuning(t)));
            }
            ScannerButtonAction::LaserSensitivityUp => {
                let mut t = self.state.device.tuning;
                t.laser_threshold_min = (t.laser_threshold_min + 5).min(120);
                let _ = self.send(UiCommand::Capture(CaptureCmd::SetDetectionTuning(t)));
            }
            ScannerButtonAction::LaserSensitivityDown => {
                let mut t = self.state.device.tuning;
                t.laser_threshold_min = t.laser_threshold_min.saturating_sub(5).max(8);
                let _ = self.send(UiCommand::Capture(CaptureCmd::SetDetectionTuning(t)));
            }
            ScannerButtonAction::ToggleAutoExposure => {
                let next = !self.state.device.auto_exposure;
                let _ = self.send(UiCommand::Capture(CaptureCmd::SetAutoExposure(next)));
            }
            ScannerButtonAction::AutoExposeOnce => {
                let _ = self.send(UiCommand::Capture(CaptureCmd::AutoExposeOnce));
            }
            ScannerButtonAction::ZoomIn => {
                self.events.push(BackendEvent::ViewportZoom(140.0));
            }
            ScannerButtonAction::ZoomOut => {
                self.events.push(BackendEvent::ViewportZoom(-140.0));
            }
        }
    }

    fn apply_detection_tuning(&mut self, tuning: scan_api::DetectionTuning) {
        self.pipeline.profile.markers.retro.threshold_min_dn = tuning.marker_threshold_min;
        self.pipeline.profile.markers.retro.threshold_max_dn = self
            .pipeline
            .profile
            .markers
            .retro
            .threshold_max_dn
            .max(tuning.marker_threshold_min);
        self.pipeline.profile.markers.retro.threshold_offset_dn = tuning.marker_threshold_offset;
        self.pipeline.profile.stripes.threshold_min = tuning.laser_threshold_min;
        self.pipeline.profile.stripes.threshold_max = self
            .pipeline
            .profile
            .stripes
            .threshold_max
            .max(tuning.laser_threshold_min);
        self.pipeline.profile.stripes.threshold_offset = tuning.laser_threshold_offset;
        if matches!(self.state.device.live_resolution, ResolutionMode::Adaptive { .. }) { return; }
        let voxel_changed =
            (self.pipeline.profile.tsdf.voxel_size_mm - tuning.live_voxel_mm).abs() > 1e-4;
        self.pipeline.profile.tsdf.voxel_size_mm = tuning.live_voxel_mm;
        if voxel_changed && self.fusion.voxel_count() == 0 {
            self.fusion.reset(tuning.live_voxel_mm);
        }
    }

    // Neither an expanded search nor a laser patch survives a change of map
    // or capture segment. The caller owns the shared search throttle.
    fn clear_tracking_aids(&mut self) {
        self.hybrid = Default::default();
        self.recovery_round = 0;
        self.reloc.abort();
    }

    fn pause_to_armed(&mut self) -> Result<(), String> {
        self.pause_to_armed_for(SessionReason::UserRequest)
    }

    fn pause_to_armed_for(&mut self, reason: SessionReason) -> Result<(), String> {
        self.empty_laser_window = None;
        if let Some(sess) = &self.session {
            sess.set_emitter_state(EmitterState::ArmedPreview)
                .map_err(|e| e.to_string())?;
        }
        // Stamp the accepted transition before bundle adjustment or surface work.
        if self.state.device.session_state == ScanSessionState::Scanning {
            self.record_session_event(SessionPhase::Pause, reason, monotonic_us());
        }
        if !self.marker_map_preloaded && self.marker_map.len() >= 3 {
            let rms = self.marker_map.optimize_bundle(25);
            if rms > 0.0 {
                self.sync_persistent_markers_to_state();
            }
        }
        self.publish_surface();
        self.is_armed_preview = true;
        self.visible_marker_indices.clear();
        self.consecutive_reg_failures = 0;
        self.clear_tracking_aids();
        self.reloc.reset();
        self.state.device.detail_active = false;
        self.state.device.session_state = ScanSessionState::Paused;
        self.state.device.laser_enabled = matches!(
            self.state.device.scan_mode,
            ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines
        );
        self.state.device.tracking_health = TrackingHealth::Idle;
        Ok(())
    }

    fn wait_for_stereo(&mut self, now_us: i64) {
        self.stereo_after_us = now_us;
        self.state.device.waiting_for_stereo = true;
    }

    fn confirm_stereo(&mut self, ir1_us: i64, ir2_us: i64) {
        if self.state.device.waiting_for_stereo && ir1_us.min(ir2_us) >= self.stereo_after_us {
            self.state.device.waiting_for_stereo = false;
            push_log(&mut self.state, &mut self.events, LogLevel::Info,
                "IR1/IR2 bereit – Scan kann gestartet werden.");
        }
    }

    fn clear_stream_preview_state(&mut self) -> Result<(), String> {
        self.clear_tracking_aids();
        self.finish_resume();
        self.state.device.waiting_for_stereo = false;
        self.memory_baseline = None;
        self.fixed_required_mib = 0;
        self.state.device.memory_blocked = self.state.device.volume_budget_mb == 0;
        self.is_armed_preview = false;
        self.ir1_preview = None;
        self.ir2_preview = None;
        self.rgb_preview = None;
        self.state.device.working_distance_mm = None;
        self.state.device.distance_histogram = [0.0; 16];
        self.state.device.detected_markers = 0;
        self.visible_marker_indices.clear();
        if self.marker_map.is_empty() && self.active_scan_node.is_some() {
            // Preview detections have no established world pose.
            self.state.markers.clear();
            self.state.marker_roles.clear();
        }
        self.sync_persistent_markers_to_state();
        // Preview clouds can already contain unsealed markers. Never expose them
        // as legacy Object markers if the role recipe cannot be committed.
        let mut result = Ok(());
        if let Some(id) = self.active_scan_node
            && !self.state.markers.is_empty()
            && self.store.clouds.contains_key(&id)
            && let Err(e) = self.store.record_marker_roles(
                id, self.state.scan_marker_mode, &self.state.markers, &self.state.marker_roles,
            )
        {
            self.marker_map.reset(); // normal fitting must not republish the rejected map
            self.marker_map_preloaded = false;
            self.state.markers.clear();
            self.state.marker_roles.clear();
            result = Err(format!("{e}; scan geometry retained without tracking markers"));
        }
        self.sync_markers_to_active_cloud();
        if self.resuming {
            if self.active_scan_node.is_none() {
                // No integrated frames: discard the attempt's uncommitted additions.
                self.store.select_scan_markers(&mut self.state);
            }
            self.resuming=false;
            self.marker_map_preloaded=false;
            self.marker_map.reset();
        }
        self.state.laser_lines.clear();
        self.laser_profile.clear();
        result
    }

    /// Toggle active scanning / emitters on physical Raptor Start/Pause button press.
    fn toggle_physical_start_pause(&mut self) {
        if self.session.is_none() {
            return;
        }
        if self.state.device.session_state == ScanSessionState::Scanning {
            if let Err(e) = self.pause_to_armed() {
                push_log(
                    &mut self.state,
                    &mut self.events,
                    LogLevel::Error,
                    format!("Failed to return to armed preview: {e}"),
                );
                return;
            }
            push_log(
                &mut self.state,
                &mut self.events,
                LogLevel::Info,
                "Scanning PAUSED (ARMED) — Start drücken zum Fortsetzen (Marker-Karte bleibt erhalten)",
            );
        } else {
            let Some(sess) = &self.session else {
                return;
            };
            if self.state.device.waiting_for_stereo {
                push_log(&mut self.state, &mut self.events, LogLevel::Warn,
                    "Start noch nicht möglich: IR1/IR2-Bildpaar fehlt. Nach Freigabe erneut drücken.");
                return;
            }
            if let Err(e) = sess.set_emitters_active(true) {
                push_log(
                    &mut self.state,
                    &mut self.events,
                    LogLevel::Error,
                    format!("Failed to activate emitters: {e}"),
                );
                return;
            }
            self.is_armed_preview = false;
            self.consecutive_reg_failures = 0;
            let now_us = monotonic_us();
            self.capture_after_us = now_us;
            // Use the same host cutoff as the frame gate, not the end of the tick.
            self.record_session_event(SessionPhase::Resume, SessionReason::UserRequest, now_us);
            self.synchronizer = StereoSynchronizer::with_tolerance_us(
                self.pipeline.profile.quirks.stereo_pair_tolerance_us,
            );
            // If Armed preview was already freshly locked onto the existing marker map (<250 ms),
            // preserve that pose so Pause -> Resume continues seamlessly without a forced reloc gap.
            let armed_pose_fresh = !self.marker_map.is_empty()
                && self.current_marker_pose.is_some()
                && self
                    .last_marker_timestamp
                    .is_some_and(|t| now_us >= t && now_us - t <= 250_000);
            if !armed_pose_fresh {
                self.current_marker_pose = None;
                self.visible_marker_indices.clear();
                self.last_marker_timestamp = None;
            }
            self.clear_tracking_aids();
            self.registration.clear_pose();
            self.state.device.detail_active = false;
            self.state.device.session_state = ScanSessionState::Scanning;
            self.auto_exposure.reset();
            self.state.device.tracking_health = TrackingHealth::Idle;
            self.state.device.laser_enabled = matches!(
                self.state.device.scan_mode,
                ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines
            );
            let mut resume_note = String::new();
            if !armed_pose_fresh && self.state.device.tracking_mode == TrackingMode::Marker {
                resume_note = " — Position wird gesucht: Scanner ruhig auf die Marker richten (Ring pulsierend grün). Die Start-Taste pausiert jetzt — nicht drücken!".to_string();
            }
            push_log(
                &mut self.state,
                &mut self.events,
                LogLevel::Info,
                format!("Scanning ACTIVE (triggered by scanner Start button){resume_note}"),
            );
            if !armed_pose_fresh && let Some(sess) = &self.session {
                // PulsatingGreen (0): relocalization search in progress — clearly distinct
                // from StaticBlue (locked) so the user never confuses "searching" with
                // "tracking" (button-press confusion reported 2026-12-20).
                let _ = sess.set_led_level(0);
            }
        }
    }

    fn recording_stats(&self) -> scan_api::RecordingStats {
        let mut stats = self.state.recording_stats;
        if let Some(sink) = &self.raw_sink {
            let (queued, peak, budget, rate) = sink.queue_stats();
            stats.queued_bytes = queued as u64;
            stats.peak_bytes = peak as u64;
            stats.budget_bytes = budget as u64;
            stats.write_mbps = rate;
            stats.incomplete |= sink.failure().is_some();
        }
        stats
    }

    fn attach_record_sink(&self) {
        let (Some(sess), Some(sink)) = (&self.session, self.raw_sink.clone()) else { return; };
        let mut tracker = GapTracker::new();
        sess.set_record_batch_sink(Some(Box::new(move |batch| {
            let mut records = Vec::with_capacity(batch.len());
            for r in batch {
                let kind = StreamKind::from_u8(r.kind)
                    .ok_or_else(|| std::io::Error::other("unknown stream"))?;
                if matches!(kind, StreamKind::Ir1 | StreamKind::Ir2 | StreamKind::Rgb | StreamKind::Imu)
                    && let Some(gap) = tracker.observe(kind, r.sequence)
                {
                    records.push(gap.to_record(r.timestamp_us));
                }
                records.push(RawRecord {
                    kind, width: r.width, height: r.height, fourcc: r.fourcc,
                    sequence: r.sequence, timestamp_us: r.timestamp_us, payload: r.payload,
                });
            }
            sink.submit_batch(records)
        })));
    }

    fn ensure_capture_recording(&mut self) -> Result<(), String> {
        self.state.laser_plus = true;
        if self.recorder.is_some() { return Ok(()); }
        self.state.recording_stats = Default::default();
        if self.state.recording.mode == scan_api::RecordingMode::Standard {
            self.state.capture_integrity_report = self.rgb_compatibility_warning().map(str::to_owned);
            let msg = "Standard: Linien-IDs und Pose bei 7 Linien mit Markern und festem Raster. Kein automatisches RAW-Archiv.";
            push_log(&mut self.state, &mut self.events, LogLevel::Info, msg);
            return Ok(());
        }
        let dir = crate::capture_directory()
            .ok_or("No capture storage directory (HOME/XDG_DATA_HOME missing)")?;
        std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
        let path = dir.join(format!("capture-{}-{}.raptor-raw", std::process::id(), monotonic_us()));
        self.start_recording(path)
    }

    fn start_recording(&mut self, path: std::path::PathBuf) -> Result<(), String> {
        let result = self.start_recording_inner(path);
        if let Err(error) = &result {
            self.capture_failure = Some(error.clone());
            let _ = self.stop_recording();
            self.state.capture_integrity_report = Some(format!("CAPTURE FAILED: {error}"));
        }
        result
    }

    fn start_recording_inner(&mut self, path: std::path::PathBuf) -> Result<(), String> {
                        if self.session.is_none() { return Err("Arm scanner before recording".into()); }
        let mib = recording_budget_mib(self.state.recording.buffer_mib,
            scan_api::memory::MemoryReading::read().map(|m| m.available_mib));
        if mib < 16 { return Err("Insufficient memory for RAW buffering".into()); }
        let bytes = usize::try_from(mib << 20).map_err(|_| "RAW buffer too large")?;
        let recorder = RawRecorder::create_buffered(&path, bytes).map_err(|e| e.to_string())?;
        self.state.recording_stats = Default::default();
        self.report_info(format!("Capture V2: {:?}, RAW buffer limit {mib} MiB", self.state.recording.mode));
                        let sink = recorder.sink();
                        self.raw_sink=Some(sink.clone());
                        self.recorder=Some(recorder);
                        self.capture_raw_path=Some(path.clone());
                        self.capture_failure=None;
                        self.derived_archive=Some(super::capture_session::DerivedArchive::create(&path).map_err(|e|e.to_string())?);
                        for (id, blob) in &self.calibration_records {
                            sink.submit(RawRecord {
                                kind: StreamKind::CalibBlob,
                                width: 0,
                                height: 0,
                                fourcc: 0,
                                sequence: *id,
                                timestamp_us: monotonic_us(),
                                payload: blob.clone(),
                            })
                            .map_err(|e| e.to_string())?;
                        }
                        if let Some(cal) = &self.calibration {
                            sink.submit(RawRecord { kind: StreamKind::CalibBlob, width:0, height:0, fourcc:0,
                                sequence:scan_cal::capture::ACTIVE_CALIBRATION_RECORD_ID, timestamp_us:monotonic_us(),
                                payload:super::capture_session::active_calibration_payload(cal) }).map_err(|e|e.to_string())?;
                        }
                        sink.submit(RawRecord {
                            kind: StreamKind::ScannerMeta,
                            width: 0,
                            height: 0,
                            fourcc: 0,
                            sequence: 0,
                            timestamp_us: monotonic_us(),
                            payload: format!(
                                "{}\n{}",
                                self.state.device.driver_id, self.state.device.product_name
                            )
                            .into_bytes(),
                        })
                        .map_err(|e| e.to_string())?;
                        sink.submit(RawRecord {
                            kind: StreamKind::CaptureConfig,
                            width: 0,
                            height: 0,
                            fourcc: 0,
                            sequence: 0,
                            timestamp_us: monotonic_us(),
                            payload: self.capture_config_payload(),
                        })
                        .map_err(|e| e.to_string())?;
                        self.state.recording_raw = true;
                        self.state.capture_integrity_report = self.rgb_compatibility_warning().map(str::to_owned);
                        self.capture_failure = None;
                        self.last_capture_config = Some(self.capture_config_payload());
                        for (field, value) in self.settings_snapshot() {
                            self.raw_sink.as_ref().unwrap().submit(SettingsEvent { field, value }.to_record(monotonic_us())).map_err(|e| e.to_string())?;
                        }
                        self.record_current_phase(SessionReason::UserRequest);
                        if let Some(error) = sink.failure() { return Err(error); }
                        // Queue the complete calibration/config/settings context
                        // before any transport producer can submit sensor bytes.
                        self.attach_record_sink();
        Ok(())
    }

    fn stop_recording(&mut self) -> Result<(), String> {
        self.finish_recording(false)
    }

    fn finish_recording(&mut self, async_finish: bool) -> Result<(), String> {
        if self.recorder.is_none() { return Ok(()); }
        // Detach under the driver's sink lock first: all accepted submissions have
        // completed, and their final health status must be sampled even when the
        // UI has not polled since an asynchronous transport/writeback failure.
        if let Some(sess) = &self.session {
            sess.set_record_sink(None);
            let health = sess.health();
            if let Some(error) = health.fatal_error.or(health.recording_error) {
                self.capture_failure.get_or_insert(error);
            }
        }
        let reason = if self.capture_failure.is_some() { SessionReason::Error } else { SessionReason::UserRequest };
        self.record_session_event(SessionPhase::Stop, reason, monotonic_us());
        if let Some(error) = self.raw_sink.as_ref().and_then(|sink| sink.failure()) {
            self.capture_failure.get_or_insert(error);
        }
        if let (Some(sink),Some(error)) = (&self.raw_sink,&self.capture_failure) { sink.fail(error.clone()); }
        self.state.recording_stats = self.recording_stats();
        self.state.recording_stats.incomplete |= self.capture_failure.is_some();
        self.raw_sink = None;
        self.last_capture_config = None;
        self.state.recording_raw = false;
        let mut errors = self.capture_failure.take().into_iter().collect::<Vec<_>>();
        let recorder = self.recorder.take();
        let derived = self.derived_archive.take();
        let raw_path = self.capture_raw_path.take();
        let warning = self.rgb_compatibility_warning();
        if async_finish {
            self.state.capture_integrity_report = Some(match errors.first() {
                Some(error) => format!("CAPTURE FAILED: {error}\nRAW-Archiv unvollständig; Dateien werden geprüft."),
                None => "Aufnahme beendet; Dateien werden abgeschlossen und geprüft.".into(),
            });
        }
        let finish = move || {
        if let Some(recorder) = recorder {
            if let Err(e) = recorder.finish_at(monotonic_us()) { errors.push(format!("raw seal failed: {e}")); }
        }
        let derived_path = derived.as_ref().map(|a| a.path.clone());
        if let Some(archive) = derived {
            if let Err(e) = archive.finish() { errors.push(format!("derived seal failed: {e}")); }
        }
        let report = raw_path.map(|path| {
            let inspection = scan_io::capture_integrity::inspect_capture(&path, derived_path.as_deref());
            let mut text = match inspection { Ok(report) => report.to_text(), Err(e) => { errors.push(format!("inspection failed: {e}")); String::new() } };
            if let Some(reason) = warning { text = format!("{reason}\n{text}"); }
            if !errors.is_empty() { text = format!("CAPTURE FAILED\n{}\n{text}", errors.join("\n")); }
            let report_path = path.with_extension("integrity.txt");
            let report_saved = match super::capture_session::publish_integrity_report(&report_path, &text) {
                Ok(()) => true,
                Err(e) => { errors.push(format!("report save failed: {e}")); text.push_str(&format!("\nreport save failed: {e}")); false }
            };
            (path, derived_path, text, report_saved)
        });
        CaptureFinish { errors, report }
        };
        if async_finish {
            self.capture_finish = Some(std::thread::spawn(finish));
            return Ok(());
        }
        self.apply_capture_finish(finish())
    }

    fn apply_capture_finish(&mut self, CaptureFinish { mut errors, report }: CaptureFinish) -> Result<(), String> {
        self.state.recording_stats.queued_bytes = 0;
        self.state.recording_stats.incomplete |= !errors.is_empty();
        if let Some((path, derived_path, text, report_saved)) = report {
            self.state.capture_integrity_report = Some(text);
            let report_path = path.with_extension("integrity.txt");
            // Acquisition evidence belongs to the project, even when Arm -> Stop
            // never produced a scene node. Keep failed/partial capture evidence as
            // well, but never claim a preexisting/conflicting report as ours.
            let mut artifacts = vec![(path.clone(), scan_io::archive::ArchiveEntryKind::RawRecording)];
            if let Some(derived) = derived_path { artifacts.push((derived, scan_io::archive::ArchiveEntryKind::Derived)); }
            if report_saved { artifacts.push((report_path, scan_io::archive::ArchiveEntryKind::Other)); }
            for (artifact, kind) in artifacts {
                match std::path::absolute(&artifact).and_then(|p| p.into_os_string().into_string().map_err(|_| std::io::Error::other("capture artifact path is not UTF-8"))) {
                    Ok(path) => {
                        if !self.store.capture_dependencies.iter().any(|d| d.path == path) {
                            self.store.capture_dependencies.push(scan_io::project::ProjectDependency { path, kind });
                        }
                    }
                    Err(e) => errors.push(format!("capture dependency retention failed: {e}")),
                }
            }
            if let Some(node) = self.active_scan_node {
                self.store.iteration_seq += 1;
                self.store.iterations.entry(node).or_default().push(scan_io::project::ProjectIteration {
                    id:self.store.iteration_seq,created_us:monotonic_us(),
                    algorithm:"capture-rc/1:uniform-cpu;derived-v2;goals-unavailable".into(),
                    calibration_ref:format!("{}:{}:raw-CalibBlob-ACTCAL01",self.state.device.driver_id,self.state.device.firmware_version),
                    source_raw:Some(path.to_string_lossy().into_owned()),goals:[-1.0;8],
                    vertex_count:self.store.clouds.get(&node).map_or(0,|c|c.positions.len() as u32),face_count:0,
                    // Existing v4 iteration fields require finite values: -1 explicitly
                    // marks unavailable capture metrics, never a zero-quality claim.
                    deviation_rms_mm:-1.0,edge_dihedral_deg:-1.0, detail: None,
                });
            }
        }
        if errors.is_empty() { Ok(()) } else { Err(errors.join("; ")) }
    }

    fn note_rgb_restriction(&mut self, new_session: bool) {
        if let Some(reason) = self.rgb_compatibility_warning()
            && (new_session || self.state.capture_integrity_report.is_none())
        {
            self.state.capture_integrity_report = Some(reason.into());
            push_log(&mut self.state, &mut self.events, LogLevel::Warn, reason);
        }
    }

    fn rgb_compatibility_warning(&self) -> Option<&'static str> {
        (self.state.device.capabilities.has_rgb && matches!(self.state.device.scan_mode,
            ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines)).then_some(
            "RGB MISSING/incomplete: continuous RGB startup disabled in LaserLines because it suppresses laser stripes/corrupts IR on tested Raptor FW 1.5.9. RGB remains required by hardware capabilities; color/texture unavailable. Mechanism unknown.")
    }

    // Shared by initial arm and readout resync; keep requested sensor streams explicit.
    fn session_config(&self, has_rgb: bool, has_imu: bool, start_armed: bool) -> SessionConfig {
        SessionConfig {
            scan_mode: self.state.device.scan_mode,
            tracking_mode: self.state.device.tracking_mode,
            blue_marker_light: if self.state.device.scan_mode == ScanMode::BlueLaser7Line {
                self.state.device.blue_marker_light
            } else { None },
            exposure_us: self.state.device.exposure_us,
            gain: self.state.device.gain,
            laser_power: self.state.device.laser_power,
            // Hardware A/B/A disproved passive continuous RGB compatibility.
            // The recording expectation deliberately remains capability-based.
            enable_rgb: has_rgb && !matches!(self.state.device.scan_mode,
                ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines),
            enable_imu: has_imu,
            start_armed,
        }
    }

    fn capture_config_payload(&self) -> Vec<u8> {
        let d=&self.state.device;
        let mode=match d.scan_mode { ScanMode::BlueLaser7Line=>0, ScanMode::NirStructuredLight=>1, ScanMode::NirBinned=>2, ScanMode::BlueLaserCrossLines=>3 };
        let mut payload=vec![1,mode,u8::from(d.tracking_mode==TrackingMode::Marker)];
        payload.extend_from_slice(b"RC-CAPTURE-1\n");
        payload.push(3 | (u8::from(d.capabilities.has_rgb)<<2) | (u8::from(d.capabilities.has_imu)<<3));
        if d.scan_mode == ScanMode::BlueLaser7Line {
            if self.session.as_ref().is_some_and(|s| s.v4l2_10bit()) {
                payload.extend_from_slice(b"\nlaser_geometry=v4l2-centroid-10\n");
                if self.session.as_ref().is_some_and(|s| s.health().ir1_recovery_enabled) {
                    payload.extend_from_slice(b"ir1_recovery=edges-v1\n");
                }
            } else if let Some(geometry) = self.session.as_ref().and_then(|s| s.precision_geometry()) {
                payload.extend_from_slice(format!("\nlaser_geometry={}\n", geometry.raw_tag()).as_bytes());
            }
            payload.extend_from_slice(format!("\nhybrid_tracking={}\n", d.hybrid_tracking).as_bytes());
            payload.extend_from_slice(format!("\nblue_line_mask={}\nblue_marker_light={:?}\n", d.blue_line_mask, d.blue_marker_light).as_bytes());
        }
        if let Some(reason) = self.rgb_compatibility_warning() {
            payload.extend_from_slice(format!("\nrgb_unavailable_reason={reason}\n").as_bytes());
        }
        payload.extend_from_slice(format!("\nsettings={:?}\ncolor_mapping={}\ntuning={:?}\nbuttons={:?}\nprofile={:?}\n",self.settings_snapshot(),d.color_mapping,d.tuning,d.button_config,self.pipeline.profile).as_bytes());
        payload
    }

    /// Snapshot of all observable acquisition settings for SettingsChanged diffs.
    fn settings_snapshot(&self) -> Vec<(SettingsField, SettingsValue)> {
        let d = &self.state.device;
        let mode_id = |m: ScanMode| -> u32 {
            match m {
                ScanMode::BlueLaser7Line => 0,
                ScanMode::NirStructuredLight => 1,
                ScanMode::NirBinned => 2,
                ScanMode::BlueLaserCrossLines => 3,
            }
        };
        let tracking_id = |t: TrackingMode| -> u32 {
            match t {
                TrackingMode::Marker => 0,
                TrackingMode::Geometry => 1,
                TrackingMode::Texture => 2,
            }
        };
        vec![
            (SettingsField::ExposureUs, SettingsValue::U32(d.exposure_us)),
            (SettingsField::Gain, SettingsValue::U32(d.gain)),
            (SettingsField::AutoExposure, SettingsValue::Bool(d.auto_exposure)),
            (SettingsField::LaserEnabled, SettingsValue::Bool(d.laser_enabled)),
            (SettingsField::LaserPower, SettingsValue::U32(u32::from(d.laser_power))),
            (SettingsField::LedLevel, SettingsValue::U32(u32::from(d.led_level))),
            (SettingsField::WhiteLedLevel, SettingsValue::U32(u32::from(d.white_led_level))),
            (SettingsField::ScanMode, SettingsValue::U32(mode_id(d.scan_mode))),
            (SettingsField::TrackingMode, SettingsValue::U32(tracking_id(d.tracking_mode))),
            (SettingsField::FusionRamMb, SettingsValue::U32(d.fusion_ram_mb)),
            (SettingsField::PruneNoiseVoxels, SettingsValue::Bool(d.prune_noise_voxels)),
        ]
    }

    /// Emit `SettingsChanged` records for every field that changed while recording.
    fn emit_settings_diff(&mut self, pre: &[(SettingsField, SettingsValue)]) {
        let Some(sink) = self.raw_sink.clone() else {
            return;
        };
        let payload = self.capture_config_payload();
        if self.last_capture_config.as_ref() != Some(&payload) {
            if let Err(e) = sink.submit(RawRecord { kind:StreamKind::CaptureConfig,width:0,height:0,fourcc:0,sequence:0,timestamp_us:monotonic_us(),payload:payload.clone() }) {
                self.capture_failure = Some(format!("capture config write failed: {e}"));
            }
            self.last_capture_config=Some(payload);
        }
        let now = self.settings_snapshot();
        for (field, value) in now {
            if let Some((_, old)) = pre.iter().find(|(f, _)| *f == field)
                && *old != value
            {
                let event = SettingsEvent { field, value };
                if let Err(e) = sink.submit(event.to_record(monotonic_us())) {
                    self.capture_failure = Some(format!("settings write failed: {e}"));
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Warn,
                        format!("Failed to persist SettingsChanged record: {e}"),
                    );
                }
            }
        }
    }

    // Manual RAW can begin mid-scan; stream resync can also happen in standby.
    fn record_current_phase(&mut self, reason: SessionReason) {
        let phase = if self.state.device.session_state == ScanSessionState::Scanning {
            SessionPhase::Resume
        } else {
            SessionPhase::Pause
        };
        self.record_session_event(phase, reason, monotonic_us());
    }

    fn record_session_event(&mut self, phase: SessionPhase, reason: SessionReason, timestamp_us: i64) {
        let Some(sink) = self.raw_sink.clone() else {
            return;
        };
        let event = SessionEventRecord { phase, reason };
        if let Err(e) = sink.submit(event.to_record(timestamp_us)) {
            push_log(
                &mut self.state,
                &mut self.events,
                LogLevel::Warn,
                format!("Failed to persist SessionEvent record: {e}"),
            );
        }
    }

    fn send_inner(&mut self, cmd: UiCommand) -> Result<(), String> {
        scan_markers::guard_marker_command(
            &self.state, &cmd,
            self.session.is_some() || self.recorder.is_some() || self.resuming
                || self.pending_resume.is_some() || self.final_surface.is_some()
                || self.capture_finish.is_some() || self.emitter_shutdown_unconfirmed,
        )?;
        if matches!(cmd, UiCommand::Mesh(MeshCmd::CancelJob)) {
            return self.mesh_jobs.cancel().then_some(()).ok_or_else(|| "No mesh job running".into());
        }
        // A job owns the source revision until its result is published or discarded.
        if self.mesh_jobs.busy() && !matches!(&cmd,
            UiCommand::Capture(CaptureCmd::StopScan | CaptureCmd::CancelStartListener | CaptureCmd::SetIdleButtonsSuspended(_))
            | UiCommand::Scene(SceneCmd::SelectNode(_) | SceneCmd::SetNodeVisible(_, _)
                | SceneCmd::SetSelectionTool(_) | SceneCmd::SetShadingMode(_))) {
            return Err("A mesh job is already running".into());
        }
        if self.resuming && matches!(cmd, UiCommand::Capture(CaptureCmd::SetTrackingMode(_))) {
            return Err("Markerbezug beim Fortsetzen gesperrt".into());
        }
        if (self.resuming || self.final_surface.is_some() || self.stopped_scan.is_some()) && matches!(cmd,UiCommand::Edit(_) | UiCommand::Scene(SceneCmd::Undo | SceneCmd::Redo | SceneCmd::DeleteNode(_))) {
            return Err("Abschluss der Fusion abwarten".into());
        }
        match cmd {
            UiCommand::Capture(c) => match c {
                CaptureCmd::SetRecording(options) => {
                    options.validate()?;
                    if self.session.is_some() || self.recorder.is_some() || self.resuming
                        || self.pending_resume.is_some() || self.final_surface.is_some()
                        || self.capture_finish.is_some() || self.emitter_shutdown_unconfirmed
                    {
                        return Err("Stop capture before changing recording settings".into());
                    }
                    self.state.recording = options;
                }
                CaptureCmd::RefreshPresence => self.refresh_presence()?,
                CaptureCmd::RefreshDevice => self.refresh_device()?,
                CaptureCmd::SelectScanner(id) => self.select_scanner(&id)?,
                CaptureCmd::ReloadScannerProfile(id) => {
                    if self.session.is_some() || self.emitter_shutdown_unconfirmed {
                        return Err("Disarm the scanner before loading its profile".into());
                    }
                    let dev = self.device.as_ref().ok_or("No active scanner")?;
                    reload_scanner_profile(&mut self.state.device, &dev.info, &id)?;
                }
                CaptureCmd::SetScanMode(mode) => {
                    if self.session.is_some() {
                        return Err("Stop scanning before changing mode".into());
                    }
                    if !self
                        .state
                        .device
                        .capabilities
                        .supported_modes
                        .contains(&mode)
                    {
                        return Err(format!(
                            "Scan mode {mode:?} is not supported by {}",
                            self.state.device.product_name
                        ));
                    }
                    if self.state.device.scan_mode != mode {
                        self.state.device.factory_calibration_text.clear();
                    }
                    self.state.device.scan_mode = mode;
                    if mode != ScanMode::BlueLaser7Line { self.state.device.hybrid_tracking = false; }
                    self.state
                        .device
                        .capabilities
                        .apply_mode_distance_bounds(mode);
                    if matches!(
                        mode,
                        ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines
                    ) {
                        self.state.device.color_mapping = false;
                        self.state.device.white_led_level = 0;
                    }
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Info,
                        format!("Selected scan mode {mode:?}"),
                    );
                }
                CaptureCmd::SetTrackingMode(mode) => {
                    if self.session.is_some() {
                        return Err("Stop scanning before changing tracking".into());
                    }
                    self.state.device.tracking_mode = mode;
                    if mode != TrackingMode::Marker { self.state.device.hybrid_tracking = false; }
                }
                CaptureCmd::SetHybridTracking(on) => {
                    if self.session.is_some() || self.emitter_shutdown_unconfirmed || self.resuming {
                        return Err("Disarm before changing hybrid tracking".into());
                    }
                    set_hybrid(&mut self.state.device, on)?;
                    self.clear_tracking_aids();
                }
                CaptureCmd::SetColorMapping(en) => {
                    if self.session.is_some() {
                        return Err("Stop scanning before changing color mapping".into());
                    }
                    let is_blue_laser = matches!(
                        self.state.device.scan_mode,
                        ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines
                    );
                    self.state.device.color_mapping = en && !is_blue_laser;
                }
                CaptureCmd::SetLaserEnabled(en) => {
                    if let Some(sess) = &self.session {
                        sess.set_laser_enabled(en).map_err(|e| e.to_string())?;
                    }
                    self.state.device.laser_enabled = en;
                }
                CaptureCmd::SetBlueOptions { mask, marker_light } => {
                    if self.session.is_some() || self.state.device.scan_mode != ScanMode::BlueLaser7Line
                        || self.state.device.driver_id != "creality-raptor" || !(1..=0x7f).contains(&mask)
                    {
                        return Err("Select at least one Raptor line while disarmed in 7-line mode".into());
                    }
                    self.state.device.blue_line_mask = mask;
                    self.state.device.blue_marker_light = marker_light;
                }
                CaptureCmd::SetLaserPower(_) => {
                    if !self.state.device.capabilities.laser_power_supported {
                        return Err(
                            "Laser power control is not supported/verified for this scanner".into(),
                        );
                    }
                }
                CaptureCmd::SetLedLevel(l) => {
                    let clamped = l.min(6);
                    if let Some(sess) = &self.session {
                        sess.set_led_level(clamped).map_err(|e| e.to_string())?;
                    }
                    self.state.device.led_level = clamped;
                }
                CaptureCmd::SetWhiteLedLevel(l) => {
                    if l > 0 && matches!(self.state.device.scan_mode,
                        ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines) {
                        return Err("White/IR flood illumination is disabled in blue laser modes; RGB capture remains available".into());
                    }
                    let clamped = l.min(4);
                    if let Some(sess) = &self.session {
                        sess.set_white_led_level(clamped)
                            .map_err(|e| e.to_string())?;
                    }
                    self.state.device.white_led_level = clamped;
                }
                CaptureCmd::SetAutoExposure(en) => {
                    self.state.device.auto_exposure = en;
                    if en {
                        self.auto_exposure.reset();
                    }
                }
                CaptureCmd::AutoExposeOnce => {
                    self.state.device.auto_exposure = false;
                    self.auto_exposure.reset();
                    if self.session.is_some() {
                        self.pending_auto_expose_once = true;
                    } else {
                        push_log(
                            &mut self.state,
                            &mut self.events,
                            LogLevel::Info,
                            "Arm scanner first to run one-shot auto-exposure",
                        );
                    }
                }
                CaptureCmd::SetExposureUs(us) => {
                    let (lo, hi) = self.state.device.capabilities.exposure_range_us;
                    let clamped = us.clamp(lo, hi);
                    self.state.device.auto_exposure = false;
                    let settle_dur = self.ae_settle_duration_us();
                    if let Some(sess) = &self.session {
                        sess.set_exposure_us(clamped).map_err(|e| e.to_string())?;
                        self.ae_settle_until_us =
                            self.ae_settle_until_us.max(monotonic_us() + settle_dur);
                    }
                    self.state.device.exposure_us = clamped;
                }
                CaptureCmd::SetGain(g) => {
                    let (lo, hi) = self.state.device.capabilities.gain_range;
                    let clamped = g.clamp(lo, hi);
                    self.state.device.auto_exposure = false;
                    let settle_dur = self.ae_settle_duration_us();
                    if let Some(sess) = &self.session {
                        sess.set_gain(clamped).map_err(|e| e.to_string())?;
                        self.ae_settle_until_us =
                            self.ae_settle_until_us.max(monotonic_us() + settle_dur);
                    }
                    self.state.device.gain = clamped;
                }
                CaptureCmd::SetFusionRamMb(manual_mb) => {
                    return self.send_inner(UiCommand::Capture(CaptureCmd::SetMemoryPolicy {
                        automatic:false,manual_mb,reserve_pct:self.state.device.reserve_pct,
                    }));
                }
                CaptureCmd::SetMemoryPolicy {automatic,manual_mb,reserve_pct} => {
                    if self.session.is_some() || matches!(self.state.device.session_state,ScanSessionState::Scanning|ScanSessionState::Paused) {
                        return Err("Disarm before changing the volume budget".into());
                    }
                    self.state.device.set_memory_policy(automatic,manual_mb,reserve_pct);
                    self.refresh_memory();
                }
                CaptureCmd::SetPruneNoiseVoxels(en) => {
                    return self.send_inner(UiCommand::Capture(CaptureCmd::SetNoiseFilter(if en {scan_api::NoiseFilter::Classic} else {scan_api::NoiseFilter::Off})));
                }
                CaptureCmd::SetNoiseFilter(filter) => {
                    if self.session.is_some() || matches!(self.state.device.session_state,ScanSessionState::Scanning|ScanSessionState::Paused) {
                        return Err("Disarm before changing the noise filter".into());
                    }
                    self.state.device.noise_filter=filter;
                    self.state.device.prune_noise_voxels=filter!=scan_api::NoiseFilter::Off;
                }
                CaptureCmd::SetManualResolution(max_mm) => {
                    let mode = scan_api::ResolutionMode::Adaptive { min_mm: max_mm * 0.5, max_mm };
                    self.send_inner(UiCommand::Capture(CaptureCmd::SetLiveResolution(mode)))?;
                    self.state.device.manual_mode = true;
                }
                CaptureCmd::SetLiveResolution(mode) => {
                    if self.session.is_some() || matches!(self.state.device.session_state, ScanSessionState::Scanning | ScanSessionState::Paused) {
                        return Err("Disarm scanner before changing live resolution".into());
                    }
                    match mode {
                        ResolutionMode::Fixed { voxel_mm } => {
                            let voxel_mm = scan_api::normalize_voxel_mm(voxel_mm).effective_mm;
                            self.state.device.tuning.live_voxel_mm = voxel_mm;
                            self.state.device.live_resolution = ResolutionMode::Fixed { voxel_mm };
                        }
                        ResolutionMode::Adaptive { min_mm, max_mm } => {
                            scan_api::AdaptiveRange { min_mm, max_mm }.two_level_mm()?;
                            self.state.device.live_resolution = mode;
                        }
                    }
                    self.state.device.manual_mode = false;
                    self.state.device.detail_active = false;
                    self.state.device.live_adaptive_stats = None;
                    self.state.device.live_voxels = None;
                }
                CaptureCmd::SetDetectionTuning(mut tuning) => {
                    tuning.marker_threshold_min = tuning.marker_threshold_min.clamp(16, 220);
                    tuning.marker_threshold_offset = tuning.marker_threshold_offset.clamp(4, 80);
                    tuning.laser_threshold_min = tuning.laser_threshold_min.clamp(8, 120);
                    tuning.laser_threshold_offset = tuning.laser_threshold_offset.clamp(4, 40);
                    tuning.live_voxel_mm =
                        scan_api::resolution::normalize_voxel_mm(tuning.live_voxel_mm).effective_mm;
                    if self.session.is_some() {
                        tuning.live_voxel_mm = self.state.device.tuning.live_voxel_mm;
                    } else if matches!(self.state.device.live_resolution, ResolutionMode::Fixed { .. }) {
                        self.state.device.live_resolution = ResolutionMode::Fixed { voxel_mm: tuning.live_voxel_mm };
                    }
                    self.state.device.tuning = tuning;
                    self.apply_detection_tuning(tuning);
                }
                CaptureCmd::SetButtonConfig(mut cfg) => {
                    cfg.exposure_step_us = cfg.exposure_step_us.clamp(50, 1000);
                    cfg.double_press_ms = cfg.double_press_ms.clamp(250, 1000);
                    self.state.device.button_config = cfg;
                }
                CaptureCmd::DeleteScanMarkers { node, epoch, expected, indices } => {
                    self.delete_references(epoch, node, expected, indices)?;
                }
                CaptureCmd::ContinueScan{node,epoch} => {
                    let pending = self.prepare_resume(node,epoch)?;
                    self.arm_target(Some(pending))?;
                }
                CaptureCmd::SeekScan{node,epoch,frame} => self.seek_scan(node,epoch,frame)?,
                CaptureCmd::BalanceScan { node, epoch, cursor, cap } => self.balance_scan(node, epoch, cursor, cap)?,
                CaptureCmd::ListenForStart(id) => self.listen_for_start(&id)?,
                CaptureCmd::SetQuietFan { scanner, quiet } => self.set_quiet_fan(&scanner, quiet)?,
                CaptureCmd::CancelStartListener => self.idle_hid = None,
                CaptureCmd::StartScan => self.arm_scanner()?,
                CaptureCmd::PauseScan => self.pause_to_armed()?,
                CaptureCmd::ToggleScan => self.toggle_physical_start_pause(),
                CaptureCmd::StopScan => {
                    self.idle_hid = None;
                    let finishing_scan = self.session.is_some() || self.resuming
                        || matches!(self.state.device.session_state, ScanSessionState::Scanning | ScanSessionState::Paused);
                    if !finishing_scan {
                        // Fatal fixed-grid capture already sealed its markers. Only
                        // drain its outstanding extraction once, never reseal on idle Stop.
                        if let Some((epoch, id)) = self.deferred_fatal_surface.take()
                            && epoch == self.state.project_epoch && self.active_scan_node == Some(id)
                            && self.store.clouds.contains_key(&id)
                        {
                            self.publish_surface();
                        }
                        if self.recorder.is_none() && !self.emitter_shutdown_unconfirmed {
                            return Ok(());
                        }
                    }
                    if self.session.is_some() || self.recorder.is_some() {
                        self.recovery.mark_dirty();
                    }
                    let mut result = Ok(());
                    let mut shutdown_unconfirmed = self.emitter_shutdown_unconfirmed;
                    if let Some(mut sess) = self.session.take() {
                        sess.stop();
                        let health = sess.health();
                        self.update_capture_totals(&health, true, true);
                        if let Some(error) = health.fatal_error.or(health.recording_error) {
                            shutdown_unconfirmed |= error.contains("Emitter shutdown not confirmed");
                            self.capture_failure = Some(error.clone());
                            result = Err(error);
                        }
                        sess.set_record_sink(None);
                    }
                    if let Err(e) = self.finish_recording(self.async_capture_finish) { result = Err(e); }
                    if finishing_scan {
                        self.finish_resume();
                        self.publish_surface();
                        if let Err(e) = self.clear_stream_preview_state() {
                            self.report_error(e.clone());
                            result = result.and(Err(e));
                        }
                    }
                    self.state.device.detail_active = false;
                    self.state.device.session_state = if self.device.is_some() {
                        ScanSessionState::Ready
                    } else {
                        ScanSessionState::Disconnected
                    };
                    self.emitter_shutdown_unconfirmed = shutdown_unconfirmed;
                    if !shutdown_unconfirmed { self.state.device.laser_enabled = false; }
                    self.state.device.tracking_health = TrackingHealth::Idle;
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        if shutdown_unconfirmed { LogLevel::Error } else { LogLevel::Info },
                        if shutdown_unconfirmed { "Laserabschaltung unbestätigt! Scanner sofort von der Stromversorgung trennen!" } else { "Stopped live scan session" },
                    );
                    if shutdown_unconfirmed {
                        let reason = result.err().unwrap_or_default();
                        return Err(format!("Laserabschaltung unbestätigt! Scanner sofort von der Stromversorgung trennen! {reason}"));
                    }
                    result?;
                    if finishing_scan && let Some((id, _)) = &self.final_surface {
                        self.stopped_scan = Some((self.state.project_epoch, *id));
                    }
                }
                CaptureCmd::ToggleRawRecording(path) => {
                    if self.capture_finish.is_some() { return Err("Previous capture finalization still running".into()); }
                    self.stop_recording()?;
                    if let Some(path) = path { self.start_recording(path)?; }
                }
                CaptureCmd::StartBoardCalibration { .. } => {
                    // The CBR1 verifier was validated on FW 1.4.8 stereo dots only
                    // (commit 5c56ad5). Newer firmware may change dot rendering/size —
                    // warn so a failed/misleading calibration is attributable to FW.
                    let fw_version = self.state.device.firmware_version.clone();
                    let (fw_major, fw_minor, _) =
                        scan_driver::transport::orbbec_xu::OrbbecXuClient::parse_fw_version(
                            &fw_version,
                        );
                    if (fw_major, fw_minor) != (1, 4) {
                        push_log(
                            &mut self.state,
                            &mut self.events,
                            LogLevel::Warn,
                            format!(
                                "CBR1 calibrate verifier was validated on FW 1.4.8 only — this device runs FW {fw_major}.{fw_minor}.{}; treat verifier results with care",
                                fw_version.split('.').nth(2).unwrap_or("?")
                            ),
                        );
                    }
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Info,
                        "Board calibration ready",
                    );
                }
                CaptureCmd::SetMarkerMode(mode) => self.marker_setup.set_mode(&mut self.state, mode)?,
                CaptureCmd::SetMarkerRole { epoch, node, expected, indices, role } => {
                    self.store.set_marker_role(&mut self.state, &mut self.events,
                        epoch, node, &expected, indices, role)?;
                }
                CaptureCmd::SaveGlobalMarkers(path) => {
                    self.store.save_marker_setup(&self.state, &path)?;
                    push_log(&mut self.state, &mut self.events, LogLevel::Info,
                        format!("Saved global markers -> {}", path.display()));
                }
                CaptureCmd::LoadGlobalMarkers(path) => {
                    self.marker_setup.load(&mut self.state, &path)?;
                    push_log(&mut self.state, &mut self.events, LogLevel::Info,
                        format!("Loaded global markers <- {}", path.display()));
                }
                CaptureCmd::SetTurntablePlane(enabled) => {
                    self.marker_setup.set_turntable_plane(&mut self.state, enabled)?;
                }
                CaptureCmd::ClearGlobalMarkers => {
                    self.marker_setup.clear(&mut self.state);
                    push_log(&mut self.state, &mut self.events, LogLevel::Info, "Cleared marker setup");
                }
                CaptureCmd::SetIdleButtonsSuspended(suspended) => {
                    self.idle_buttons_suspended = suspended;
                    if suspended {
                        self.idle_hid = None;
                    }
                }
            },
            UiCommand::Scene(s) => match s {
                SceneCmd::SelectNode(id) => {
                    self.state.active_node = id;
                    if self.session.is_none() && self.final_surface.is_none() {
                        self.store.select_scan_markers(&mut self.state);
                    }
                }
                SceneCmd::SelectArchivedVariant(selection) => {
                    self.store.select_archived_variant(&mut self.state, selection)?;
                }
                SceneCmd::ShowArchivedVariant(request) => {
                    self.store.show_archived_variant(&mut self.state, request)?;
                }
                SceneCmd::SetNodeVisible(id, vis) => {
                    if let Some(n) = self.state.scene.iter_mut().find(|n| n.id == id) {
                        n.visible = vis;
                    }
                }
                SceneCmd::DeleteNode(id) => {
                    if self.session.is_some() && self.active_scan_node == Some(id) {
                        return Err("Stop scanning before deleting the active scan".into());
                    }
                    self.store
                        .delete_node(id, &mut self.state, &mut self.events);
                    self.store.forget_deleted_scan(id);
                }
                SceneCmd::RenameNode(id, name) => {
                    if let Some(n) = self.state.scene.iter_mut().find(|n| n.id == id) {
                        n.name = name;
                    }
                }
                SceneCmd::SetSelectionTool(tool) => self.state.selection_tool = tool,
                SceneCmd::SetShadingMode(mode) => self.state.shading_mode = mode,
                SceneCmd::Undo => {
                    if self.session.is_some() {
                        return Err("Stop scanning before undoing edits".into());
                    }
                    self.store.undo(&mut self.state, &mut self.events);
                    self.restore_marker_indices();
                }
                SceneCmd::Redo => {
                    if self.session.is_some() {
                        return Err("Stop scanning before redoing edits".into());
                    }
                    self.store.redo(&mut self.state, &mut self.events);
                    self.restore_marker_indices();
                }
            },
            UiCommand::Edit(cmd) => {
                handle_edit_cmd(&mut self.store, &mut self.state, &mut self.events, cmd)?;
            }
            bound @ UiCommand::WithCloudSource { .. } => {
                if self.session.is_some() || self.resuming || self.final_surface.is_some() || self.capture_finish.is_some() {
                    return Err("Finish capture before offline processing".into());
                }
                self.store.run_cloud_input(&mut self.state, &mut self.events, bound)?;
            }
            UiCommand::Mesh(cmd) => {
                if matches!(cmd, MeshCmd::FusionPreview(..) | MeshCmd::FusionApply(..) | MeshCmd::FusionModel(..)
                    | MeshCmd::SmoothFusion { .. } | MeshCmd::SolidCopy { .. })
                    && (self.session.is_some() || self.final_surface.is_some() || self.capture_finish.is_some()) {
                    return Err("Finish capture before offline fusion".into());
                }
                if self.session.is_some() && matches!(cmd, scan_api::MeshCmd::ReconstructMeasured { .. }) {
                    return Err("Stop scanning before measured offline reconstruction".into());
                }
                if matches!(cmd, MeshCmd::FuseAndMesh { .. } | MeshCmd::SmoothMesh { .. } | MeshCmd::DecimateMesh { .. }) {
                    if self.session.is_some() || self.final_surface.is_some() || self.capture_finish.is_some() {
                        return Err("Finish capture before processing a mesh".into());
                    }
                    super::ops::mesh::dispatch_mesh_job(&mut self.store, &mut self.state, &mut self.events, cmd, Some(&mut self.mesh_jobs))?;
                } else {
                    handle_mesh_cmd(&mut self.store, &mut self.state, &mut self.events, cmd)?;
                }
            }
            UiCommand::Metrology(cmd) => {
                handle_metrology_cmd(&mut self.store, &mut self.state, &mut self.events, cmd)?;
            }
            UiCommand::Project(cmd) => {
                if self.session.is_some() {
                    return Err("Stop scanning before project operations".into());
                }
                // Even scans without a timeline acquire their immutable source
                // only when the final surface replaces the live preview.
                if self.final_surface.is_some() && self.capture_finish.is_none()
                    && !self.scan_used_adaptive
                    && self.active_scan_node.is_some_and(|id| !self.store.timelines.contains_key(&id))
                    && matches!(cmd, scan_api::ProjectCmd::SaveProject(_))
                {
                    // Preserve immediate Save after Stop for fixed-grid RAW
                    // captures. Queue a barrier behind the final extraction.
                    self.fusion.flush_final();
                    let _ = self.fusion.share_volume();
                    self.poll_fusion_updates();
                    self.poll_final_surface();
                }
                if self.capture_finish.is_some() || self.final_surface.is_some() {
                    return Err("Aufnahme oder Oberfläche wird noch abgeschlossen".into());
                }
                let epoch=self.state.project_epoch;
                self.project_command(cmd)?;
                if self.state.project_epoch!=epoch {
                    self.active_scan_node=None;
                    self.clear_tracking_aids();
                    self.marker_map.reset();
                    self.marker_map_preloaded=false;
                }
            }
        }
        Ok(())
    }
}

impl LiveScannerBackend {
    pub(super) fn point_cloud_arc(&self, id: SceneNodeId) -> Option<Arc<PointCloudBuffer>> {
        self.store.clouds.get(&id).cloned()
    }

    pub(super) fn mesh_arc(&self, id: SceneNodeId) -> Option<Arc<MeshBuffer>> {
        self.store.meshes.get(&id).cloned()
    }

    fn current_marker_holes(&self) -> Vec<MarkerHole> {
        let mut holes = Vec::new();
        if !self.marker_map.is_empty() {
            let origin = self.world_origin_mm.unwrap_or([0.0; 3]);
            let world_rot = self.world_rot();
            holes.extend(
                self.marker_map
                    .markers_world
                    .iter()
                    .enumerate()
                    .map(|(i, m)| {
                        let local = [m[0] - origin[0], -(m[1] - origin[1]), -(m[2] - origin[2])];
                        let center_mm = mat3_mul_vec(&world_rot, local);
                        let n_opt = self
                            .marker_map
                            .normals_world
                            .get(i)
                            .copied()
                            .unwrap_or([0.0, 0.0, -1.0]);
                        let normal = mat3_mul_vec(&world_rot, [n_opt[0], -n_opt[1], -n_opt[2]]);
                        let inner_diameter_mm = self
                            .marker_map
                            .diameters_world
                            .get(i)
                            .copied()
                            .unwrap_or(6.0);
                        MarkerHole {
                            center_mm,
                            normal,
                            inner_diameter_mm,
                        }
                    }),
            );
        }
        // Include stereo-observed markers that were not yet admitted to `marker_map`
        // (e.g. small or briefly visible markers) so their masked footprints are still bridged.
        for obs in &self.observed_marker_holes {
            let dup = holes.iter().any(|h| {
                let dx = h.center_mm[0] - obs.center_mm[0];
                let dy = h.center_mm[1] - obs.center_mm[1];
                let dz = h.center_mm[2] - obs.center_mm[2];
                dx * dx + dy * dy + dz * dz < 5.0 * 5.0
            });
            if !dup {
                holes.push(*obs);
            }
        }
        holes
    }

    fn warn_volume_gap(&mut self) {
        if !self.volume_limited {
            self.volume_limited = true;
            push_log(&mut self.state,&mut self.events,LogLevel::Error,
                "Speicherlimit: Live-Fusion unvollständig; Raw-Aufnahme bleibt unabhängig");
        }
    }

    fn poll_fusion_updates(&mut self) {
        self.fusion.flush_final();
        let inbox = self.fusion.poll_inbox();
        for &(frame, before, after) in &inbox.pose_corrections {
            push_log(&mut self.state, &mut self.events, LogLevel::Warn,
                format!("Markerpose bei Bild {frame} interpoliert, lokale Überdeckung {before}% → {after}%"));
        }
        if matches!(self.state.device.live_resolution, ResolutionMode::Adaptive { .. })
            && let Some(counts) = inbox.adaptive_counts
        {
            let frame = inbox.adaptive_frame.unwrap_or_default();
            let coarse_mm = self.fusion.voxel_size_mm();
            if frame.capacity_limited
                && self
                    .last_capacity_warn
                    .is_none_or(|t| t.elapsed() >= std::time::Duration::from_secs(10))
            {
                self.last_capacity_warn = Some(std::time::Instant::now());
                push_log(&mut self.state, &mut self.events, LogLevel::Warn,
                    "Adaptives Volumen-Budget erschöpft — Eviction kann nicht mehr freigeben (alle Zellen gepinnt oder Sample-Limit). Volumenlimit manuell erhöhen");
            }
            self.state.device.live_adaptive_stats = Some(LiveAdaptiveStats {
                shift_rejections: inbox.shift_rejections,
                coarse_mm, fine_mm: coarse_mm * 0.5,
                coarse_cells: counts.coarse_leaves, fine_cells: counts.fine_leaves,
                cached_points: counts.cached_points, retained_points: frame.retained_points,
                reduced_points: frame.redundant_points, capacity_limited: frame.capacity_limited,
            });
        }
        for dur in inbox.fusion_elapsed {
            self.performance.record(Stage::Fusion, dur);
        }
        if let Some(err) = inbox.tsdf_error {
            self.state.device.tracking_health = TrackingHealth::Lost;
            self.state.device.tracking_issue = None;
            push_log(&mut self.state, &mut self.events, LogLevel::Error, err);
        }
        if let Some(required) = inbox.volume_full {
            // Queued jobs can finish after Stop or after a budget increase.
            if matches!(self.state.device.session_state, ScanSessionState::Scanning | ScanSessionState::Paused)
                && required > u64::from(self.state.device.volume_budget_mb)
            {
                self.fixed_required_mib = self.fixed_required_mib.max(required);
                self.state.device.memory_blocked = true;
            }
            self.warn_volume_gap();
        }
        if let Some(update) = inbox.latest_surface {
            if !self.publish_resume() {return;}
            self.performance
                .record(Stage::SurfaceMesh, update.mesh_elapsed);
            let pub_start = Instant::now();
            let mut old_buf: Option<PointCloudBuffer> = None;
            if let Some(scan_id) = self.active_scan_node
                && let Some(slot) = self.store.clouds.get_mut(&scan_id)
            {
                self.state.device.live_voxels = update.live_cells
                    .filter(|_| matches!(self.state.device.live_resolution, ResolutionMode::Adaptive { .. }))
                    .map(|cells| scan_api::LiveVoxelPreview {
                        project_epoch: self.state.project_epoch,
                        node: scan_id,
                        cells,
                    });
                let next_revision = slot.revision + 1;
                let new_arc = Arc::new(PointCloudBuffer {
                    positions: update.positions,
                    normals: update.normals,
                    colors_rgba: update.colors_rgba,
                    deviation_mm: None,
                    quality: (!update.quality.is_empty()).then_some(update.quality),
                    selected: Vec::new(),
                    markers: if self.session.is_none() { slot.markers.clone() } else { self.state.markers.clone() },
                    point_spacing_mm: update.point_spacing_mm,
                    unchanged_prefix_len: update.unchanged_prefix_len,
                    revision: next_revision,
                });
                let prev_arc = std::mem::replace(slot, new_arc);
                // Reuse the old heap buffers off-thread when no UI snapshot still holds them.
                old_buf = Arc::try_unwrap(prev_arc).ok();
                if let Some(n) = self.state.scene.iter_mut().find(|n| n.id == scan_id) {
                    n.vertex_count = update.vertex_count;
                    n.bounds_mm = update.bounds_mm;
                }
                self.state.device.total_points = update.vertex_count;
                self.events.push(BackendEvent::NodeUpdated(scan_id));
            }
            if let Some(recycled) = old_buf {
                self.fusion.recycle_surface(recycled);
            }
            self.performance
                .record(Stage::SurfacePublish, pub_start.elapsed());
        }
    }

    fn poll_final_surface(&mut self) {
        let Some((id, reply)) = self.final_surface.as_ref() else { return; };
        let id = *id;
        match reply.try_recv() {
            Ok(FinalSurface { mesh, elapsed, live_cells }) => {
                self.final_surface = None;
                self.performance.record(Stage::SurfaceMesh, elapsed);
                if self.active_scan_node == Some(id)
                    && self.state.device.session_state != ScanSessionState::Scanning
                    && self.store.clouds.contains_key(&id)
                {
                    self.state.device.live_voxels = live_cells
                        .filter(|_| matches!(self.state.device.live_resolution, ResolutionMode::Adaptive { .. }))
                        .map(|cells| scan_api::LiveVoxelPreview {
                            project_epoch: self.state.project_epoch,
                            node: id,
                            cells,
                        });
                    if self.session.is_none() {
                        // Selection can change between Stop and the worker reply.
                        self.state.markers = self.store.clouds[&id].markers.clone();
                    }
                    self.apply_surface(mesh);
                    if self.session.is_none() {
                        self.recovery.mark_dirty();
                        self.sync_scan_journal(id);
                        if self.state.active_node != Some(id) {
                            self.store.select_scan_markers(&mut self.state);
                        }
                    }
                }
            }
            Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                self.final_surface = None;
                self.stopped_scan = None;
                self.report_error("Final surface was not produced".into());
            }
            Err(std::sync::mpsc::TryRecvError::Empty) => {},
        }
    }

    fn notify_scan_finished(&mut self) {
        if self.final_surface.is_some() || self.capture_finish.is_some() { return; }
        let Some((epoch, node)) = self.stopped_scan.take() else { return; };
        if self.session.is_some() || self.active_scan_node != Some(node) || epoch != self.state.project_epoch { return; }
        let Some(cloud) = self.store.clouds.get(&node) else { return; };
        let cursor = self.store.timelines.get(&node)
            .and_then(|log| log.lock().ok().map(|t| t.cursor)).unwrap_or_default();
        self.events.push(BackendEvent::ScanFinalized { epoch, node, revision: cloud.revision, cursor });
    }

    #[cfg(test)]
    fn save_live_adaptive_mesh(&mut self, mesh: &scan_slam::tsdf::TsdfMesh) -> SceneNodeId {
        let id = self.store.alloc_id();
        let bounds_mm = compute_bounds(&mesh.vertices);
        self.store.meshes.insert(id, Arc::new(scan_api::MeshBuffer {
            positions: mesh.vertices.clone(), normals: mesh.normals.clone(),
            colors_rgba: vec![[204, 218, 234, 255]; mesh.vertices.len()],
            uvs: super::ops::compute_planar_uvs(&mesh.vertices), indices: mesh.indices.clone(),
            quad_indices: None, deviation_mm: None, revision: 1,
        }));
        self.state.scene.push(SceneNode {
            id, name: format!("Live TSDF adaptiv {}", id.0), kind: SceneNodeKind::Mesh,
            visible: true, locked: false, vertex_count: mesh.vertices.len(), triangle_count: mesh.indices.len(),
            bounds_mm, transform: identity_mat4(),
        });
        if let Some(source) = self.active_scan_node
            && let Some(n) = self.state.scene.iter_mut().find(|n| n.id == source)
        { n.visible = false; }
        self.state.active_node = Some(id);
        self.events.push(BackendEvent::NodeCreated(id));
        id
    }

    fn finalize_failed_capture(&mut self) {
        // A pending pause snapshot may predate frames accepted after resume.
        self.finish_resume();
        if self.scan_used_adaptive || self.active_scan_node.is_some_and(|id|self.store.timelines.contains_key(&id)) {
            self.publish_surface();
        } else if let Some(id) = self.active_scan_node {
            self.deferred_fatal_surface = Some((self.state.project_epoch, id));
        }
        if let Err(e) = self.clear_stream_preview_state() {
            self.report_error(e);
        }
        self.state.device.detail_active = false;
        self.state.device.session_state = ScanSessionState::Ready;
    }

    fn surface_thresholds(&self) -> (f32, u16, usize) {
        self.state.device.noise_filter.thresholds()
    }

    fn publish_surface(&mut self) {
        if !self.publish_resume() {return;}
        let Some(node) = self.active_scan_node else { return; };
        let (min_weight, min_obs_frames, min_component_tris) = self.surface_thresholds();
        let marker_holes = self.current_marker_holes();
        let reply = self.fusion.request_final(marker_holes, min_weight, min_obs_frames, min_component_tris);
        self.final_surface = Some((node, reply));
    }

    fn apply_surface(&mut self, mesh: scan_slam::tsdf::TsdfMesh) {
        let start = Instant::now();
        if let Some(scan_id) = self.active_scan_node
            && let Some(slot) = self.store.clouds.get_mut(&scan_id)
        {
            let next_revision = slot.revision + 1;
            let colors_rgba = mesh
                .colors
                .iter()
                .map(|c| [c[0], c[1], c[2], 255])
                .collect();
            let bounds = compute_bounds(&mesh.vertices);
            let vcount = mesh.vertices.len();
            push_log(&mut self.state, &mut self.events, LogLevel::Info,
                format!("Fusion result: {vcount} points, {} triangles", mesh.indices.len()));
            let prev_arc = std::mem::replace(
                slot,
                Arc::new(PointCloudBuffer {
                    positions: mesh.vertices,
                    normals: mesh.normals,
                    colors_rgba,
                    deviation_mm: None,
                    quality: (!mesh.quality.is_empty()).then_some(mesh.quality),
                    selected: Vec::new(),
                    markers: self.state.markers.clone(),
                    point_spacing_mm: self.fusion.voxel_size_mm(),
                    unchanged_prefix_len: 0,
                    revision: next_revision,
                }),
            );
            if let Ok(recycled) = Arc::try_unwrap(prev_arc) {
                self.fusion.recycle_surface(recycled);
            }
            if let Some(n) = self.state.scene.iter_mut().find(|n| n.id == scan_id) {
                n.vertex_count = vcount;
                n.bounds_mm = bounds;
            }
            self.state.device.total_points = vcount;
            self.events.push(BackendEvent::NodeUpdated(scan_id));
        }
        self.fit_marker_normals();
        if self.session.is_none() && let Some(id) = self.active_scan_node {
            // Fitting can update normals and curvature after the buffer was built.
            self.sync_markers_to_active_cloud();
            self.seal_history(id);
        }
        self.performance
            .record(Stage::SurfacePublish, start.elapsed());
    }

    /// Fit each persistent marker's surface normal and local quadratic curvature to the
    /// scanned surface around the marker, orienting outward against the immutable camera
    /// viewing direction (`view_dirs_world`). Works on flat, curved/bent, and partial patches.
    fn fit_marker_normals(&mut self) {
        if self.marker_map.is_empty() {
            return;
        }
        let Some(scan_id) = self.active_scan_node else {
            return;
        };
        let Some(buf) = self.store.clouds.get(&scan_id) else {
            return;
        };
        if buf.positions.is_empty() {
            return;
        }
        let origin = self.world_origin_mm.unwrap_or([66.8, 0.0, 275.0]);
        let world_rot = self.world_rot();
        let m_count = self.marker_map.len();
        if self.marker_curvatures_cad.len() < m_count {
            self.marker_curvatures_cad.resize(m_count, [0.0; 3]);
        }

        // Precompute CAD-space marker metadata and a single-lookup 16 mm spatial hash
        // so fitting all markers against 200k+ live surface vertices runs in O(V + M).
        const CELL_MM: f64 = 16.0;
        let mut marker_gw = Vec::with_capacity(m_count);
        let mut marker_view_cad = Vec::with_capacity(m_count);
        let mut marker_outer_r = Vec::with_capacity(m_count);
        let mut marker_max_sq = Vec::with_capacity(m_count);
        let mut aabb_min = [f64::INFINITY; 3];
        let mut aabb_max = [f64::NEG_INFINITY; 3];
        let mut cell_map: std::collections::HashMap<[i32; 3], Vec<usize>> =
            std::collections::HashMap::with_capacity(m_count * 8);

        for (i, m) in self.marker_map.markers_world.iter().enumerate() {
            let local = [m[0] - origin[0], -(m[1] - origin[1]), -(m[2] - origin[2])];
            let gw = mat3_mul_vec(&world_rot, local);
            let view_opt = self
                .marker_map
                .view_dirs_world
                .get(i)
                .or_else(|| self.marker_map.normals_world.get(i))
                .copied()
                .unwrap_or([0.0, 0.0, -1.0]);
            let view_cad = mat3_mul_vec(&world_rot, [view_opt[0], -view_opt[1], -view_opt[2]]);
            let diam = self
                .marker_map
                .diameters_world
                .get(i)
                .copied()
                .unwrap_or(6.0);
            let inner_r = (diam * 0.5).clamp(1.5, 4.0);
            let outer_r = inner_r * (5.0 / 3.0);
            let patch_r = (outer_r * 2.2).clamp(7.0, 13.0);
            for k in 0..3 {
                aabb_min[k] = aabb_min[k].min(gw[k] - patch_r);
                aabb_max[k] = aabb_max[k].max(gw[k] + patch_r);
            }
            let cx = (gw[0] / CELL_MM).floor() as i32;
            let cy = (gw[1] / CELL_MM).floor() as i32;
            let cz = (gw[2] / CELL_MM).floor() as i32;
            for dz in -1..=1 {
                for dy in -1..=1 {
                    for dx in -1..=1 {
                        cell_map
                            .entry([cx + dx, cy + dy, cz + dz])
                            .or_default()
                            .push(i);
                    }
                }
            }
            marker_gw.push(gw);
            marker_view_cad.push(view_cad);
            marker_outer_r.push(outer_r);
            marker_max_sq.push(patch_r * patch_r);
        }

        let mut patches_pts: Vec<Vec<[f64; 3]>> = vec![Vec::new(); m_count];
        let mut patches_normals: Vec<Vec<[f64; 3]>> = vec![Vec::new(); m_count];
        let has_normals = buf.normals.len() == buf.positions.len();
        for (vi, vp) in buf.positions.iter().enumerate() {
            let px = f64::from(vp[0]);
            let py = f64::from(vp[1]);
            let pz = f64::from(vp[2]);
            if px < aabb_min[0]
                || px > aabb_max[0]
                || py < aabb_min[1]
                || py > aabb_max[1]
                || pz < aabb_min[2]
                || pz > aabb_max[2]
            {
                continue;
            }
            let key = [
                (px / CELL_MM).floor() as i32,
                (py / CELL_MM).floor() as i32,
                (pz / CELL_MM).floor() as i32,
            ];
            let Some(candidates) = cell_map.get(&key) else {
                continue;
            };
            for &i in candidates {
                let gw = marker_gw[i];
                let dx = px - gw[0];
                let dy = py - gw[1];
                let dz = pz - gw[2];
                if dx * dx + dy * dy + dz * dz <= marker_max_sq[i] {
                    if has_normals {
                        let vn = buf.normals[vi];
                        let vc = marker_view_cad[i];
                        let vn_dot = f64::from(vn[0]) * vc[0]
                            + f64::from(vn[1]) * vc[1]
                            + f64::from(vn[2]) * vc[2];
                        if vn_dot <= -0.15 {
                            continue;
                        }
                        patches_normals[i].push([
                            f64::from(vn[0]),
                            f64::from(vn[1]),
                            f64::from(vn[2]),
                        ]);
                    }
                    patches_pts[i].push([px, py, pz]);
                }
            }
        }

        let mut updated = false;
        for i in 0..m_count {
            if patches_pts[i].len() < 4 {
                continue;
            }
            if let Some((n_cad, curvature)) = scan_slam::multiscan::fit_marker_surface(
                marker_gw[i],
                marker_view_cad[i],
                &patches_pts[i],
                &patches_normals[i],
                marker_outer_r[i],
            ) {
                let rt = [
                    world_rot[0][0] * n_cad[0]
                        + world_rot[1][0] * n_cad[1]
                        + world_rot[2][0] * n_cad[2],
                    world_rot[0][1] * n_cad[0]
                        + world_rot[1][1] * n_cad[1]
                        + world_rot[2][1] * n_cad[2],
                    world_rot[0][2] * n_cad[0]
                        + world_rot[1][2] * n_cad[1]
                        + world_rot[2][2] * n_cad[2],
                ];
                if let Some(slot) = self.marker_map.normals_world.get_mut(i) {
                    *slot = [rt[0], -rt[1], -rt[2]];
                    updated = true;
                }
                if let Some(cslot) = self.marker_curvatures_cad.get_mut(i) {
                    *cslot = curvature;
                }
            }
        }
        if updated {
            self.sync_persistent_markers_to_state();
        }
    }

    /// Consume in order without pre-draining the bounded capture queue. A slow frame
    /// is indivisible, but it never makes the next command wait for another frame.
    fn process_capture_packets(
        &mut self,
        mut next: impl FnMut(&mut Self) -> Option<(SessionPacket, Instant)>,
    ) {
        let started = Instant::now();
        self.capture_yielded = false;
        for count in 0..64 {
            if self.capture_stop.pending() { return; }
            if count > 0 && started.elapsed() >= Duration::from_millis(4) {
                self.capture_yielded = true;
                return;
            }
            let Some((packet, queued)) = next(self) else {
                return;
            };
            if self.process_capture_packet(packet, queued) {
                self.capture_yielded = true;
                return;
            }
        }
        self.capture_yielded = true;
    }

    fn process_capture_packet(&mut self, pkt: SessionPacket, queued: Instant) -> bool {
        self.performance.record(Stage::QueueAge, queued.elapsed());
        if let SessionPacket::Ir1 { timestamp_us, .. } | SessionPacket::Ir2 { timestamp_us, .. } = &pkt {
            // Cameras start before emitter setup finishes. Drain pre-arm frames
            // without spending a worker slice or metering AE on unlit images.
            // The driver records raw packets independently of this preview queue.
            // Both members must be new: the final integration gate sees only IR1.
            if (self.state.device.waiting_for_stereo && *timestamp_us < self.stereo_after_us)
                || (self.state.device.session_state == ScanSessionState::Scanning
                    && self.capture_after_us != i64::MAX && *timestamp_us < self.capture_after_us)
            {
                return false;
            }
            let before = self.synchronizer.discarded;
            let pair = self.synchronizer.push_timed(pkt, queued);
            self.state.device.unpaired_frames += self.synchronizer.discarded - before;
            if let Some(pair) = pair {
                let start = Instant::now();
                self.process_pair(pair);
                self.performance.record(Stage::Pair, start.elapsed());
                return true;
            }
            return false;
        }
        match pkt {
            SessionPacket::Ir1 { .. } | SessionPacket::Ir2 { .. } => unreachable!(),
            SessionPacket::Rgb(frame) => {
                if self.active_preview_camera() == PreviewCamera::Rgb {
                    self.rgb_preview = Some(downsample_rgb_to_rgba(
                        &frame.rgb8,
                        frame.width,
                        frame.height,
                        PREVIEW_W,
                        PREVIEW_H,
                        frame.timestamp_us,
                    ));
                }
                self.rgb_keyframe = Some(frame);
                self.events.push(BackendEvent::CameraFrameUpdated);
            }
            SessionPacket::Imu(sample) => {
                if sample.temperature_c.is_finite()
                    && (-10.0..=95.0).contains(&sample.temperature_c)
                {
                    self.state.device.imu_temp_c = Some(sample.temperature_c);
                } else {
                    self.state.device.imu_temp_c = None;
                }
                // Factory IMU bias correction (prop 4036) in the raw sensor frame, before
                // the IMU->CAD axis remap. A default calibration (zero bias) is a no-op,
                // leaving the integrator's online bias learning as the fallback.
                let imu_cal = self.calibration.as_ref().map(|c| c.imu).unwrap_or_default();
                let sample = scan_driver::hid::ImuSample {
                    accel_mps2: imu_cal.correct_accel(sample.accel_mps2),
                    gyro_rads: imu_cal.correct_gyro(sample.gyro_rads),
                    ..sample
                };
                // Lock world +Z to real-world gravity Up on first valid 1g accelerometer sample.
                // Verified from live Raptor IMU telemetry: IMU axes match optical (+X, +Y, +Z),
                // so the same right-handed 180° X-rotation (+x, -y, -z) maps raw IMU -> tracker frame.
                let imu_to_tracker =
                    |v: [f32; 3]| -> [f64; 3] { [v[0] as f64, -(v[1] as f64), -(v[2] as f64)] };
                let a = imu_to_tracker(sample.accel_mps2);
                let anorm = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
                if (anorm - 9.81).abs() < 2.5 {
                    self.latest_accel_cad = Some(a);
                    if !self.gravity_locked {
                        self.gravity_rot = mat3_mul(&Z_UP, &rotation_align_to_plus_y(a));
                        self.gravity_locked = true;
                        push_log(
                            &mut self.state,
                            &mut self.events,
                            LogLevel::Info,
                            format!(
                                "Gravity locked: raw accel=({:.2}, {:.2}, {:.2}) -> tracker=({:.2}, {:.2}, {:.2}) m/s²",
                                sample.accel_mps2[0],
                                sample.accel_mps2[1],
                                sample.accel_mps2[2],
                                a[0],
                                a[1],
                                a[2],
                            ),
                        );
                    }
                }
                if let Some(prev_ts) = self.last_imu_ts_us
                    && sample.timestamp_us > prev_ts
                {
                    let dt = (sample.timestamp_us - prev_ts) as f64 * 1e-6;
                    self.imu.update(
                        imu_to_tracker(sample.gyro_rads),
                        imu_to_tracker(sample.accel_mps2),
                        dt,
                    );
                }
                self.last_imu_ts_us = Some(sample.timestamp_us);
            }
            SessionPacket::Button(ev) => {
                if self.last_button_seq == Some(ev.sequence) {
                    return false;
                }
                self.last_button_seq = Some(ev.sequence);
                let cfg = self.state.device.button_config;
                let action = match (ev.button, ev.action) {
                    (RaptorButton::StartPause, 2) => Some(cfg.center_long),
                    (RaptorButton::StartPause, 1) => {
                        let now = Instant::now();
                        let is_double = cfg.center_double_press_stop
                            && self.last_center_press.is_some_and(|t| {
                                now.duration_since(t).as_millis() <= u128::from(cfg.double_press_ms)
                            });
                        if is_double {
                            self.last_center_press = None;
                            Some(ScannerButtonAction::StopScan)
                        } else {
                            self.last_center_press = Some(now);
                            Some(cfg.center_short)
                        }
                    }
                    (RaptorButton::BrightnessUp, 1) => Some(cfg.brightness_up),
                    (RaptorButton::BrightnessDown, 1) => Some(cfg.brightness_down),
                    (RaptorButton::ZoomIn, 1) => Some(cfg.zoom_in),
                    (RaptorButton::ZoomOut, 1) => Some(cfg.zoom_out),
                    _ => None,
                };
                if let Some(act) = action {
                    self.execute_button_action(act, cfg);
                }
            }
        }
        false
    }

    fn ae_settle_duration_us(&self) -> i64 {
        match self.state.device.scan_mode {
            ScanMode::NirStructuredLight => 140_000,
            ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines | ScanMode::NirBinned => {
                90_000
            }
        }
    }

    fn process_pair(&mut self, pair: StereoPair) {
        let low = match (&pair.ir1, self.session.as_ref()) {
            (SessionPacket::Ir1 { sequence, timestamp_us, .. }, Some(s)) => {
                // Keep the synchronizer's kernel-clock pairing unless both UVC
                // timestamps prove that these are different exposures.
                if let SessionPacket::Ir2 { sequence: seq2, timestamp_us: us2, .. } = &pair.ir2
                    && let (Some(left), Some(right)) = (
                        s.v4l2_pts(1, *sequence, *timestamp_us),
                        s.v4l2_pts(2, *seq2, *us2),
                    )
                    && left != right
                {
                    self.state.device.unpaired_frames += 2;
                    return;
                }
                let low = s.take_ir1_precision(*sequence, *timestamp_us);
                if low.is_none() && (s.v4l2_10bit() || s.precision_geometry().is_some()) {
                    self.report_error("IR1: fehlende 10-Bit-Daten / missing precision plane".into());
                    return;
                }
                low
            }
            _ => None,
        };
        self.process_pair_samples(pair, low);
    }

    fn process_pair_samples(&mut self, pair: StereoPair, low: Option<Vec<u8>>) {
        let SessionPacket::Ir2 {
            width,
            height,
            gray8,
            timestamp_us,
            sequence: ir2_seq,
        } = pair.ir2
        else {
            return;
        };
        let settle_until = self.ae_settle_until_us.max(
            self.session
                .as_ref()
                .map_or(0, |s| s.control_settle_until_us()),
        );
        if timestamp_us < settle_until {
            return;
        }
        let ir2_us = timestamp_us;
        if self.active_preview_camera() == PreviewCamera::Ir2 {
            self.ir2_preview = Some(downsample_gray_to_rgba(
                &gray8,
                width,
                height,
                PREVIEW_W,
                PREVIEW_H,
                timestamp_us,
                false,
            ));
        }
        self.last_ir2_gray = Some((width, height, gray8));
        if let SessionPacket::Ir1 {
            width, height, gray8, timestamp_us, is_laser_frame, sequence,
        } = pair.ir1
        {
            if self.thermal.is_some() {
                self.poll_temperature(timestamp_us);
            }
            if is_laser_frame && width == 1920 && height == 1200 {
                self.ir1_wrap_check_counter = self.ir1_wrap_check_counter.wrapping_add(1);
                // Always verify the first 6 frames after stream start/resync so a wrapped IR1
                // stream can never seed fake markers into the map, then check every 15 frames.
                if self.ir1_wrap_check_counter <= 6
                    || self.ir1_wrap_streak > 0
                    || self.ir1_wrap_check_counter % 15 == 1
                {
                    let wrap_shift = self
                        .last_ir2_gray
                        .as_ref()
                        .filter(|(w2, h2, _)| *w2 == width && *h2 == height)
                        .and_then(|(_, _, g2)| {
                            detect_ir1_horizontal_wrap(&gray8, g2, width, height)
                        });
                    if let Some(shift_px) = wrap_shift {
                        self.ir1_wrap_streak = self.ir1_wrap_streak.saturating_add(1);
                        self.state.device.stereo_blocked += 1;
                        if self.ir1_wrap_streak == 1 {
                            push_log(&mut self.state, &mut self.events, LogLevel::Warn,
                                format!("IR1 wrap suspected (~{shift_px:+} px): stereo pair blocked"));
                        }
                        if self.ir1_wrap_streak >= 3 && self.state.device.session_state == ScanSessionState::Scanning {
                            self.pause_after_ir_outage();
                        }
                        return;
                    } else {
                        self.ir1_wrap_streak = 0;
                    }
                }
            }
            self.confirm_stereo(timestamp_us, ir2_us);
            self.fps_frames += 1;
            self.capture_pair = Some((sequence, ir2_seq, ir2_us));
            self.process_ir1_samples(width, height, &gray8, timestamp_us, is_laser_frame, low.as_deref());
            self.capture_pair = None;
        }
    }

    // Transport may still deliver buffers when no decoded packets reach pairing.
    // Ignore pre-Resume time, tracking loss and isolated corrupt images.
    fn stalled_ir(&self, h: &scan_driver::SessionHealth, now: i64) -> Option<usize> {
        let d = &self.state.device;
        if self.capture_stop.pending() || h.fatal_error.is_some()
            || d.driver_id != "creality-raptor" || d.scan_mode != ScanMode::BlueLaser7Line
            || d.session_state != ScanSessionState::Scanning || !d.laser_enabled
            || self.emitter_shutdown_unconfirmed
        {
            return None;
        }
        // Zero means no successful decode yet. In that case Resume starts the timer.
        h.last_decoded_ir_us.iter().position(|&last| {
            now.saturating_sub(last.max(self.capture_after_us)) >= 750_000
        }).map(|i| i + 1).or_else(|| {
            // 0 denotes the stereo link, not an individual decoder. A new
            // synchronizer on Resume/restart clears the mismatch interval.
            (now.saturating_sub(self.capture_after_us) >= 750_000
                && self.synchronizer.sustained_mismatch(Duration::from_millis(750)))
                .then_some(0)
        })
    }

    fn pause_after_ir_outage(&mut self) {
        if let Err(error) = self.pause_to_armed_for(SessionReason::Error) {
            self.capture_failure = Some(format!("IR pause failed: {error}"));
            let stop = self.send_inner(UiCommand::Capture(CaptureCmd::StopScan));
            self.report_error(format!("IR-Pause fehlgeschlagen / IR pause failed: {error}; Stop: {stop:?}"));
            return;
        }
        self.current_marker_pose = None;
        self.last_marker_timestamp = None;
        self.last_imu_ts_us = None;
        self.last_reg_imu_rot = None;
        self.registration.clear_pose();
        self.synchronizer = StereoSynchronizer::with_tolerance_us(
            self.pipeline.profile.quirks.stereo_pair_tolerance_us,
        );
        self.wait_for_stereo(monotonic_us());
        push_log(&mut self.state, &mut self.events, LogLevel::Warn,
            "IR-Fehler: pausiert. Nach frischem Bildpaar Start drücken. / IR error: paused. Press Start after a fresh stereo pair.");
    }

    fn resync_ir(&mut self) {
        if self.capture_stop.pending() { return; }
        self.last_ir1_resync_at = Some(Instant::now());
        self.ir1_wrap_streak = 0;
        self.ir1_wrap_check_counter = 0;
        let Some(dev) = self.device.clone() else {
            return;
        };
        let was_scanning = self.state.device.session_state == ScanSessionState::Scanning;
        let was_illuminated = self.state.device.laser_enabled;
        let mode = self.state.device.scan_mode;
        if matches!(mode, ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines) {
            self.state.device.white_led_level = 0;
        }
        push_log(
            &mut self.state,
            &mut self.events,
            LogLevel::Warn,
            "IR-Ausfall: einmalige Neusynchronisierung / IR outage: one stereo restart",
        );
        if let Some(mut old) = self.session.take() {
            old.stop();
            self.record_session_event(SessionPhase::Pause, SessionReason::Error, monotonic_us());
            let final_health = old.health();
            self.update_capture_totals(&final_health, true, true);
            if let Some(error) = final_health.recording_error {
                self.capture_failure = Some(error);
                let _ = self.finish_recording(self.async_capture_finish);
            }
            if let Some(error) = final_health.fatal_error {
                self.emitter_shutdown_unconfirmed |= error.contains("Emitter shutdown not confirmed");
                if !self.emitter_shutdown_unconfirmed { self.state.device.laser_enabled = false; }
                self.capture_failure = Some(error.clone());
                let _ = self.finish_recording(self.async_capture_finish);
                self.finalize_failed_capture();
                self.report_error(error);
                return;
            }
        }
        self.state.device.laser_enabled = false;
        // Reacquire against the existing map, never propagate a pre-gap pose.
        self.current_marker_pose = None;
        self.last_marker_timestamp = None;
        self.last_imu_ts_us = None;
        self.last_reg_imu_rot = None;
        self.clear_tracking_aids();
        self.registration.clear_pose();
        self.reloc.reset();
        self.state.device.tracking_health = TrackingHealth::Lost;
        self.ir2_guard = Default::default();
        self.state.device.stereo_integrity = scan_api::StereoIntegrity::Idle;
        self.last_ir2_gray = None;
        self.last_ir2_blobs.clear();
        self.last_ir2_ids.clear();
        self.marker_pairing.clear();
        self.ir1_tracks = BlobTrackSet::new();
        self.ir2_tracks = BlobTrackSet::new();
        self.synchronizer = StereoSynchronizer::with_tolerance_us(
            self.pipeline.profile.quirks.stereo_pair_tolerance_us,
        );
        std::thread::sleep(Duration::from_millis(180));

        let cfg = self.session_config(dev.info.capabilities.has_rgb, dev.info.capabilities.has_imu, !was_scanning);
        self.note_rgb_restriction(false);
        let Some(driver) = self.registry.driver_for(&dev.info.driver_id) else {
            return;
        };
        let Ok(cancelled) = self.capture_stop.begin_session() else { return; };
        match driver.start_session_cancellable(&dev, cfg, cancelled) {
            Ok(sess) => {
                if sess.v4l2_10bit() && std::env::var("ODS_RAPTOR_RLE_RECOVERY").as_deref() == Ok("1") {
                    sess.enable_ir1_recovery();
                }
                self.state.device.laser_enabled = was_illuminated;
                if self.state.device.white_led_level > 0 {
                    let _ = sess.set_white_led_level(self.state.device.white_led_level);
                }
                self.session = Some(sess);
                self.attach_record_sink();
                self.capture_after_us = monotonic_us();
                let phase = if was_scanning { SessionPhase::Resume } else { SessionPhase::Pause };
                self.record_session_event(phase, SessionReason::Error, self.capture_after_us);
                if !was_scanning { self.wait_for_stereo(self.capture_after_us); }
                push_log(
                    &mut self.state,
                    &mut self.events,
                    LogLevel::Info,
                    "IR1/IR2 stream restarted; waiting for fresh pairs",
                );
            }
            Err(e) => {
                self.emitter_shutdown_unconfirmed |= e.to_string().contains("Emitter shutdown not confirmed");
                self.capture_failure = Some(format!("Auto-resync failed: {e}"));
                let _ = self.finish_recording(self.async_capture_finish);
                self.finalize_failed_capture();
                self.is_armed_preview = false;
                self.report_error(format!("Auto-resync failed: {e}"));
            }
        }
    }

    fn update_auto_exposure(&mut self, gray8: &[u8], width: u32, height: u32) {
        let scanning = self.state.device.session_state == ScanSessionState::Scanning;
        self.state.device.exposure_hint =
            classify_exposure_hint(gray8, width, height, self.state.device.scan_mode, scanning);
        let one_shot = self.pending_auto_expose_once;
        if !one_shot && !self.state.device.auto_exposure {
            return;
        }
        let Some(sess) = &self.session else {
            return;
        };
        let input = AeInput {
            scan_mode: self.state.device.scan_mode,
            scanning,
            exposure_us: self.state.device.exposure_us,
            gain: self.state.device.gain,
            exposure_range_us: self.state.device.capabilities.exposure_range_us,
            ae_laser_range_us: self.state.device.capabilities.ae_laser_range_us,
            ae_nir_max_us: self.state.device.capabilities.ae_nir_max_us,
            gain_range: self.state.device.capabilities.gain_range,
        };
        let upd = if one_shot {
            self.pending_auto_expose_once = false;
            AutoExposureController::meter_one_shot(gray8, width, height, input)
        } else {
            self.auto_exposure
                .evaluate(gray8, width, height, input, Instant::now())
        };
        let Some(upd) = upd else {
            return;
        };
        let mut exp_changed = false;
        if !sess.fixed_laser_drive() && (one_shot || upd.exposure_us != self.state.device.exposure_us)
            && sess.set_exposure_us(upd.exposure_us).is_ok()
        {
            self.state.device.exposure_us = upd.exposure_us;
            exp_changed = true;
        }
        if (one_shot || upd.gain != self.state.device.gain) && sess.set_gain(upd.gain).is_ok() {
            self.state.device.gain = upd.gain;
        }
        if one_shot {
            let exposure = self.state.device.exposure_us;
            let denom = (1_000_000.0 / exposure.max(1) as f64)
                .round()
                .max(1.0) as u32;
            let iso = ((upd.gain as f64
                / self.state.device.capabilities.gain_range.0.max(1) as f64)
                * 100.0)
                .round() as u32;
            push_log(
                &mut self.state,
                &mut self.events,
                LogLevel::Info,
                format!(
                    "One-shot auto-exposure locked: 1/{denom} s ({exposure} µs), ISO {iso}"
                ),
            );
        }
        if exp_changed {
            // Only pause preview/fusion on exposure writes (gain transitions cleanly without
            // tearing and must not introduce mid-scan microfreezes).
            let settle_until = monotonic_us() + self.ae_settle_duration_us();
            self.ae_settle_until_us = self.ae_settle_until_us.max(settle_until);
            if self.state.device.session_state == ScanSessionState::Scanning {
                self.capture_after_us = self.capture_after_us.max(settle_until);
            }
        }
    }

    #[cfg(test)]
    fn process_ir1_frame(&mut self, width: u32, height: u32, gray8: &[u8], timestamp_us: i64, is_laser_frame: bool) {
        self.process_ir1_samples(width, height, gray8, timestamp_us, is_laser_frame, None);
    }

    fn process_ir1_samples(
        &mut self,
        width: u32,
        height: u32,
        gray8: &[u8],
        timestamp_us: i64,
        is_laser_frame: bool,
        low: Option<&[u8]>,
    ) {
        if self.active_preview_camera() == PreviewCamera::Ir1 {
            self.ir1_preview = Some(downsample_gray_to_rgba(
                gray8,
                width,
                height,
                PREVIEW_W,
                PREVIEW_H,
                timestamp_us,
                is_laser_frame,
            ));
        }
        self.events.push(BackendEvent::CameraFrameUpdated);
        let gap = self.capture_pair.and_then(|(seq, _, _)| {
            let gap = self.session.as_ref()?.ir1_gap(seq, timestamp_us)?;
            push_log(&mut self.state, &mut self.events, LogLevel::Warn,
                format!("IR1 #{seq}: RLE-Teilbild · {} von {height} Zeilen gerettet · Lücke {}..{}",
                    height as usize - gap.len(), gap.start, gap.end));
            Some(gap)
        });
        if gap.is_none() { self.update_auto_exposure(gray8, width, height); }

        // Only detect/display markers when Marker tracking is active (or a Global Marker Map is
        // loaded). Skipping NIR marker detection in markerless Geometry/Texture modes avoids
        // distracting false blobs and saves ~3–5 ms/frame on CPU.
        let use_markers =
            self.state.device.tracking_mode == TrackingMode::Marker || !self.marker_map.is_empty();
        let (blobs, right_blobs) = if use_markers {
            // Both detectors are read-only. Join before updating either tracker so
            // no frame can overtake another, and skip detection on wrapped pairs.
            let pipeline = &self.pipeline;
            let cal = self.calibration.as_ref();
            let left = || {
                let mut blobs = pipeline.detect_blobs(gray8, width, height, cal);
                if let Some(gap) = &gap {
                    blobs.retain(|b| scan_driver::rle::outside_gap(b, gap));
                }
                blobs
            };
            let right = || self.last_ir2_gray.as_ref().map_or_else(Vec::new, |(w, h, gray)| {
                pipeline.detect_blobs(gray, *w, *h, cal)
            });
            if is_laser_frame && width >= 1280 && self.last_ir2_gray.is_some() {
                std::thread::scope(|scope| {
                    match std::thread::Builder::new().spawn_scoped(scope, left) {
                        Ok(worker) => {
                            let ir2 = right();
                            (worker.join().expect("IR1 marker detection"), ir2)
                        }
                        Err(_) => (left(), right()),
                    }
                })
            } else {
                (left(), right())
            }
        } else {
            self.state.device.detected_markers = 0;
            self.state.markers.clear();
            (Vec::new(), Vec::new())
        };
        let mut checked_peaks = None;
        if is_laser_frame && (width, height) == (1920, 1200)
            && self.state.device.scan_mode == ScanMode::BlueLaser7Line
            && self.state.device.driver_id == "creality-raptor"
            && let Some((1920, 1200, right)) = self.last_ir2_gray.as_ref()
        {
            use scan_api::StereoIntegrity::*;
            let (status, peaks) = self.ir2_guard.check(
                &self.pipeline, self.calibration.as_ref(), (gray8, right),
            );
            checked_peaks = peaks;
            let d = &mut self.state.device;
            let previous = std::mem::replace(&mut d.stereo_integrity, status);
            if status == Invalid { d.stereo_blocked += 1; }
            if previous != status && !(previous == Idle && status == Stable) {
                let message = match status {
                    Invalid => "IR2 alignment uncertain: stereo pair blocked before tracking/fusion",
                    _ => "IR2 original alignment restored",
                };
                push_log(&mut self.state, &mut self.events, LogLevel::Warn, message.to_owned());
            }
            if status == Invalid { return; }
        }
        self.last_ir2_blobs = right_blobs;
        self.last_ir2_ids = self.ir2_tracks.update(&blob_uv(&self.last_ir2_blobs));
        let left_ids = self.ir1_tracks.update(&blob_uv(&blobs));
        let front_offset_mm = self.state.device.capabilities.optical_to_front_mm as f64;
        let mut stereo_marker_zs: Vec<f64> = Vec::new();
        let mut frame_stereo_markers = None;
        let mut marker_rms_mm = None;
        let hybrid = self.state.device.hybrid_tracking && !self.resuming
            && self.state.device.scan_mode == ScanMode::BlueLaser7Line
            && self.state.device.tracking_mode == TrackingMode::Marker
            && self.state.device.driver_id == "creality-raptor";
        let mut relock = None;
        let mut strong_anchor = false;
        let mut fresh_marker_pose = false;
        {
            // Keep the last locked pose as local-tracking prior across brief blinks,
            // but clear it once tracking is genuinely Lost so full-360° relocalization can run.
            let previous_pose = if self.state.device.tracking_health == TrackingHealth::Lost {
                self.current_marker_pose
            } else {
                self.current_marker_pose
                    .or_else(|| self.registration.pose())
            };
            if !blobs.is_empty() {
                let stereo_sized = if let Some(cal) = &self.calibration
                    && !self.last_ir2_blobs.is_empty()
                {
                    let s = self.pipeline.triangulate_markers_sized(
                        &blobs,
                        &left_ids,
                        &self.last_ir2_blobs,
                        &self.last_ir2_ids,
                        &self.marker_pairing,
                        cal,
                    );
                    // 2D pairing memory for the next frame: survives brief blinks so a
                    // reappearing marker re-pairs to its previous partner instead of swapping
                    // with a neighbour.
                    self.marker_pairing = s
                        .iter()
                        .map(|m| (left_ids[m.left], self.last_ir2_ids[m.right]))
                        .collect();
                    stereo_marker_zs.extend(s.iter().map(|m| {
                        (cal.scanner_forward_distance_mm(m.marker.position_mm) - front_offset_mm)
                            .max(0.0)
                    }));
                    Some(s)
                } else {
                    None
                };

                // Only update live preview markers while the persistent 3D marker map hasn't been
                // seeded yet; prefer true stereo 3D positions over monocular size guessing so
                // preview markers never hallucinate into mid-air.
                if self.marker_map.is_empty() {
                    let active_pose = self.registration.pose();
                    let preview_rot = if active_pose.is_some() {
                        self.world_rot()
                    } else {
                        let r_rel = self.current_imu_rel_rot();
                        mat3_mul(&self.gravity_rot, &r_rel)
                    };
                    let raw_detected = if let Some(ref sized) = stereo_sized {
                        let origin = self.world_origin_mm.unwrap_or([66.8, 0.0, 275.0]);
                        // Fit a trimmed coplanar plane normal whenever 4+ stereo markers share a
                        // plane (e.g. table/board); non-coplanar 3D markers face the view ray.
                        let pts_opt: Vec<[f64; 3]> =
                            sized.iter().map(|m| m.marker.position_mm).collect();
                        sized
                            .iter()
                            .map(|m| {
                                let p = m.marker.position_mm;
                                let v_len =
                                    (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt().max(1e-6);
                                let vd = [-p[0] / v_len, -p[1] / v_len, -p[2] / v_len];
                                let no = scan_slam::multiscan::estimate_coplanar_marker_normal(
                                    p, vd, &pts_opt, 180.0,
                                )
                                .unwrap_or(vd);
                                let (reg_p, reg_n) = if let Some(pose) = active_pose {
                                    (pose.transform_point(p), pose.transform_normal(no))
                                } else {
                                    (p, no)
                                };
                                let gn =
                                    mat3_mul_vec(&preview_rot, [reg_n[0], -reg_n[1], -reg_n[2]]);
                                let n_len = (gn[0] * gn[0] + gn[1] * gn[1] + gn[2] * gn[2])
                                    .sqrt()
                                    .max(1e-6);
                                let local = [
                                    reg_p[0] - origin[0],
                                    -(reg_p[1] - origin[1]),
                                    -(reg_p[2] - origin[2]),
                                ];
                                let world = mat3_mul_vec(&preview_rot, local);
                                let dist_mm = self
                                    .calibration
                                    .as_ref()
                                    .map_or(p[2], |c| c.scanner_forward_distance_mm(p))
                                    - front_offset_mm;
                                let image_uv = blobs
                                    .get(m.left)
                                    .map(|b| {
                                        [
                                            (b.u / width.max(1) as f64) as f32,
                                            (b.v / height.max(1) as f64) as f32,
                                        ]
                                    })
                                    .unwrap_or([0.5, 0.5]);
                                DetectedMarker {
                                    image_uv,
                                    position_mm: [
                                        world[0] as f32,
                                        world[1] as f32,
                                        world[2] as f32,
                                    ],
                                    normal: [
                                        (gn[0] / n_len) as f32,
                                        (gn[1] / n_len) as f32,
                                        (gn[2] / n_len) as f32,
                                    ],
                                    curvature: [0.0; 3],
                                    distance_mm: dist_mm.max(0.0) as f32,
                                    diameter_mm: m.marker.diameter_mm as f32,
                                    visible: true,
                                }
                            })
                            .collect()
                    } else if self.calibration.is_none() {
                        let optical_fallback_z = self
                            .state
                            .device
                            .working_distance_mm
                            .map(|d| d + self.state.device.capabilities.optical_to_front_mm);
                        blobs_to_detected_markers(
                            &blobs,
                            width,
                            height,
                            self.calibration.as_ref(),
                            optical_fallback_z,
                            self.world_origin_mm,
                            &preview_rot,
                        )
                    } else {
                        Vec::new()
                    };
                    let detected = smooth_detected_markers(&self.state.markers, raw_detected);
                    self.state.device.detected_markers = detected.len();
                    self.state.markers = detected;
                } else {
                    self.state.device.detected_markers =
                        stereo_sized.as_ref().map_or(blobs.len(), Vec::len);
                }
                self.last_marker_seen_secs = self.elapsed_secs;

                // Only simultaneous stereo markers may establish a metric pose.
                if self.state.device.session_state == ScanSessionState::Scanning
                    && timestamp_us >= self.capture_after_us
                    && self.state.device.tracking_mode == TrackingMode::Marker
                    && let Some(ref sized) = stereo_sized
                {
                    let markers_3d: Vec<[f64; 3]> =
                        sized.iter().map(|m| m.marker.position_mm).collect();
                    let diameters_mm: Vec<f64> =
                        sized.iter().map(|m| m.marker.diameter_mm).collect();
                    let tol = self.pipeline.profile.markers.map_tol_mm;
                    let gravity_prior = self.reloc_gravity_prior();
                    let was_empty = self.marker_map.is_empty();
                    let relocalizing = !was_empty && previous_pose.is_none();
                    let min_reloc_markers = if self.marker_map.len() >= 4 { 4 } else { 3 };
                    let accepted = if relocalizing {
                        // Hit counting, global-search throttle, and the hand-repositioning
                        // continuity limits live in `scan_slam::RelocTracker`; the marker-map
                        // solves are injected as closures with gravity filtering inside.
                        // Keep the search set fixed through confirmation. Expand only
                        // after a failed, non-throttled attempt, never on a timer tick.
                        let due = self.reloc.pending() || self.reloc.global_search_due(timestamp_us, 140_000);
                        let extra = [0, 8, 24, 64][self.recovery_round];
                        let view = (due && extra > 0).then(|| self.marker_map.recovery_view(extra));
                        let map = view.as_ref().unwrap_or(&self.marker_map);
                        // Apply the stronger gate on both the seed and its independent
                        // verification. A rejected seed must not restart at round zero.
                        let eligible = |m: &MarkerMapMatch| {
                            (m.matched_known >= 6 && m.rms_mm <= 0.65)
                                || m.matched_indices.iter().all(|&i| self.marker_map.is_reference_candidate(i))
                        };
                        let result = self.reloc.step(
                            timestamp_us,
                            |cand| {
                                map.verify_relocalize_with_diameters(
                                    &markers_3d,
                                    Some(&diameters_mm),
                                    cand,
                                    tol,
                                    min_reloc_markers,
                                )
                                .filter(|m| {
                                    pose_matches_gravity_with(gravity_prior, &m.pose)
                                        || (m.matched_known >= 6 && m.rms_mm <= 0.65)
                                })
                                .filter(eligible)
                            },
                            || {
                                map.localize_with_prior(
                                    &markers_3d,
                                    Some(&diameters_mm),
                                    None,
                                    gravity_prior,
                                    tol,
                                    tol,
                                    min_reloc_markers,
                                )
                                .filter(|m| pose_matches_gravity_with(gravity_prior, &m.pose))
                                .filter(eligible)
                                .or_else(|| {
                                    // Uncalibrated IMU axes can disagree with optical frame when
                                    // the scanner is rolled/tilted after pause. Allow a strict
                                    // >= 6 marker rigid lock (RMS <= 0.65 mm) without gravity veto.
                                    if gravity_prior.is_some() && markers_3d.len() >= 6 {
                                        map.localize_with_prior(
                                            &markers_3d,
                                            Some(&diameters_mm),
                                            None,
                                            None,
                                            tol,
                                            tol,
                                            6,
                                        )
                                        .filter(|m| m.matched_known >= 6 && m.rms_mm <= 0.65)
                                    } else {
                                        None
                                    }
                                })
                            },
                        );
                        if result.is_some() {
                            self.recovery_round = 0;
                        } else if due && !self.reloc.pending() && markers_3d.len() >= min_reloc_markers {
                            self.recovery_round = (self.recovery_round + 1).min(3);
                        }
                        result
                    } else {
                        self.recovery_round = 0;
                        if self.marker_map.prune_dead_markers() > 0 {
                            // Side caches use positional indices. Never attach a deleted
                            // marker's surface fit or visibility to its successor.
                            self.marker_curvatures_cad.clear();
                            self.visible_marker_indices.clear();
                            self.sync_persistent_markers_to_state();
                        }
                        self.marker_map.track_local_with_prior(
                            &markers_3d,
                            Some(&diameters_mm),
                            previous_pose,
                            gravity_prior,
                            tol,
                            tol,
                            3,
                            8.0,
                        )
                    };
                    if let Some(m) = accepted {
                        fresh_marker_pose = true;
                        if !relocalizing {
                            self.marker_map.observe_stereo(|i| {
                                let pair = sized.get(i)?;
                                let a = blobs.get(pair.left)?.circularity;
                                let b = self.last_ir2_blobs.get(pair.right)?.circularity;
                                Some((pair.reprojection_rms_px?, (1.0 - (a-b).abs()).clamp(0., 1.)))
                            });
                        }
                        if relocalizing && hybrid {
                            relock = Some((m.matched_known, markers_3d.len(), m.rms_mm));
                        } else if relocalizing {
                            push_log(
                                &mut self.state,
                                &mut self.events,
                                LogLevel::Info,
                                format!(
                                    "Tracking relocalized ({} / {} visible markers matched, RMS {:.2} mm)",
                                    m.matched_known,
                                    markers_3d.len(),
                                    m.rms_mm
                                ),
                            );
                        }
                        if was_empty && !self.marker_map_preloaded {
                            // Lock world +Z to the exact gravity vector at frame-0 when the scan
                            // seeds (not an earlier desk/arming pose) with identity scan_start_rot
                            // so orbiting around the physical vertical rotates around +Z.
                            if let Some(a) = self.latest_accel_cad {
                                self.gravity_rot = mat3_mul(&Z_UP, &rotation_align_to_plus_y(a));
                                self.gravity_locked = true;
                            }
                            self.scan_start_rot = Some(Pose3::identity().r);
                        } else {
                            let r_rel = self.current_imu_rel_rot();
                            self.scan_start_rot.get_or_insert(r_rel);
                        }
                        self.current_marker_pose = Some(m.pose);
                        if !was_empty && m.matched_known > 0 {
                            marker_rms_mm = Some(m.rms_mm);
                        }
                        self.last_marker_fit_weak =
                            m.rms_mm > 0.8 || m.matched_known * 5 < markers_3d.len().max(1) * 3;
                        strong_anchor = !was_empty && !relocalizing && !self.last_marker_fit_weak
                            && m.matched_known >= 4 && m.rms_mm <= 0.65;
                        self.last_marker_timestamp = Some(timestamp_us);
                        self.visible_marker_indices = m.matched_indices;
                        self.sync_persistent_markers_to_state();
                        if was_empty {
                            push_log(
                                &mut self.state,
                                &mut self.events,
                                LogLevel::Info,
                                format!(
                                    "6-DoF marker map seeded ({} {} markers locked)",
                                    m.matched_known, "stereo"
                                ),
                            );
                        }

                    }
                } else if self.state.device.session_state == ScanSessionState::Paused
                    && self.is_armed_preview
                    && !self.marker_map.is_empty()
                    && self.state.device.tracking_mode == TrackingMode::Marker
                    && let Some(ref sized) = stereo_sized
                {
                    let markers_3d: Vec<[f64; 3]> =
                        sized.iter().map(|m| m.marker.position_mm).collect();
                    let diameters_mm: Vec<f64> =
                        sized.iter().map(|m| m.marker.diameter_mm).collect();
                    let tol = self.pipeline.profile.markers.map_tol_mm;
                    let armed_prev_pose = self.current_marker_pose.filter(|_| {
                        self.last_marker_timestamp
                            .is_some_and(|t| timestamp_us >= t && timestamp_us - t <= 250_000)
                    });
                    let armed_min = if armed_prev_pose.is_none() && self.marker_map.len() >= 4 {
                        4
                    } else {
                        3
                    };
                    let armed_gravity = self.reloc_gravity_prior();
                    // Shares the relocalization global-search throttle (armed-preview cadence).
                    let run_search = armed_prev_pose.is_some()
                        || self.reloc.global_search_due(timestamp_us, 100_000);
                    if run_search {
                        if armed_prev_pose.is_none() {
                            self.reloc.note_global_search(timestamp_us);
                        }
                        if let Some(m) = self
                            .marker_map
                            .localize_with_prior(
                                &markers_3d,
                                Some(&diameters_mm),
                                armed_prev_pose,
                                armed_gravity,
                                tol,
                                tol,
                                armed_min,
                            )
                            .filter(|m| {
                                armed_prev_pose.is_some() || self.pose_matches_gravity(&m.pose)
                            })
                        {
                            self.current_marker_pose = Some(m.pose);
                            self.last_marker_timestamp = Some(timestamp_us);
                            self.visible_marker_indices = m.matched_indices;
                        } else {
                            self.visible_marker_indices.clear();
                        }
                    }
                }
                frame_stereo_markers = stereo_sized;
            } else if (self.elapsed_secs - self.last_marker_seen_secs) > 0.30 {
                self.state.device.detected_markers = 0;
                self.visible_marker_indices.clear();
                // Keep persistent world-anchored markers visible in the point cloud even if currently out of view
                if self.marker_map.is_empty() {
                    self.state.markers.clear();
                } else {
                    self.sync_persistent_markers_to_state();
                }
            }
        }

        if !is_laser_frame
            && matches!(
                self.state.device.scan_mode,
                ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines
            )
        {
            return;
        }
        let Some(cal) = &self.calibration else {
            return;
        };

        let is_laser_mode = matches!(
            self.state.device.scan_mode,
            ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines
        );
        // Mask ONLY stereo-validated 3D markers from laser triangulation so unvalidated 2D
        // blobs (laser-stripe bends, specular glints on black objects, reflections) never
        // punch holes in scanned geometry, and every masked footprint matches `current_marker_holes`.
        let (mask_ir1, mask_ir2): (Vec<DetectedBlob>, Vec<DetectedBlob>) = if let Some(ref sized) =
            frame_stereo_markers
        {
            let mut proj1 = Vec::with_capacity(sized.len());
            let mut proj2 = Vec::with_capacity(sized.len());
            let unmap_u = |u: f64, w: u32| -> f64 {
                if cal.frame_mapping.flip_x {
                    (w.saturating_sub(1) as f64) - u
                } else {
                    u
                }
            };
            for m in sized {
                if let Some((u1, v1)) = scan_cal::geometry::project_point(
                    m.marker.position_mm,
                    &cal.ir1_intrinsics,
                    &cal.ir1_distortion,
                ) {
                    proj1.push((unmap_u(u1, cal.ir1_intrinsics.width), v1));
                }
                let p2 = cal.ir1_to_ir2.transform_point(m.marker.position_mm);
                if let Some((u2, v2)) =
                    scan_cal::geometry::project_point(p2, &cal.ir2_intrinsics, &cal.ir2_distortion)
                {
                    proj2.push((unmap_u(u2, cal.ir2_intrinsics.width), v2));
                }
            }
            let (p_ir1, p_ir2) = if cal.frame_mapping.swap_cameras {
                (&proj2, &proj1)
            } else {
                (&proj1, &proj2)
            };
            let filter_matched =
                |src: &[DetectedBlob], projs: &[(f64, f64)]| -> Vec<DetectedBlob> {
                    src.iter()
                        .copied()
                        .filter(|b| {
                            projs.iter().any(|&(pu, pv)| {
                                let du = b.u - pu;
                                let dv = b.v - pv;
                                du * du + dv * dv <= 4.0 * 4.0
                            })
                        })
                        .collect()
                };
            (
                filter_matched(&blobs, p_ir1),
                filter_matched(&self.last_ir2_blobs, p_ir2),
            )
        } else {
            (Vec::new(), Vec::new())
        };
        let depth_start = Instant::now();
        let (all_pts_mm, all_nir_normals, labeled_laser_pts): (
            Vec<[f64; 3]>,
            Vec<[f64; 3]>,
            Vec<TriangulatedLaserPoint>,
        ) = if let Some((w2, h2, ref g2)) = self.last_ir2_gray {
            if w2 != width || h2 != height {
                return;
            }
            if is_laser_mode {
                // Keep near-field 25..135 mm & far >520 mm phantom planes from poisoning
                // `second_score` disambiguation during active scanning (still allow down to
                // 25 mm when Armed/Idle or when markers indicate the user is very close).
                let laser_z_min = if self.state.device.session_state == ScanSessionState::Scanning
                    && self
                        .state
                        .device
                        .working_distance_mm
                        .is_none_or(|d| d >= 135.0)
                {
                    135.0
                } else {
                    25.0
                };
                let geometry = self.session.as_ref().and_then(|s| s.precision_geometry());
                // The offline joint replay injects samples without a hardware session.
                #[cfg(test)]
                let geometry = if self.session.is_none() && low.is_some() {
                    Some(PrecisionGeometry::JointV1)
                } else {
                    geometry
                };
                let result = match (geometry, low) {
                    (Some(PrecisionGeometry::LinesV2), Some(bits)) => self.pipeline.reconstruct_lines_v2(
                        gray8, g2, bits, width, height, checked_peaks,
                        &mask_ir1, &mask_ir2, cal, laser_z_min, 520.0,
                    ),
                    (Some(PrecisionGeometry::ProfileV3), Some(bits)) => self.pipeline.reconstruct_profile_v3(
                        gray8, g2, bits, width, height, checked_peaks,
                        &mask_ir1, &mask_ir2, cal, laser_z_min, 520.0,
                    ),
                    (Some(PrecisionGeometry::JointV1), Some(bits)) => self.pipeline.reconstruct_joint(
                        gray8, g2, bits, width, height, checked_peaks,
                        &mask_ir1, &mask_ir2, cal, laser_z_min, 520.0,
                    ),
                    _ => (|| {
                        let [mut left, right] = match checked_peaks {
                            Some(peaks) => peaks,
                            None => self.pipeline.extract_stripes_stereo(gray8, g2, width, height)?,
                        };
                        // A precision plane alone does not select an experimental estimator.
                        // Refine wire IR1 before calibration maps the camera roles.
                        if self.state.device.scan_mode == ScanMode::BlueLaser7Line
                            && self.state.device.driver_id == "creality-raptor"
                            && let Some(bits) = low
                        {
                            self.pipeline.refine_ir1_10bit(&mut left, gray8, bits, width, height)?;
                        }
                        if let Some(gap) = &gap {
                            scan_driver::rle::mask_ir1_gap(&mut left, gap);
                        }
                        Ok(scan_cal::triangulate::triangulate_stereo_laser_masked_labeled(
                            &left, &right, &mask_ir1, &mask_ir2, cal, laser_z_min, 520.0,
                        ))
                    })(),
                };
                match result {
                    Ok(labeled) => {
                        #[cfg(test)]
                        if geometry == Some(PrecisionGeometry::JointV1) && low.is_some() {
                            self.joint_stats.0 += 1;
                            self.joint_stats.1 += labeled.len();
                        }
                        let pts = labeled.iter().map(|p| p.point_mm).collect();
                        (pts, Vec::new(), labeled)
                    }
                    Err(e) => {
                        self.state.device.tracking_health = TrackingHealth::Lost;
                        self.state.device.tracking_issue = None;
                        self.state.laser_lines.clear();
                        self.report_error(e);
                        return;
                    }
                }
            } else {
                match self
                    .pipeline
                    .reconstruct_nir_with_normals(gray8, g2, width, height, cal)
                {
                    Ok(frame) => (frame.points, frame.normals, Vec::new()),
                    Err(e) => {
                        self.state.device.tracking_health = TrackingHealth::Lost;
                        self.state.device.tracking_issue = None;
                        self.state.laser_lines.clear();
                        self.report_error(e);
                        return;
                    }
                }
            }
        } else {
            (Vec::new(), Vec::new(), Vec::new())
        };

        self.performance.record(Stage::Depth, depth_start.elapsed());
        let mut z_samples: Vec<f64> = all_pts_mm
            .iter()
            .map(|&p| (cal.scanner_forward_distance_mm(p) - front_offset_mm).max(0.0))
            .collect();
        if z_samples.len() < 15 && !stereo_marker_zs.is_empty() {
            z_samples.extend_from_slice(&stereo_marker_zs);
        }
        let opt_range = self.state.device.capabilities.working_distance_mm;
        let bar_range = self.state.device.capabilities.distance_bar_range_mm;
        // Aggregate marker working-distance advice (reference SDK renders this per
        // marker as TOO_CLOSE/TOO_FAR/NORMAL): median optical marker distance vs
        // the device's optimal range.
        self.state.device.marker_distance_advice =
            marker_distance_advice_from_zs(&stereo_marker_zs, opt_range);
        let telem = if z_samples.len() < 3 || (z_samples.len() < 15 && stereo_marker_zs.is_empty())
        {
            scan_slam::DistanceTelemetry::default()
        } else {
            evaluate_distance_z_range(
                &z_samples,
                [opt_range[0] as f64, opt_range[1] as f64],
                [bar_range[0] as f64, bar_range[1] as f64],
            )
        };
        if let Some(curr) = telem.median_mm {
            self.frames_without_distance = 0;
            self.state.device.working_distance_mm = match self.state.device.working_distance_mm {
                Some(prev) => Some(prev * 0.60 + curr * 0.40),
                None => Some(curr),
            };
            self.state.device.distance_histogram = telem.histogram;
        } else {
            self.frames_without_distance = self.frames_without_distance.saturating_add(1);
            // Detect near-field stereo blind zone (< ~60 mm) when the scanner moves too close
            // to the surface and stereo overlap drops while bright near reflections fill IR1.
            let sample_count = (gray8.len() / 256).max(1) as u64;
            let mean_luma = gray8
                .iter()
                .step_by(256)
                .map(|&b| u64::from(b))
                .sum::<u64>()
                / sample_count;
            let prev = self.state.device.working_distance_mm;
            if prev.is_some_and(|p| p < opt_range[0] + 15.0)
                && mean_luma >= 45
                && self.frames_without_distance <= 15
            {
                self.state.device.working_distance_mm = Some(prev.unwrap().min(95.0));
                self.state.device.distance_histogram = [0.0; 16];
                self.state.device.distance_histogram[0] = 1.0;
            } else if self.frames_without_distance >= 8 {
                // Never stay stuck on a stale green reading when target is lost or out of range
                self.state.device.working_distance_mm = None;
                self.state.device.distance_histogram = [0.0; 16];
            }
        }

        // Preserve the full reconstructed frame BEFORE display/fusion working-volume pruning.
        let archival_frame = self.derived_archive.as_ref().zip(self.capture_pair).map(|(_, (frame_seq, ir2_seq, ir2_us))| {
            if self.state.device.scan_mode == ScanMode::BlueLaser7Line {
                let (frame, laser) = super::capture_session::laser_frame(
                    (frame_seq, timestamp_us), (ir2_seq, ir2_us),
                    &super::capture_session::active_calibration_payload(cal), &labeled_laser_pts,
                );
                return (frame, Some(laser));
            }
            (scan_io::derived::FrameDerived {
                frame_seq,
                timestamp_us,
                pose: [f32::NAN; 12], // explicitly unavailable until registration accepts a pose
                tracking_quality: 0.0,
                points: all_pts_mm.iter().map(|p| p.map(|x| x as f32)).collect(),
                sigmas_mm: Vec::new(), // no calibrated uncertainty source in this pipeline
                normals: if all_nir_normals.len() == all_pts_mm.len() {
                    all_nir_normals.iter().map(|n| n.map(|x| x as f32)).collect()
                } else { Vec::new() },
            }, None)
        });
        // Filter points to the calibrated working volume before registration & TSDF fusion
        // (prevents <155 mm near-field cross-plane ghost reflections and distant desk clutter
        // from polluting TSDF fusion while keeping the red "Too Near" distance gauge intact).
        let (pts_mm, precomputed_normals, filtered_laser_pts) = if is_laser_mode {
            let near_front_mm = f64::from(opt_range[0]).max(155.0);
            let far_front_mm = (f64::from(opt_range[1]) + 60.0).min(460.0);
            let filtered: Vec<TriangulatedLaserPoint> = labeled_laser_pts
                .into_iter()
                .filter(|p| {
                    let front_d = cal.scanner_forward_distance_mm(p.point_mm) - front_offset_mm;
                    (near_front_mm..=far_front_mm).contains(&front_d)
                })
                .collect();
            let pts: Vec<[f64; 3]> = filtered.iter().map(|p| p.point_mm).collect();
            (pts, None, filtered)
        } else {
            let z_lo = (f64::from(opt_range[0]) - 20.0).max(120.0);
            let z_hi = (f64::from(opt_range[1]) + 60.0).min(500.0);
            if all_nir_normals.len() == all_pts_mm.len() {
                let mut f_pts = Vec::with_capacity(all_pts_mm.len());
                let mut f_nrms = Vec::with_capacity(all_nir_normals.len());
                for (p, n) in all_pts_mm.into_iter().zip(all_nir_normals) {
                    if (z_lo..=z_hi).contains(&p[2]) {
                        f_pts.push(p);
                        f_nrms.push(n);
                    }
                }
                (f_pts, Some(f_nrms), Vec::new())
            } else {
                let f_pts: Vec<[f64; 3]> = all_pts_mm
                    .into_iter()
                    .filter(|p| (z_lo..=z_hi).contains(&p[2]))
                    .collect();
                (f_pts, None, Vec::new())
            }
        };

        self.last_reg_points = pts_mm.len();

        let look_dist_mm = self
            .state
            .device
            .working_distance_mm
            .map(|d| f64::from(d + self.state.device.capabilities.optical_to_front_mm))
            .unwrap_or(275.0)
            .clamp(120.0, 500.0);

        if is_laser_mode {
            self.laser_profile.line_mask = if self.state.device.scan_mode == ScanMode::BlueLaser7Line {
                self.state.device.blue_line_mask
            } else { 0x7f };
            self.laser_profile.update(&filtered_laser_pts, height);
        }

        let rgb_max_age = self.pipeline.profile.quirks.rgb_max_age_us;
        let mut colors = self
            .rgb_keyframe
            .as_ref()
            .filter(|f| f.timestamp_us.abs_diff(timestamp_us) <= rgb_max_age)
            .map(|f| {
                scan_cal::texture::sample_rgb_for_ir1_points(
                    &pts_mm,
                    &f.rgb8,
                    f.width,
                    f.height,
                    cal,
                    [200, 210, 220],
                )
            });

        // Armed/Paused: laser + distance bar + markers stay live for aiming, but do NOT capture points
        if self.state.device.session_state != ScanSessionState::Scanning
            || timestamp_us < self.capture_after_us
        {
            if let (Some((frame, laser)), Some(archive)) = (archival_frame, &mut self.derived_archive)
                && let Err(e) = archive.submit(frame, laser)
            {
                self.capture_failure = Some(format!("derived archive failed: {e}"));
            }
            if self.is_armed_preview {
                let armed_pose = self
                    .current_marker_pose
                    .or_else(|| self.registration.pose());
                let origin = self.world_origin_mm.unwrap_or([66.8, 0.0, 275.0]);
                let cal_clone = self.calibration.clone();
                let world_rot = if armed_pose.is_some() {
                    self.world_rot()
                } else {
                    let r_rel = self.current_imu_rel_rot();
                    mat3_mul(&self.gravity_rot, &r_rel)
                };
                if let Some(ref cal) = cal_clone {
                    self.state.laser_lines = build_laser_line_segments(
                        &self.laser_profile,
                        cal,
                        is_laser_mode,
                        look_dist_mm,
                        armed_pose,
                        &world_rot,
                        origin,
                    );
                }
            } else {
                self.state.laser_lines.clear();
                self.laser_profile.clear();
            }
            return;
        }

        self.frame_index += 1;
        if let Some((matched, seen, rms)) = relock && let Some(pose) = self.current_marker_pose {
            let check = self.hybrid.check_pose(&pts_mm, pose);
            self.state.device.hybrid_checks += u64::from(check.is_some());
            if check == Some(false) {
                self.state.device.hybrid_vetoes += 1;
                self.current_marker_pose = None;
                self.last_marker_timestamp = None;
                marker_rms_mm = None;
                self.visible_marker_indices.clear();
                self.sync_persistent_markers_to_state();
            } else {
                push_log(&mut self.state, &mut self.events, LogLevel::Info,
                    format!("Tracking relocalized ({matched} / {seen} visible markers matched, RMS {rms:.2} mm, surface {check:?})"));
            }
        }
        let marker_pose = self.current_marker_pose.filter(|_| {
            self.last_marker_timestamp
                .is_some_and(|t| if hybrid { fresh_marker_pose } else { timestamp_us >= t && timestamp_us - t <= 40_000 })
        });
        let registration_start = Instant::now();
        let compute_normals =
            !is_laser_mode || self.state.device.tracking_mode != TrackingMode::Marker;
        let r_rel_now = self.current_imu_rel_rot();
        let imu_turn = self.last_reg_imu_rot
            .filter(|_| self.imu.is_initialized() && self.last_imu_ts_us.is_some())
            .map(|prev| pose_guard::angle(prev, r_rel_now));
        let ir1_intr = self.calibration.as_ref().map(|c| c.ir1_intrinsics);
        let texture_pose = if marker_pose.is_none()
            && self.state.device.tracking_mode == TrackingMode::Texture
            && let Some(intr) = ir1_intr
        {
            self.texture_tracker
                .estimate_pose(gray8, width, height, &pts_mm, &intr)
        } else {
            None
        };
        let imu_prior_pose = if texture_pose.is_some() {
            texture_pose
        } else if marker_pose.is_none()
            && let (Some(prev_pose), Some(r_prev)) =
                (self.registration.last_pose(), self.last_reg_imu_rot)
        {
            // Relative CAD rotation `d_cad = r_prev^T * r_curr`, conjugated by diag(1, -1, -1)
            // into optical camera coordinates so ICP starts pre-aligned to scanner rotation.
            let d_cad = mat3_transpose_mul(&r_prev, &r_rel_now);
            let s = [1.0, -1.0, -1.0];
            let mut d_opt = [[0.0f64; 3]; 3];
            for i in 0..3 {
                for j in 0..3 {
                    d_opt[i][j] = s[i] * s[j] * d_cad[i][j];
                }
            }
            Some(Pose3 {
                r: mat3_mul(&prev_pose.r, &d_opt),
                t: prev_pose.t,
            })
        } else {
            None
        };
        // A bridge is a geometrically estimated pose, never a marker measurement.
        // Do not renew the marker timestamp, learn anchors or re-seed from it.
        let bridge = if hybrid && marker_pose.is_none() && self.state.device.tracking_health != TrackingHealth::Lost
            && let Some(prior) = imu_prior_pose.or(self.registration.pose())
            && let Some(sized) = &frame_stereo_markers && sized.len() >= 2 {
            let obs: Vec<_> = sized.iter().map(|m| m.marker.position_mm).collect();
            let ds: Vec<_> = sized.iter().map(|m| m.marker.diameter_mm).collect();
            self.hybrid.bridge(timestamp_us, &pts_mm, prior, &self.marker_map, &obs, &ds)
        } else { None };
        let registered = self.registration.register_with_prior_and_normals(
            &pts_mm,
            precomputed_normals.as_deref(),
            marker_pose.or(bridge),
            imu_prior_pose,
            self.state.device.tracking_mode == TrackingMode::Marker,
            compute_normals,
        );
        self.performance
            .record(Stage::Registration, registration_start.elapsed());
        if hybrid && let Some(reg) = &registered {
            if bridge.is_some() {
                self.state.device.hybrid_bridges += 1;
                self.current_marker_pose = None;
                self.visible_marker_indices.clear();
                self.sync_persistent_markers_to_state();
            } else if strong_anchor {
                self.hybrid.anchor(timestamp_us, &pts_mm, reg.pose);
            }
        }
        if let Some((mut frame, mut laser)) = archival_frame {
            if let Some(reg) = &registered {
                // Match the exact optical -> CAD fusion transform below, including
                // the first accepted frame's IMU rotation, axis flip and world origin.
                let world_rot = mat3_mul(&self.gravity_rot, &self.scan_start_rot.unwrap_or(r_rel_now));
                let origin = self.world_origin_mm.unwrap_or([0.0; 3]);
                for col in 0..3 {
                    let column = mat3_mul_vec(&world_rot, [reg.pose.r[0][col], -reg.pose.r[1][col], -reg.pose.r[2][col]]);
                    for (row, value) in column.into_iter().enumerate() { frame.pose[col * 3 + row] = value as f32; }
                }
                let translation = mat3_mul_vec(&world_rot, [reg.pose.t[0] - origin[0], -(reg.pose.t[1] - origin[1]), -(reg.pose.t[2] - origin[2])]);
                for (row, value) in translation.into_iter().enumerate() { frame.pose[9 + row] = value as f32; }
                // Binary registration acceptance, not a fabricated statistical confidence.
                frame.tracking_quality = 1.0;
                if let Some(laser) = &mut laser {
                    use scan_io::derived::Registration;
                    laser.registration = if marker_pose.is_some() { Registration::Marker } else { Registration::Geometry };
                }
            }
            if let Some(archive) = &mut self.derived_archive {
                if let Err(e) = archive.submit(frame, laser) {
                    self.capture_failure = Some(format!("derived archive failed: {e}"));
                }
            }
        }
        // An isolated empty exposure or a gap in delivery is not evidence
        // that the emitter needs another mid-stream control transaction.
        let sustained_empty = if pts_mm.is_empty() && is_laser_mode
            && self.state.device.laser_enabled
            && self.state.device.session_state == ScanSessionState::Scanning
        {
            let start = self.empty_laser_window
                .filter(|&(_, prev)| (1..=100_000).contains(&timestamp_us.saturating_sub(prev)))
                .map_or(timestamp_us, |(first, _)| first);
            self.empty_laser_window = Some((start, timestamp_us));
            timestamp_us.saturating_sub(start) >= 500_000
        } else {
            self.empty_laser_window = None;
            false
        };
        let Some(registered) = registered else {

            // Emitter-loss / stuck-gain self-heal: pts=0 while the app believes the laser
            // is on has two known causes: (a) emitter state silently lost (stream restart
            // drops the session and its Drop shuts emitters down), (b) the AE ramped the
            // GAIN into the laser-line destruction zone (≥ ~6000 drowns the thin lines —
            // depth returns 0 points). Re-assert emitters; when the gain sits in the
            // destruction zone, reset gain to the proven 1000 baseline and KEEP exposure —
            // 3000 µs/gain 1000 is the scene's working point (175 pts live).
            //
            // SKIP for 15 s after any stream resync: (1) the resync restarts the session
            // with the full emitter state already applied, so a re-assert is redundant;
            // (2) a pts=0 window right after STREAMON is transient garbage frames, not
            // emitter loss; (3) the mid-stream emitter writes themselves can trigger the
            // next IR1 DMA wrap — re-asserting in the wrap-aftermath would create a
            // wrap→heal→wrap cascade (observed live, FW 1.5.9, 2026-12-20).
            let recent_resync = self
                .last_ir1_resync_at
                .is_some_and(|t| t.elapsed() < Duration::from_secs(15));
            if sustained_empty && !recent_resync
                && timestamp_us.saturating_sub(self.last_emitter_reassert_us) >= 10_000_000
            {
                self.last_emitter_reassert_us = timestamp_us;
                let expo_us = self.state.device.exposure_us;
                let old_gain = self.state.device.gain;
                let mut gain = old_gain;
                let mut note = "laser re-asserted".to_string();
                if gain >= 6000 {
                    gain = 1000;
                    note = format!(
                        "laser re-asserted; gain reset queued (1000, was {old_gain}), exposure kept at {expo_us}us"
                    );
                }
                if let Some(sess) = &self.session {
                    // Minimal mid-stream footprint: only the laser-specific props
                    // (V14 enable + strobe + blue-laser mode), NOT the full emitter
                    // batch (LED/emitter-enable writes mid-stream can trigger wraps).
                    let result = sess.set_laser_enabled(true)
                        .and_then(|_| if sess.fixed_laser_drive() { Ok(()) } else { sess.set_exposure_us(expo_us) })
                        .and_then(|_| sess.set_gain(gain));
                    let (level, message) = match result {
                        Ok(()) => {
                            self.state.device.gain = gain;
                            (LogLevel::Warn, format!("No laser points in frame — self-heal: {note}"))
                        }
                        Err(e) => (LogLevel::Error, format!("Laser recovery failed: {e}")),
                    };
                    push_log(&mut self.state, &mut self.events, level, message);
                }
            }
            // In Marker tracking mode, a valid 6-DoF `marker_pose` means camera tracking IS
            // locked — do NOT declare TrackingHealth::Lost or wipe `current_marker_pose` just
            // because the current frame had few/no laser points on a dark surface!
            if self.state.device.tracking_mode == TrackingMode::Marker
                && let Some(mp) = marker_pose
            {
                self.consecutive_reg_failures = 0;
                self.reloc.reset();
                let was_not_locked = self.state.device.tracking_health != TrackingHealth::Locked;
                self.state.device.tracking_health = TrackingHealth::Locked;
                // Clear the PulsatingGreen "searching" hint once tracking is locked again —
                // the ring must never stay in search-state visuals after a successful lock.
                if was_not_locked && let Some(sess) = &self.session {
                    let _ = sess.set_led_level(1); // StaticBlue: locked
                }
                let world_rot = self.world_rot();
                let origin = self.world_origin_mm.unwrap_or([0.0; 3]);
                if let Some(ref cal) = self.calibration {
                    self.state.laser_lines = build_laser_line_segments(
                        &self.laser_profile,
                        cal,
                        is_laser_mode,
                        look_dist_mm,
                        Some(mp),
                        &world_rot,
                        origin,
                    );
                }
                return;
            }
            self.consecutive_reg_failures = self.consecutive_reg_failures.saturating_add(1);
            // Surface the specific registration failure as a user-facing tracking
            // issue (reference SDK OBScanTrackingStatus taxonomy). An empty cloud
            // from a valid non-marker frame means the scene has no texture for
            // ZNCC to match — a distinct, actionable reason.
            self.state.device.tracking_issue = match self.registration.last_failure() {
                Some(RegistrationFailure::Markerless) => Some(TrackingIssue::Markerless),
                Some(RegistrationFailure::AmbiguousPlane) => Some(TrackingIssue::AmbiguousPlane),
                Some(RegistrationFailure::MovingTooFast) => Some(TrackingIssue::MovingTooFast),
                Some(RegistrationFailure::InsufficientPoints) => {
                    if pts_mm.is_empty() && self.state.device.tracking_mode != TrackingMode::Marker
                    {
                        Some(TrackingIssue::Textureless)
                    } else {
                        Some(TrackingIssue::InsufficientPoints)
                    }
                }
                // Unspecified failure (e.g. keyframe relocalization miss, bad-fit
                // RMS): the error log or generic banner already covers it.
                None => None,
            };
            let acquiring_markers = self.state.device.tracking_mode == TrackingMode::Marker
                && self.marker_map.is_empty();
            let lost_threshold = if acquiring_markers { 10 } else { 15 };
            let prev_health = self.state.device.tracking_health;
            self.state.device.tracking_health = if self.consecutive_reg_failures >= lost_threshold {
                self.current_marker_pose = None;
                self.registration.clear_pose();
                // Do NOT clear pending markers while acquiring the initial seed map — otherwise
                // once `consecutive_reg_failures >= lost_threshold` every subsequent frame wipes
                // `pending` after count=1 and the scan can never seed until restarted!
                if !acquiring_markers {
                    self.marker_map.clear_pending();
                }
                self.visible_marker_indices.clear();
                self.sync_persistent_markers_to_state();
                self.state.laser_lines.clear();
                self.laser_profile.clear();
                if prev_health != TrackingHealth::Lost {
                    let message = if self.state.device.tracking_mode == TrackingMode::Marker {
                        let seen = frame_stereo_markers.as_ref().map_or(0, Vec::len);
                        let needed = if self.marker_map.len() >= 4 { 4 } else { 3 };
                        format!("Tracking: keine sichere Pose ({seen} Stereomarker, {} Kartenmarker). Mindestens {needed} passende Marker ins Bild nehmen. Keine Fusion bis zur Bestätigung.", self.marker_map.len())
                    } else {
                        format!("Tracking: Registrierung verloren ({} Punkte). Zur letzten erfassten Fläche zurückkehren.", pts_mm.len())
                    };
                    push_log(&mut self.state, &mut self.events, LogLevel::Warn, message);
                }
                if prev_health != TrackingHealth::Lost
                    && let Some(ref sess) = self.session
                {
                    let _ = sess.set_led_level(6); // FlashingRed: tracking lost
                }
                TrackingHealth::Lost
            } else {
                TrackingHealth::Degraded
            };
            return;
        };
        self.consecutive_reg_failures = 0;
        self.state.device.tracking_issue = None;
        self.reloc.reset();
        let was_lost = self.state.device.tracking_health == TrackingHealth::Lost;
        if self.state.device.tracking_health != TrackingHealth::Locked
            && let Some(ref sess) = self.session
        {
            let led = if is_laser_mode { 1 } else { 2 }; // StaticBlue / StaticLightBlue
            let _ = sess.set_led_level(led);
        }
        self.state.device.tracking_health = TrackingHealth::Locked;
        let r_rel = r_rel_now;
        self.last_reg_imu_rot = Some(r_rel);
        self.scan_start_rot.get_or_insert(r_rel);
        if self.state.device.tracking_mode == TrackingMode::Texture
            && let Some(ref cal) = self.calibration
        {
            self.texture_tracker.update_reference(
                gray8,
                width,
                height,
                &pts_mm,
                &cal.ir1_intrinsics,
                registered.pose,
            );
        }
        let world_rot = self.world_rot();
        let origin = self.world_origin_mm.unwrap_or([0.0; 3]);
        if let Some(ref cal) = self.calibration {
            self.state.laser_lines = build_laser_line_segments(
                &self.laser_profile,
                cal,
                is_laser_mode,
                look_dist_mm,
                Some(registered.pose),
                &world_rot,
                origin,
            );
        }
        // Skip TSDF fusion on the very first frame after relocalization (matches CrealityScan's
        // reloc-frame skip rule) so transient reloc jitter never bakes ghost double-shells.
        if was_lost {
            return;
        }
        // Low-confidence marker fit gate: in the degraded rotated-incidence regime a
        // poisoned nearest-greedy assignment can pass the per-frame gates and fuse the
        // object a second time at a displaced position ("double object below the table",
        // live turntable session on FW 1.5.9). While the latest marker fit is weak
        // (minority match or inflated RMS), skip TSDF integration — tracking keeps
        // running, only the fusion is held back until a confident fit returns.
        if self.state.device.tracking_mode == TrackingMode::Marker && self.last_marker_fit_weak {
            return;
        }
        let cam_world = {
            let c = registered.pose.transform_point([0.0, 0.0, 0.0]);
            mat3_mul_vec(
                &world_rot,
                [c[0] - origin[0], -(c[1] - origin[1]), -(c[2] - origin[2])],
            )
        };
        if let Some(sized) = frame_stereo_markers {
            for m in sized {
                let p_reg = registered.pose.transform_point(m.marker.position_mm);
                let center_mm = mat3_mul_vec(
                    &world_rot,
                    [
                        p_reg[0] - origin[0],
                        -(p_reg[1] - origin[1]),
                        -(p_reg[2] - origin[2]),
                    ],
                );
                let vx = cam_world[0] - center_mm[0];
                let vy = cam_world[1] - center_mm[1];
                let vz = cam_world[2] - center_mm[2];
                let len = (vx * vx + vy * vy + vz * vz).sqrt().max(1e-6);
                let normal = [vx / len, vy / len, vz / len];
                if let Some(existing) = self.observed_marker_holes.iter_mut().find(|h| {
                    let dx = h.center_mm[0] - center_mm[0];
                    let dy = h.center_mm[1] - center_mm[1];
                    let dz = h.center_mm[2] - center_mm[2];
                    dx * dx + dy * dy + dz * dz < 3.0 * 3.0
                }) {
                    for k in 0..3 {
                        existing.center_mm[k] = existing.center_mm[k] * 0.8 + center_mm[k] * 0.2;
                        existing.normal[k] = existing.normal[k] * 0.8 + normal[k] * 0.2;
                    }
                    let nlen = (existing.normal[0] * existing.normal[0]
                        + existing.normal[1] * existing.normal[1]
                        + existing.normal[2] * existing.normal[2])
                        .sqrt()
                        .max(1e-6);
                    for n in &mut existing.normal {
                        *n /= nlen;
                    }
                    existing.inner_diameter_mm =
                        existing.inner_diameter_mm * 0.8 + m.marker.diameter_mm * 0.2;
                } else if self.observed_marker_holes.len() < 512 {
                    self.observed_marker_holes.push(MarkerHole {
                        center_mm,
                        normal,
                        inner_diameter_mm: m.marker.diameter_mm,
                    });
                }
            }
        }
        let mut points = Vec::with_capacity(pts_mm.len());
        let mut normals = Vec::with_capacity(pts_mm.len());
        let mut view_dirs = Vec::with_capacity(pts_mm.len());
        let mut line_ids = (self.state.device.scan_mode == ScanMode::BlueLaser7Line)
            .then(|| Vec::with_capacity(pts_mm.len()));
        // Keep the full stereo evidence for registration, AE and the raw archive.
        // Apply the software selection only at the fusion boundary.
        for (idx, p) in pts_mm.iter().enumerate() {
            if is_laser_mode && !self.laser_profile.includes(filtered_laser_pts[idx].plane_index) {
                continue;
            }
            if let Some(ids) = &mut line_ids { ids.push(filtered_laser_pts[idx].plane_index); }
            if let Some(rgb) = &mut colors {
                rgb[points.len()] = rgb[idx];
            }
            let p_reg = registered.pose.transform_point(*p);
            let pw = mat3_mul_vec(
                &world_rot,
                [
                    p_reg[0] - origin[0],
                    -(p_reg[1] - origin[1]),
                    -(p_reg[2] - origin[2]),
                ],
            );
            // For 7-line laser frames, project SDF along the noise-free camera viewing ray
            // instead of rank-deficient 1D stripe PCA normals, eliminating flat-surface ripples.
            let nw = if is_laser_mode {
                let vx = cam_world[0] - pw[0];
                let vy = cam_world[1] - pw[1];
                let vz = cam_world[2] - pw[2];
                let len = (vx * vx + vy * vy + vz * vz).sqrt().max(1e-6);
                [vx / len, vy / len, vz / len]
            } else {
                let n = registered
                    .normals
                    .get(idx)
                    .copied()
                    .unwrap_or([0.0, 0.0, -1.0]);
                let n_reg = registered.pose.transform_normal(n);
                mat3_mul_vec(&world_rot, [n_reg[0], -n_reg[1], -n_reg[2]])
            };
            // Sensor-to-surface viewing ray feeds per-voxel view-direction diversity,
            // used later by quality-adaptive meshing (grazing single-view voxels are
            // down-weighted, well-covered multi-view voxels keep their detail).
            let vx = cam_world[0] - pw[0];
            let vy = cam_world[1] - pw[1];
            let vz = cam_world[2] - pw[2];
            let vlen = (vx * vx + vy * vy + vz * vz).sqrt().max(1e-6);
            view_dirs.push([vx / vlen, vy / vlen, vz / vlen]);
            points.push(pw);
            normals.push(nw);
        }
        if points.is_empty() { return; }
        if let Some(rgb) = &mut colors { rgb.truncate(points.len()); }
        if self.state.device.memory_blocked {
            self.warn_volume_gap();
            return;
        }
        let (min_weight, min_obs_frames, _) = self.surface_thresholds();
        if self.capture_stop.pending() { return; }
        let marker_holes = self.current_marker_holes();
        if self.resuming && (self.visible_marker_indices.len()<4 || self.last_marker_fit_weak || marker_pose.is_none()) {return;}
        let mut timeline = self.stamp(timestamp_us, &marker_holes);
        if let (Some(stamp), Some(mut ids)) = (&mut timeline, line_ids) {
            ids.truncate(points.len());
            let mut pose = [0.; 12];
            let r = registered.pose.r;
            for col in 0..3 {
                let axis = mat3_mul_vec(&world_rot, [r[0][col], -r[1][col], -r[2][col]]);
                pose[3*col..3*col+3].copy_from_slice(&axis);
            }
            pose[9..].copy_from_slice(&cam_world);
            let d = crate::timeline::LaserDetail { pose, marker_rms_mm, ids };
            if d.valid(points.len()) {
                stamp.laser = Some(Box::new(d));
            } else {
                push_log(&mut self.state, &mut self.events, LogLevel::Warn,
                    "Laser+: ungültige Zuordnung, Messschritt ohne Zusatzdaten.");
            }
        }
        if !self.fusion.try_integrate(IntegrateJob {
            check_marker_pose: marker_pose.is_some() && !self.resuming && !was_lost
                && self.state.device.tracking_mode == TrackingMode::Marker,
            imu_turn,
            timeline,
            manual_mode: self.state.device.manual_mode,
            detail_active: self.state.device.detail_active,
            points,
            normals,
            colors,
            view_dirs: Some(view_dirs),
            marker_holes,
            truncation_voxels: self.pipeline.profile.tsdf.truncation_voxels,
            frame_index: self.frame_index,
            noise: self.state.device.noise_filter,
            budget_mib: Some(self.state.device.volume_budget_mb),
            min_weight,
            min_obs_frames,
            max_voxels: self.pipeline.profile.tsdf.max_voxels,
        }) {
            self.state.device.skipped_fusion += 1;
            self.report_error("Messung nicht integriert / Measurement not integrated".into());
            self.pause_for_fusion_pressure();
        } else if self.fusion.near_limit() {
            self.pause_for_fusion_pressure();
        }
        self.poll_fusion_updates();
    }

    fn pause_for_fusion_pressure(&mut self) {
        if self.state.device.session_state != ScanSessionState::Scanning {
            return;
        }
        if let Err(e) = self.pause_to_armed_for(SessionReason::QueueOverflow) {
            self.capture_failure = Some(format!("Fusion pause failed: {e}"));
            let stop = self.send_inner(UiCommand::Capture(CaptureCmd::StopScan));
            self.report_error(format!("Fusionspuffer / fusion buffer: {e}; Stop: {stop:?}"));
            return;
        }
        push_log(&mut self.state, &mut self.events, LogLevel::Warn,
            "Fusionspuffer ausgelastet: pausiert. Nach Abschluss der Fusion fortsetzen. / Fusion backlog: paused. Resume after fusion finishes.");
    }
}

const LASER_PROFILE_BINS: usize = 32;
const MAX_LASER_PLANES: usize = 16;

#[derive(Debug, Clone, Copy, Default)]
struct LaserBinState {
    z_mm: f64,
    confidence: f32,
}

/// Temporally smoothed 1D depth profile per calibrated laser plane so live 3D laser lines
/// drape smoothly over the surface without popping, breaking into dashes, or flickering.
#[derive(Debug, Clone)]
struct LaserProfileState {
    line_mask: u8,
    bins: [[LaserBinState; LASER_PROFILE_BINS]; MAX_LASER_PLANES],
}

impl Default for LaserProfileState {
    fn default() -> Self {
        Self {
            line_mask: 0x7f,
            bins: [[LaserBinState::default(); LASER_PROFILE_BINS]; MAX_LASER_PLANES],
        }
    }
}

impl LaserProfileState {
    fn includes(&self, plane: u8) -> bool {
        self.line_mask == 0x7f || (plane < 7 && self.line_mask & (1 << plane) != 0)
    }

    fn clear(&mut self) {
        self.bins = [[LaserBinState::default(); LASER_PROFILE_BINS]; MAX_LASER_PLANES];
    }

    fn update(&mut self, labeled_pts: &[TriangulatedLaserPoint], img_height: u32) {
        let h = img_height.max(1) as f64;
        let v_min = 0.08 * h;
        let v_span = (0.84 * h).max(1.0);

        let mut sums = [[0.0f64; LASER_PROFILE_BINS]; MAX_LASER_PLANES];
        let mut counts = [[0u32; LASER_PROFILE_BINS]; MAX_LASER_PLANES];

        for p in labeled_pts {
            let plane_idx = p.plane_index as usize;
            if plane_idx >= MAX_LASER_PLANES {
                continue;
            }
            let t = ((p.row as f64 - v_min) / v_span).clamp(0.0, 1.0);
            let bin = ((t * (LASER_PROFILE_BINS - 1) as f64).round() as usize)
                .min(LASER_PROFILE_BINS - 1);
            sums[plane_idx][bin] += p.point_mm[2];
            counts[plane_idx][bin] += 1;
        }

        for p in 0..MAX_LASER_PLANES {
            for b in 0..LASER_PROFILE_BINS {
                let state = &mut self.bins[p][b];
                if counts[p][b] > 0 {
                    let mean_z = sums[p][b] / f64::from(counts[p][b]);
                    if state.confidence > 0.1 && (mean_z - state.z_mm).abs() <= 20.0 {
                        state.z_mm = state.z_mm * 0.60 + mean_z * 0.40;
                        state.confidence = (state.confidence + 0.55).min(1.0);
                    } else {
                        state.z_mm = mean_z;
                        state.confidence = (state.confidence + 0.55).min(1.0);
                    }
                } else {
                    state.confidence *= 0.82;
                    if state.confidence < 0.05 {
                        state.confidence = 0.0;
                    }
                }
            }
        }
    }
}

/// Build world-space 3D laser stripe polylines from the temporally smoothed per-plane profile
/// (or a translucent cyan aiming reticle in NIR mode) so the operator always sees steady,
/// continuous aiming lines in the 3D viewport.
fn build_laser_line_segments(
    profile: &LaserProfileState,
    cal: &ScannerCalibration,
    is_laser_mode: bool,
    look_dist_mm: f64,
    pose: Option<Pose3>,
    world_rot: &[[f64; 3]; 3],
    origin: [f64; 3],
) -> Vec<LaserLineSegment> {
    let to_world = |p_ir1: [f64; 3]| -> [f32; 3] {
        let reg = match pose {
            Some(p) => p.transform_point(p_ir1),
            None => p_ir1,
        };
        let local = [
            reg[0] - origin[0],
            -(reg[1] - origin[1]),
            -(reg[2] - origin[2]),
        ];
        let w = mat3_mul_vec(world_rot, local);
        [w[0] as f32, w[1] as f32, w[2] as f32]
    };

    let dist_mm = |a: [f32; 3], b: [f32; 3]| -> f32 {
        let dx = a[0] - b[0];
        let dy = a[1] - b[1];
        let dz = a[2] - b[2];
        (dx * dx + dy * dy + dz * dz).sqrt()
    };

    let mut segments = Vec::new();
    if is_laser_mode {
        const MAX_JUMP_MM: f32 = 28.0;
        let fy = cal.ir1_intrinsics.fy.max(100.0);
        let h = cal.ir1_intrinsics.height.max(100) as f64;
        let cy = cal.ir1_intrinsics.cy;

        for plane in &cal.laser_planes {
            if !profile.includes(plane.index) || plane.a.abs() <= 1e-6 {
                continue;
            }
            let p_idx = plane.index as usize;
            let raw = if p_idx < MAX_LASER_PLANES {
                profile.bins[p_idx]
            } else {
                [LaserBinState::default(); LASER_PROFILE_BINS]
            };

            let mut bin_z = [look_dist_mm; LASER_PROFILE_BINS];
            let mut bin_conf = [0.0f32; LASER_PROFILE_BINS];
            for b in 0..LASER_PROFILE_BINS {
                if raw[b].confidence >= 0.15 {
                    bin_z[b] = raw[b].z_mm;
                    bin_conf[b] = raw[b].confidence;
                }
            }

            // Reject isolated 1-bin floating wrong-plane specular spikes that jump > 22 mm from
            // both neighboring bins (prevents stray blue specks flickering high above the surface).
            let orig_z = bin_z;
            let orig_c = bin_conf;
            for b in 0..LASER_PROFILE_BINS {
                if orig_c[b] < 0.15 {
                    continue;
                }
                let left_ok =
                    b > 0 && orig_c[b - 1] >= 0.15 && (orig_z[b] - orig_z[b - 1]).abs() <= 22.0;
                let right_ok = b + 1 < LASER_PROFILE_BINS
                    && orig_c[b + 1] >= 0.15
                    && (orig_z[b] - orig_z[b + 1]).abs() <= 22.0;
                if !left_ok && !right_ok {
                    bin_conf[b] = 0.0;
                    bin_z[b] = look_dist_mm;
                }
            }

            // Bridge short dropouts (<= 4 bins, e.g. marker holes or dark patches) smoothly
            // when both sides sit on a continuous surface (within 20 mm).
            let mut b = 0;
            while b < LASER_PROFILE_BINS {
                if bin_conf[b] < 0.15 {
                    let start = b;
                    while b < LASER_PROFILE_BINS && bin_conf[b] < 0.15 {
                        b += 1;
                    }
                    let gap_len = b - start;
                    if start > 0 && b < LASER_PROFILE_BINS && gap_len <= 4 {
                        let z0 = bin_z[start - 1];
                        let z1 = bin_z[b];
                        let c0 = bin_conf[start - 1];
                        let c1 = bin_conf[b];
                        if (z1 - z0).abs() <= 20.0 {
                            for (k, i) in (start..b).enumerate() {
                                let t = (k + 1) as f64 / (gap_len + 1) as f64;
                                bin_z[i] = z0 + (z1 - z0) * t;
                                bin_conf[i] = (c0 + (c1 - c0) * t as f32) * 0.85;
                            }
                        }
                    }
                } else {
                    b += 1;
                }
            }

            let mut prev: Option<([f32; 3], f32)> = None;
            for idx in 0..LASER_PROFILE_BINS {
                let t = idx as f64 / (LASER_PROFILE_BINS - 1) as f64;
                let v = (0.08 + 0.84 * t) * h;
                let z = bin_z[idx];
                let y = (v - cy) / fy * z;
                let x = -(plane.b * y + plane.c * z + plane.d + plane.cy2 * y * y) / plane.a;
                let cur_w = to_world([x, y, z]);
                let cur_c = bin_conf[idx];
                if let Some((pw, pc)) = prev
                    && dist_mm(pw, cur_w) <= MAX_JUMP_MM
                {
                    let c = 0.5 * (pc + cur_c);
                    segments.push(LaserLineSegment {
                        start_mm: pw,
                        end_mm: cur_w,
                        color: [0.12, 0.56 + 0.18 * c, 1.0, 0.34 + 0.62 * c],
                    });
                }
                prev = Some((cur_w, cur_c));
            }
        }
    } else {
        // NIR structured light mode: draw translucent cyan brackets matching the actual rectified
        // stereo overlap FOV at `look_dist_mm` so markers inside stereo range stay inside the frame.
        const NIR_COLOR: [f32; 4] = [0.20, 0.82, 0.96, 0.55];
        let (x_l, x_r, y_t, y_b) = nir_stereo_overlap_bounds(cal, look_dist_mm);
        let x_c = 0.5 * (x_l + x_r);
        let y_c = 0.5 * (y_t + y_b);
        let arm_x = (x_r - x_l) * 0.14;
        let arm_y = (y_b - y_t) * 0.14;
        let cross = (x_r - x_l).min(y_b - y_t) * 0.05;

        let pairs = [
            // Top-left corner
            ([x_l, y_t, look_dist_mm], [x_l + arm_x, y_t, look_dist_mm]),
            ([x_l, y_t, look_dist_mm], [x_l, y_t + arm_y, look_dist_mm]),
            // Top-right corner
            ([x_r, y_t, look_dist_mm], [x_r - arm_x, y_t, look_dist_mm]),
            ([x_r, y_t, look_dist_mm], [x_r, y_t + arm_y, look_dist_mm]),
            // Bottom-left corner
            ([x_l, y_b, look_dist_mm], [x_l + arm_x, y_b, look_dist_mm]),
            ([x_l, y_b, look_dist_mm], [x_l, y_b - arm_y, look_dist_mm]),
            // Bottom-right corner
            ([x_r, y_b, look_dist_mm], [x_r - arm_x, y_b, look_dist_mm]),
            ([x_r, y_b, look_dist_mm], [x_r, y_b - arm_y, look_dist_mm]),
            // Center crosshair
            (
                [x_c - cross, y_c, look_dist_mm],
                [x_c + cross, y_c, look_dist_mm],
            ),
            (
                [x_c, y_c - cross, look_dist_mm],
                [x_c, y_c + cross, look_dist_mm],
            ),
        ];
        for (a, b) in pairs {
            segments.push(LaserLineSegment {
                start_mm: to_world(a),
                end_mm: to_world(b),
                color: NIR_COLOR,
            });
        }
    }

    segments
}

/// Compute the rectified NIR stereo-overlap bounds `(x_left, x_right, y_top, y_bottom)` in mm
/// in the IR1 optical frame at depth `z_mm`.
fn nir_stereo_overlap_bounds(cal: &ScannerCalibration, z_mm: f64) -> (f64, f64, f64, f64) {
    let fx1 = cal.ir1_intrinsics.fx.max(100.0);
    let fy1 = cal.ir1_intrinsics.fy.max(100.0);
    let w1 = cal.ir1_intrinsics.width.max(100) as f64;
    let h1 = cal.ir1_intrinsics.height.max(100) as f64;
    let cx1 = cal.ir1_intrinsics.cx;
    let cy1 = cal.ir1_intrinsics.cy;

    let x1_l = -cx1 / fx1 * z_mm;
    let x1_r = (w1 - cx1) / fx1 * z_mm;
    let y_t = -cy1 / fy1 * z_mm;
    let y_b = (h1 - cy1) / fy1 * z_mm;

    let baseline = -cal.ir1_to_ir2.translation[0];
    if baseline > 1.0 && cal.ir2_intrinsics.fx > 100.0 && cal.ir2_intrinsics.width >= 100 {
        let fx2 = cal.ir2_intrinsics.fx;
        let w2 = cal.ir2_intrinsics.width as f64;
        let cx2 = cal.ir2_intrinsics.cx;
        let x2_l = -cx2 / fx2 * z_mm + baseline;
        let x2_r = (w2 - cx2) / fx2 * z_mm + baseline;
        let x_l = x1_l.max(x2_l);
        let x_r = x1_r.min(x2_r);
        if x_r > x_l + 10.0 {
            return (x_l, x_r, y_t, y_b);
        }
    }
    (x1_l, x1_r, y_t, y_b)
}

/// Convert 2D retro-reflective blobs from `detect_retro_markers` into 2D+3D `DetectedMarker`s
/// with per-marker optical depth (mm) for Red (<150 mm) / Green (150–400 mm) / Blue (>400 mm) overlays.
#[allow(clippy::too_many_arguments)]
/// Blob centroids as (u, v) pairs for [`BlobTrackSet::update`].
fn blob_uv(blobs: &[DetectedBlob]) -> Vec<(f64, f64)> {
    blobs.iter().map(|b| (b.u, b.v)).collect()
}

fn blobs_to_detected_markers(
    blobs: &[DetectedBlob],
    width: u32,
    height: u32,
    cal: Option<&ScannerCalibration>,
    fallback_z_mm: Option<f32>,
    world_origin_mm: Option<[f64; 3]>,
    world_rot: &[[f64; 3]; 3],
) -> Vec<DetectedMarker> {
    if width == 0 || height == 0 {
        return Vec::new();
    }
    let w = width as f64;
    let h = height as f64;
    let origin = world_origin_mm.unwrap_or([0.0, 0.0, fallback_z_mm.unwrap_or(275.0) as f64]);

    let nrm = mat3_mul_vec(world_rot, [0.0, 0.0, -1.0]);
    let n_len = (nrm[0] * nrm[0] + nrm[1] * nrm[1] + nrm[2] * nrm[2])
        .sqrt()
        .max(1e-6);
    let marker_normal = [
        (nrm[0] / n_len) as f32,
        (nrm[1] / n_len) as f32,
        (nrm[2] / n_len) as f32,
    ];
    blobs
        .iter()
        .take(64)
        .map(|b| {
            let diameter_px = 2.0 * (b.area_px as f64 / std::f64::consts::PI).sqrt().max(1.5);
            let (ray, fx) = if let Some(c) = cal {
                (
                    undistort_pixel(b.u, b.v, &c.ir1_intrinsics, &c.ir1_distortion),
                    c.ir1_intrinsics.fx.max(500.0),
                )
            } else {
                let fx = 1450.0;
                ([(b.u - w * 0.5) / fx, (b.v - h * 0.5) / fx, 1.0], fx)
            };
            // Classify standard 3 mm vs 6 mm Creality Raptor retro-reflective dot using
            // known working distance when available, falling back to pixel diameter at ~300 mm.
            let ref_z = fallback_z_mm.map(f64::from).unwrap_or(300.0);
            let est_d_mm = diameter_px * ref_z / fx;
            let std_d_mm = if est_d_mm < 4.4 { 3.0 } else { 6.0 };
            let est_z = ((fx * std_d_mm) / diameter_px).clamp(90.0, 650.0);
            let z_mm = fallback_z_mm
                .map(|fz| 0.55 * est_z + 0.45 * fz as f64)
                .unwrap_or(est_z);

            let cam_pt = [ray[0] * z_mm, ray[1] * z_mm, z_mm];
            let local = [
                cam_pt[0] - origin[0],
                -(cam_pt[1] - origin[1]),
                -(cam_pt[2] - origin[2]),
            ];
            let world = mat3_mul_vec(world_rot, local);
            DetectedMarker {
                image_uv: [(b.u / w) as f32, (b.v / h) as f32],
                position_mm: [world[0] as f32, world[1] as f32, world[2] as f32],
                normal: marker_normal,
                curvature: [0.0; 3],
                distance_mm: z_mm as f32,
                diameter_mm: std_d_mm as f32,
                visible: true,
            }
        })
        .collect()
}

/// Temporally smooth 3D detected markers against the previous frame via nearest-neighbor EMA
/// in 3D world space so stereo preview markers stay rock-steady without cross-marker blending.
fn smooth_detected_markers(
    prev: &[DetectedMarker],
    curr: Vec<DetectedMarker>,
) -> Vec<DetectedMarker> {
    const ALPHA: f32 = 0.25;
    const MAX_DIST_MM2: f32 = 12.0 * 12.0;
    let dist2_3d = |a: [f32; 3], b: [f32; 3]| -> f32 {
        (a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)
    };
    curr.into_iter()
        .map(|mut m| {
            let best = prev.iter().min_by(|a, b| {
                dist2_3d(a.position_mm, m.position_mm)
                    .total_cmp(&dist2_3d(b.position_mm, m.position_mm))
            });
            if let Some(p) = best {
                let d2 = dist2_3d(p.position_mm, m.position_mm);
                if d2 <= MAX_DIST_MM2 {
                    m.image_uv[0] = p.image_uv[0] * (1.0 - ALPHA) + m.image_uv[0] * ALPHA;
                    m.image_uv[1] = p.image_uv[1] * (1.0 - ALPHA) + m.image_uv[1] * ALPHA;
                    for k in 0..3 {
                        m.position_mm[k] =
                            p.position_mm[k] * (1.0 - ALPHA) + m.position_mm[k] * ALPHA;
                    }
                    m.distance_mm = p.distance_mm * (1.0 - ALPHA) + m.distance_mm * ALPHA;
                }
            }
            m
        })
        .collect()
}

/// Aggregate visible-marker optical distances into working-distance advice:
/// median vs the device's optimal range. The reference SDK reports this per
/// marker (`OBScanMarkerStatus` NORMAL/TOO_CLOSE/TOO_FAR) and color-codes the
/// rendered markers; we aggregate to one operator-facing hint.
fn marker_distance_advice_from_zs(zs_mm: &[f64], opt_range: [f32; 2]) -> MarkerDistanceAdvice {
    if zs_mm.is_empty() {
        return MarkerDistanceAdvice::Unknown;
    }
    let mut zs = zs_mm.to_vec();
    zs.sort_by(f64::total_cmp);
    let median = zs[zs.len() / 2];
    if median < opt_range[0] as f64 {
        MarkerDistanceAdvice::TooClose
    } else if median > opt_range[1] as f64 {
        MarkerDistanceAdvice::TooFar
    } else {
        MarkerDistanceAdvice::Normal
    }
}

fn mat3_mul_vec(r: &[[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    [
        r[0][0] * v[0] + r[0][1] * v[1] + r[0][2] * v[2],
        r[1][0] * v[0] + r[1][1] * v[1] + r[1][2] * v[2],
        r[2][0] * v[0] + r[2][1] * v[1] + r[2][2] * v[2],
    ]
}

fn mat3_mul(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0f64; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    out
}

fn mat3_transpose_mul(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0f64; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = a[0][i] * b[0][j] + a[1][i] * b[1][j] + a[2][i] * b[2][j];
        }
    }
    out
}

fn downsample_gray_to_rgba(
    gray8: &[u8],
    src_w: u32,
    src_h: u32,
    dst_w: u32,
    dst_h: u32,
    timestamp_us: i64,
    blue_tint: bool,
) -> CameraPreviewFrame {
    let mut rgba8 = vec![0u8; (dst_w * dst_h * 4) as usize];
    if src_w == 0 || src_h == 0 || gray8.len() < (src_w * src_h) as usize {
        return CameraPreviewFrame {
            width: dst_w,
            height: dst_h,
            rgba8,
            timestamp_us,
        };
    }
    let sw = src_w as usize;
    let sh = src_h as usize;
    let dw = dst_w as usize;
    let dh = dst_h as usize;
    // Area box-average downsample eliminates coarse aliasing of high-frequency NIR speckles;
    // in blue-laser mode, blend with block peak so thin 2 px stripes stay crisp.
    let mut luma = vec![0u8; dw * dh];
    for y in 0..dh {
        let sy0 = (y * sh) / dh;
        let sy1 = (((y + 1) * sh) / dh).max(sy0 + 1).min(sh);
        for x in 0..dw {
            let sx0 = (x * sw) / dw;
            let sx1 = (((x + 1) * sw) / dw).max(sx0 + 1).min(sw);
            let mut sum = 0u32;
            let mut peak = 0u8;
            let mut count = 0u32;
            for sy in sy0..sy1 {
                let row = &gray8[sy * sw + sx0..sy * sw + sx1];
                for &px in row {
                    sum += u32::from(px);
                    if px > peak {
                        peak = px;
                    }
                }
                count += row.len() as u32;
            }
            let avg = (sum / count.max(1)) as u8;
            luma[y * dw + x] = if blue_tint {
                ((u16::from(avg) + u16::from(peak)) / 2) as u8
            } else {
                avg
            };
        }
    }
    // In NIR mode, suppress DOE speckle-grid Moiré checkerboard beats (box-filter sidelobes +
    // PiP bilinear scaling) with a fast separable [1, 2, 1] / 4 low-pass on the preview only.
    if !blue_tint && dw >= 3 && dh >= 3 {
        let mut tmp = luma.clone();
        for y in 0..dh {
            let row = y * dw;
            for x in 1..dw - 1 {
                tmp[row + x] = ((u16::from(luma[row + x - 1])
                    + 2 * u16::from(luma[row + x])
                    + u16::from(luma[row + x + 1])
                    + 2)
                    / 4) as u8;
            }
        }
        for y in 1..dh - 1 {
            let row = y * dw;
            for x in 0..dw {
                luma[row + x] = ((u16::from(tmp[row - dw + x])
                    + 2 * u16::from(tmp[row + x])
                    + u16::from(tmp[row + dw + x])
                    + 2)
                    / 4) as u8;
            }
        }
    }
    for (i, &v) in luma.iter().enumerate() {
        let idx = i * 4;
        if blue_tint {
            rgba8[idx] = v / 3;
            rgba8[idx + 1] = v / 2;
            rgba8[idx + 2] = v;
        } else {
            rgba8[idx] = v;
            rgba8[idx + 1] = v;
            rgba8[idx + 2] = v;
        }
        rgba8[idx + 3] = 255;
    }
    CameraPreviewFrame {
        width: dst_w,
        height: dst_h,
        rgba8,
        timestamp_us,
    }
}

mod wrap;
#[cfg(test)]
mod blue_replay;
#[cfg(test)]
mod ir2_replay;
#[cfg(test)]
mod markerless_replay;
use wrap::detect_ir1_horizontal_wrap;

fn downsample_rgb_to_rgba(
    rgb8: &[u8],
    src_w: u32,
    src_h: u32,
    dst_w: u32,
    dst_h: u32,
    timestamp_us: i64,
) -> CameraPreviewFrame {
    let mut rgba8 = vec![0u8; (dst_w * dst_h * 4) as usize];
    if src_w == 0 || src_h == 0 || rgb8.len() < (src_w * src_h * 3) as usize {
        return CameraPreviewFrame {
            width: dst_w,
            height: dst_h,
            rgba8,
            timestamp_us,
        };
    }
    let sw = src_w as usize;
    let sh = src_h as usize;
    let dw = dst_w as usize;
    let dh = dst_h as usize;
    for y in 0..dh {
        let sy0 = (y * sh) / dh;
        let sy1 = (((y + 1) * sh) / dh).max(sy0 + 1).min(sh);
        for x in 0..dw {
            let sx0 = (x * sw) / dw;
            let sx1 = (((x + 1) * sw) / dw).max(sx0 + 1).min(sw);
            let (mut sr, mut sg, mut sb, mut count) = (0u32, 0u32, 0u32, 0u32);
            for sy in sy0..sy1 {
                let row_base = sy * sw;
                for sx in sx0..sx1 {
                    let sidx = (row_base + sx) * 3;
                    sr += u32::from(rgb8[sidx]);
                    sg += u32::from(rgb8[sidx + 1]);
                    sb += u32::from(rgb8[sidx + 2]);
                    count += 1;
                }
            }
            let c = count.max(1);
            let didx = (y * dw + x) * 4;
            rgba8[didx] = (sr / c) as u8;
            rgba8[didx + 1] = (sg / c) as u8;
            rgba8[didx + 2] = (sb / c) as u8;
            rgba8[didx + 3] = 255;
        }
    }
    CameraPreviewFrame {
        width: dst_w,
        height: dst_h,
        rgba8,
        timestamp_us,
    }
}

impl ScannerBackend for LiveScannerBackend {
    fn tick(&mut self, dt_secs: f32) {
        if self.quiet_fan.as_ref().is_some_and(|fan| fan.finished())
            && let Err(e) = self.restore_fan() { self.report_error(e); }
        if let Some(done) = self.mesh_jobs.poll() {
            match done {
                JobCompletion::Finished { outcome } => {
                    super::ops::mesh::apply_mesh_job(&mut self.store, &mut self.state, &mut self.events, outcome);
                }
                JobCompletion::Cancelled { label } => self.report_info(format!("{label} cancelled")),
                JobCompletion::Failed { label, error } => self.report_error(format!("{label} failed: {error}")),
            }
        }
        if !self.capture_stop.pending() && self.memory_sample.is_none_or(|t| t.elapsed() >= Duration::from_millis(500)) {
            if self.session.is_none() { self.memory_baseline = None; }
            self.refresh_memory();
        }
        if self.capture_finish.as_ref().is_some_and(|job| job.is_finished()) {
            let job = self.capture_finish.take().unwrap();
            match job.join().map_err(|_| "Capture finalizer failed".to_string()).and_then(|done| self.apply_capture_finish(done)) {
                Ok(()) => {},
                Err(error) => {
                    self.stopped_scan = None;
                    self.report_error(error);
                }
            }
        }
        let tick_start = Instant::now();
        let pre_settings = self.settings_snapshot();
        self.poll_fusion_updates();
        self.poll_final_surface();
        self.notify_scan_finished();
        let capturing = self.session.is_some();
        self.elapsed_secs += dt_secs as f64;
        self.fps_accum += dt_secs;
        if self.fps_accum >= 0.5 {
            self.state.device.fps = self.fps_frames as f32 / self.fps_accum;
            if self.raw_sink.is_some() && self.state.recording.mode == scan_api::RecordingMode::Diagnostics {
                let q = self.recording_stats();
                let d = &self.state.device;
                self.report_info(format!("Capture V2: {:.1} pairs/s, unpaired={}, rejected={}, fusion skipped={}, RAW {}/{} bytes, peak={}, {:.1} MB/s",
                    d.fps, d.unpaired_frames, d.rejected_frames, d.skipped_fusion,
                    q.queued_bytes, q.budget_bytes, q.peak_bytes, q.write_mbps));
            }
            self.fps_accum = 0.0;
            self.fps_frames = 0;
        }

        // Read sysfs only unless the user explicitly enabled the one-shot Start listener.
        if self.session.is_none() {
            if !self.mesh_jobs.busy() { self.poll_idle_buttons(); }
            self.usb_poll_accum += dt_secs;
            if self.session.is_none() && !self.idle_buttons_suspended && self.usb_poll_accum >= 1.5 {
                self.usb_poll_accum = 0.0;
                if let Ok(found) = self.registry.list_attached() {
                    self.update_discovery(found, false);
                }
            }
        } else {
            self.usb_poll_accum = 0.0;
        }

        if let Some(sess) = &self.session {
            let health = sess.health();
            self.update_capture_totals(&health, false, self.fps_accum < dt_secs);
            // Settings/lifecycle producers and the disk worker can fail even
            // when no more camera packets reach the driver's recording hook.
            if self.recorder.is_some()
                && let Some(error) = self.capture_failure.clone()
                    .or(health.recording_error)
                    .or_else(|| self.raw_sink.as_ref()?.failure())
            {
                self.capture_failure = Some(error.clone());
                let _ = self.finish_recording(self.async_capture_finish);
                push_log(&mut self.state, &mut self.events, LogLevel::Error, error);
            }
            if let Some(error) = health.fatal_error {
                let error = if self.state.device.waiting_for_stereo && error.contains("camera frames for 3 seconds") {
                    format!("Kein stabiles IR1/IR2-Bildpaar. Scanner nach dem Stop neu verbinden. {error}")
                } else { error };
                self.capture_failure = Some(error.clone());
                if let Some(mut sess) = self.session.take() {
                    sess.stop();
                    let final_health = sess.health();
                    self.update_capture_totals(&final_health, true, true);
                    if let Some(error) = final_health.fatal_error
                        && error.contains("Emitter shutdown not confirmed")
                    {
                        self.emitter_shutdown_unconfirmed = true;
                        self.capture_failure = Some(error);
                    }
                }
                let _ = self.finish_recording(self.async_capture_finish);
                self.session = None;
                self.finalize_failed_capture();
                if !self.emitter_shutdown_unconfirmed { self.state.device.laser_enabled = false; }
                self.state.device.tracking_health = TrackingHealth::Lost;
                let error = if self.emitter_shutdown_unconfirmed {
                    format!("Laserabschaltung unbestätigt! Scanner sofort von der Stromversorgung trennen! {error}")
                } else { error };
                push_log(&mut self.state, &mut self.events, LogLevel::Error, error);
            }
        }
        self.process_capture_packets(|backend| backend.session.as_ref()?.try_recv_timed());
        // Drain physical pause requests first. A dead camera never enters pair handling.
        if let Some(sess) = &self.session
            && let Some(stream) = self.stalled_ir(&sess.health(), monotonic_us())
            && self.device.is_some()
        {
            let warning = if stream == 0 {
                "IR1/IR2: seit mindestens 750 ms keine synchronen Bildpaare / no synchronized stereo pairs".to_owned()
            } else {
                format!("IR{stream}: seit mindestens 750 ms kein lesbares Bild / no decoded frame")
            };
            push_log(&mut self.state, &mut self.events, LogLevel::Warn, warning);
            if self.ir_restart_used {
                self.pause_after_ir_outage();
            } else {
                self.ir_restart_used = true;
                self.resync_ir();
            }
        }
        if self.session.is_some() {
            self.update_scanner_pose();
            if !self.marker_map.is_empty() {
                self.sync_persistent_markers_to_state();
            }
        } else {
            self.state.scanner_pose = None;
            self.state.laser_lines.clear();
        }
        self.emit_settings_diff(&pre_settings);
        if capturing {
            self.performance.record(Stage::Tick, tick_start.elapsed());
        }
    }

    fn snapshot(&self) -> AppStateSnapshot {
        let mut s=self.state.clone();
        s.device.idle_start_enabled = self.idle_hid.is_some();
        s.device.quiet_fan = self.quiet_fan.is_some();
        if s.device.connected && s.device.session_state == ScanSessionState::Ready
            && self.session.is_none() && self.recorder.is_none()
            && let Some(fan) = &self.quiet_fan
        {
            s.device.idle_temperatures = fan.temperatures();
            // QuietFan verifies this version on the pinned FD even after passive discovery.
            if s.device.idle_temperatures.is_some() {
                s.device.firmware_version = "1.5.9".into();
            }
        }
        s.active_job = self.mesh_jobs.active_job();
        s.job_cancel = self.mesh_jobs.cancel_token();
        s.recording_stats = self.recording_stats();
        if self.session.is_none() && s.active_job.is_none()
            && (self.capture_finish.is_some() || self.final_surface.is_some())
        {
            s.active_job = Some(scan_api::JobProgress {
                label: "Scan abschließen · Finalizing scan".into(), fraction: None,
            });
        }
        if self.session.is_none() && !self.resuming {
            if self.final_surface.is_some() && self.active_scan_node != s.active_node {
                self.store.select_scan_markers(&mut s);
            } else {
                self.store.sync_marker_roles(&mut s);
            }
        } else {
            s.marker_roles.resize(s.markers.len(), MarkerRole::Object);
        }
        let assessed = if self.session.is_some() || (self.active_scan_node.is_some()
            && self.active_scan_node == s.active_node && self.map_matches(&s.markers)) {
            self.marker_map.len()
        } else { 0 };
        s.device.marker_assessments = (0..assessed).map(|i| {
            let q = self.marker_map.marker_quality(i);
            scan_api::MarkerAssessment {
                trusted: self.marker_map.is_reference_candidate(i),
                score: q.map(|q| q.score),
                samples: q.map_or(0, |q| q.samples),
                position_rms_mm: q.map(|q| q.position_rms_mm),
                spacing_rms_mm: q.map(|q| q.spacing_rms_mm),
                reprojection_rms_px: q.and_then(|q| q.reprojection_rms_px),
                views: q.map_or(0, |q| q.views),
            }
        }).collect();
        if self.session.is_none() && self.final_surface.is_none() && self.capture_finish.is_none() {
            s.cloud_sources = self.store.cloud_inputs(&s);
        }
        s.active_cloud_revision = s.active_node.and_then(|id| self.store.clouds.get(&id)).map(|c| c.revision);
        s.active_oriented_import = s.active_node.is_some_and(|id| self.store.oriented_import(id));
        if self.session.is_none() && self.final_surface.is_none() && self.capture_finish.is_none() {
            for (&node, log) in &self.store.timelines {
                let t=log.lock().unwrap();
                if t.cursor>0 {s.timelines.push(scan_api::ScanTimeline{node,cursor:t.cursor,frames:t.frames.len(),steps:t.preview(),voxel_mm:t.voxel,noise:t.noise});}
            }
        }
        s
    }

    fn send(&mut self, cmd: UiCommand) -> Result<(), String> {
        // T3/T4: while recording, settings changes and session lifecycle
        // transitions are persisted as context records in the .raptor-raw file.
        let pre_settings = self.settings_snapshot();
        let result = self.send_inner(cmd);
        self.emit_settings_diff(&pre_settings);
        result
    }

    fn poll_events(&mut self) -> Vec<BackendEvent> {
        std::mem::take(&mut self.events)
    }

    fn camera_preview(&self, cam: PreviewCamera) -> Option<&CameraPreviewFrame> {
        match cam {
            PreviewCamera::Ir1 => self.ir1_preview.as_ref(),
            PreviewCamera::Ir2 => self.ir2_preview.as_ref(),
            PreviewCamera::Rgb => self.rgb_preview.as_ref(),
        }
    }

    fn set_preview_camera(&self, cam: PreviewCamera) {
        let code = match cam {
            PreviewCamera::Ir1 => 0,
            PreviewCamera::Ir2 => 1,
            PreviewCamera::Rgb => 2,
        };
        self.active_preview_cam.store(code, Ordering::Relaxed);
    }

    fn point_cloud_buffer(&self, id: SceneNodeId) -> Option<&PointCloudBuffer> {
        self.store.clouds.get(&id).map(Arc::as_ref)
    }

    fn mesh_buffer(&self, id: SceneNodeId) -> Option<&MeshBuffer> {
        self.store.meshes.get(&id).map(Arc::as_ref)
    }
}

#[cfg(test)]
mod capture_rc_tests {
    use super::*;

    #[test]
    fn arm_and_resync_disable_blue_rgb_but_keep_expected_rgb_and_nir_stream() {
        let mut b = LiveScannerBackend::offline();
        b.state.device.capabilities.has_rgb = true;
        for mode in [ScanMode::BlueLaser7Line, ScanMode::BlueLaserCrossLines, ScanMode::NirStructuredLight, ScanMode::NirBinned] {
            b.state.device.scan_mode = mode;
            let blue = matches!(mode, ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines);
            for armed in [true, false] {
                let cfg = b.session_config(true, true, armed);
                assert_eq!(cfg.enable_rgb, !blue, "arm and scanning resync must obey identical stream policy");
                assert_eq!(cfg.start_armed, armed);
                assert!(cfg.enable_imu);
                assert_eq!(cfg.tracking_mode, b.state.device.tracking_mode);
                let config = scan_io::raw_recording::CaptureConfig::decode(&b.capture_config_payload()).unwrap();
                assert_eq!(config.expected_streams.unwrap() & 4, 4);
                assert_eq!(b.rgb_compatibility_warning().is_some(), blue);
                assert_eq!(String::from_utf8_lossy(&config.context).contains("rgb_unavailable_reason="), blue);
            }
        }
    }

    #[test]
    fn blue_rgb_restriction_is_persisted_visible_and_capture_stays_incomplete() {
        let mut b = LiveScannerBackend::offline();
        b.state.device.capabilities.has_rgb = true;
        b.state.device.capabilities.has_imu = false;
        b.state.device.scan_mode = ScanMode::BlueLaser7Line;
        let config = scan_io::raw_recording::CaptureConfig::decode(&b.capture_config_payload()).unwrap();
        assert_eq!(config.expected_streams.unwrap() & 4, 4, "hardware RGB stays expected, never silently waived");
        assert!(String::from_utf8_lossy(&config.context).contains("RGB MISSING/incomplete"), "restriction reason must survive raw replay");
        let dir = std::env::temp_dir().join(format!("backend-blue-rgb-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("capture.raptor-raw");
        b.session = Some(Box::new(FakeSession { sink:Arc::new(std::sync::Mutex::new(None)), disconnected:false }));
        b.start_recording(path.clone()).unwrap();
        assert!(b.snapshot().capture_integrity_report.as_deref().unwrap().contains("RGB MISSING/incomplete"), "UI must show restriction while recording");
        b.note_rgb_restriction(true);
        b.note_rgb_restriction(false);
        assert_eq!(b.state.logs.iter().filter(|l| l.message.contains("RGB MISSING/incomplete")).count(), 1);
        b.stop_recording().unwrap();
        let report = b.snapshot().capture_integrity_report.unwrap();
        assert!(report.contains("RGB") && report.contains("MISSING"));
        assert!(report.contains("continuous RGB startup"), "saved integrity report must explain the restriction");
        assert_eq!(std::fs::read_to_string(path.with_extension("integrity.txt")).unwrap(), report);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn blue_mode_clears_white_state_and_rejects_nonzero_manual_levels_offline() {
        let mut backend = LiveScannerBackend::offline();
        backend.state.device.capabilities.supported_modes = vec![ScanMode::BlueLaser7Line, ScanMode::BlueLaserCrossLines, ScanMode::NirStructuredLight];
        for mode in [ScanMode::BlueLaser7Line, ScanMode::BlueLaserCrossLines] {
            backend.state.device.white_led_level = 3;
            backend.send_inner(UiCommand::Capture(CaptureCmd::SetScanMode(mode))).unwrap();
            assert_eq!(backend.state.device.white_led_level, 0, "blue mode must not retain an impossible recorded/UI white level");
            let err = backend.send_inner(UiCommand::Capture(CaptureCmd::SetWhiteLedLevel(2))).unwrap_err();
            assert!(err.contains("blue laser"));
            assert_eq!(backend.state.device.white_led_level, 0);
            backend.send_inner(UiCommand::Capture(CaptureCmd::SetWhiteLedLevel(0))).unwrap();
        }
        backend.send_inner(UiCommand::Capture(CaptureCmd::SetScanMode(ScanMode::NirStructuredLight))).unwrap();
        backend.send_inner(UiCommand::Capture(CaptureCmd::SetWhiteLedLevel(3))).unwrap();
        assert_eq!(backend.state.device.white_led_level, 3);
    }

    #[derive(Default)]
    struct SensorSession {
        pts: [Option<u32>; 2],
        geometry: Option<PrecisionGeometry>,
        low: Option<Vec<u8>>,
    }

    impl ScannerSession for SensorSession {
        fn precision_geometry(&self) -> Option<PrecisionGeometry> { self.geometry }
        fn v4l2_10bit(&self) -> bool { self.geometry.is_none() && self.low.is_some() }
        fn v4l2_pts(&self, stream: u8, sequence: u32, timestamp_us: i64) -> Option<u32> {
            match (stream, sequence, timestamp_us) {
                (1, 17, 100000) => self.pts[0],
                (2, 25, 100100) => self.pts[1],
                _ => panic!("wrong frame identity"),
            }
        }
        fn take_ir1_precision(&self, sequence: u32, timestamp_us: i64) -> Option<Vec<u8>> {
            assert_eq!((sequence, timestamp_us), (17, 100000));
            self.low.clone()
        }
        fn try_recv_timed(&self) -> Option<(SessionPacket, Instant)> { None }
        fn set_emitter_state(&self, _: EmitterState) -> std::io::Result<()> { Ok(()) }
        fn set_exposure_us(&self, _: u32) -> std::io::Result<()> { Ok(()) }
        fn set_laser_enabled(&self, _: bool) -> std::io::Result<()> { Ok(()) }
        fn set_led_level(&self, _: u8) -> std::io::Result<()> { Ok(()) }
        fn set_record_sink(&self, _: Option<scan_driver::RecordSink>) {}
        fn health(&self) -> scan_driver::SessionHealth { Default::default() }
        fn stop(&mut self) {}
    }

    #[test]
    fn v4l2_pts_vetoes_only_proven_mismatches_before_processing() {
        for (pts, rejected) in [
            ([Some(42), Some(43)], true),
            ([Some(42), Some(42)], false),
            ([Some(42), None], false),
            ([None, Some(43)], false),
            ([None, None], false),
        ] {
            let mut b = LiveScannerBackend::offline();
            b.state.device.driver_id = "creality-raptor".into();
            b.state.device.scan_mode = ScanMode::BlueLaser7Line;
            b.state.device.auto_exposure = false;
            b.session = Some(Box::new(SensorSession { pts, ..Default::default() }));
            b.process_pair(StereoPair {
                ir1: SessionPacket::Ir1 {
                    sequence: 17, timestamp_us: 100000, width: 128, height: 64,
                    gray8: vec![0; 128 * 64], is_laser_frame: true,
                },
                ir2: SessionPacket::Ir2 {
                    sequence: 25, timestamp_us: 100100, width: 128, height: 64,
                    gray8: vec![0; 128 * 64],
                },
            });
            assert_eq!(b.state.device.unpaired_frames, if rejected { 2 } else { 0 });
            assert_eq!(b.last_ir2_gray.is_none(), rejected);
        }
    }

    struct PrecisionSession(PrecisionGeometry);
    impl ScannerSession for PrecisionSession {
        fn precision_geometry(&self) -> Option<PrecisionGeometry> { Some(self.0) }
        fn try_recv_timed(&self) -> Option<(SessionPacket, Instant)> { None }
        fn set_emitter_state(&self, _: EmitterState) -> std::io::Result<()> { unreachable!() }
        fn set_exposure_us(&self, _: u32) -> std::io::Result<()> { unreachable!() }
        fn set_laser_enabled(&self, _: bool) -> std::io::Result<()> { unreachable!() }
        fn set_led_level(&self, _: u8) -> std::io::Result<()> { unreachable!() }
        fn set_record_sink(&self, _: Option<scan_driver::RecordSink>) {}
        fn health(&self) -> scan_driver::SessionHealth { Default::default() }
        fn stop(&mut self) {}
    }

    #[test]
    fn lines_v2_rejects_missing_precision_before_processing() {
        let mut b = LiveScannerBackend::offline();
        b.session = Some(Box::new(PrecisionSession(PrecisionGeometry::LinesV2)));
        b.state.device.scan_mode = ScanMode::BlueLaser7Line;
        b.process_pair(StereoPair {
            ir1: SessionPacket::Ir1 {
                sequence: 17, timestamp_us: 100000, width: 128, height: 64,
                gray8: vec![0; 128 * 64], is_laser_frame: true,
            },
            ir2: SessionPacket::Ir2 {
                sequence: 25, timestamp_us: 100000, width: 128, height: 64,
                gray8: vec![0; 128 * 64],
            },
        });
        assert!(b.state.logs.iter().any(|l| l.message.contains("missing precision plane")));
        assert!(b.last_ir2_gray.is_none());
    }

    #[test]
    fn lines_v2_dispatch_checks_stereo_calibration_instead_of_using_joint() {
        let mut b = LiveScannerBackend::offline();
        b.session = Some(Box::new(PrecisionSession(PrecisionGeometry::LinesV2)));
        b.state.device.scan_mode = ScanMode::BlueLaser7Line;
        b.state.device.tracking_mode = TrackingMode::Geometry;
        b.state.device.session_state = ScanSessionState::Scanning;
        b.state.device.auto_exposure = false;
        let k = scan_cal::CameraIntrinsics {
            width: 128, height: 64, fx: 100., fy: 100., cx: 64., cy: 32.,
        };
        b.calibration = Some(ScannerCalibration {
            ir1_intrinsics: k, ir2_intrinsics: scan_cal::CameraIntrinsics { width: 256, ..k },
            rgb_intrinsics: k, ir1_distortion: Default::default(), ir2_distortion: Default::default(),
            rgb_distortion: Default::default(), ir1_to_ir2: Default::default(),
            ir1_to_rgb: Default::default(), laser_planes: vec![], imu: Default::default(),
            frame_mapping: Default::default(),
        });
        b.last_ir2_gray = Some((128, 64, vec![0; 128 * 64]));
        b.process_ir1_samples(128, 64, &[0; 128 * 64], 100000, true, Some(&[0; 32 * 64]));
        assert!(b.state.logs.iter().any(|l| l.message.contains("mismatched calibration")));
    }

    #[test]
    fn precision_geometry_tag_follows_only_seven_line_session() {
        use scan_driver::traits::PrecisionGeometry::{JointV1, LinesV2, ProfileV3};
        let mut b = LiveScannerBackend::offline();
        let tags = |b: &LiveScannerBackend| {
            let payload = b.capture_config_payload();
            String::from_utf8_lossy(&payload).lines()
                .filter_map(|s| s.strip_prefix("laser_geometry=").map(str::to_owned))
                .collect::<Vec<_>>()
        };
        for (geometry, tag) in [(JointV1, "joint-v1"), (LinesV2, "lines-v2"), (ProfileV3, "profile-v3")] {
            b.session = Some(Box::new(PrecisionSession(geometry)));
            b.state.device.scan_mode = ScanMode::BlueLaser7Line;
            assert_eq!(tags(&b), [tag]);
            b.state.device.scan_mode = ScanMode::NirStructuredLight;
            assert!(tags(&b).is_empty());
        }
        b.state.device.scan_mode = ScanMode::BlueLaser7Line;
        b.session = Some(connected_session());
        assert!(tags(&b).is_empty());
        b.session = Some(Box::new(SensorSession { low: Some(vec![0]), ..Default::default() }));
        assert_eq!(tags(&b), ["v4l2-centroid-10"]);
    }

    struct FakeSession { sink: Arc<std::sync::Mutex<Option<scan_driver::RecordSink>>>, disconnected: bool }
    pub(super) fn connected_session() -> Box<dyn ScannerSession> {
        Box::new(FakeSession { sink: Default::default(), disconnected: false })
    }
    pub(super) fn disconnected_session() -> Box<dyn ScannerSession> {
        Box::new(FakeSession { sink: Default::default(), disconnected: true })
    }
    impl ScannerSession for FakeSession {
        fn try_recv_timed(&self) -> Option<(SessionPacket, Instant)> { None }
        fn set_emitter_state(&self, _: EmitterState) -> std::io::Result<()> { Ok(()) }
        fn set_exposure_us(&self, _: u32) -> std::io::Result<()> { Ok(()) }
        fn set_laser_enabled(&self, _: bool) -> std::io::Result<()> {
            if self.disconnected { Err(std::io::Error::other("laser unavailable")) } else { Ok(()) }
        }
        fn set_led_level(&self, _: u8) -> std::io::Result<()> { Ok(()) }
        fn set_record_sink(&self, sink: Option<scan_driver::RecordSink>) { *self.sink.lock().unwrap() = sink; }
        fn health(&self) -> scan_driver::SessionHealth { scan_driver::SessionHealth { fatal_error:self.disconnected.then(||"fake device disconnected".into()), ..Default::default() } }
        fn stop(&mut self) {}
    }
    #[test]
    fn raw_phase_tracks_active_start_and_each_button_edge_at_capture_time() {
        let mut b = LiveScannerBackend::offline();
        b.session = Some(Box::new(FakeSession { sink: Default::default(), disconnected: false }));
        b.state.device.session_state = ScanSessionState::Scanning;
        let dir = std::env::temp_dir().join(format!("raw-phase-{}-{}", std::process::id(), monotonic_us()));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("phase.raptor-raw");
        b.start_recording(path.clone()).unwrap();
        // Two hardware edges can arrive during one packet drain, with no net state change.
        b.toggle_physical_start_pause();
        b.toggle_physical_start_pause();
        let resumed = b.capture_after_us;
        b.send(UiCommand::Capture(CaptureCmd::PauseScan)).unwrap();
        b.stop_recording().unwrap();
        let mut reader = scan_io::raw_recording::RawReader::open(std::fs::File::open(&path).unwrap()).unwrap();
        let mut events = Vec::new();
        while let Some(record) = reader.next_record().unwrap() {
            if record.kind == StreamKind::SessionEvent {
                events.push((SessionEventRecord::decode(&record.payload).unwrap().phase, record.timestamp_us));
            }
        }
        std::fs::remove_dir_all(dir).unwrap();
        use SessionPhase::{Pause, Resume, Stop};
        assert_eq!(events.iter().map(|e| e.0).collect::<Vec<_>>(), [Resume, Pause, Resume, Pause, Stop]);
        assert_eq!(events[2].1, resumed);
    }

    #[test]
    fn raw_sink_failure_stops_only_archive_and_survives_rgb_resync_warning() {
        let mut b = LiveScannerBackend::offline();
        b.session = Some(Box::new(FakeSession { sink: Default::default(), disconnected: false }));
        b.state.device.session_state = ScanSessionState::Scanning;
        b.state.device.capabilities.has_rgb = true;
        b.state.device.scan_mode = ScanMode::BlueLaser7Line;
        b.async_capture_finish = true;
        let dir = std::env::temp_dir().join(format!("raw-fault-{}-{}", std::process::id(), monotonic_us()));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("fault.raptor-raw");
        b.start_recording(path.clone()).unwrap();
        // A backend producer or the disk worker can fail without a driver submission.
        b.raw_sink.as_ref().unwrap().fail("injected raw recorder queue overflow");
        b.tick(0.01);
        assert!(!b.state.recording_raw);
        assert!(b.snapshot().recording_stats.incomplete);
        assert_eq!(b.state.device.session_state, ScanSessionState::Scanning);
        assert!(b.session.is_some());
        assert!(b.state.capture_integrity_report.as_deref().unwrap().contains("queue overflow"));
        let done = b.capture_finish.take().unwrap().join().unwrap();
        assert!(b.apply_capture_finish(done).unwrap_err().contains("queue overflow"));
        b.note_rgb_restriction(false);
        let text = b.state.capture_integrity_report.as_deref().unwrap();
        assert!(text.contains("CAPTURE FAILED") && text.contains("queue overflow") && text.contains("RGB MISSING"));
        let mut reader = scan_io::raw_recording::RawReader::open(std::fs::File::open(path).unwrap()).unwrap();
        while let Some(record) = reader.next_record().unwrap() {
            assert_ne!(record.kind, StreamKind::RecordingEnd);
        }
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn hybrid_is_opt_in_and_disarmed_only() {
        let mut b = LiveScannerBackend::offline();
        let set = |on| UiCommand::Capture(CaptureCmd::SetHybridTracking(on));
        assert!(!b.snapshot().device.hybrid_tracking);
        b.state.device.scan_mode = ScanMode::NirStructuredLight;
        assert!(b.send_inner(set(true)).is_err());
        b.state.device.scan_mode = ScanMode::BlueLaser7Line;
        b.state.device.tracking_mode = TrackingMode::Marker;
        b.state.device.driver_id = "creality-raptor".into();
        b.send_inner(set(true)).unwrap();
        assert!(b.snapshot().device.hybrid_tracking);
        b.session = Some(Box::new(FakeSession { sink: Default::default(), disconnected: false }));
        assert!(b.send_inner(set(false)).is_err());
        b.session = None;
        b.send_inner(UiCommand::Capture(CaptureCmd::SetTrackingMode(TrackingMode::Geometry))).unwrap();
        assert!(!b.snapshot().device.hybrid_tracking);
        assert!(b.send_inner(set(true)).is_err());
    }

    #[test]
    fn blue_options_are_disarmed_only_and_preserve_tracking() {
        let mut b = LiveScannerBackend::offline();
        b.state.device.scan_mode = ScanMode::BlueLaser7Line;
        b.state.device.driver_id = "creality-raptor".into();
        b.state.device.tracking_mode = TrackingMode::Marker;
        let set = |mask| UiCommand::Capture(CaptureCmd::SetBlueOptions { mask, marker_light: Some(false) });
        assert_eq!(b.state.device.blue_line_mask, 127);
        assert!(b.send_inner(set(0)).is_err());
        assert!(b.send_inner(set(128)).is_err());
        b.send_inner(set(8)).unwrap();
        for armed in [true, false] {
            let cfg = b.session_config(true, true, armed);
            assert_eq!(cfg.tracking_mode, TrackingMode::Marker);
            assert_eq!(cfg.blue_marker_light, Some(false));
        }
        b.session = Some(Box::new(FakeSession { sink: Default::default(), disconnected: false }));
        assert!(b.send_inner(set(127)).is_err());
        assert_eq!(b.state.device.blue_line_mask, 8);
        b.session = None;
        b.state.device.scan_mode = ScanMode::NirStructuredLight;
        assert_eq!(b.session_config(true, true, true).blue_marker_light, None);
        assert!(b.send_inner(set(1)).is_err());
    }

    #[test]
    fn stale_startup_pair_cannot_enable_scan_without_new_ir1() {
        let mut b = LiveScannerBackend::offline();
        b.session = Some(Box::new(FakeSession { sink: Default::default(), disconnected: false }));
        b.state.device.session_state = ScanSessionState::Paused;
        b.is_armed_preview = true;
        b.wait_for_stereo(100_000);
        b.confirm_stereo(99_999, 100_001);
        b.toggle_physical_start_pause();
        assert_eq!(b.state.device.session_state, ScanSessionState::Paused);
        assert!(b.state.device.waiting_for_stereo);
        b.confirm_stereo(120_000, 119_999);
        assert!(!b.state.device.waiting_for_stereo);
        b.toggle_physical_start_pause();
        assert_eq!(b.state.device.session_state, ScanSessionState::Scanning);
        b.wait_for_stereo(140_000);
        b.clear_stream_preview_state().unwrap();
        assert!(!b.state.device.waiting_for_stereo);
    }

    #[test]
    fn fatal_after_resume_supersedes_pending_pause_surface() {
        let mut b = LiveScannerBackend::offline();
        b.scan_used_adaptive = true;
        let id = b.store.alloc_id();
        b.store.clouds.insert(id, Arc::new(PointCloudBuffer::default()));
        b.active_scan_node = Some(id);
        b.session = Some(Box::new(FakeSession { sink: Default::default(), disconnected: true }));
        b.state.device.session_state = ScanSessionState::Paused;
        let (pause, rx) = std::sync::mpsc::channel();
        b.final_surface = Some((id, rx));
        b.toggle_physical_start_pause();
        assert_eq!(b.state.device.session_state, ScanSessionState::Scanning);
        b.tick(0.01);
        assert!(b.final_surface.is_some());
        assert!(pause.send(FinalSurface::default()).is_err());
    }

    #[test]
    fn stop_role_capacity_failure_keeps_surface_without_unclassified_markers() {
        let mut b = LiveScannerBackend::offline();
        let id = b.store.alloc_id();
        b.active_scan_node = Some(id);
        b.state.active_node = Some(id);
        b.state.scan_marker_mode = MarkerMode::Hybrid;
        b.marker_map.insert_frozen([0., 0., 300.], [0., 0., -1.], 6.);
        b.sync_persistent_markers_to_state();
        b.store.clouds.insert(id, Arc::new(PointCloudBuffer {
            positions: vec![[1., 2., 3.]], markers: b.state.markers.clone(), ..Default::default()
        }));
        b.store.branch_recipes.resize(4096, Arc::from([]));
        b.session = Some(Box::new(FakeSession { sink: Default::default(), disconnected: false }));
        b.state.device.session_state = ScanSessionState::Scanning;
        let result = b.send(UiCommand::Capture(CaptureCmd::StopScan));
        assert_eq!(b.store.clouds[&id].positions, [[1., 2., 3.]]);
        assert!(b.store.clouds[&id].markers.is_empty());
        assert!(b.snapshot().markers.is_empty());
        assert!(result.unwrap_err().contains("No space for scan marker roles"));

        let (tx, rx) = std::sync::mpsc::channel();
        let mesh = scan_slam::tsdf::TsdfMesh {
            vertices: vec![[4., 5., 6.]], ..Default::default()
        };
        tx.send(FinalSurface { mesh, ..Default::default() }).unwrap();
        b.final_surface = Some((id, rx));
        b.poll_final_surface();
        assert_eq!(b.store.clouds[&id].positions, [[4., 5., 6.]]);
        assert!(b.store.clouds[&id].markers.is_empty());
        assert!(b.snapshot().markers.is_empty());
    }

    #[test]
    fn stop_extracts_fatal_fixed_volume_without_timeline() {
        use crate::fusion_worker::capture_stop_tests::adaptive_test_job;
        let mut b = LiveScannerBackend::offline();
        let id = b.store.alloc_id();
        b.active_scan_node = Some(id);
        b.store.clouds.insert(id, Arc::new(PointCloudBuffer::default()));
        b.state.device.live_resolution = ResolutionMode::Fixed { voxel_mm: 0.1 };
        b.state.device.noise_filter = scan_api::NoiseFilter::Off;
        b.reset_live_fusion(0.1).unwrap();
        for frame in 0..2 {
            assert!(b.fusion.try_integrate(adaptive_test_job(frame)));
        }
        b.state.device.session_state = ScanSessionState::Scanning;
        b.session = Some(Box::new(FakeSession { sink: Default::default(), disconnected: true }));
        b.tick(0.01);
        assert!(b.session.is_none() && b.final_surface.is_none());
        assert!(!b.store.timelines.contains_key(&id));

        b.send(UiCommand::Capture(CaptureCmd::StopScan)).unwrap();
        assert_eq!(b.final_surface.as_ref().map(|(node, _)| *node), Some(id));
        b.fusion.flush_final();
        assert!(b.fusion.share_volume().is_some()); // Wait behind the fixed-grid extraction.
        b.poll_final_surface();
        assert!(!b.store.clouds[&id].positions.is_empty());
        b.send(UiCommand::Capture(CaptureCmd::StopScan)).unwrap();
        assert!(b.final_surface.is_none());
    }

    #[test]
    fn fatal_adaptive_capture_queues_final_surface_before_allowing_rearm() {
        let mut b = LiveScannerBackend::offline();
        b.scan_used_adaptive = true;
        let id = b.store.alloc_id();
        b.store.clouds.insert(id, Arc::new(PointCloudBuffer::default()));
        b.active_scan_node = Some(id);
        b.state.device.session_state = ScanSessionState::Scanning;
        b.session = Some(Box::new(FakeSession { sink: Default::default(), disconnected: true }));

        b.tick(0.01);

        assert!(b.session.is_none());
        assert_eq!(b.final_surface.as_ref().map(|(node, _)| *node), Some(id));
        assert!(b.arm_scanner().unwrap_err().contains("still finishing its surface"));
    }

    #[test]
    fn stop_recording_never_replaces_existing_or_symlinked_integrity_report() {
        for symlink in [false, true] {
            let dir=std::env::temp_dir().join(format!("backend-report-{}-{symlink}",std::process::id()));
            std::fs::create_dir_all(&dir).unwrap();
            let path=dir.join("capture.raptor-raw");
            let report_path=path.with_extension("integrity.txt");
            let mut b=LiveScannerBackend::offline();
            b.session=Some(Box::new(FakeSession { sink:Arc::new(std::sync::Mutex::new(None)), disconnected:false }));
            b.start_recording(path.clone()).unwrap();
            if symlink { std::os::unix::fs::symlink(&path, &report_path).unwrap(); }
            else { std::fs::write(&report_path, b"preexisting report").unwrap(); }
            let result=b.stop_recording();
            let raw=std::fs::read(&path).unwrap();
            assert_eq!(&raw[..8], b"RAPTRAW1", "report publication must never overwrite raw through a symlink");
            if !symlink { assert_eq!(std::fs::read(&report_path).unwrap(), b"preexisting report"); }
            assert!(result.unwrap_err().contains("report save failed"));
            assert!(b.state.capture_integrity_report.as_ref().unwrap().contains("report save failed"));
            std::fs::remove_dir_all(dir).unwrap();
        }
    }

    #[test]
    fn shutdown_alarm_survives_missing_usb_nodes() {
        let mut b = LiveScannerBackend::offline();
        b.emitter_shutdown_unconfirmed = true;
        b.state.device.laser_enabled = true;
        b.update_discovery(vec![], true);
        assert!(b.emitter_shutdown_unconfirmed && b.state.device.laser_enabled);
        let error = b.send(UiCommand::Capture(CaptureCmd::StopScan)).unwrap_err();
        assert!(error.contains("Stromversorgung"));
    }

    #[test]
    fn stop_scan_rejects_unpolled_recording_error_without_fatal_error() {
        struct RecordingErrorSession(FakeSession);
        impl ScannerSession for RecordingErrorSession {
            fn try_recv_timed(&self) -> Option<(SessionPacket, Instant)> { None }
            fn set_emitter_state(&self, _: EmitterState) -> std::io::Result<()> { Ok(()) }
            fn set_exposure_us(&self, _: u32) -> std::io::Result<()> { Ok(()) }
            fn set_laser_enabled(&self, _: bool) -> std::io::Result<()> { Ok(()) }
            fn set_led_level(&self, _: u8) -> std::io::Result<()> { Ok(()) }
            fn set_record_sink(&self, sink: Option<scan_driver::RecordSink>) { self.0.set_record_sink(sink); }
            fn health(&self) -> scan_driver::SessionHealth {
                scan_driver::SessionHealth { recording_error: Some("fake control recording failure".into()), ..Default::default() }
            }
            fn stop(&mut self) {}
        }
        let dir = std::env::temp_dir().join(format!("backend-stop-recording-error-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("capture.raptor-raw");
        let mut b = LiveScannerBackend::offline();
        b.session = Some(Box::new(RecordingErrorSession(FakeSession {
            sink: Arc::new(std::sync::Mutex::new(None)), disconnected: false,
        })));
        b.start_recording(path.clone()).unwrap();
        let result = b.send(UiCommand::Capture(CaptureCmd::StopScan));
        let mut reader = scan_io::raw_recording::RawReader::open(std::fs::File::open(&path).unwrap()).unwrap();
        while let Some(record) = reader.next_record().unwrap() {
            assert_ne!(record.kind, StreamKind::RecordingEnd, "recording error must prevent clean seal even without a fatal transport error");
        }
        assert!(result.unwrap_err().contains("fake control recording failure"));
        let report = b.state.capture_integrity_report.as_ref().unwrap();
        assert!(report.contains("CAPTURE FAILED") && report.contains("fake control recording failure"));
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn active_capture_sidecar_collisions_save_and_export_only_owned_artifacts() {
        use scan_api::ProjectCmd;
        use scan_io::archive::ArchiveEntryKind as K;
        for derived_collision in [false, true] {
            for symlink in [false, true] {
                let dir = std::env::temp_dir().join(format!("backend-owned-sidecars-{}-{derived_collision}-{symlink}", std::process::id()));
                std::fs::create_dir_all(&dir).unwrap();
                let path = dir.join("capture.raptor-raw");
                let collision = path.with_extension(if derived_collision { "raptor-derv" } else { "integrity.txt" });
                let target = dir.join("unrelated.txt");
                let old = b"unrelated preexisting artifact";
                std::fs::write(&target, old).unwrap();
                if symlink { std::os::unix::fs::symlink(&target, &collision).unwrap(); }
                else { std::fs::write(&collision, old).unwrap(); }
                let mut b = LiveScannerBackend::offline();
                b.session = Some(Box::new(FakeSession { sink: Arc::new(std::sync::Mutex::new(None)), disconnected: false }));
                let id = b.store.alloc_id();
                b.active_scan_node = Some(id);
                b.state.active_node = Some(id);
                b.store.clouds.insert(id, Arc::new(PointCloudBuffer::default()));
                b.state.scene.push(SceneNode { id, name: "Capture".into(), kind: SceneNodeKind::PointCloud, visible: true, locked: false, vertex_count: 0, triangle_count: 0, bounds_mm: [[0.;3];2], transform: identity_mat4() });
                let started = b.start_recording(path.clone());
                if derived_collision {
                    assert!(started.is_err());
                    b.send(UiCommand::Capture(CaptureCmd::StopScan)).unwrap();
                } else {
                    started.unwrap();
                    assert!(b.send(UiCommand::Capture(CaptureCmd::StopScan)).unwrap_err().contains("report save failed"));
                }
                let raw_before = std::fs::read(&path).unwrap();
                let report = b.state.capture_integrity_report.clone().unwrap();
                assert!(report.contains(if derived_collision { "CAPTURE FAILED" } else { "report save failed" }));
                assert!(b.store.iterations[&id][0].source_raw.is_some());
                let owned = b.store.capture_dependencies.clone();
                assert_eq!(owned.len(), 2);
                let saved = dir.join("saved.raptor-proj");
                b.send(UiCommand::Project(ProjectCmd::SaveProject(saved.clone()))).unwrap();
                let (_, metadata) = scan_io::project::RaptorProject::load_with_metadata(std::fs::File::open(&saved).unwrap()).unwrap();
                assert_eq!(metadata.dependencies.len(), owned.len(), "Save must not infer ownership of a colliding sidecar");
                assert!(!metadata.dependencies.iter().any(|d| std::path::Path::new(&d.path) == collision));
                assert_eq!(metadata.integrity_report.as_deref(), Some(report.as_str()));
                // Reopen first, so persisted ownership must be authoritative too.
                b.send(UiCommand::Project(ProjectCmd::OpenProject(saved))).unwrap();
                let archive = dir.join("capture.raptor-archive");
                b.send(UiCommand::Project(ProjectCmd::ExportPortable { out: archive.clone(), extras: vec![] })).unwrap();
                let extracted = dir.join("extracted");
                let entries = scan_io::archive::extract_archive(&archive, &extracted).unwrap();
                assert_eq!(entries.len(), owned.len() + 1);
                assert!(!entries.iter().any(|e| e.name == collision.file_name().unwrap().to_str().unwrap()));
                let project_entry = entries.iter().find(|e| e.kind == K::Project).unwrap();
                let (_, archived_metadata) = scan_io::project::RaptorProject::load_with_metadata(std::fs::File::open(extracted.join(&project_entry.name)).unwrap()).unwrap();
                assert_eq!(archived_metadata.integrity_report.as_deref(), Some(report.as_str()));
                let raw_entry = entries.iter().find(|e| e.kind == K::RawRecording).unwrap();
                assert_eq!(std::fs::read(extracted.join(&raw_entry.name)).unwrap(), raw_before);
                assert_eq!(std::fs::read(&path).unwrap(), raw_before);
                assert_eq!(std::fs::read(&collision).unwrap(), old);
                assert_eq!(std::fs::read(&target).unwrap(), old);
                assert_eq!(std::fs::symlink_metadata(&collision).unwrap().file_type().is_symlink(), symlink);
                std::fs::remove_dir_all(dir).unwrap();
            }
        }
    }

    #[test]
    fn stop_recording_checks_unpolled_transport_failure_before_sealing() {
        let dir=std::env::temp_dir().join(format!("backend-unpolled-{}",std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path=dir.join("capture.raptor-raw");
        let mut b=LiveScannerBackend::offline();
        b.session=Some(Box::new(FakeSession { sink:Arc::new(std::sync::Mutex::new(None)), disconnected:true }));
        b.start_recording(path.clone()).unwrap();
        let result=b.stop_recording();
        let mut reader=scan_io::raw_recording::RawReader::open(std::fs::File::open(&path).unwrap()).unwrap();
        while let Some(record)=reader.next_record().unwrap() {
            assert_ne!(record.kind, StreamKind::RecordingEnd, "unpolled transport failure must prevent successful seal");
        }
        assert!(result.unwrap_err().contains("fake device disconnected"));
        assert!(b.state.capture_integrity_report.as_ref().unwrap().contains("fake device disconnected"));
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn backend_drop_finishes_capture_and_writes_report() {
        let dir=std::env::temp_dir().join(format!("backend-drop-{}",std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path=dir.join("capture.raptor-raw");
        {
            let mut b=LiveScannerBackend::offline();
            b.session=Some(Box::new(FakeSession { sink:Arc::new(std::sync::Mutex::new(None)),disconnected:false }));
            b.start_recording(path.clone()).unwrap();
        }
        assert!(path.with_extension("integrity.txt").exists(),"shutdown must produce report");
        let mut reader=scan_io::derived::DerivedReader::open(std::fs::File::open(path.with_extension("raptor-derv")).unwrap()).unwrap();
        assert!(reader.next_record().unwrap().is_none());
        std::fs::remove_dir_all(dir).unwrap();
    }

    fn seven_line_fixture(b: &mut LiveScannerBackend) -> (Vec<u8>, Vec<u8>) {
        let k = scan_cal::CameraIntrinsics { width:256, height:96, fx:400., fy:400., cx:128., cy:48. };
        let mut left = vec![0u8; 256*96];
        let mut right = left.clone();
        let mut planes = vec![];
        for i in 0..7 {
            let x = 88 + 16*i;
            planes.push(scan_cal::LaserPlane::new(i as u8, 1., 0., 0., -(x as f64 - 128.)*250./400.));
            for y in 0..96 {
                left[y*256+x] = 220;
                right[y*256+x-32] = 220;
            }
        }
        b.calibration = Some(ScannerCalibration {
            ir1_intrinsics:k, ir2_intrinsics:k, rgb_intrinsics:k,
            ir1_distortion:Default::default(), ir2_distortion:Default::default(), rgb_distortion:Default::default(),
            ir1_to_ir2:scan_cal::RigidTransform { translation:[-20.,0.,0.], ..Default::default() },
            ir1_to_rgb:Default::default(), laser_planes:planes, imu:Default::default(), frame_mapping:Default::default(),
        });
        b.state.device.scan_mode = ScanMode::BlueLaser7Line;
        b.state.device.capabilities.apply_mode_distance_bounds(ScanMode::BlueLaser7Line);
        b.state.device.tracking_mode = TrackingMode::Geometry;
        b.state.device.session_state = ScanSessionState::Scanning;
        (left, right)
    }

    #[test]
    fn normal_raptor_refines_ir1_without_switching_to_joint_geometry() {
        check_raptor_refinement(None);
        check_raptor_refinement(Some(PrecisionGeometry::ProfileV3));
    }

    fn check_raptor_refinement(geometry: Option<PrecisionGeometry>) {
        let mut b = LiveScannerBackend::offline();
        let (mut left, right) = seven_line_fixture(&mut b);
        b.capture_after_us = 0;
        b.state.device.driver_id = "creality-raptor".into();
        b.state.device.auto_exposure = false;
        let mut low = vec![0; left.len() / 4];
        for row in 0..96 {
            let x = row * 256 + 88;
            left[x - 1] = 10;
            left[x + 1] = 10;
            low[x / 4] = 3 << 4; // only the right shoulder is brighter in native DN
        }
        let [mut l, r] = b.pipeline.extract_stripes_stereo(&left, &right, 256, 96).unwrap();
        let cal = b.calibration.as_ref().unwrap();
        let expected = if geometry == Some(PrecisionGeometry::ProfileV3) {
            b.pipeline.refine_ir1_profile(&mut l, &left, &low, 256, 96).unwrap();
            scan_cal::triangulate::triangulate_stereo_laser_masked_labeled_lines_v2(
                &l, &r, &[], &[], cal, 135., 520.,
            )
        } else {
            b.pipeline.refine_ir1_10bit(&mut l, &left, &low, 256, 96).unwrap();
            scan_cal::triangulate::triangulate_stereo_laser_masked_labeled(
                &l, &r, &[], &[], cal, 135., 520.,
            )
        };
        let z = expected.iter().find(|p| p.plane_index == 0).unwrap().point_mm[2];
        assert!((z - 250.).abs() > 0.001);
        b.session = Some(Box::new(SensorSession { geometry, low: Some(low), ..Default::default() }));
        b.process_pair(StereoPair {
            ir1: SessionPacket::Ir1 {
                sequence: 17, timestamp_us: 100000, width: 256, height: 96,
                gray8: left, is_laser_frame: true,
            },
            ir2: SessionPacket::Ir2 {
                sequence: 25, timestamp_us: 100100, width: 256, height: 96, gray8: right,
            },
        });
        assert_eq!(b.last_reg_points, expected.len());
        let actual = b.laser_profile.bins[0][0].z_mm;
        assert!((actual - z).abs() < 1e-8, "got {actual}, expected {z}");
        b.fusion.flush_final();
        assert!(b.fusion.share_volume().is_some());
        b.poll_fusion_updates();
        assert!(b.fusion.voxel_count() > 0);
    }

    #[test]
    #[cfg(feature = "experimental-t14")]
    fn offline_seven_line_capture_preserves_stereo_evidence_into_replay() {
        use crate::ops::derived_fusion::laser::{LaserMode, LaserReplay};
        use scan_io::derived::DerivedReader;
        let dir = std::env::temp_dir().join(format!("backend-seven-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("capture.raptor-raw");
        let mut b = LiveScannerBackend::offline();
        let sink = Arc::new(std::sync::Mutex::new(None));
        b.session = Some(Box::new(FakeSession { sink: sink.clone(), disconnected: false }));
        let (left, right) = seven_line_fixture(&mut b);
        b.start_recording(path.clone()).unwrap();
        b.capture_after_us = 0;
        b.ae_settle_until_us = 0;
        for (kind, sequence, payload) in [(1, 17, left.clone()), (2, 25, right.clone())] {
            sink.lock().unwrap().as_mut().unwrap()(scan_driver::CaptureRecord {
                kind, width:256, height:96, fourcc:u32::from_le_bytes(*b"GREY"), sequence, timestamp_us:100000, payload,
            }).unwrap();
        }
        b.process_pair(StereoPair {
            ir1:SessionPacket::Ir1 { sequence:17, timestamp_us:100000, width:256, height:96, gray8:left, is_laser_frame:true },
            ir2:SessionPacket::Ir2 { sequence:25, timestamp_us:100000, width:256, height:96, gray8:right },
        });
        b.stop_recording().unwrap();
        let derived = path.with_extension("raptor-derv");
        let mut reader = DerivedReader::open(std::fs::File::open(&derived).unwrap()).unwrap();
        let (record, laser) = reader.next_observed().unwrap().unwrap();
        let frame = record.frame().unwrap();
        let laser = laser.unwrap();
        assert_eq!((frame.frame_seq,laser.ir2_seq),(17,25));
        assert!(frame.normals.is_empty() && frame.sigmas_mm.is_empty());
        for id in 0..7 { assert!(laser.samples.iter().any(|s| s.plane_index == id && s.match_error_px < 0.01)); }
        let run = LaserReplay::open(&path,&derived).unwrap().fuse(1.,LaserMode::UniformRay).unwrap();
        assert_eq!(run.points,frame.points.len());
        assert!(run.volume.voxel_count()>0);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn offline_cpu_frames_are_archived_before_fusion_pruning() {
        let retained_fixture = std::env::var_os("OPEN3DSCAN_CAPTURE_FIXTURE_DIR");
        let dir = retained_fixture.as_ref().map(std::path::PathBuf::from).unwrap_or_else(|| std::env::temp_dir().join(format!("backend-derived-{}", std::process::id())));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("capture.raptor-raw");
        let mut b = LiveScannerBackend::offline();
        let sink = Arc::new(std::sync::Mutex::new(None));
        b.session = Some(Box::new(FakeSession { sink:sink.clone(), disconnected:false }));
        let k = scan_cal::CameraIntrinsics { width:128, height:64, fx:100., fy:100., cx:64., cy:32. };
        b.calibration = Some(ScannerCalibration {
            ir1_intrinsics:k, ir2_intrinsics:scan_cal::CameraIntrinsics { cx:72., ..k }, rgb_intrinsics:k,
            ir1_distortion:Default::default(), ir2_distortion:Default::default(), rgb_distortion:Default::default(),
            ir1_to_ir2:scan_cal::RigidTransform { translation:[-20.,0.,0.], ..Default::default() },
            ir1_to_rgb:Default::default(), laser_planes:vec![], imu:Default::default(), frame_mapping:Default::default(),
        });
        b.pipeline.profile.nir.stride = 12;
        b.state.device.scan_mode = ScanMode::NirStructuredLight;
        b.state.device.tracking_mode = TrackingMode::Geometry;
        b.state.device.session_state = ScanSessionState::Scanning;
        b.start_recording(path.clone()).unwrap();
        b.capture_after_us = 0;
        let mut seed = 17u32;
        let left: Vec<u8> = (0..128*64).map(|_| { seed=seed.wrapping_mul(1664525).wrapping_add(1013904223); (seed>>24) as u8 }).collect();
        let mut right=vec![0;128*64];
        for y in 0..64 { for x in 2..128 { right[y*128+x-2]=left[y*128+x]; } }
        for seq in 0..5 {
            // Derived computation also happens while aiming/paused and before
            // capture_after_us: archive that evidence even without tracking.
            b.state.device.session_state = if seq == 3 { ScanSessionState::Paused } else { ScanSessionState::Scanning };
            b.capture_after_us = if seq == 4 { i64::MAX } else { 0 };
            b.ae_settle_until_us = 0; // keep this fixture about archival, not AE transition gating
            // Exercise the real backend's driver sink as well as derived processing.
            // These are labelled synthetic GREY images, not a hardware acquisition.
            for (kind, payload) in [(1, left.clone()), (2, right.clone())] {
                let timestamp_us = 100000+seq as i64*20000;
                let mut sink = sink.lock().unwrap();
                let writer = sink.as_mut().unwrap();
                writer(scan_driver::CaptureRecord { kind, width:128, height:64, fourcc:u32::from_le_bytes(*b"GREY"), sequence:seq, timestamp_us, payload }).unwrap();
                let timing = scan_io::raw_recording::CaptureTiming { stream:StreamKind::from_u8(kind).unwrap(), sequence:seq, host_receipt_us:timestamp_us+100, transport_timestamp_us:timestamp_us, v4l2_pts: None, uvc_pts:None, transport_flags:0x2000 };
                writer(scan_driver::CaptureRecord { kind:13,width:0,height:0,fourcc:0,sequence:seq,timestamp_us:timestamp_us+100,payload:timing.encode() }).unwrap();
            }
            b.process_pair(StereoPair {
                ir1:SessionPacket::Ir1 { sequence:seq, timestamp_us:100000+seq as i64*20000, width:128, height:64, gray8:left.clone(), is_laser_frame:false },
                ir2:SessionPacket::Ir2 { sequence:seq, timestamp_us:100000+seq as i64*20000, width:128, height:64, gray8:right.clone() },
            });
        }
        {
            let mut reports = sink.lock().unwrap();
            let writer = reports.as_mut().unwrap();
            writer(scan_driver::CaptureRecord { kind:3,width:16,height:8,fourcc:u32::from_le_bytes(*b"YUYV"),sequence:0,timestamp_us:100000,payload:[80,128,80,128].repeat(64) }).unwrap();
            let timing = scan_io::raw_recording::CaptureTiming { stream:StreamKind::Rgb,sequence:0,host_receipt_us:100100,transport_timestamp_us:100000,v4l2_pts: None, uvc_pts:None, transport_flags:0x2000 };
            writer(scan_driver::CaptureRecord { kind:13,width:0,height:0,fourcc:0,sequence:0,timestamp_us:100100,payload:timing.encode() }).unwrap();
            let mut hid=vec![0;248]; hid[..4].copy_from_slice(&[1,7,24,10]);
            for i in 0..10 { let off=8+i*24; hid[off..off+2].copy_from_slice(&(i as u16).to_le_bytes()); hid[off+6..off+8].copy_from_slice(&8192i16.to_le_bytes()); hid[off+16..off+24].copy_from_slice(&(100000+i as u64*5000).to_le_bytes()); }
            writer(scan_driver::CaptureRecord { kind:4,width:0,height:0,fourcc:u32::from_le_bytes(*b"HID1"),sequence:0,timestamp_us:150000,payload:hid }).unwrap();
        }
        b.stop_recording().unwrap();
        let mut raw = scan_io::raw_recording::RawReader::open(std::fs::File::open(&path).unwrap()).unwrap();
        let mut counts=[0usize;5];
        let mut found_config=false;
        let mut active_cal=false;
        let mut settings=0;
        while let Some(record)=raw.next_record().unwrap() {
            if matches!(record.kind, StreamKind::CaptureConfig | StreamKind::CalibBlob | StreamKind::ScannerMeta | StreamKind::RecordingEnd) {
                assert!(record.timestamp_us > 0, "backend context/finalization must carry a measured host clock, not a zero placeholder");
            }
            if record.kind==StreamKind::CaptureConfig {
                let config=scan_io::raw_recording::CaptureConfig::decode(&record.payload).unwrap();
                assert_eq!(config.mode,1); found_config=true;
            }
            if record.kind==StreamKind::CalibBlob && record.sequence==scan_cal::capture::ACTIVE_CALIBRATION_RECORD_ID {
                scan_cal::capture::decode_active_calibration(&record.payload).unwrap(); active_cal=true;
            }
            if record.kind==StreamKind::SettingsChanged { settings+=1; }
            if (record.kind as u8)<=4 { assert!(found_config && active_cal && settings==11, "sensor bytes must follow the full initial context"); counts[record.kind as usize]+=1; }
        }
        assert_eq!(counts,[0,5,5,1,1]);
        let mut reader=scan_io::derived::DerivedReader::open(std::fs::File::open(path.with_extension("raptor-derv")).unwrap()).unwrap();
        let mut count=0;
        let mut tracked=0;
        while let Some(record)=reader.next_record().unwrap() {
            let frame=record.frame().unwrap();
            assert!(!frame.points.is_empty());
            assert!(frame.sigmas_mm.is_empty(), "must never invent uncertainties");
            if frame.tracking_quality > 0.0 {
                tracked+=1;
                assert_eq!(&frame.pose[..9], &[1., 0., 0., 0., 0., -1., 0., 1., 0.],
                    "archived optical right/down/forward must map to CAD +X/-Z/+Y");
            } else {
                assert!(frame.pose.iter().all(|v| v.is_nan()), "untracked pose must remain explicitly unavailable");
            }
            count+=1;
        }
        assert_eq!(count,5,"every processed depth frame, including paused/pre-start, must be archived");
        assert!(tracked > 0, "fixture must exercise an accepted archived CAD pose");
        if retained_fixture.is_none() { std::fs::remove_dir_all(dir).unwrap(); }
    }

    #[test]
    fn capture_v2_standard_keeps_pose_path_without_raw_and_locks_mode() {
        let mut b = LiveScannerBackend::offline();
        let standard = scan_api::RecordingSettings { mode: scan_api::RecordingMode::Standard, buffer_mib: 0 };
        let set = |options| UiCommand::Capture(CaptureCmd::SetRecording(options));
        assert_eq!(b.snapshot().recording, standard);
        b.send_inner(set(scan_api::RecordingSettings { mode: scan_api::RecordingMode::Full, ..standard })).unwrap();
        assert!(b.send_inner(set(scan_api::RecordingSettings { buffer_mib: 99999, ..standard })).is_err());
        b.send_inner(set(standard)).unwrap();
        b.session = Some(Box::new(FakeSession { sink: Default::default(), disconnected: false }));
        b.ensure_capture_recording().unwrap();
        assert!(b.state.laser_plus && b.raw_sink.is_none() && !b.state.recording_raw);
        assert!(b.send_inner(set(Default::default())).is_err());
        assert_eq!(b.snapshot().recording, standard);
    }

    #[test]
    fn capture_v2_budget_is_bounded_even_for_large_override() {
        assert_eq!(recording_budget_mib(0, Some(48_000)), 2048);
        assert_eq!(recording_budget_mib(4096, Some(4096)), 512);
        assert_eq!(recording_budget_mib(256, Some(48_000)), 256);
        assert_eq!(recording_budget_mib(0, None), 256);
    }

    #[test]
    fn standard_capture_keeps_live_session_without_archives() {
        let sink = Arc::new(std::sync::Mutex::new(None));
        let mut b = LiveScannerBackend::offline();
        b.session = Some(Box::new(FakeSession { sink: sink.clone(), disconnected: false }));
        b.ensure_capture_recording().unwrap();
        assert!(b.state.laser_plus, "standard must retain pose and line IDs");
        assert!(b.session.is_some() && sink.lock().unwrap().is_none());
        assert!(b.recorder.is_none() && b.derived_archive.is_none());
        assert!(!b.state.recording_raw && b.capture_raw_path.is_none());
        b.stop_recording().unwrap();
    }

    #[test]
    fn capture_first_session_starts_automatically_and_keeps_initial_settings() {
        for mode in [scan_api::RecordingMode::Full, scan_api::RecordingMode::Diagnostics] {
            check_raw_session(mode);
        }
    }

    fn check_raw_session(mode: scan_api::RecordingMode) {
        let sink = Arc::new(std::sync::Mutex::new(None));
        let mut b = LiveScannerBackend::offline();
        b.session = Some(Box::new(FakeSession { sink, disconnected:false }));
        b.state.device.exposure_us = 2345;
        b.state.recording = scan_api::RecordingSettings { mode, buffer_mib: 256 };
        b.ensure_capture_recording().unwrap();
        assert!(b.state.laser_plus);
        let path = b.capture_raw_path.clone().unwrap();
        assert!(b.state.recording_raw);
        let stats = b.snapshot().recording_stats;
        assert!((1..=256 << 20).contains(&stats.budget_bytes));
        assert!(stats.peak_bytes > 0 && !stats.incomplete);
        b.stop_recording().unwrap();
        let done = b.snapshot().recording_stats;
        assert_eq!(done.queued_bytes, 0);
        assert!(done.peak_bytes >= stats.peak_bytes && !done.incomplete);
        let mut reader = scan_io::raw_recording::RawReader::open(std::fs::File::open(&path).unwrap()).unwrap();
        let mut found = false;
        while let Some(record) = reader.next_record().unwrap() {
            if record.kind == StreamKind::SettingsChanged {
                let event = SettingsEvent::decode(&record.payload).unwrap();
                found |= event.field == SettingsField::ExposureUs && event.value == SettingsValue::U32(2345);
            }
        }
        assert!(found, "actual initial exposure was not archived");
        for p in [path.clone(), path.with_extension("raptor-derv"), path.with_extension("integrity.txt")] { std::fs::remove_file(p).unwrap(); }
    }

    #[test]
    fn arm_stop_without_scene_keeps_capture_through_portable_relocation() {
        let dir=std::env::temp_dir().join(format!("backend-no-scene-{}",std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path=dir.join("capture.raptor-raw");
        let mut b=LiveScannerBackend::offline();
        b.session=Some(Box::new(FakeSession { sink:Arc::new(std::sync::Mutex::new(None)), disconnected:false }));
        b.start_recording(path.clone()).unwrap();
        b.send(UiCommand::Capture(CaptureCmd::StopScan)).unwrap();
        assert!(b.state.scene.is_empty());
        assert_eq!(b.store.capture_dependencies.len(),3,"completed captures must not depend on a scene iteration existing");
        let raw_before=std::fs::read(&path).unwrap();
        let archive=dir.join("armed.raptor-archive");
        b.send(UiCommand::Project(scan_api::ProjectCmd::ExportPortable {out:archive.clone(),extras:vec![]})).unwrap();
        let unrelated=dir.join("unrelated"); std::fs::create_dir(&unrelated).unwrap();
        let moved=unrelated.join("moved.raptor-archive"); std::fs::rename(archive,&moved).unwrap();
        b.send(UiCommand::Project(scan_api::ProjectCmd::NewProject)).unwrap();
        b.send(UiCommand::Project(scan_api::ProjectCmd::OpenProject(moved))).unwrap();
        assert!(b.state.scene.is_empty());
        let project_path=b.state.project_path.as_ref().unwrap();
        let (_,metadata)=scan_io::project::RaptorProject::load_with_metadata(std::fs::File::open(project_path).unwrap()).unwrap();
        assert_eq!(metadata.dependencies.len(),3);
        let dep=metadata.dependencies.iter().find(|d| d.kind==scan_io::archive::ArchiveEntryKind::RawRecording).unwrap();
        let imported=project_path.parent().unwrap().join(&dep.path);
        assert_eq!(std::fs::read(&imported).unwrap(),raw_before);
        let mut replay=scan_io::raw_recording::RawReader::open(std::fs::File::open(imported).unwrap()).unwrap();
        let mut clean=false;
        while let Some(record)=replay.next_record().unwrap() { clean|=record.kind==StreamKind::RecordingEnd; }
        assert!(clean);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn stop_scan_seals_sidecar_and_publishes_integrity_report() {
        let dir = std::env::temp_dir().join(format!("backend-capture-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("capture.raptor-raw");
        let sink = Arc::new(std::sync::Mutex::new(None));
        let mut b = LiveScannerBackend::offline();
        b.session = Some(Box::new(FakeSession { sink: sink.clone(), disconnected:false }));
        let id=b.store.alloc_id();
        b.active_scan_node=Some(id);
        b.store.clouds.insert(id,Arc::new(PointCloudBuffer::default()));
        b.state.scene.push(SceneNode { id,name:"Capture".into(),kind:SceneNodeKind::PointCloud,visible:true,locked:false,vertex_count:0,triangle_count:0,bounds_mm:[[0.;3];2],transform:identity_mat4() });
        b.send(UiCommand::Capture(CaptureCmd::ToggleRawRecording(Some(path.clone())))).unwrap();
        b.send(UiCommand::Capture(CaptureCmd::StopScan)).unwrap();
        assert!(path.with_extension("raptor-derv").exists(), "derived sidecar missing");
        assert!(b.snapshot().capture_integrity_report.is_some(), "integrity report missing");
        assert!(sink.lock().unwrap().is_none());
        assert!(!b.snapshot().recording_raw);
        assert_eq!(b.store.iterations[&id][0].source_raw.as_deref(),path.to_str());
        let project_path=dir.join("saved.raptor-proj");
        b.send(UiCommand::Project(scan_api::ProjectCmd::SaveProject(project_path.clone()))).unwrap();
        let (project,metadata)=scan_io::project::RaptorProject::load_with_metadata(std::fs::File::open(project_path).unwrap()).unwrap();
        assert_eq!(project.nodes[0].iterations[0].source_raw.as_deref(),path.to_str());
        assert_eq!(metadata.dependencies.len(),3);
        assert!(metadata.integrity_report.is_some());
        std::fs::remove_dir_all(dir).unwrap();
    }
}

#[cfg(test)]
mod reconstruction_tests {
    use super::*;
    #[test]
    #[ignore = "requires Vulkan; uses synthetic frames, no scanner access"]
    fn live_nir_fuses_only_scanning_frames_and_publishes_final_surface() {
        let mut b = LiveScannerBackend::disconnected();
        let ctx = Arc::new(pollster::block_on(ComputeContext::new_vulkan()).unwrap());
        let mut profile = ComputeProfile::default();
        profile.nir.stride = 12;
        profile.markers.use_nir_detector = true;
        b.pipeline = DepthPipeline::vulkan(ctx, profile);
        let k = scan_cal::CameraIntrinsics {
            width: 128,
            height: 64,
            fx: 100.,
            fy: 100.,
            cx: 64.,
            cy: 32.,
        };
        b.calibration = Some(ScannerCalibration {
            ir1_intrinsics: k,
            ir2_intrinsics: scan_cal::CameraIntrinsics { cx: 72., ..k },
            rgb_intrinsics: k,
            ir1_distortion: Default::default(),
            ir2_distortion: Default::default(),
            rgb_distortion: Default::default(),
            ir1_to_ir2: scan_cal::RigidTransform {
                translation: [-20., 0., 0.],
                ..Default::default()
            },
            ir1_to_rgb: Default::default(),
            laser_planes: Vec::new(),
            imu: Default::default(),
            frame_mapping: Default::default(),
        });
        b.state.device.scan_mode = ScanMode::NirStructuredLight;
        b.state.device.tracking_mode = TrackingMode::Geometry;
        b.state.device.session_state = ScanSessionState::Paused;
        let id = b.store.alloc_id();
        b.active_scan_node = Some(id);
        b.store.clouds.insert(
            id,
            Arc::new(PointCloudBuffer {
                positions: Vec::new(),
                normals: Vec::new(),
                colors_rgba: Vec::new(),
                deviation_mm: None,
                quality: None,
                selected: Vec::new(),
                markers: Vec::new(),
                point_spacing_mm: 0.0,
                unchanged_prefix_len: 0,
                revision: 0,
            }),
        );
        let mut seed = 17u32;
        let left: Vec<u8> = (0..128 * 64)
            .map(|_| {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                (seed >> 24) as u8
            })
            .collect();
        let mut right = vec![0; 128 * 64];
        for y in 0..64 {
            for x in 2..128 {
                right[y * 128 + x - 2] = left[y * 128 + x];
            }
        }
        let pair = |ts| StereoPair {
            ir1: SessionPacket::Ir1 {
                sequence: 0,
                timestamp_us: ts,
                width: 128,
                height: 64,
                gray8: left.clone(),
                is_laser_frame: false,
            },
            ir2: SessionPacket::Ir2 {
                sequence: 0,
                timestamp_us: ts,
                width: 128,
                height: 64,
                gray8: right.clone(),
            },
        };
        b.process_pair(pair(100_000));
        assert_eq!(b.fusion.voxel_count(), 0);
        b.state.device.session_state = ScanSessionState::Scanning;
        b.capture_after_us = 110_000;
        b.process_pair(pair(100_000));
        assert_eq!(b.fusion.voxel_count(), 0);
        b.process_pair(pair(120_000));
        assert_eq!(b.state.device.tracking_health, TrackingHealth::Locked);
        b.send(UiCommand::Capture(CaptureCmd::StopScan)).unwrap();
        // Stop queues the final mesh. Wait behind it on the fixed-volume worker
        // before polling both the fusion timings and the separate final reply.
        b.fusion.flush_final();
        assert!(b.fusion.share_volume().is_some());
        b.poll_fusion_updates();
        b.poll_final_surface();
        assert!(b.fusion.voxel_count() > 0);
        assert!(!b.store.clouds[&id].positions.is_empty());
        let report = b
            .performance
            .report(Instant::now() + Duration::from_secs(5))
            .unwrap();
        for stage in [
            "depth=",
            "registration=",
            "fusion=",
            "surface_mesh=",
            "surface_publish=",
        ] {
            assert!(report.contains(stage), "{report}");
        }
        // The worker integrates directly into its shared sparse CPU volume;
        // no GPU sample readback or full-volume surface copy happens anymore.
        assert!(!report.contains("tsdf_gpu="), "{report}");
        assert!(!report.contains("surface_copy="), "{report}");
        let count = b.fusion.voxel_count();
        b.process_pair(pair(140_000));
        assert_eq!(b.fusion.voxel_count(), count);
    }
}

#[cfg(test)]
mod scheduling_tests {
    #[test]
    fn adaptive_final_surface_publishes_only_the_live_cloud() {
        let mut backend = LiveScannerBackend::new();
        let cloud = backend.store.alloc_id();
        backend.store.clouds.insert(cloud, Arc::new(PointCloudBuffer::default()));
        backend.active_scan_node = Some(cloud);
        backend.scan_used_adaptive = true;
        let (tx, rx) = std::sync::mpsc::channel();
        let mesh = scan_slam::tsdf::TsdfMesh {
            vertices: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            normals: vec![[0.0, 0.0, 1.0]; 3],
            indices: vec![[0, 1, 2]],
            colors: vec![[180, 180, 180]; 3],
            ..Default::default()
        };
        tx.send(FinalSurface { mesh, ..Default::default() }).unwrap();
        backend.final_surface = Some((cloud, rx));
        backend.poll_final_surface();
        assert!(backend.store.meshes.is_empty());
        assert_eq!(backend.store.clouds[&cloud].positions.len(), 3);
        assert!(backend.store.clouds[&cloud].quality.is_none());
    }

    #[test]
    fn final_surface_refreshes_voxels_without_an_intermediate_preview() {
        use crate::fusion_worker::capture_stop_tests::adaptive_test_job;
        let mut b = LiveScannerBackend::offline();
        let id = b.store.alloc_id();
        b.active_scan_node = Some(id);
        b.store.clouds.insert(id, Arc::new(PointCloudBuffer::default()));
        b.state.device.live_resolution = ResolutionMode::Adaptive { min_mm: 0.2, max_mm: 0.5 };
        b.reset_live_fusion(0.5).unwrap();
        assert!(b.fusion.try_integrate(adaptive_test_job(0)));
        assert!(b.fusion.try_integrate(adaptive_test_job(1)));
        b.final_surface = Some((id, b.fusion.request_final(Vec::new(), 1.0, 2, 1)));
        b.fusion.flush_final();
        assert!(b.fusion.share_volume().is_none());
        b.poll_final_surface();
        assert!(!b.store.clouds[&id].positions.is_empty());
        let preview = b.state.device.live_voxels.as_ref().expect("final voxel diagnostics");
        assert_eq!(preview.node, id);
        assert!(b.store.meshes.is_empty());
        assert!(preview.cells.iter().any(|cell| cell.frames == 2));
    }

    #[test]
    fn live_voxels_follow_the_surface_and_clear_on_adaptive_restart() {
        use crate::fusion_worker::capture_stop_tests::adaptive_test_job;
        let mut b = LiveScannerBackend::offline();
        let id = b.store.alloc_id();
        b.active_scan_node = Some(id);
        b.store.clouds.insert(id, Arc::new(PointCloudBuffer::default()));
        let mode = ResolutionMode::Adaptive { min_mm: 0.2, max_mm: 0.5 };
        b.send(UiCommand::Capture(CaptureCmd::SetLiveResolution(mode))).unwrap();
        b.reset_live_fusion(0.5).unwrap();
        for frame in 0..2 {
            assert!(b.fusion.try_integrate(adaptive_test_job(frame)));
        }
        b.fusion.rebuild_live_surface(1.0, 2);
        assert!(b.fusion.share_volume().is_none()); // Barrier after surface rebuild.
        b.poll_fusion_updates();
        let before = b.snapshot();
        let data = before.device.live_voxels.as_ref().unwrap();
        assert_eq!(data.node, id);
        assert_eq!(data.project_epoch, before.project_epoch);
        assert!(!data.cells.is_empty());
        b.fusion.rebuild_live_surface(1.0, 3);
        assert!(b.fusion.share_volume().is_none());
        b.poll_fusion_updates();
        assert!(b.store.clouds[&id].positions.is_empty());
        assert!(b.snapshot().device.live_voxels.is_none());
        b.reset_live_fusion(0.5).unwrap();
        assert!(b.fusion.share_volume().is_none());
        b.poll_fusion_updates();
        assert!(b.snapshot().device.live_voxels.is_none());
        assert!(b.snapshot().device.live_adaptive_stats.is_none());
    }

    #[test]
    fn manual_detail_button_uses_mapping_and_ignores_duplicate_packets() {
        use super::*;
        let mut b = LiveScannerBackend::new();
        let mut cfg = ButtonMappingConfig::default();
        cfg.zoom_in = ScannerButtonAction::ToggleDetail;
        cfg.zoom_out = ScannerButtonAction::BaseOnly;
        for a in ScannerButtonAction::ALL { assert_eq!(ScannerButtonAction::from_key(a.as_key()),Some(a)); }
        b.send(UiCommand::Capture(CaptureCmd::SetButtonConfig(cfg))).unwrap();
        let packet = |button,sequence| SessionPacket::Button(ButtonEvent {button, sequence, action:1});
        b.process_capture_packet(packet(RaptorButton::ZoomIn,1),Instant::now());
        assert!(!b.state.device.detail_active);
        b.send(UiCommand::Capture(CaptureCmd::SetManualResolution(0.5))).unwrap();
        b.state.device.session_state = ScanSessionState::Scanning;
        assert!(b.send(UiCommand::Capture(CaptureCmd::SetManualResolution(0.4))).is_err());
        for seq in [2,2,3,4] {
            b.process_capture_packet(packet(RaptorButton::ZoomIn,seq),Instant::now());
            assert_eq!(b.state.device.detail_active,seq!=3);
        }
        b.process_capture_packet(packet(RaptorButton::ZoomOut,5),Instant::now());
        assert!(!b.state.device.detail_active);
        b.execute_button_action(ScannerButtonAction::DetailOnly,cfg);
        assert!(b.state.device.detail_active);
        b.send(UiCommand::Capture(CaptureCmd::StopScan)).unwrap();
        assert!(!b.state.device.detail_active);
    }

    #[test]
    fn p6_missing_memory_reading_never_reopens_fusion() {
        use scan_api::memory::MemoryReading;
        let mut b = LiveScannerBackend::offline();
        b.apply_memory_reading(None);
        assert_eq!(b.state.device.memory_blocked, cfg!(target_os = "linux"));
        b.apply_memory_reading(Some(MemoryReading { available_mib: 32000, rss_mib: 100 }));
        assert!(!b.state.device.memory_blocked);
        // Flat model: 3000 MiB available yields a 2400 MiB budget — usable.
        b.apply_memory_reading(Some(MemoryReading { available_mib: 3000, rss_mib: 100 }));
        assert!(!b.state.device.memory_blocked);
        // Essentially no memory: nothing usable, integration blocks.
        b.apply_memory_reading(Some(MemoryReading { available_mib: 1, rss_mib: 100 }));
        assert!(b.state.device.memory_blocked);
        b.apply_memory_reading(None);
        b.apply_memory_reading(None);
        assert!(b.state.device.memory_blocked);
        assert_eq!(b.state.device.volume_budget_mb, 0);
        b.apply_memory_reading(Some(MemoryReading { available_mib: 32000, rss_mib: 100 }));
        assert!(!b.state.device.memory_blocked);
    }

    #[test]
    fn p6_fixed_chunks_block_until_budget_fits_or_scan_ends() {
        use crate::fusion_worker::capture_stop_tests::adaptive_test_job;
        use scan_api::memory::MemoryReading;
        let mut b = LiveScannerBackend::offline();
        b.reset_live_fusion(0.5).unwrap();
        b.state.device.session_state = ScanSessionState::Scanning;
        b.memory_baseline = Some(100);
        let reading = |mb| Some(MemoryReading { available_mib: (mb * 5 + 3) / 4, rss_mib: 100 });
        let mut seed = adaptive_test_job(0);
        for (i, point) in seed.points.iter_mut().enumerate() {
            point[0] = i as f64 * 32.0;
        }
        assert!(b.fusion.try_integrate(seed));
        let volume = b.fusion.share_volume().unwrap();
        let used = volume.lock().unwrap().chunk_bytes() as u64 / (1024 * 1024);
        assert!(used > 1);
        for round in 0..2 {
            b.apply_memory_reading(reading(1));
            let mut job = adaptive_test_job(1);
            job.budget_mib = Some(1);
            assert!(b.fusion.try_integrate(job));
            b.fusion.share_volume().unwrap();
            b.poll_fusion_updates();
            assert!(b.state.device.memory_blocked);
            b.apply_memory_reading(reading(1));
            assert!(b.state.device.memory_blocked);
            b.apply_memory_reading(reading(used));
            assert!(b.state.device.memory_blocked);
            if round == 0 {
                b.apply_memory_reading(reading(used + 1));
                assert!(!b.state.device.memory_blocked);
            }
        }
        b.send(UiCommand::Capture(CaptureCmd::StopScan)).unwrap();
        b.apply_memory_reading(reading(1));
        assert!(!b.state.device.memory_blocked);
        b.reset_live_fusion(0.5).unwrap();
        b.memory_baseline = Some(100); // Replace real process RSS with the fixture baseline.
        b.apply_memory_reading(reading(1));
        assert!(!b.state.device.memory_blocked);
        assert!(!b.volume_limited);
    }

    #[test]
    fn voxel_pitch_never_overrides_noise_filter() {
        use super::*;
        let mut b = LiveScannerBackend::offline();
        b.state.device.scan_mode = ScanMode::BlueLaser7Line;
        for voxel_mm in [0.05, 0.2, 0.5] {
            b.state.device.live_resolution = ResolutionMode::Fixed { voxel_mm };
            for filter in [scan_api::NoiseFilter::Classic, scan_api::NoiseFilter::Off] {
                b.state.device.noise_filter = filter;
                assert_eq!(b.surface_thresholds(), filter.thresholds());
            }
        }
    }

    #[test]
    fn p6_reserve_blocks_only_fusion_and_manual_limit_can_exceed_eight_gib() {
        use super::*;
        use scan_api::memory::MemoryReading;
        let mut b=LiveScannerBackend::new();
        b.send(UiCommand::Capture(CaptureCmd::SetMemoryPolicy {automatic:false,manual_mb:16384,reserve_pct:20})).unwrap();
        b.send(UiCommand::Capture(CaptureCmd::SetNoiseFilter(scan_api::NoiseFilter::Adaptive))).unwrap();
        b.memory_baseline=Some(100);
        b.apply_memory_reading(Some(MemoryReading{available_mib:64000,rss_mib:100}));
        assert_eq!(b.state.device.volume_budget_mb,16384);
        b.state.device.session_state=ScanSessionState::Scanning;
        // Flat model: 3500 available is a legitimate ~2800 MiB budget. Blocking
        // needs real scarcity: growth (100) past the shrunken budget (80).
        b.apply_memory_reading(Some(MemoryReading{available_mib:100,rss_mib:200}));
        assert!(b.state.device.memory_blocked);
        assert_eq!(b.state.device.session_state,ScanSessionState::Scanning);
        assert!(b.send(UiCommand::Capture(CaptureCmd::SetNoiseFilter(scan_api::NoiseFilter::Off))).is_err());
        assert!(b.send(UiCommand::Capture(CaptureCmd::SetFusionRamMb(512))).is_err());
        b.apply_memory_reading(Some(MemoryReading{available_mib:32000,rss_mib:200}));
        assert!(!b.state.device.memory_blocked);
        assert!(b.state.device.volume_budget_mb>8192);
    }

    #[test]
    fn adaptive_live_resolution_changes_pre_arm_and_is_locked_during_scan() {
        use super::*;
        let mut backend = LiveScannerBackend::new();
        let mode = ResolutionMode::Adaptive { min_mm: 0.2, max_mm: 0.5 };
        backend.send(UiCommand::Capture(CaptureCmd::SetLiveResolution(mode))).unwrap();
        assert_eq!(backend.snapshot().device.live_resolution, mode);
        backend.send(UiCommand::Capture(CaptureCmd::SetFusionRamMb(512))).unwrap();
        backend.state.device.session_state = ScanSessionState::Scanning;
        assert!(backend.send(UiCommand::Capture(CaptureCmd::SetFusionRamMb(256))).is_err());
        assert_eq!(backend.snapshot().device.fusion_ram_mb,512);
        assert!(backend.send(UiCommand::Capture(CaptureCmd::SetLiveResolution(ResolutionMode::Fixed { voxel_mm: 0.3 }))).is_err());
        assert_eq!(backend.snapshot().device.live_resolution, mode);
    }
    use super::*;
    use std::collections::VecDeque;

    #[test]
    fn laser_mode_detects_markers_without_brightness_alternation() {
        let mut backend = LiveScannerBackend::disconnected();
        let mut gray = vec![15; 128 * 128];
        for (cx, cy) in [(30i32, 30i32), (80, 40), (50, 95)] {
            for dy in -4..=4 {
                for dx in -4..=4 {
                    if dx * dx + dy * dy <= 16 {
                        gray[((cy + dy) * 128 + cx + dx) as usize] = 225;
                    }
                }
            }
        }
        for y in 10..110 {
            gray[y * 128 + 100] = 240;
            gray[y * 128 + 101] = 240;
        }
        // Constant scene, laser-mode flag set: both consecutive frames retain markers.
        for timestamp in [20_000, 40_000] {
            backend.process_ir1_frame(128, 128, &gray, timestamp, true);
            assert_eq!(backend.state.device.detected_markers, 3);
        }
    }
    #[test]
    fn ir_restart_does_not_pair_pre_restart_right_with_fresh_left() {
        let mut b = LiveScannerBackend::offline();
        b.state.device.session_state = ScanSessionState::Scanning;
        b.capture_after_us = 100_000;
        b.ir_restart_used = true;
        let right = SessionPacket::Ir2 {
            sequence: 1, timestamp_us: 99_999, width: 8, height: 8, gray8: vec![0; 64],
        };
        let left = SessionPacket::Ir1 {
            sequence: 1, timestamp_us: 100_001, width: 8, height: 8,
            gray8: vec![0; 64], is_laser_frame: true,
        };
        assert!(!b.process_capture_packet(right, Instant::now()));
        assert!(!b.process_capture_packet(left, Instant::now()));
        let fresh = SessionPacket::Ir2 {
            sequence: 2, timestamp_us: 100_002, width: 8, height: 8, gray8: vec![0; 64],
        };
        assert!(b.process_capture_packet(fresh, Instant::now()));
    }

    #[test]
    fn startup_backlog_does_not_consume_pair_budget_or_drive_preview() {
        let mut b = LiveScannerBackend::offline();
        b.is_armed_preview = true;
        b.wait_for_stereo(100_000);
        for sequence in 0..=5 {
            let timestamp_us = i64::from(sequence) * 20_000;
            let left = SessionPacket::Ir1 {
                sequence, timestamp_us, width: 8, height: 8,
                gray8: vec![0; 64], is_laser_frame: true,
            };
            let right = SessionPacket::Ir2 {
                sequence, timestamp_us, width: 8, height: 8, gray8: vec![0; 64],
            };
            assert!(!b.process_capture_packet(left, Instant::now()));
            assert_eq!(b.process_capture_packet(right, Instant::now()), sequence == 5);
            assert_eq!(b.state.device.waiting_for_stereo, sequence < 5);
        }
        assert_eq!(b.fps_frames, 1);
    }

    #[test]
    fn yields_after_a_pair_without_consuming_the_next_frame() {
        let mut backend = LiveScannerBackend::disconnected();
        let mut packets = VecDeque::new();
        for sequence in 0..3 {
            let timestamp_us = sequence as i64 * 20_000;
            packets.push_back((
                SessionPacket::Ir1 {
                    sequence,
                    timestamp_us,
                    width: 8,
                    height: 8,
                    gray8: vec![0; 64],
                    is_laser_frame: true,
                },
                Instant::now(),
            ));
            packets.push_back((
                SessionPacket::Ir2 {
                    sequence,
                    timestamp_us,
                    width: 8,
                    height: 8,
                    gray8: vec![0; 64],
                },
                Instant::now(),
            ));
        }
        // A slow machine can yield before pairing, but never processes two pairs in one slice.
        for expected in 1..=3 {
            let deadline = Instant::now() + Duration::from_secs(5);
            while backend.fps_frames < expected {
                assert!(Instant::now() < deadline);
                backend.process_capture_packets(|_| packets.pop_front());
            }
            assert_eq!(backend.fps_frames, expected);
            assert_eq!(packets.len(), (3 - expected) as usize * 2);
            assert_eq!(
                backend.ir1_preview.as_ref().unwrap().timestamp_us,
                (expected - 1) as i64 * 20_000
            );
            assert!(backend.capture_yielded);
        }
        backend.process_capture_packets(|_| packets.pop_front());
        assert!(!backend.capture_yielded);
        assert_eq!(backend.synchronizer.discarded, 0);
    }

    #[test]
    fn time_budget_leaves_unread_packets_in_the_source() {
        let mut backend = LiveScannerBackend::disconnected();
        let (tx, rx) = std::sync::mpsc::sync_channel(2);
        for timestamp_us in [1, 2] {
            let sample = scan_driver::hid::ImuSample {
                timestamp_us,
                ..Default::default()
            };
            tx.send((SessionPacket::Imu(sample), Instant::now()))
                .unwrap();
        }
        backend.process_capture_packets(|_| {
            let packet = rx.try_recv().ok()?;
            std::thread::sleep(Duration::from_millis(5));
            Some(packet)
        });
        assert!(backend.capture_yielded);
        assert_eq!(backend.last_imu_ts_us, Some(1));
        backend.process_capture_packets(|_| rx.try_recv().ok());
        assert_eq!(backend.last_imu_ts_us, Some(2));
        assert!(!backend.capture_yielded);
    }

    #[test]
    fn armed_to_scanning_keeps_camera_pose_continuous() {
        let mut backend = LiveScannerBackend::disconnected();
        backend.is_armed_preview = true;
        backend.state.device.session_state = ScanSessionState::Paused;
        backend.world_origin_mm = Some([66.8, 0.0, 275.0]);
        backend.update_scanner_pose();

        // Simulate rotating the scanner while aiming during Armed preview.
        for _ in 0..25 {
            backend
                .imu
                .update([0.4, -0.6, 0.2], [0.0, -9.81, 0.0], 0.02);
        }
        backend.update_scanner_pose();
        let armed_pose = backend.state.scanner_pose.expect("armed pose");

        // Transition to Scanning and lock initial identity pose.
        backend.is_armed_preview = false;
        backend.state.device.session_state = ScanSessionState::Scanning;
        backend.current_marker_pose = Some(Pose3::identity());
        backend.update_scanner_pose();
        let scan_pose = backend.state.scanner_pose.expect("scanning pose");

        for k in 0..3 {
            assert!(
                (armed_pose.eye_mm[k] - scan_pose.eye_mm[k]).abs() < 1e-4,
                "eye jumped on axis {k}: armed={:?}, scan={:?}",
                armed_pose.eye_mm,
                scan_pose.eye_mm
            );
            assert!(
                (armed_pose.target_mm[k] - scan_pose.target_mm[k]).abs() < 1e-4,
                "target jumped on axis {k}: armed={:?}, scan={:?}",
                armed_pose.target_mm,
                scan_pose.target_mm
            );
        }
    }

    #[test]
    fn capture_report_does_not_repeat_old_decode_fault_on_transport_rejection() {
        let mut b = LiveScannerBackend::disconnected();
        let mut h = scan_driver::SessionHealth {
            rejected_frames: 2,
            decode_errors: 2,
            last_decode_error: Some("IR1 #204".into()),
            ..Default::default()
        };
        b.update_capture_totals(&h, false, true);
        h.rejected_frames += 1;
        b.update_capture_totals(&h, false, true);
        assert_eq!(b.state.logs.iter().filter(|l| l.message.contains("IR1 #204")).count(), 1);
        assert!(b.state.logs.iter().last().unwrap().message.contains("0 new decode errors"));
        h.decode_errors += 1;
        h.last_decode_error = Some("IR1 #205".into());
        b.update_capture_totals(&h, true, true);
        assert!(b.state.logs.iter().last().unwrap().message.contains("IR1 #205"));
    }

    #[test]
    fn p7_capture_totals_survive_resync_without_double_counting() {
        let mut b = LiveScannerBackend::disconnected();
        let first = scan_driver::SessionHealth { rejected_frames: 105, decode_errors: 85, ir1_missing_estimate: 8, ..Default::default() };
        let next = scan_driver::SessionHealth { rejected_frames: 4, decode_errors: 3, ir1_missing_estimate: 1, ..Default::default() };
        b.update_capture_totals(&first, false, false);
        b.update_capture_totals(&first, true, true);
        b.update_capture_totals(&next, false, true);
        b.update_capture_totals(&next, true, true);
        assert_eq!(b.performance_capture_counts, (0, 109));
        assert_eq!(b.state.device.rejected_frames, 109);
        assert_eq!(b.state.device.ir1_missing_estimate, 9);
        assert_eq!(b.state.device.dropped_packets, 0);
        assert_eq!(b.state.device.skipped_fusion, 0);
        assert_eq!(b.state.logs.iter().filter(|l| l.message.contains("88 decode errors")).count(), 1);
    }

    #[test]
    fn marker_seeding_does_not_immediately_report_tracking_lost() {
        let mut backend = LiveScannerBackend::disconnected();
        backend.calibration = Some(ScannerCalibration {
            ir1_intrinsics: scan_cal::CameraIntrinsics {
                width: 128,
                height: 64,
                fx: 100.,
                fy: 100.,
                cx: 64.,
                cy: 32.,
            },
            ir2_intrinsics: scan_cal::CameraIntrinsics {
                width: 128,
                height: 64,
                fx: 100.,
                fy: 100.,
                cx: 72.,
                cy: 32.,
            },
            rgb_intrinsics: scan_cal::CameraIntrinsics {
                width: 128,
                height: 64,
                fx: 100.,
                fy: 100.,
                cx: 64.,
                cy: 32.,
            },
            ir1_distortion: Default::default(),
            ir2_distortion: Default::default(),
            rgb_distortion: Default::default(),
            ir1_to_ir2: Default::default(),
            ir1_to_rgb: Default::default(),
            laser_planes: Vec::new(),
            imu: Default::default(),
            frame_mapping: Default::default(),
        });
        backend.state.device.scan_mode = ScanMode::BlueLaser7Line;
        backend.state.device.tracking_mode = TrackingMode::Marker;
        backend.state.device.session_state = ScanSessionState::Scanning;
        backend.capture_after_us = 0;

        let blank = vec![0u8; 128 * 64];
        for i in 1..=9 {
            backend.process_ir1_frame(128, 64, &blank, i * 20_000, true);
            assert_eq!(
                backend.state.device.tracking_health,
                TrackingHealth::Degraded,
                "frame {i} should remain Degraded while acquiring initial marker lock"
            );
        }
        backend.process_ir1_frame(128, 64, &blank, 200_000, true);
        assert_eq!(backend.state.device.tracking_health, TrackingHealth::Lost);
        for i in 11..=140 {
            backend.process_ir1_frame(128, 64, &blank, i * 20_000, true);
        }
        assert!(!backend.state.logs.iter().any(|e| e.message.contains("DBG-resume")));
        assert_eq!(backend.state.logs.iter().filter(|e| e.message.contains("Tracking: ")).count(), 1);
        backend.state.device.laser_enabled = true;
        backend.process_ir1_frame(128, 64, &blank, 20_000_000, true);
        assert_eq!(backend.last_emitter_reassert_us, 0, "a single blank frame must not trigger emitter writes");
        for i in 1..=30 {
            backend.process_ir1_frame(128, 64, &blank, 20_000_000 + i * 20_000, true);
        }
        assert!(backend.last_emitter_reassert_us >= 20_500_000);
        backend.session = Some(super::capture_rc_tests::disconnected_session());
        // Keep real-clock AE settling out of this synthetic frame timeline.
        backend.state.device.auto_exposure = false;
        for i in 0..=30 {
            backend.process_ir1_frame(128, 64, &blank, 31_000_000 + i * 20_000, true);
        }
        assert!(backend.state.logs.iter().any(|e| e.message.contains("laser unavailable")));
    }

    #[test]
    fn lost_tracking_freezes_scanner_pose_against_imu_drift() {
        let mut backend = LiveScannerBackend::disconnected();
        backend.world_origin_mm = Some([66.8, 0.0, 275.0]);
        backend.state.device.session_state = ScanSessionState::Scanning;
        backend.state.device.tracking_health = TrackingHealth::Locked;
        backend.current_marker_pose = Some(Pose3::identity());
        backend.update_scanner_pose();
        let locked_pose = backend.state.scanner_pose.expect("locked pose");

        // Simulate tracking loss + gyro drift + working distance jump.
        backend.state.device.tracking_health = TrackingHealth::Lost;
        backend.state.device.working_distance_mm = Some(420.0);
        for _ in 0..20 {
            backend
                .imu
                .update([0.5, -0.4, 0.3], [0.0, -9.81, 0.0], 0.02);
        }
        backend.update_scanner_pose();
        let after_lost = backend.state.scanner_pose.expect("frozen pose");
        assert_eq!(locked_pose.eye_mm, after_lost.eye_mm);
        assert_eq!(locked_pose.target_mm, after_lost.target_mm);
    }

    fn raptor_without_cameras() -> scan_driver::usb::UsbDeviceInfo {
        scan_driver::usb::UsbDeviceInfo {
            vid: scan_driver::RAPTOR_VID,
            pid: scan_driver::RAPTOR_PID,
            bus_num: 1,
            dev_num: 5,
            speed_mbps: "5000".into(),
            manufacturer: "Orbbec".into(),
            product: "CR-Scan Raptor".into(),
            serial: None,
            sysfs_dir: std::path::PathBuf::from("/sys/bus/usb/devices/fake"),
            video_nodes: Vec::new(),
            hid_nodes: Vec::new(),
        }
    }

    #[test]
    fn ir_watchdog_detects_continuous_decodes_without_a_stereo_pair() {
        let mut b = LiveScannerBackend::offline();
        b.state.device.driver_id = "creality-raptor".into();
        b.state.device.scan_mode = ScanMode::BlueLaser7Line;
        b.state.device.session_state = ScanSessionState::Scanning;
        b.state.device.laser_enabled = true;
        b.capture_after_us = 100_000;
        let h = scan_driver::SessionHealth {
            last_decoded_ir_us: [900_000, 910_000], ..Default::default()
        };
        let start = Instant::now() - Duration::from_millis(810);
        for i in 0..=40 {
            let t = 100_000 + i * 20_000;
            let q = start + Duration::from_micros((t - 100_000) as u64);
            assert!(!b.process_capture_packet(SessionPacket::Ir1 {
                sequence: i as u32, timestamp_us: t, width: 8, height: 8,
                gray8: vec![0; 64], is_laser_frame: true,
            }, q));
            assert!(!b.process_capture_packet(SessionPacket::Ir2 {
                sequence: i as u32, timestamp_us: t + 10_000, width: 8, height: 8,
                gray8: vec![0; 64],
            }, q + Duration::from_millis(10)));
            if i < 38 { assert_eq!(b.stalled_ir(&h, 910_000), None); }
        }
        assert_eq!(b.stalled_ir(&h, 910_000), Some(0));
        b.state.device.session_state = ScanSessionState::Paused;
        assert_eq!(b.stalled_ir(&h, 910_000), None);
        b.state.device.session_state = ScanSessionState::Scanning;
        assert!(b.process_capture_packet(SessionPacket::Ir1 {
            sequence: 41, timestamp_us: 910_000, width: 8, height: 8,
            gray8: vec![0; 64], is_laser_frame: true,
        }, Instant::now()));
        assert_eq!(b.stalled_ir(&h, 910_000), None);
    }

    #[test]
    fn ir_watchdog_times_out_even_before_first_decodable_frame() {
        let mut b = LiveScannerBackend::offline();
        b.state.device.driver_id = "creality-raptor".into();
        b.state.device.scan_mode = ScanMode::BlueLaser7Line;
        b.state.device.session_state = ScanSessionState::Scanning;
        b.state.device.laser_enabled = true;
        let mut h = scan_driver::SessionHealth::default();
        assert_eq!(b.stalled_ir(&h, 900_000), None);
        b.capture_after_us = 100_000;
        h.last_decoded_ir_us = [0, 850_000];
        assert_eq!(b.stalled_ir(&h, 849_999), None);
        assert_eq!(b.stalled_ir(&h, 850_000), Some(1));
        h.last_decoded_ir_us.swap(0, 1);
        assert_eq!(b.stalled_ir(&h, 850_000), Some(2));
        b.state.device.session_state = ScanSessionState::Paused;
        assert_eq!(b.stalled_ir(&h, 850_000), None);
    }

    #[test]
    fn ir_watchdog_recovers_only_a_sustained_active_camera_outage_once() {
        let mut b = LiveScannerBackend::offline();
        b.state.device.driver_id = "creality-raptor".into();
        b.state.device.scan_mode = ScanMode::BlueLaser7Line;
        b.state.device.session_state = ScanSessionState::Scanning;
        b.state.device.laser_enabled = true;
        b.capture_after_us = 100_000;
        let mut h = scan_driver::SessionHealth {
            last_decoded_ir_us: [100_000, 850_000], ..Default::default()
        };
        assert_eq!(b.stalled_ir(&h, 849_999), None);
        assert_eq!(b.stalled_ir(&h, 850_000), Some(1));
        h.last_decoded_ir_us.swap(0, 1);
        assert_eq!(b.stalled_ir(&h, 850_000), Some(2));
        b.capture_after_us = 840_000;
        assert_eq!(b.stalled_ir(&h, 850_000), None);
        b.capture_after_us = 100_000;
        b.state.device.laser_enabled = false;
        assert_eq!(b.stalled_ir(&h, 850_000), None);
        b.state.device.laser_enabled = true;
        b.ir_restart_used = true;
        // Restart budget controls the response, not detection of later outages.
        assert_eq!(b.stalled_ir(&h, 850_000), Some(2));
    }

    #[test]
    fn ir_watchdog_failed_pause_stops_instead_of_leaving_active_emitters() {
        struct FailedPause;
        impl ScannerSession for FailedPause {
            fn try_recv_timed(&self) -> Option<(SessionPacket, Instant)> { None }
            fn set_emitter_state(&self, _: EmitterState) -> std::io::Result<()> {
                Err(std::io::Error::other("preview unavailable"))
            }
            fn set_exposure_us(&self, _: u32) -> std::io::Result<()> { unreachable!() }
            fn set_laser_enabled(&self, _: bool) -> std::io::Result<()> { unreachable!() }
            fn set_led_level(&self, _: u8) -> std::io::Result<()> { unreachable!() }
            fn set_record_sink(&self, _: Option<scan_driver::RecordSink>) {}
            fn health(&self) -> scan_driver::SessionHealth { Default::default() }
            fn stop(&mut self) {}
        }
        let mut b = LiveScannerBackend::offline();
        b.session = Some(Box::new(FailedPause));
        b.state.device.session_state = ScanSessionState::Scanning;
        b.state.device.laser_enabled = true;
        b.pause_after_ir_outage();
        assert!(b.session.is_none());
        assert!(!b.state.device.laser_enabled);
        assert_ne!(b.state.device.session_state, ScanSessionState::Scanning);
    }

    #[test]
    fn ir_watchdog_second_outage_pauses_until_a_fresh_pair_and_explicit_resume() {
        let mut b = LiveScannerBackend::offline();
        b.device = b.registry.discover_from_usb(&[raptor_without_cameras()]).pop();
        b.session = Some(super::capture_rc_tests::connected_session());
        b.state.device.driver_id = "creality-raptor".into();
        b.state.device.scan_mode = ScanMode::BlueLaser7Line;
        b.state.device.session_state = ScanSessionState::Scanning;
        b.state.device.laser_enabled = true;
        b.capture_after_us = monotonic_us() - 800_000;
        b.ir_restart_used = true;
        let dir = std::env::temp_dir().join(format!("ir-repeat-{}-{}", std::process::id(), monotonic_us()));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("repeat.raptor-raw");
        b.start_recording(path.clone()).unwrap();
        b.tick(0.01);
        assert_eq!(b.state.device.session_state, ScanSessionState::Paused);
        assert!(b.session.is_some() && b.state.recording_raw && b.state.device.waiting_for_stereo);
        let cutoff = b.stereo_after_us;
        b.confirm_stereo(cutoff - 1, cutoff);
        b.toggle_physical_start_pause();
        assert_eq!(b.state.device.session_state, ScanSessionState::Paused);
        b.confirm_stereo(cutoff, cutoff);
        assert_eq!(b.state.device.session_state, ScanSessionState::Paused);
        b.toggle_physical_start_pause();
        assert_eq!(b.state.device.session_state, ScanSessionState::Scanning);
        assert!(b.ir_restart_used);
        b.stop_recording().unwrap();
        let mut reader = scan_io::raw_recording::RawReader::open(std::fs::File::open(path).unwrap()).unwrap();
        let mut pauses = Vec::new();
        while let Some(record) = reader.next_record().unwrap() {
            if record.kind == StreamKind::SessionEvent {
                let event = SessionEventRecord::decode(&record.payload).unwrap();
                if event.phase == SessionPhase::Pause { pauses.push(event.reason); }
            }
        }
        assert_eq!(pauses, [SessionReason::Error]);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn ir_watchdog_failed_restart_marks_raw_incomplete_and_exits_capture() {
        let mut b = LiveScannerBackend::offline();
        b.device = b.registry.discover_from_usb(&[raptor_without_cameras()]).pop();
        b.session = Some(super::capture_rc_tests::connected_session());
        b.state.device.session_state = ScanSessionState::Scanning;
        let dir = std::env::temp_dir().join(format!("ir-outage-{}-{}", std::process::id(), monotonic_us()));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("outage.raptor-raw");
        b.start_recording(path.clone()).unwrap();
        b.resync_ir();
        assert!(b.session.is_none() && !b.state.recording_raw);
        assert_eq!(b.state.device.session_state, ScanSessionState::Ready);
        let mut reader = scan_io::raw_recording::RawReader::open(std::fs::File::open(path).unwrap()).unwrap();
        let mut phases = Vec::new();
        while let Some(record) = reader.next_record().unwrap() {
            if record.kind == StreamKind::SessionEvent {
                let event = SessionEventRecord::decode(&record.payload).unwrap();
                phases.push((event.phase, event.reason));
            }
        }
        assert!(b.state.recording_stats.incomplete);
        assert!(phases.contains(&(SessionPhase::Pause, SessionReason::Error)), "{phases:?}");
        assert_eq!(phases.last(), Some(&(SessionPhase::Stop, SessionReason::Error)));
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn failed_resync_blocks_rearm_until_adaptive_surface_finishes() {
        let mut b = LiveScannerBackend::offline();
        b.device = b.registry.discover_from_usb(&[raptor_without_cameras()]).pop();
        b.state.device.session_state = ScanSessionState::Scanning;
        b.scan_used_adaptive = true;
        let id = b.store.alloc_id();
        b.active_scan_node = Some(id);
        b.store.clouds.insert(id, Arc::new(PointCloudBuffer::default()));
        b.resync_ir();
        assert_eq!(b.state.device.session_state, ScanSessionState::Ready);
        assert_eq!(b.final_surface.as_ref().map(|(node, _)| *node), Some(id));
        assert!(b.arm_scanner().unwrap_err().contains("still finishing its surface"));
    }

    #[test]
    fn cbr1_switch_and_disconnect_clear_button_history() {
        let mut b = LiveScannerBackend::offline();
        let mut dev = b.registry.discover_from_usb(&[raptor_without_cameras()]).remove(0);
        b.activate_discovered(dev.clone());
        b.last_button_seq = Some(42);
        b.last_center_press = Some(Instant::now());
        b.activate_discovered(dev.clone());
        assert_eq!(b.last_button_seq, Some(42));
        dev.info.id = ScannerId("test:other".into());
        b.activate_discovered(dev);
        assert!(b.last_button_seq.is_none() && b.last_center_press.is_none());
        b.last_button_seq = Some(42);
        b.last_center_press = Some(Instant::now());
        b.update_discovery(vec![], true);
        assert!(b.last_button_seq.is_none() && b.last_center_press.is_none());
    }

    #[test]
    fn async_mesh_cancel_preserves_input_and_completed_edit_can_be_undone() {
        let mut b = LiveScannerBackend::offline();
        b.idle_buttons_suspended = true;
        let target = b.save_live_adaptive_mesh(&scan_slam::tsdf::TsdfMesh {
            vertices: vec![[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]],
            normals: vec![[0., 0., 1.]; 3],
            indices: vec![[0, 1, 2]],
            ..Default::default()
        });
        let original = b.store.meshes[&target].clone();
        let smooth = UiCommand::Mesh(scan_api::MeshCmd::SmoothMesh { target, iterations: 1, lambda: 0.1 });
        let finish = |b: &mut LiveScannerBackend| {
            let deadline = Instant::now() + Duration::from_secs(5);
            while b.snapshot().active_job.is_some() {
                assert!(Instant::now() < deadline);
                std::thread::yield_now();
                b.tick(0.0);
            }
        };
        b.send(smooth.clone()).unwrap();
        assert!(b.snapshot().active_job.is_some());
        assert!(b.send(UiCommand::Scene(SceneCmd::DeleteNode(target))).is_err());
        assert!(b.send(UiCommand::Project(scan_api::ProjectCmd::NewProject)).is_err());
        b.send(UiCommand::Mesh(scan_api::MeshCmd::CancelJob)).unwrap();
        finish(&mut b);
        assert!(Arc::ptr_eq(&original, &b.store.meshes[&target]));
        b.send(smooth).unwrap();
        finish(&mut b);
        assert_eq!(b.store.meshes[&target].revision, original.revision + 1);
        b.send(UiCommand::Scene(SceneCmd::Undo)).unwrap();
        assert_eq!(b.store.meshes[&target].positions, original.positions);
    }

    #[test]
    fn passive_idle_never_opens_hid_on_connect_stop_or_wizard_exit() {
        let mut b = LiveScannerBackend::offline();
        let mut dev = b.registry.discover_from_usb(&[raptor_without_cameras()]).remove(0);
        dev.hidraw_path = Some("/dev/null".into());
        b.update_discovery(vec![dev], false);
        assert_eq!(b.state.device.session_state, ScanSessionState::Ready);
        assert!(b.idle_hid.is_none(), "discovery must not acquire HID");
        for cmd in [CaptureCmd::StopScan, CaptureCmd::SetIdleButtonsSuspended(true),
                    CaptureCmd::SetIdleButtonsSuspended(false)] {
            b.send(UiCommand::Capture(cmd)).unwrap();
            assert!(b.idle_hid.is_none());
        }
    }

    #[test]
    fn passive_idle_start_button_stays_enabled_until_cancelled() {
        check_idle_listener(Duration::ZERO);
    }

    #[test]
    #[ignore = "real-time check beyond the old 60-second deadline"]
    fn idle_start_without_time_limit() {
        check_idle_listener(Duration::from_secs(61));
    }

    fn check_idle_listener(wait: Duration) {
        use std::os::fd::AsRawFd;
        let (reader, writer) = std::io::pipe().unwrap();
        let mut b = LiveScannerBackend::offline();
        let mut dev = b.registry.discover_from_usb(&[raptor_without_cameras()]).remove(0);
        dev.hidraw_path = Some(format!("/proc/self/fd/{}", reader.as_raw_fd()).into());
        let id = dev.info.id.clone();
        b.update_discovery(vec![dev], false);
        let listen = UiCommand::Capture(CaptureCmd::ListenForStart(id));
        b.send(listen.clone()).unwrap();
        assert!(b.snapshot().device.idle_start_enabled);
        b.send(UiCommand::Capture(CaptureCmd::CancelStartListener)).unwrap();
        assert!(b.idle_hid.is_none());
        b.send(listen.clone()).unwrap();
        std::thread::sleep(wait);
        b.poll_idle_buttons();
        assert!(b.idle_hid.is_some(), "listener must survive the old timeout");
        drop(writer);
        b.poll_idle_buttons();
        assert!(!b.snapshot().device.idle_start_enabled);
        b.send(listen.clone()).unwrap();
        b.send(UiCommand::Capture(CaptureCmd::SetIdleButtonsSuspended(true))).unwrap();
        assert!(b.idle_hid.is_none());
        assert!(b.send(listen.clone()).is_err());
        b.send(UiCommand::Capture(CaptureCmd::SetIdleButtonsSuspended(false))).unwrap();
        assert!(b.idle_hid.is_none());
        b.send(listen.clone()).unwrap();
        b.send(UiCommand::Capture(CaptureCmd::StopScan)).unwrap();
        assert!(b.idle_hid.is_none());
        b.emitter_shutdown_unconfirmed = true;
        assert!(b.send(listen).is_err());
    }

    #[test]
    fn raptor_diagnostics_reset_on_usb_replacement() {
        let mut b = LiveScannerBackend::offline();
        let mut dev = b.registry.discover_from_usb(&[raptor_without_cameras()]).remove(0);
        b.try_activate_discovered(dev.clone()).unwrap();
        b.state.device.fps = 12.;
        b.fps_frames = 6;
        b.state.device.dropped_packets = 42;
        dev.usb.dev_num += 1;
        b.try_activate_discovered(dev).unwrap();
        let d = b.snapshot().device;
        assert_eq!((d.fps, b.fps_frames, d.dropped_packets), (0., 0, 0));
    }

    #[test]
    fn quiet_fan_rejects_stale_or_active_requests_without_usb() {
        let mut b = LiveScannerBackend::offline();
        let found = b.registry.discover_from_usb(&[raptor_without_cameras()]);
        let id = found[0].info.id.clone();
        b.update_discovery(found, true);
        assert!(b.set_quiet_fan(&ScannerId("stale".into()), true).is_err());
        // A passive Raptor selection can request quiet without starting capture.
        assert!(b.set_quiet_fan(&id, true).unwrap_err().contains("Missing IR1"));
        assert!(b.session.is_none());
        for state in [ScanSessionState::Scanning, ScanSessionState::Paused] {
            b.state.device.session_state = state;
            assert!(b.set_quiet_fan(&id, true).unwrap_err().contains("Stop scanning"));
        }
        b.state.device.session_state = ScanSessionState::Ready;
        b.emitter_shutdown_unconfirmed = true;
        assert!(b.set_quiet_fan(&id, true).unwrap_err().contains("Stop scanning"));
        assert!(!b.snapshot().device.quiet_fan);
    }

    #[test]
    fn dashboard_starts_without_discovery_or_idle_buttons() {
        let mut b = LiveScannerBackend::for_dashboard();
        assert!(b.idle_buttons_suspended && b.idle_hid.is_none());
        assert!(b.arm_scanner().is_err());
        assert!(b.refresh_device().is_err());
        b.tick(2.0);
        assert!(b.device.is_none() && b.session.is_none());
    }

    #[test]
    fn cbr1_wizard_locks_device() {
        let mut b = LiveScannerBackend::offline();
        let found = b.registry.discover_from_usb(&[raptor_without_cameras()]);
        let id = found[0].info.id.clone();
        b.update_discovery(found, true);
        b.send(UiCommand::Capture(CaptureCmd::SetIdleButtonsSuspended(true))).unwrap();
        assert!(b.select_scanner(&id).is_err());
        b.update_discovery(vec![], true);
        assert_eq!(b.state.device.active_scanner_id.as_ref(), Some(&id));
        assert!(b.arm_scanner().unwrap_err().contains("calibration"));
        b.send(UiCommand::Capture(CaptureCmd::SetIdleButtonsSuspended(false))).unwrap();
        b.select_scanner(&id).unwrap();
    }

    #[test]
    fn cbr1_wizard_requires_unique_requested_serial() {
        let b = LiveScannerBackend::offline();
        let mut usb = raptor_without_cameras();
        let mut devices = b.registry.discover_from_usb(&[usb.clone()]);
        let missing = devices[0].info.id.clone();
        usb.serial = Some("target".into());
        devices.extend(b.registry.discover_from_usb(&[usb]));
        let target = devices[1].info.id.clone();
        use crate::calibration_worker::wizard_target;
        assert_eq!(wizard_target(devices.clone(), &target).unwrap().info.id, target);
        assert!(wizard_target(devices.clone(), &missing).is_err());
        assert!(wizard_target(devices.clone(), &ScannerId("gone".into())).is_err());
        devices.push(devices[1].clone());
        assert!(wizard_target(devices, &target).is_err());
    }

    #[test]
    fn cbr1_factory_and_effective_values_follow_mode_and_selection() {
        use scan_cal::cal_store::*;
        if std::env::var_os("CBR1_LIVE_TEST").is_none() {
            let root = std::env::temp_dir().join(format!("cbr1-live-{}", std::process::id()));
            std::fs::create_dir(&root).unwrap();
            let status = std::process::Command::new(std::env::current_exe().unwrap())
                .arg("cbr1_factory_and_effective_values").env("CBR1_LIVE_TEST", "1")
                .env("HOME", &root).env("XDG_CONFIG_HOME", &root).status().unwrap();
            std::fs::remove_dir_all(root).unwrap();
            assert!(status.success());
            return;
        }
        let mut b = LiveScannerBackend::offline();
        let driver = "creality-raptor";
        let scanner = "usb:1234:abcd:test";
        b.state.device.active_scanner_id = Some(ScannerId(scanner.into()));
        let k = scan_cal::CameraIntrinsics { width:1280, height:800, fx:1032.5, fy:1001., cx:620., cy:401. };
        let factory = ScannerCalibration {
            ir1_intrinsics:k, ir2_intrinsics:k, rgb_intrinsics:k, ir1_distortion:Default::default(),
            ir2_distortion:Default::default(), rgb_distortion:Default::default(),
            ir1_to_ir2:scan_cal::RigidTransform { translation:[-130.,0.,0.], ..Default::default() },
            ir1_to_rgb:Default::default(), imu:Default::default(), frame_mapping:Default::default(),
            laser_planes:(0..7).map(|i| scan_cal::LaserPlane::new(i,1.,0.,0.,-50.)).collect(),
        };
        let ov = SavedCalibrationOverride {
            snapshot: None,
            driver_id:driver.into(), board_serial:"board".into(), active:true, created_unix_s:1, pose_count:9,
            cmm_rms_3d_mm:0.02, factory_cmm_rms_3d_mm:0.03, laser_depth_rms_mm:0.04,
            factory_laser_depth_rms_mm:0.1, scale_error_180mm_mm:0., laser_planes:factory.laser_planes.clone(),
            ir1_to_ir2:scan_cal::RigidTransform { translation:[-129.,0.,0.], ..Default::default() },
        };
        let apply = |b:&mut LiveScannerBackend, mode| LiveScannerBackend::apply_host_cal_override(
            driver, mode, factory.clone(), &mut b.state, &mut b.events);
        save_driver_override(&ov).unwrap();
        assert_eq!(apply(&mut b, ScanMode::BlueLaser7Line), (factory.clone(), false));
        use scan_cal::calibrate_solve::{CalibrationMetrics, CalibrationSolveReport};
        let metrics = CalibrationMetrics {
            pose_count:9, total_dot_obs:342, cmm_rms_3d_mm:0.02, cmm_max_3d_mm:0.04,
            mean_scale_error_180mm_mm:0., stereo_reproj_rms_px:0.1, model_reproj_rms_px:0.1,
            depth_span_mm:150., laser_sample_count:500, laser_offset_rms_mm:0.01,
            laser_depth_rms_mm:0.04, per_plane:vec![],
        };
        let mut wizard = crate::calibration_worker::CalibrationWizardSnapshot {
            driver_id:driver.into(), board_serial:"board".into(),
            solve_report:Some(CalibrationSolveReport {
                calibrated:ov.apply_to_factory(&factory), factory_metrics:metrics.clone(), calibrated_metrics:metrics,
                holdout_factory_metrics:None, holdout_calibrated_metrics:None,
                baseline_factory_mm:130., baseline_calibrated_mm:129., baseline_delta_mm:-1.,
                stereo_rotation_delta_deg:0., planes_updated:[true;7], safety_passed:false,
                gate_failures:vec![], warnings:vec![],
            }), ..Default::default()
        };
        let target = ScannerId(scanner.into());
        wizard.save_and_activate(&target);
        assert!(wizard.last_error.is_some());
        assert!(list_versions(driver, scanner).unwrap().is_empty());
        wizard.solve_report.as_mut().unwrap().safety_passed = true;
        wizard.save_and_activate(&target);
        assert!(wizard.last_error.is_none());
        assert!(std::path::Path::new(wizard.saved_override_path.as_ref().unwrap()).is_file());
        wizard.save_and_activate(&target);
        assert_eq!(list_versions(driver, scanner).unwrap().len(), 1);
        for mode in [ScanMode::BlueLaserCrossLines, ScanMode::NirStructuredLight, ScanMode::NirBinned] {
            assert_eq!(apply(&mut b, mode), (factory.clone(), false));
        }
        let (effective, from_override) = apply(&mut b, ScanMode::BlueLaser7Line);
        assert!(from_override);
        assert_eq!(effective.ir1_to_ir2, ov.ir1_to_ir2);
        let (same, selected) = LiveScannerBackend::apply_host_cal_override(
            driver, ScanMode::BlueLaser7Line, effective.clone(), &mut b.state, &mut b.events);
        assert!(selected);
        assert_eq!(same, effective);
        // A newly selected calibration is a complete snapshot, not a patch
        // on top of whatever camera model happens to be loaded at startup.
        let mut changed = factory.clone();
        changed.ir1_intrinsics.fx += 5.;
        changed.ir2_distortion.k1 = 0.01;
        let (reloaded, selected) = LiveScannerBackend::apply_host_cal_override(
            driver, ScanMode::BlueLaser7Line, changed, &mut b.state, &mut b.events);
        assert!(selected);
        assert_eq!(reloaded, effective);
        let _ = apply(&mut b, ScanMode::BlueLaser7Line);
        for label in ["BlueLaser7Line", "1032.5", "px", "mm", "-130", "-129", "CBR1"] {
            assert!(b.state.device.factory_calibration_text.contains(label), "{label}");
        }
        select_version(driver, scanner, None).unwrap();
        assert_eq!(apply(&mut b, ScanMode::BlueLaser7Line), (factory, false));
        assert!(!b.state.device.factory_calibration_text.contains("-129"));
        b.update_discovery(vec![], true);
        assert!(b.state.device.factory_calibration_text.is_empty());
    }

    #[test]
    fn scanner_profile_switch_resets_settings_but_refresh_preserves_edits() {
        let mut b = LiveScannerBackend::offline();
        let mut dev = b.registry.discover_from_usb(&[raptor_without_cameras()]).remove(0);
        dev.info.id = ScannerId("test:profile:a".into());
        b.activate_discovered(dev.clone());
        b.state.device.exposure_us = 1500;
        b.state.device.auto_exposure = false;
        b.state.device.white_led_level = 3;
        b.state.device.color_mapping = true;
        b.activate_discovered(dev.clone());
        assert_eq!(b.state.device.exposure_us, 1500);
        assert!(!b.state.device.auto_exposure);
        dev.info.id = ScannerId("test:profile:b".into());
        b.activate_discovered(dev);
        assert!(b.state.device.auto_exposure);
        assert_ne!(b.state.device.exposure_us, 1500);
        assert_eq!(b.state.device.white_led_level, 0);
        assert!(!b.state.device.color_mapping);
    }

    #[test]
    fn scanner_profile_hotplug_replaces_device_at_same_count() {
        let mut b = LiveScannerBackend::offline();
        let mut found = b.registry.discover_from_usb(&[raptor_without_cameras()]);
        b.update_discovery(found.clone(), false);
        found[0].info.id = ScannerId("test:replacement".into());
        let replacement = found[0].info.clone();
        b.update_discovery(found, false);
        assert_eq!(b.state.device.active_scanner_id.as_ref(), Some(&replacement.id));
        assert_eq!(b.state.available_scanners, vec![replacement]);
    }

    #[test]
    fn scanner_profile_reload_rejects_stale_and_armed_targets_without_activation() {
        let mut b = LiveScannerBackend::offline();
        let found = b.registry.discover_from_usb(&[raptor_without_cameras()]);
        let id = found[0].info.id.clone();
        b.update_discovery(found, false);
        b.state.device.exposure_us = 1620;
        let logs = b.state.logs.len();
        let reload = |id| UiCommand::Capture(CaptureCmd::ReloadScannerProfile(id));
        assert!(b.send(reload(ScannerId("stale".into()))).is_err());
        assert_eq!(b.state.device.active_scanner_id.as_ref(), Some(&id));
        b.state.device.session_state = ScanSessionState::Paused;
        assert!(b.send(reload(id)).is_err());
        assert_eq!(b.state.device.session_state, ScanSessionState::Paused);
        assert_eq!(b.state.device.exposure_us, 1620);
        assert_eq!(b.state.logs.len(), logs);
    }

    #[test]
    fn scanner_profile_local_file_activation_and_reload() {
        // Isolate real profile I/O without changing the environment of parallel tests.
        let root = std::env::temp_dir().join(format!("backend-profiles-{}", std::process::id()));
        if std::env::var_os("SCAN_BACKEND_PROFILE_CHILD").is_none() {
            std::fs::create_dir(&root).unwrap();
            let status = std::process::Command::new(std::env::current_exe().unwrap())
                .args(["--exact", std::thread::current().name().unwrap()])
                .env("SCAN_BACKEND_PROFILE_CHILD", &root)
                .env("XDG_CONFIG_HOME", &root)
                .env("HOME", &root)
                .status().unwrap();
            std::fs::remove_dir_all(root).unwrap();
            assert!(status.success());
            return;
        }
        let dir = std::env::var_os("SCAN_BACKEND_PROFILE_CHILD").unwrap();
        assert_eq!(std::env::var_os("XDG_CONFIG_HOME").as_ref(), Some(&dir));
        assert_eq!(std::env::var_os("HOME").as_ref(), Some(&dir));
        let mut b = LiveScannerBackend::offline();
        let found = b.registry.discover_from_usb(&[raptor_without_cameras()]);
        let info = found[0].info.clone();
        let mut profile = ScannerProfile::from_device(&b.state.device);
        profile.mode = ScanMode::NirStructuredLight;
        profile.auto_exposure = false;
        profile.exposure_us = 1420;
        profile.buttons.double_press_ms = 710;
        profile.save(&info).unwrap();
        b.update_discovery(found, false);
        assert_eq!(b.state.device.scan_mode, profile.mode);
        assert_eq!(b.state.device.exposure_us, 1420);
        assert_eq!(b.state.device.button_config.double_press_ms, 710);
        profile.exposure_us = 1830;
        profile.save(&info).unwrap();
        let logs = b.state.logs.len();
        let reload = UiCommand::Capture(CaptureCmd::ReloadScannerProfile(info.id));
        b.state.device.session_state = ScanSessionState::Paused;
        assert!(b.send(reload.clone()).is_err());
        assert_eq!(b.state.device.exposure_us, 1420);
        b.state.device.session_state = ScanSessionState::Ready;
        b.send(reload).unwrap();
        assert_eq!(b.state.device.exposure_us, 1830);
        assert_eq!(b.state.logs.len(), logs);
        assert_eq!(b.state.device.session_state, ScanSessionState::Ready);
        assert!(b.session.is_none() && !b.state.device.laser_enabled);

        let mock_info = crate::MockScannerBackend::new().snapshot().available_scanners.remove(0);
        profile.save(&mock_info).unwrap();
        let mut mock = crate::MockScannerBackend::new();
        assert_eq!(mock.snapshot().device.exposure_us, 1830);
        profile.exposure_us = 1820;
        profile.save(&mock_info).unwrap();
        let reload = UiCommand::Capture(CaptureCmd::ReloadScannerProfile(mock_info.id));
        assert!(b.send(reload.clone()).is_err());
        assert_eq!(b.state.device.exposure_us, 1830);
        mock.send(reload.clone()).unwrap();
        assert_eq!(mock.snapshot().device.exposure_us, 1820);
        mock.send(UiCommand::Capture(CaptureCmd::StartScan)).unwrap();
        assert!(mock.send(reload).is_err());
    }

    #[test]
    fn select_scanner_rejects_unknown_id_and_switches_when_discovered() {
        let mut backend = LiveScannerBackend::disconnected();
        assert!(
            backend
                .send(UiCommand::Capture(CaptureCmd::SelectScanner(ScannerId(
                    "usb:0000:0000".into()
                ))))
                .is_err()
        );
        let found = backend.registry.discover_from_usb(&[raptor_without_cameras()]);
        assert_eq!(found.len(), 1);
        let id = found[0].info.id.clone();
        backend.discovered = found;
        backend
            .send(UiCommand::Capture(CaptureCmd::SelectScanner(id.clone())))
            .unwrap();
        assert_eq!(backend.state.device.active_scanner_id, Some(id));
        assert!(backend.state.device.connected);
        assert_eq!(backend.state.device.driver_id, "creality-raptor");
    }

    #[test]
    fn scanner_and_measured_points_share_right_handed_z_up_world() {
        let mut b = LiveScannerBackend::disconnected();
        b.world_origin_mm = Some([66.8, 0., 275.]);
        b.is_armed_preview = true;
        b.update_scanner_pose();
        let camera = b.state.scanner_pose.unwrap();
        assert_eq!(camera.eye_mm, [0., -275., 0.]);
        assert_eq!(camera.target_mm, [0.; 3]);
        assert_eq!(camera.up_mm, [0., 0., 1.]);
        b.marker_map.insert_frozen([76.8, -20., 305.], [0., 0., -1.], 6.);
        b.sync_persistent_markers_to_state();
        let m = &b.state.markers[0];
        assert_eq!(m.position_mm, [10., 30., 20.]);
        assert_eq!(m.normal, [0., -1., 0.]);
        assert_eq!(scan_markers::optical(m.position_mm), [10., -20., 30.]);
    }

    #[test]
    fn armed_camera_matches_scanning_and_yaws_around_cad_z() {
        let mut backend = LiveScannerBackend::disconnected();
        backend.world_origin_mm = Some([66.8, 0.0, 275.0]);
        backend.is_armed_preview = true;

        // Tick before any IMU sample must NOT latch ref_imu_rot to identity.
        backend.update_scanner_pose();
        assert!(backend.ref_imu_rot.is_none());

        // Feed two upright IMU samples (raw accel ≈ [-8.95, -1.02, -3.27] -> cad [-8.95, 1.02, 3.27]).
        let upright_raw = [-8.95f32, -1.02, -3.27];
        for ts in [1_000_000u64, 1_010_000] {
            backend.process_capture_packet(
                SessionPacket::Imu(scan_driver::hid::ImuSample {
                    timestamp_us: ts,
                    accel_mps2: upright_raw,
                    gyro_rads: [0.0; 3],
                    temperature_c: 35.0,
                }),
                Instant::now(),
            );
        }
        backend.update_scanner_pose();
        let armed_pose = backend.state.scanner_pose.expect("armed pose");

        // Compare against Scanning frame-0 with identity marker pose & identity scan_start_rot.
        backend.current_marker_pose = Some(Pose3::identity());
        backend.scan_start_rot = Some(Pose3::identity().r);
        backend.update_scanner_pose();
        let scan_pose = backend.state.scanner_pose.expect("scan pose");
        for k in 0..3 {
            assert!(
                (armed_pose.eye_mm[k] - scan_pose.eye_mm[k]).abs() < 1e-3,
                "armed eye[{k}]={} != scan eye[{k}]={}",
                armed_pose.eye_mm[k],
                scan_pose.eye_mm[k]
            );
            assert!(
                (armed_pose.target_mm[k] - scan_pose.target_mm[k]).abs() < 1e-3,
                "armed target[{k}]={} != scan target[{k}]={}",
                armed_pose.target_mm[k],
                scan_pose.target_mm[k]
            );
        }

        // Now yaw around physical vertical (gravity axis in body coords) in Armed state:
        // eye Z height must stay invariant while X/Y orbit around CAD +Z.
        backend.current_marker_pose = None;
        backend.scan_start_rot = None;
        let a_cad = [-8.95f64, 1.02, 3.27];
        let a_norm = (a_cad[0] * a_cad[0] + a_cad[1] * a_cad[1] + a_cad[2] * a_cad[2]).sqrt();
        // Raw gyro along gravity axis in raw IMU frame (undo imu_to_tracker y/z negation):
        let omega = 1.0; // rad/s
        let gyro_raw = [
            (a_cad[0] / a_norm * omega) as f32,
            -(a_cad[1] / a_norm * omega) as f32,
            -(a_cad[2] / a_norm * omega) as f32,
        ];
        for i in 1..=50u64 {
            backend.process_capture_packet(
                SessionPacket::Imu(scan_driver::hid::ImuSample {
                    timestamp_us: 1_010_000 + i * 10_000,
                    accel_mps2: upright_raw,
                    gyro_rads: gyro_raw,
                    temperature_c: 35.0,
                }),
                Instant::now(),
            );
        }
        backend.update_scanner_pose();
        let yawed_pose = backend.state.scanner_pose.expect("yawed pose");
        assert!(
            (yawed_pose.eye_mm[2] - armed_pose.eye_mm[2]).abs() < 2.0,
            "yaw around physical vertical should preserve CAD Z height: before={} after={}",
            armed_pose.eye_mm[2],
            yawed_pose.eye_mm[2]
        );
        let dx = yawed_pose.eye_mm[0] - armed_pose.eye_mm[0];
        let dy = yawed_pose.eye_mm[1] - armed_pose.eye_mm[1];
        assert!(
            (dx * dx + dy * dy).sqrt() > 50.0,
            "yaw should move eye horizontally in CAD XY plane"
        );
    }

    #[test]
    fn factory_imu_calibration_corrects_samples_before_integration() {
        let make_backend = |imu: Option<scan_cal::ImuCalibration>| {
            let mut b = LiveScannerBackend::disconnected();
            let k = scan_cal::CameraIntrinsics {
                width: 128,
                height: 64,
                fx: 100.,
                fy: 100.,
                cx: 64.,
                cy: 32.,
            };
            b.calibration = Some(ScannerCalibration {
                ir1_intrinsics: k,
                ir2_intrinsics: scan_cal::CameraIntrinsics { cx: 72., ..k },
                rgb_intrinsics: k,
                ir1_distortion: Default::default(),
                ir2_distortion: Default::default(),
                rgb_distortion: Default::default(),
                ir1_to_ir2: Default::default(),
                ir1_to_rgb: Default::default(),
                laser_planes: Vec::new(),
                imu: imu.unwrap_or_default(),
                frame_mapping: Default::default(),
            });
            b
        };
        let g = 9.80665f32;
        let dps = std::f32::consts::PI / 180.0;
        // Raw sample: accel reads 1g plus a +0.1 g z bias; gyro reads 1.5 deg/s yaw
        // (around the gravity axis) — factory bias is 1 deg/s, so the true yaw is 0.5 deg/s.
        let feed = |b: &mut LiveScannerBackend| {
            for i in 0..10u64 {
                b.process_capture_packet(
                    SessionPacket::Imu(scan_driver::hid::ImuSample {
                        timestamp_us: 1_000_000 + i * 10_000,
                        accel_mps2: [0.0, 0.0, g * 1.1],
                        gyro_rads: [0.0, 0.0, 1.5 * dps],
                        temperature_c: 35.0,
                    }),
                    Instant::now(),
                );
            }
        };

        // With factory calibration: the corrected yaw (0.5 deg/s) stays below the
        // stationary deadband, so no rotation integrates past the gravity snap, and the
        // accel bias is removed from the locked gravity vector.
        let mut b = make_backend(Some(scan_cal::ImuCalibration {
            accel_bias: [0.0, 0.0, 0.1],
            gyro_bias: [0.0, 0.0, 1.0], // deg/s
            ..Default::default()
        }));
        feed(&mut b);
        assert_eq!(b.imu.orientation, [0.0, 1.0, 0.0, 0.0]);
        let a = b.latest_accel_cad.expect("accel");
        // 1.1 g raw minus 0.1 g factory bias = exactly 1.0 g.
        assert!((a[2] + g as f64).abs() < 1e-3, "z={}", a[2]);

        // Without calibration: the full 1.5 deg/s gyro exceeds the deadband and integrates
        // a small rotation on top of the gravity snap.
        let mut b = make_backend(None);
        feed(&mut b);
        assert_ne!(b.imu.orientation, [0.0, 1.0, 0.0, 0.0]);
    }

    #[test]
    fn stalled_fusion_pauses_before_losing_measurements() {
        let mut b = LiveScannerBackend::disconnected();
        b.state.device.session_state = ScanSessionState::Scanning;
        b.pause_for_fusion_pressure();
        assert_eq!(b.state.device.session_state, ScanSessionState::Paused);
        assert_eq!(b.state.device.skipped_fusion, 0);
        assert!(b.state.logs.iter().any(|entry| entry.message.contains("Fusionspuffer")));
    }

    #[test]
    fn pause_returns_to_armed_preview_with_live_tracking_and_stop_clears_preview() {
        let mut backend = LiveScannerBackend::disconnected();
        backend.state.device.scan_mode = ScanMode::BlueLaser7Line;
        backend.state.device.session_state = ScanSessionState::Scanning;
        backend.state.device.laser_enabled = true;
        backend.world_origin_mm = Some([66.8, 0.0, 275.0]);
        backend.ir1_preview = Some(CameraPreviewFrame {
            width: 2,
            height: 2,
            rgba8: vec![255; 16],
            timestamp_us: 100,
        });

        // Seed registration pose from an active scan frame.
        let pts = vec![[0.0, 0.0, 250.0], [10.0, 0.0, 250.0], [0.0, 10.0, 250.0]];
        let _ = backend
            .registration
            .register(&pts, Some(Pose3::identity()), true);
        backend.current_marker_pose = Some(Pose3::identity());
        backend.update_scanner_pose();
        let initial_pose = backend.state.scanner_pose.expect("initial pose");
        assert!(initial_pose.attach_viewport);

        // Pausing returns to Armed preview: emitters/laser stay enabled and viewport stays attached.
        backend.recovery_round = 3;
        backend
            .send(UiCommand::Capture(CaptureCmd::PauseScan))
            .unwrap();
        assert_eq!(backend.recovery_round, 0, "resume starts with trusted markers only");
        assert_eq!(backend.state.device.session_state, ScanSessionState::Paused);
        assert!(backend.is_armed_preview);
        assert!(backend.state.device.laser_enabled);

        // Moving the scanner while Armed updates current_marker_pose and moves the viewport camera.
        backend.current_marker_pose = Some(Pose3 {
            r: Pose3::identity().r,
            t: [40.0, 0.0, 0.0],
        });
        backend.update_scanner_pose();
        let moved_pose = backend.state.scanner_pose.expect("moved armed pose");
        assert!(moved_pose.attach_viewport);
        assert!(
            (moved_pose.eye_mm[0] - initial_pose.eye_mm[0]).abs() > 30.0,
            "armed preview should track updated marker pose instead of freezing on last scan pose"
        );

        // StopScan disarms cleanly and clears preview frames.
        backend
            .send(UiCommand::Capture(CaptureCmd::StopScan))
            .unwrap();
        assert!(!backend.is_armed_preview);
        assert!(!backend.state.device.laser_enabled);
        assert!(backend.ir1_preview.is_none());
        assert!(backend.state.laser_lines.is_empty());
    }

    #[test]
    fn laser_line_segments_group_by_plane_split_gaps_and_project_unhit_guides() {
        let k = scan_cal::CameraIntrinsics {
            width: 1280,
            height: 800,
            fx: 1000.0,
            fy: 1000.0,
            cx: 640.0,
            cy: 400.0,
        };
        let mut cal = ScannerCalibration {
            ir1_intrinsics: k,
            ir1_distortion: Default::default(),
            ir2_intrinsics: k,
            ir2_distortion: Default::default(),
            rgb_intrinsics: k,
            rgb_distortion: Default::default(),
            ir1_to_ir2: Default::default(),
            ir1_to_rgb: Default::default(),
            laser_planes: vec![
                scan_cal::LaserPlane::new(0, 1.0, 0.0, 0.0, -50.0),
                scan_cal::LaserPlane::new(1, 1.0, 0.0, 0.0, -70.0),
            ],
            imu: Default::default(),
            frame_mapping: Default::default(),
        };

        // Plane 0 gets hits over two frames (plus a 1-frame dropout) so temporal smoothing
        // holds surface confidence steady without flickering; Plane 1 stays unhit (guide).
        let labeled = vec![
            TriangulatedLaserPoint {
                match_error_px: 0.1,
                plane_index: 0,
                row: 360,
                point_mm: [50.0, 0.0, 260.0],
            },
            TriangulatedLaserPoint {
                match_error_px: 0.1,
                plane_index: 0,
                row: 400,
                point_mm: [50.0, 4.0, 260.0],
            },
            TriangulatedLaserPoint {
                match_error_px: 0.1,
                plane_index: 0,
                row: 440,
                point_mm: [50.0, 8.0, 260.0],
            },
        ];

        let mut profile = LaserProfileState::default();
        profile.update(&labeled, 800);
        profile.update(&labeled, 800);
        // Simulate a single-frame dropout: confidence decays smoothly rather than vanishing.
        profile.update(&[], 800);

        let segs = build_laser_line_segments(
            &profile,
            &cal,
            true,
            275.0,
            Some(Pose3::identity()),
            &Pose3::identity().r,
            [66.8, 0.0, 275.0],
        );

        let bright: Vec<_> = segs.iter().filter(|s| s.color[3] > 0.6).collect();
        let guides: Vec<_> = segs.iter().filter(|s| s.color[3] <= 0.6).collect();
        assert!(
            !bright.is_empty(),
            "plane 0 should retain bright surface segments across a 1-frame dropout"
        );
        assert!(
            guides.len() >= LASER_PROFILE_BINS - 1,
            "unhit plane 1 and off-surface spans should emit continuous aiming guide segments"
        );

        profile.line_mask = 2;
        let single = build_laser_line_segments(&profile, &cal, true, 275.0, None,
            &Pose3::identity().r, [0.0; 3]);
        assert!(!single.is_empty());
        assert!(single.iter().all(|s| (s.start_mm[0] - 70.0).abs() < 0.01));
        assert!(!profile.includes(0) && profile.includes(1));
        // NIR mode emits 10 reticle segments (4 corners x 2 + center crosshair x 2) centered on
        // the rectified stereo overlap, even when `cx1` is shifted away from `w / 2`.
        cal.laser_planes.clear();
        cal.ir1_intrinsics.cx = 963.05;
        cal.ir2_intrinsics.cx = 963.05 + 658.0;
        cal.ir1_to_ir2.translation[0] = -131.26;
        let (x_l, x_r, y_t, y_b) = nir_stereo_overlap_bounds(&cal, 275.0);
        let origin = [0.5 * (x_l + x_r), 0.5 * (y_t + y_b), 275.0];
        let nir_segs = build_laser_line_segments(
            &profile,
            &cal,
            false,
            275.0,
            Some(Pose3::identity()),
            &Pose3::identity().r,
            origin,
        );
        assert_eq!(nir_segs.len(), 10);
        // Crosshair segments (last 2) must sit at CAD world X = 0, Y = 0.
        let cross_h = &nir_segs[8];
        let cross_x = 0.5 * (cross_h.start_mm[0] + cross_h.end_mm[0]);
        assert!(
            cross_x.abs() < 1e-3,
            "NIR reticle must be centered, got x={cross_x}"
        );
    }

    #[test]
    fn unseen_persistent_markers_are_marked_not_visible() {
        let mut backend = LiveScannerBackend::disconnected();
        backend.marker_map.markers_world = vec![
            [0.0, 0.0, 250.0],
            [40.0, 0.0, 250.0],
            [0.0, 40.0, 250.0],
            [40.0, 40.0, 250.0],
        ];
        backend.marker_map.normals_world = vec![[0.0, 0.0, -1.0]; 4];
        backend.marker_map.diameters_world = vec![6.0; 4];

        backend.visible_marker_indices = vec![0, 2];
        backend.sync_persistent_markers_to_state();
        let flags: Vec<bool> = backend.state.markers.iter().map(|m| m.visible).collect();
        assert_eq!(flags, vec![true, false, true, false]);

        backend.clear_stream_preview_state().unwrap();
        let flags_after: Vec<bool> = backend.state.markers.iter().map(|m| m.visible).collect();
        assert_eq!(flags_after, vec![false, false, false, false]);
    }
}

#[cfg(test)]
mod nir_capture_tests {
    //! Replay a retained NIR stereo capture through the live backend path to prove
    //! NIR + marker tracking seeds and holds (regression: NIR scan lost tracking
    //! instantly on scan start while offline replay of the same frames succeeded).
    use super::*;
    use scan_io::raw_recording::{RawReader, StreamKind};
    use std::{
        fs::File,
        io::BufReader,
        path::{Path, PathBuf},
    };

    fn capture_inputs() -> Option<(PathBuf, PathBuf)> {
        let captures = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../captures");
        let raw = captures.join("ir-baseline-20261206/stereo.raptor-raw");
        let cal_dir = captures.join("calib-nir-20261206");
        let cal_ready = cal_dir.join("prop_4026_baseline.bin").is_file()
            && cal_dir.join("prop_4027_calib_table.bin").is_file();
        (raw.is_file() && cal_ready).then_some((raw, cal_dir))
    }

    #[test]
    fn nir_marker_scan_seeds_and_holds_tracking() {
        let Some((raw_path, cal_dir)) = capture_inputs() else {
            eprintln!("skipping: NIR capture or calibration absent");
            return;
        };
        let cal = scan_cal::orbbec_flash::nir_stereo_calibration(
            &std::fs::read(cal_dir.join("prop_4026_baseline.bin")).unwrap(),
            &std::fs::read(cal_dir.join("prop_4027_calib_table.bin")).unwrap(),
            1280,
            800,
        )
        .unwrap();

        let mut backend = LiveScannerBackend::disconnected();
        backend.calibration = Some(cal.clone());
        // Mirror the driver's NIR-mode compute overrides (NIR marker detector on).
        let mut profile = ComputeProfile::default();
        profile.markers.use_nir_detector = true;
        backend.pipeline = DepthPipeline::cpu_reference(profile);
        backend.state.device.scan_mode = ScanMode::NirStructuredLight;
        backend.state.device.tracking_mode = TrackingMode::Marker;
        backend.state.device.session_state = ScanSessionState::Scanning;
        backend.capture_after_us = 0;
        let (x_l, x_r, y_t, y_b) = nir_stereo_overlap_bounds(&cal, 275.0);
        backend.world_origin_mm = Some([0.5 * (x_l + x_r), 0.5 * (y_t + y_b), 275.0]);

        let mut reader =
            RawReader::open(BufReader::new(File::open(&raw_path).unwrap())).unwrap();
        let mut pairs = 0usize;
        let mut seeded_at: Option<usize> = None;
        while let Some(rec) = reader.next_record().unwrap() {
            if !matches!(rec.kind, StreamKind::Ir1 | StreamKind::Ir2) {
                continue;
            }
            let packet = if rec.kind == StreamKind::Ir1 {
                SessionPacket::Ir1 {
                    sequence: rec.sequence,
                    timestamp_us: rec.timestamp_us,
                    width: u32::from(rec.width),
                    height: u32::from(rec.height),
                    gray8: rec.payload,
                    is_laser_frame: false,
                }
            } else {
                SessionPacket::Ir2 {
                    sequence: rec.sequence,
                    timestamp_us: rec.timestamp_us,
                    width: u32::from(rec.width),
                    height: u32::from(rec.height),
                    gray8: rec.payload,
                }
            };
            if let Some(pair) = backend.synchronizer.push(packet) {
                backend.process_pair(pair);
                pairs += 1;
                if seeded_at.is_none() && !backend.marker_map.is_empty() {
                    seeded_at = Some(pairs);
                }
                if pairs >= 120 {
                    break;
                }
            }
        }

        assert!(pairs >= 100, "only {pairs} stereo pairs from capture");
        let seeded = seeded_at.expect("NIR marker map never seeded during live replay");
        eprintln!("seeded after {seeded} pairs; map={} health={:?}", backend.marker_map.len(), backend.state.device.tracking_health);
        assert!(
            backend.marker_map.len() >= 3,
            "marker map seeded with only {} markers",
            backend.marker_map.len()
        );
        assert_eq!(
            backend.state.device.tracking_health,
            TrackingHealth::Locked,
            "tracking not Locked after seeding"
        );
        // Tracking must hold over the remaining frames (no instant loss).
        assert!(
            backend.current_marker_pose.is_some(),
            "marker pose dropped after seeding"
        );
    }

    #[test]
    fn marker_distance_advice_matches_optical_range() {
        let opt = [150.0f32, 400.0];
        assert_eq!(
            marker_distance_advice_from_zs(&[], opt),
            MarkerDistanceAdvice::Unknown
        );
        assert_eq!(
            marker_distance_advice_from_zs(&[120.0, 130.0, 140.0], opt),
            MarkerDistanceAdvice::TooClose
        );
        assert_eq!(
            marker_distance_advice_from_zs(&[420.0, 450.0, 500.0], opt),
            MarkerDistanceAdvice::TooFar
        );
        assert_eq!(
            marker_distance_advice_from_zs(&[200.0, 250.0, 300.0], opt),
            MarkerDistanceAdvice::Normal
        );
        // Median, not mean: one stray close marker must not flip the advice.
        assert_eq!(
            marker_distance_advice_from_zs(&[80.0, 260.0, 270.0, 280.0, 290.0], opt),
            MarkerDistanceAdvice::Normal
        );
    }
}

#[cfg(test)]
mod hardware_tests {
    //! Live hardware probe for marker tracking (run with `--ignored` on a connected Raptor).
    //! Drives the real backend: arm -> simulated physical Start -> tick loop, printing
    //! tracking-health transitions, marker counts, and backend logs for diagnosis.
    use super::*;
    use std::time::{Duration, Instant};

    fn probe(mode: ScanMode, label: &str, seconds: u64) {
        let mut backend = LiveScannerBackend::new();
        assert!(
            backend.state.device.connected,
            "no scanner connected for hardware probe"
        );
        backend
            .send(UiCommand::Capture(CaptureCmd::SetScanMode(mode)))
            .expect("set scan mode");
        backend
            .send(UiCommand::Capture(CaptureCmd::SetTrackingMode(
                TrackingMode::Marker,
            )))
            .expect("set tracking mode");
        backend
            .send(UiCommand::Capture(CaptureCmd::StartScan))
            .expect("arm scanner");

        let t0 = Instant::now();
        while t0.elapsed() < Duration::from_secs(3) {
            backend.tick(0.016);
            std::thread::sleep(Duration::from_millis(8));
        }
        let snap = backend.snapshot();
        eprintln!(
            "[{label}] armed: exposure_us={} gain={} exposure_range={:?} state={:?} detected={} preview_markers={} health={:?} settle={} ctrl_settle={}",
            snap.device.exposure_us,
            snap.device.gain,
            snap.device.capabilities.exposure_range_us,
            snap.device.session_state,
            snap.device.detected_markers,
            backend.state.markers.len(),
            snap.device.tracking_health,
            backend.ae_settle_until_us,
            backend.session.as_ref().map_or(0, |s| s.control_settle_until_us()),
        );

        backend.toggle_physical_start_pause();
        let start = Instant::now();
        let mut last_health = None;
        let mut first_seed: Option<(u64, usize)> = None;
        let mut diag_done = false;
        let mut next_telemetry = 1.0f64;
        while start.elapsed() < Duration::from_secs(seconds) {
            backend.tick(0.016);
            std::thread::sleep(Duration::from_millis(8));
            if !diag_done && let Some((w, h, gray)) = backend.last_ir2_gray.as_ref() {
                diag_done = true;
                let cfg = &backend.pipeline.profile.markers;
                eprintln!(
                    "[{label}] frame {w}x{h} marker cfg: use_nir={} z={}..{} map_tol={}",
                    cfg.use_nir_detector, cfg.z_min_mm, cfg.z_max_mm, cfg.map_tol_mm,
                );
                if let Some(cal) = &backend.calibration {
                    eprintln!(
                        "[{label}] cal: {}x{} fx={:.2} baseline_tx={:.3}",
                        cal.ir1_intrinsics.width,
                        cal.ir1_intrinsics.height,
                        cal.ir1_intrinsics.fx,
                        cal.ir1_to_ir2.translation[0],
                    );
                }
                let det = backend.pipeline.detect_blobs(gray, *w, *h, backend.calibration.as_ref());
                eprintln!("[{label}] pipeline detect_blobs on live IR2: {}", det.len());
                let direct = scan_cal::board::detect_nir_markers(
                    gray, *w, *h, backend.calibration.as_ref(), 150.0, 650.0,
                );
                eprintln!("[{label}] detect_nir_markers(150..650) on live IR2: {}", direct.len());
                eprintln!(
                    "[{label}] emitters: blue_markers={} white_leds={} tracking={:?} rgb={}",
                    backend.state.device.tracking_mode == TrackingMode::Marker,
                    backend.state.device.color_mapping
                        || backend.state.device.tracking_mode == TrackingMode::Texture,
                    backend.state.device.tracking_mode,
                    backend.state.device.color_mapping,
                );
            }
            if start.elapsed().as_secs_f64() >= next_telemetry {
                next_telemetry += 1.0;
                let now_us = monotonic_us();
                let sess = backend.session.as_ref();
                eprintln!(
                    "[{label} +{:.1}s] health={:?} ir1_markers={} ir2_blobs={} map={} pose={} reg_pts={} reg_fails={} exp={}us gain={} dist={:?} cap_open_ms={:.0} ae_settle_ms={:.0} ctrl_settle_ms={:.0} sync_drop={} pkt_drop={} rej={}",
                    start.elapsed().as_secs_f64(),
                    backend.state.device.tracking_health,
                    backend.state.device.detected_markers,
                    backend.last_ir2_blobs.len(),
                    backend.marker_map.len(),
                    backend.current_marker_pose.is_some(),
                    backend.last_reg_points,
                    backend.consecutive_reg_failures,
                    backend.state.device.exposure_us,
                    backend.state.device.gain,
                    backend.state.device.working_distance_mm,
                    (now_us - backend.capture_after_us).max(0) as f64 / 1000.0,
                    (backend.ae_settle_until_us - now_us).max(0) as f64 / 1000.0,
                    sess.map_or(0, |s| (s.control_settle_until_us() - now_us).max(0)) as f64
                        / 1000.0,
                    backend.synchronizer.discarded,
                    backend.performance_capture_counts.0,
                    backend.performance_capture_counts.1,
                );
            }
            let health = backend.state.device.tracking_health;
            if last_health != Some(health) {
                eprintln!(
                    "[{label} +{:.1}s] health {:?} -> {:?} detected={} map={} pose={} sync_discarded={}",
                    start.elapsed().as_secs_f64(),
                    last_health.unwrap_or(TrackingHealth::Idle),
                    health,
                    backend.state.device.detected_markers,
                    backend.marker_map.len(),
                    backend.current_marker_pose.is_some(),
                    backend.synchronizer.discarded,
                );
                last_health = Some(health);
            }
            if first_seed.is_none() && !backend.marker_map.is_empty() {
                first_seed = Some((start.elapsed().as_secs_f64() as u64, backend.marker_map.len()));
            }
        }
        eprintln!(
            "[{label}] after {seconds}s: health={:?} detected={} map={} pose={} first_seed={:?} capture_after={} now={} ae_settle={} fps_frames={} reg_failures={} reg_pts={} sync_drop={} pkt_drop={} rej={} exp={}us gain={}",
            backend.state.device.tracking_health,
            backend.state.device.detected_markers,
            backend.marker_map.len(),
            backend.current_marker_pose.is_some(),
            first_seed,
            backend.capture_after_us,
            monotonic_us(),
            backend.ae_settle_until_us,
            backend.fps_frames,
            backend.consecutive_reg_failures,
            backend.last_reg_points,
            backend.synchronizer.discarded,
            backend.performance_capture_counts.0,
            backend.performance_capture_counts.1,
            backend.state.device.exposure_us,
            backend.state.device.gain,
        );
        for entry in &backend.state.logs {
            eprintln!("[{label} log {:?}] {}", entry.level, entry.message);
        }
        let _ = backend.send(UiCommand::Capture(CaptureCmd::StopScan));
    }

    #[test]
    #[ignore]
    fn nir_marker_live_probe() {
        probe(ScanMode::NirStructuredLight, "nir", 20);
    }

    #[test]
    #[ignore]
    fn laser_marker_live_probe() {
        probe(ScanMode::BlueLaser7Line, "laser", 20);
    }

    #[test]
    #[ignore = "supervised hardware only: active laser and full RAW recording"]
    fn laser_marker_continuity_probe() {
        probe(ScanMode::BlueLaser7Line, "laser", 65);
    }
}
