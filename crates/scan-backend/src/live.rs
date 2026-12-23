//! Live multi-scanner backend adapter bridging [`ScannerBackend`] to `scan-driver`, `scan-cal`,
//! `scan-compute`, `scan-slam`, `scan-geom`, and `scan-io`.
//!
//! Safety & ergonomics:
//! - UI `StartScan` **arms** the scanner (`start_armed = true`, illuminated preview, green ring, live camera
//!   preview + HID button listener active) and enters `ScanSessionState::Paused`.
//! - Scanning and resuming are triggered by the physical Start/Pause button on the scanner
//!   (when supported by the driver's capabilities).

use std::sync::Arc;
use std::sync::atomic::{AtomicU8, Ordering};
use std::time::{Duration, Instant};

use scan_api::{
    AppStateSnapshot, BackendEvent, CameraPreviewFrame, CaptureCmd, DetectedMarker,
    LaserLineSegment, LogLevel, MarkerDistanceAdvice, MeshBuffer, MeshCmd, PointCloudBuffer,
    PreviewCamera, ScanMode, ScanSessionState, ScannerBackend, ScannerCameraPose, ScannerId,
    SceneCmd, SceneNode, SceneNodeId, SceneNodeKind, TrackingHealth, TrackingIssue, TrackingMode,
    UiCommand,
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
use scan_driver::{
    DiscoveredScanner, EmitterState, ScannerComputeOverrides, ScannerRegistry, ScannerSession,
    SessionConfig, SessionPacket, monotonic_us,
};
use scan_io::raw_recording::{RawRecord, RawRecorder, StreamKind};
use scan_slam::live::{LiveRegistration, RegistrationFailure};
use scan_slam::{
    BlobTrackSet, GlobalMarkerMap, ImuIntegrator, MarkerHole, MarkerMapMatch, Pose3, RelocTracker,
    RelocTuning, TextureKeypointTracker, evaluate_distance_z_range, rotation_align_to_plus_y,
};

use super::auto_exposure::{AeInput, AutoExposureController, classify_exposure_hint};
use super::fusion_worker::{FusionWorker, IntegrateJob};
use super::mesh_job::{JobCompletion, MeshJobRunner};
use super::ops::mesh::apply_mesh_job;
use super::ops::{
    SceneStore, compute_bounds, handle_edit_cmd, handle_mesh_cmd, handle_metrology_cmd,
    handle_project_cmd, identity_mat4, push_log,
};
use super::performance::{Performance, Stage};

const PREVIEW_W: u32 = 320;
const PREVIEW_H: u32 = 200;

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

pub struct LiveScannerBackend {
    state: AppStateSnapshot,
    events: Vec<BackendEvent>,
    store: SceneStore,
    registry: ScannerRegistry,
    discovered: Vec<DiscoveredScanner>,
    device: Option<DiscoveredScanner>,
    idle_hid: Option<HidImu>,
    session: Option<Box<dyn ScannerSession>>,
    calibration: Option<ScannerCalibration>,
    marker_map: GlobalMarkerMap,
    marker_curvatures_cad: Vec<[f32; 3]>,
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
    compute_ctx: Option<Arc<ComputeContext>>,
    pipeline: DepthPipeline,
    synchronizer: StereoSynchronizer,
    registration: LiveRegistration,
    fusion: FusionWorker,
    performance: Performance,
    pub(super) capture_yielded: bool,
    performance_capture_counts: (u64, u64),
    recorder: Option<RawRecorder>,
    calibration_records: Vec<(u32, Vec<u8>)>,
    last_marker_timestamp: Option<i64>,
    capture_after_us: i64,
    last_health_counts: (u64, u64),
    is_armed_preview: bool,
    imu: ImuIntegrator,
    last_imu_ts_us: Option<u64>,
    ref_imu_rot: Option<[[f64; 3]; 3]>,
    /// Fixed rotation aligning initial scanner gravity-up vector to CAD world `+Y`.
    gravity_rot: [[f64; 3]; 3],
    gravity_locked: bool,
    /// Most recent 1g accelerometer vector in CAD coords so `gravity_rot` locks to the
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
    active_scan_node: Option<SceneNodeId>,
    ir1_preview: Option<CameraPreviewFrame>,
    ir2_preview: Option<CameraPreviewFrame>,
    rgb_preview: Option<CameraPreviewFrame>,
    active_preview_cam: Arc<AtomicU8>,
    rgb_keyframe: Option<scan_driver::texture::RgbKeyframe>,
    frame_index: u64,
    elapsed_secs: f64,
    last_marker_seen_secs: f64,
    fps_accum: f32,
    fps_frames: u32,
    usb_poll_accum: f32,
    auto_exposure: AutoExposureController,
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

impl Default for LiveScannerBackend {
    fn default() -> Self {
        Self::new()
    }
}

impl LiveScannerBackend {
    pub fn new() -> Self {
        let mut this = Self::disconnected();
        if let Err(error) = this.refresh_device() {
            this.report_error(error);
        }
        this
    }

    fn disconnected() -> Self {
        Self {
            state: AppStateSnapshot::default(),
            events: Vec::new(),
            store: SceneStore::new(),
            registry: ScannerRegistry::with_builtin_drivers(),
            discovered: Vec::new(),
            device: None,
            idle_hid: None,
            session: None,
            calibration: None,
            marker_map: GlobalMarkerMap::new(),
            marker_curvatures_cad: Vec::new(),
            marker_map_preloaded: false,
            visible_marker_indices: Vec::new(),
            observed_marker_holes: Vec::new(),
            current_marker_pose: None,
            reloc: RelocTracker::new(RelocTuning::default()),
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
            performance_capture_counts: (0, 0),
            recorder: None,
            calibration_records: Vec::new(),
            last_marker_timestamp: None,
            capture_after_us: i64::MAX,
            last_health_counts: (0, 0),
            is_armed_preview: false,
            imu: ImuIntegrator::default(),
            last_imu_ts_us: None,
            ref_imu_rot: None,
            gravity_rot: Pose3::identity().r,
            gravity_locked: false,
            latest_accel_cad: None,
            scan_start_rot: None,
            consecutive_reg_failures: 0,
            last_reg_points: 0,
            frames_without_distance: 0,
            laser_profile: LaserProfileState::default(),
            world_origin_mm: None,
            last_button_seq: None,
            active_scan_node: None,
            ir1_preview: None,
            ir2_preview: None,
            rgb_preview: None,
            active_preview_cam: Arc::new(AtomicU8::new(0)),
            rgb_keyframe: None,
            frame_index: 0,
            elapsed_secs: 0.0,
            last_marker_seen_secs: -10.0,
            fps_accum: 0.0,
            fps_frames: 0,
            usb_poll_accum: 0.0,
            auto_exposure: AutoExposureController::new(),
            ae_settle_until_us: 0,
            last_reg_imu_rot: None,
            texture_tracker: TextureKeypointTracker::default(),
            mesh_jobs: MeshJobRunner::new(),
        }
    }

    pub fn report_error(&mut self, message: String) {
        push_log(&mut self.state, &mut self.events, LogLevel::Error, message);
    }

    pub(super) fn record_timing(&mut self, stage: Stage, elapsed: Duration) {
        self.performance.record(stage, elapsed);
    }

    pub(super) fn report_performance(&mut self) {
        if let Some(mut message) = self.performance.report(Instant::now()) {
            use std::fmt::Write;
            let (dropped, rejected) = self.performance_capture_counts;
            let _ = write!(
                message,
                "; capture totals dropped={dropped} rejected={rejected}; stereo discarded={} (since pairing reset)",
                self.synchronizer.discarded
            );
            push_log(&mut self.state, &mut self.events, LogLevel::Info, message);
        }
    }

    fn activate_discovered(&mut self, dev: DiscoveredScanner) {
        self.state.device.connected = true;
        self.state.device.active_scanner_id = Some(dev.info.id.clone());
        self.state.device.driver_id = dev.info.driver_id.clone();
        self.state.device.product_name = dev.info.product_name.clone();
        self.state.device.usb_speed_mbps = dev.info.usb_speed_mbps.clone();
        self.state.device.firmware_version = dev.firmware_version.clone();
        self.state.device.hardware_version = dev.hardware_version.clone();
        self.state.device.sdk_version = dev.sdk_version.clone();
        self.state.device.capabilities = dev.info.capabilities.clone();
        self.state.device.session_state = ScanSessionState::Ready;

        if !dev
            .info
            .capabilities
            .supported_modes
            .contains(&self.state.device.scan_mode)
            && let Some(&first_mode) = dev.info.capabilities.supported_modes.first()
        {
            self.state.device.scan_mode = first_mode;
        }
        self.state
            .device
            .capabilities
            .apply_mode_distance_bounds(self.state.device.scan_mode);
        let (exp_min, exp_max) = dev.info.capabilities.exposure_range_us;
        self.state.device.exposure_us = self.state.device.exposure_us.clamp(exp_min, exp_max);
        let (gain_min, gain_max) = dev.info.capabilities.gain_range;
        self.state.device.gain = self.state.device.gain.clamp(gain_min, gain_max);

        self.calibration = None;
        self.calibration_records.clear();
        if let Some(driver) = self.registry.driver_for(&dev.info.driver_id)
            && let Ok((cal, records)) = driver.load_calibration(&dev, self.state.device.scan_mode)
        {
            self.calibration = Some(cal);
            self.calibration_records = records;
        }

        let msg = format!(
            "Connected {} [{}] (FW {}, USB {} Mbps)",
            self.state.device.product_name,
            self.state.device.driver_id,
            self.state.device.firmware_version,
            self.state.device.usb_speed_mbps
        );
        self.device = Some(dev);
        self.open_idle_hid();
        push_log(&mut self.state, &mut self.events, LogLevel::Info, msg);
    }

    fn select_scanner(&mut self, id: &ScannerId) -> Result<(), String> {
        if self.session.is_some() {
            return Err("Stop scanning before switching scanners".into());
        }
        let dev = self
            .discovered
            .iter()
            .find(|d| &d.info.id == id)
            .cloned()
            .ok_or_else(|| format!("Scanner '{id}' not found; refresh devices first"))?;
        self.activate_discovered(dev);
        Ok(())
    }

    fn refresh_device(&mut self) -> Result<(), String> {
        if self.session.is_some() {
            return Err("Stop scanning before refreshing the device".into());
        }
        self.calibration = None;
        self.calibration_records.clear();
        let found = self
            .registry
            .discover_all()
            .map_err(|e| format!("USB discovery failed: {e}"))?;
        self.state.available_scanners = found.iter().map(|d| d.info.clone()).collect();
        self.discovered = found;

        let preferred = self
            .state
            .device
            .active_scanner_id
            .as_ref()
            .and_then(|id| self.discovered.iter().find(|d| &d.info.id == id))
            .or_else(|| self.discovered.first())
            .cloned();

        let Some(dev) = preferred else {
            self.session = None;
            self.idle_hid = None;
            self.device = None;
            self.state.device.connected = false;
            self.state.device.active_scanner_id = None;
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
            return Ok(());
        };

        self.activate_discovered(dev);
        Ok(())
    }

    fn open_idle_hid(&mut self) {
        self.idle_hid = self
            .device
            .as_ref()
            .and_then(|d| d.hidraw_path.as_deref())
            .and_then(|p| HidImu::open_readonly(p).ok());
    }

    fn poll_idle_buttons(&mut self) {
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
        // so `gravity_rot * r_rel` always maps real-world gravity Up to CAD +Y.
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
        let world_raw = [wr[1][0], -wr[1][1], -wr[1][2]];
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
        // ~31 deg margin for hand acceleration while rejecting inverted/wrong-face locks.
        Some((cam_up_opt, world_up_opt, 0.85))
    }

    /// Check that a candidate optical-frame camera pose is consistent with the scanner's
    /// live IMU gravity vector relative to the scan's locked world +Y up axis.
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
            .unwrap_or([0.0, 0.0, -275.0]);
        self.state.markers.clear();
        self.state
            .markers
            .reserve(self.marker_map.markers_world.len());
        for (i, m) in self.marker_map.markers_world.iter().enumerate() {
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
    /// Called only on low-frequency lifecycle transitions (stop / load markers), never per-tick,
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
            // to CAD world (+X right, +Y up, -Z forward) so scanner rotations match viewport axes 1:1.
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
        // Always pass world gravity Up (+Y); OrbitCamera::set_look_at smoothly parallel-transports
        // across zenith/nadir without sudden 180° flips or 270° reverse spins.
        let attach =
            self.state.device.session_state == ScanSessionState::Scanning || self.is_armed_preview;
        self.state.scanner_pose = Some(ScannerCameraPose {
            eye_mm: eye_w,
            target_mm: target_w,
            up_mm: [0.0, 1.0, 0.0],
            attach_viewport: attach,
        });
    }

    /// Arm the scanner in standby mode (`start_armed = true`): V4L2 preview and HID buttons
    /// come online in illuminated aiming preview; the physical button starts accumulation.
    fn arm_scanner(&mut self) -> Result<(), String> {
        if self.session.is_some() {
            push_log(
                &mut self.state,
                &mut self.events,
                LogLevel::Info,
                "Scanner is ARMED — press the physical Start button on the scanner to scan",
            );
            return Ok(());
        }

        let dev = self
            .device
            .clone()
            .ok_or_else(|| "No 3D scanner connected".to_string())?;
        let driver = self
            .registry
            .driver_for(&dev.info.driver_id)
            .ok_or_else(|| format!("Driver '{}' is not registered", dev.info.driver_id))?;

        let mode = self.state.device.scan_mode;
        let mut profile = profile_from_overrides(&driver.compute_overrides(mode));
        if matches!(mode, ScanMode::NirStructuredLight | ScanMode::NirBinned) {
            profile.tsdf.voxel_size_mm = 1.0;
            if self.state.device.exposure_us > AutoExposureController::NIR_MAX_AE_US {
                self.state.device.exposure_us = AutoExposureController::NIR_MAX_AE_US;
            }
        }
        profile.tsdf.max_voxels = scan_api::max_voxels_for_ram_mb(self.state.device.fusion_ram_mb);
        profile.tsdf.prune_noise_voxels = self.state.device.prune_noise_voxels;
        if self.compute_ctx.is_none() {
            self.compute_ctx = Some(Arc::new(pollster::block_on(ComputeContext::new_vulkan())?));
        }
        let ctx = Arc::clone(self.compute_ctx.as_ref().unwrap());
        self.pipeline = DepthPipeline::vulkan(ctx, profile.clone());

        let cfg = SessionConfig {
            scan_mode: mode,
            tracking_mode: self.state.device.tracking_mode,
            exposure_us: self.state.device.exposure_us,
            gain: self.state.device.gain,
            laser_power: self.state.device.laser_power,
            enable_rgb: self.state.device.color_mapping
                || self.state.device.tracking_mode == TrackingMode::Texture,
            enable_imu: dev.info.capabilities.has_imu,
            start_armed: true,
        };
        self.idle_hid = None;
        let sess = match driver.start_session(&dev, cfg) {
            Ok(sess) => sess,
            Err(e) => {
                self.open_idle_hid();
                return Err(format!("Arm scanner failed: {e}"));
            }
        };
        // Mode changes alter disparity offset and focal length. Always load active-mode calibration.
        let (calibration, cal_records) = driver.load_calibration(&dev, mode)?;
        self.calibration = Some(calibration);
        self.calibration_records = cal_records;
        self.session = Some(sess);
        self.auto_exposure.reset();
        if !self.marker_map_preloaded {
            self.marker_map.reset();
            self.marker_curvatures_cad.clear();
        }
        self.visible_marker_indices.clear();
        self.observed_marker_holes.clear();
        self.current_marker_pose = None;
        self.reloc.reset();
        self.synchronizer =
            StereoSynchronizer::with_tolerance_us(profile.quirks.stereo_pair_tolerance_us);
        self.registration = LiveRegistration::default();
        self.performance = Performance::default();
        self.performance_capture_counts = (0, 0);
        self.fusion.reset(profile.tsdf.voxel_size_mm);
        self.ae_settle_until_us = 0;
        self.last_reg_imu_rot = None;
        self.texture_tracker.reset();
        self.frame_index = 0;
        self.last_marker_timestamp = None;
        self.last_ir2_gray = None;
        self.rgb_keyframe = None;
        self.last_ir2_blobs.clear();
        self.last_ir2_ids.clear();
        self.marker_pairing.clear();
        self.ir1_tracks = BlobTrackSet::new();
        self.ir2_tracks = BlobTrackSet::new();
        self.is_armed_preview = true;
        self.imu = ImuIntegrator::default();
        self.last_imu_ts_us = None;
        self.ref_imu_rot = None;
        self.gravity_rot = Pose3::identity().r;
        self.gravity_locked = false;
        self.latest_accel_cad = None;
        self.scan_start_rot = self.marker_map_preloaded.then_some(Pose3::identity().r);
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

        // Hide previous scan nodes in the viewport so a new scan starts on a clean canvas
        // (previous scans stay preserved in the Scene Outliner for alignment/merging).
        for node in &mut self.state.scene {
            node.visible = false;
        }
        self.state.device.total_points = 0;
        self.state.device.detected_markers = 0;
        if !self.marker_map_preloaded {
            self.state.markers.clear();
        }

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
            "Scanner ARMED — press the physical Start button on the scanner to begin scanning",
        );
        Ok(())
    }

    /// Return from active scanning to Armed preview: keep cameras, aiming emitters,
    /// distance gauge, and live viewport tracking active without fusing new points.
    fn pause_to_armed(&mut self) -> Result<(), String> {
        if let Some(sess) = &self.session {
            sess.set_emitter_state(EmitterState::ArmedPreview)
                .map_err(|e| e.to_string())?;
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
        self.reloc.reset();
        self.state.device.session_state = ScanSessionState::Paused;
        self.state.device.laser_enabled = matches!(
            self.state.device.scan_mode,
            ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines
        );
        self.state.device.tracking_health = TrackingHealth::Idle;
        Ok(())
    }

    fn clear_stream_preview_state(&mut self) {
        self.is_armed_preview = false;
        self.ir1_preview = None;
        self.ir2_preview = None;
        self.rgb_preview = None;
        self.state.device.working_distance_mm = None;
        self.state.device.distance_histogram = [0.0; 16];
        self.state.device.detected_markers = 0;
        self.visible_marker_indices.clear();
        self.sync_persistent_markers_to_state();
        self.sync_markers_to_active_cloud();
        self.state.laser_lines.clear();
        self.laser_profile.clear();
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
                "Scanning PAUSED (ARMED) — press scanner Start button to resume",
            );
        } else {
            let Some(sess) = &self.session else {
                return;
            };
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
            self.capture_after_us = monotonic_us();
            self.synchronizer = StereoSynchronizer::with_tolerance_us(
                self.pipeline.profile.quirks.stereo_pair_tolerance_us,
            );
            self.current_marker_pose = None;
            self.visible_marker_indices.clear();
            self.reloc.abort();
            self.registration.clear_pose();
            self.last_marker_timestamp = None;
            self.state.device.session_state = ScanSessionState::Scanning;
            self.auto_exposure.reset();
            self.state.device.tracking_health = TrackingHealth::Idle;
            self.state.device.laser_enabled = matches!(
                self.state.device.scan_mode,
                ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines
            );
            push_log(
                &mut self.state,
                &mut self.events,
                LogLevel::Info,
                "Scanning ACTIVE (triggered by scanner Start button)",
            );
        }
    }

    fn stop_recording(&mut self) -> Result<(), String> {
        if let Some(sess) = &self.session {
            sess.set_record_sink(None);
        }
        self.state.recording_raw = false;
        if let Some(recorder) = self.recorder.take() {
            recorder.finish().map_err(|e| e.to_string())?;
        }
        Ok(())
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

    fn poll_fusion_updates(&mut self) {
        let inbox = self.fusion.poll_inbox();
        for dur in inbox.tsdf_elapsed {
            self.performance.record(Stage::TsdfGpu, dur);
        }
        for dur in inbox.fusion_elapsed {
            self.performance.record(Stage::Fusion, dur);
        }
        if let Some(err) = inbox.tsdf_error {
            self.state.device.tracking_health = TrackingHealth::Lost;
            self.state.device.tracking_issue = None;
            push_log(&mut self.state, &mut self.events, LogLevel::Error, err);
        }
        if let Some((count, limit)) = inbox.volume_full
            && self.state.device.session_state == ScanSessionState::Scanning
        {
            if let Err(error) = self.send(UiCommand::Capture(CaptureCmd::PauseScan)) {
                self.report_error(error);
            }
            self.state.device.tracking_health = TrackingHealth::Lost;
            self.state.device.tracking_issue = None;
            push_log(
                &mut self.state,
                &mut self.events,
                LogLevel::Error,
                format!(
                    "Fusion volume full ({count} / {limit} voxels); raise RAM limit or stop and save this scan"
                ),
            );
        }
        if let Some(update) = inbox.latest_surface {
            self.performance
                .record(Stage::SurfaceMesh, update.mesh_elapsed);
            let pub_start = Instant::now();
            let mut old_buf: Option<PointCloudBuffer> = None;
            if let Some(scan_id) = self.active_scan_node
                && let Some(slot) = self.store.clouds.get_mut(&scan_id)
            {
                let next_revision = slot.revision + 1;
                let new_arc = Arc::new(PointCloudBuffer {
                    positions: update.positions,
                    normals: update.normals,
                    colors_rgba: update.colors_rgba,
                    deviation_mm: None,
                    quality: Some(update.quality),
                    selected: Vec::new(),
                    markers: self.state.markers.clone(),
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

    fn publish_surface(&mut self) {
        // Use the exact same TSDF filter thresholds as the live viewport (`TsdfConfig::surface_filter`)
        // so pausing/stopping never hides or changes data that was visible while scanning.
        let (min_weight, min_obs_frames, min_component_tris) =
            self.pipeline.profile.tsdf.surface_filter();
        let marker_holes = self.current_marker_holes();
        if let Some((mesh, elapsed)) =
            self.fusion
                .publish_final(marker_holes, min_weight, min_obs_frames, min_component_tris)
        {
            self.performance.record(Stage::SurfaceMesh, elapsed);
            self.apply_surface(mesh);
        }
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
            let prev_arc = std::mem::replace(
                slot,
                Arc::new(PointCloudBuffer {
                    positions: mesh.vertices,
                    normals: mesh.normals,
                    colors_rgba,
                    deviation_mm: None,
                    quality: Some(mesh.quality),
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
        if matches!(pkt, SessionPacket::Ir1 { .. } | SessionPacket::Ir2 { .. }) {
            if let Some(pair) = self.synchronizer.push(pkt) {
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
                // Lock world +Y to real-world gravity Up on first valid 1g accelerometer sample.
                // Verified from live Raptor IMU telemetry: IMU axes match optical (+X, +Y, +Z),
                // so the same right-handed 180° X-rotation (+x, -y, -z) maps raw IMU -> CAD world.
                let imu_to_cad =
                    |v: [f32; 3]| -> [f64; 3] { [v[0] as f64, -(v[1] as f64), -(v[2] as f64)] };
                let a = imu_to_cad(sample.accel_mps2);
                let anorm = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
                if (anorm - 9.81).abs() < 2.5 {
                    self.latest_accel_cad = Some(a);
                    if !self.gravity_locked {
                        self.gravity_rot = rotation_align_to_plus_y(a);
                        self.gravity_locked = true;
                        push_log(
                            &mut self.state,
                            &mut self.events,
                            LogLevel::Info,
                            format!(
                                "Gravity locked: raw accel=({:.2}, {:.2}, {:.2}) -> cad=({:.2}, {:.2}, {:.2}) m/s²",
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
                        imu_to_cad(sample.gyro_rads),
                        imu_to_cad(sample.accel_mps2),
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
                if ev.action == 1 {
                    match ev.button {
                        RaptorButton::StartPause => self.toggle_physical_start_pause(),
                        RaptorButton::BrightnessUp => {
                            let hi = self.state.device.capabilities.exposure_range_us.1;
                            let next = (self.state.device.exposure_us + 200).min(hi);
                            let _ = self.send(UiCommand::Capture(CaptureCmd::SetExposureUs(next)));
                        }
                        RaptorButton::BrightnessDown => {
                            let lo = self.state.device.capabilities.exposure_range_us.0;
                            let next = self.state.device.exposure_us.saturating_sub(200).max(lo);
                            let _ = self.send(UiCommand::Capture(CaptureCmd::SetExposureUs(next)));
                        }
                        RaptorButton::ZoomIn | RaptorButton::ZoomOut => {}
                    }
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
        let SessionPacket::Ir2 {
            width,
            height,
            gray8,
            timestamp_us,
            ..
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
        let use_markers =
            self.state.device.tracking_mode == TrackingMode::Marker || !self.marker_map.is_empty();
        self.last_ir2_blobs = if use_markers {
            self.pipeline
                .detect_blobs(&gray8, width, height, self.calibration.as_ref())
        } else {
            Vec::new()
        };
        // Track update runs even when detection is gated off so IR2 identities coast and expire.
        self.last_ir2_ids = self.ir2_tracks.update(&blob_uv(&self.last_ir2_blobs));
        self.last_ir2_gray = Some((width, height, gray8));
        if let SessionPacket::Ir1 {
            width,
            height,
            gray8,
            timestamp_us,
            is_laser_frame,
            ..
        } = pair.ir1
        {
            self.fps_frames += 1;
            self.process_ir1_frame(width, height, &gray8, timestamp_us, is_laser_frame);
        }
    }

    fn update_auto_exposure(&mut self, gray8: &[u8], width: u32, height: u32) {
        let scanning = self.state.device.session_state == ScanSessionState::Scanning;
        self.state.device.exposure_hint =
            classify_exposure_hint(gray8, width, height, self.state.device.scan_mode, scanning);
        if !self.state.device.auto_exposure {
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
        let Some(upd) = self
            .auto_exposure
            .evaluate(gray8, width, height, input, Instant::now())
        else {
            return;
        };
        let mut exp_changed = false;
        // Laser mode: `exposure_us` IS the combined emitter drive (prop 2026).
        // A mid-session rewrite re-latches the emitter subsystem and permanently
        // dims the laser to ~22% regardless of value (live sweeps Q1-Q3/R1q/R2q
        // 2026-12-08), so AE must never write it — the drive is set once, before
        // the work-mode switch, in session init. NIR exposure is a V4L2 sensor
        // control and stays safe. Gain is always safe.
        let laser_mode = matches!(
            self.state.device.scan_mode,
            ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines
        );
        if !laser_mode
            && upd.exposure_us != self.state.device.exposure_us
            && sess.set_exposure_us(upd.exposure_us).is_ok()
        {
            self.state.device.exposure_us = upd.exposure_us;
            exp_changed = true;
        }
        if upd.gain != self.state.device.gain && sess.set_gain(upd.gain).is_ok() {
            self.state.device.gain = upd.gain;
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

    fn process_ir1_frame(
        &mut self,
        width: u32,
        height: u32,
        gray8: &[u8],
        timestamp_us: i64,
        is_laser_frame: bool,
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
        self.update_auto_exposure(gray8, width, height);

        // Only detect/display markers when Marker tracking is active (or a Global Marker Map is
        // loaded). Skipping NIR marker detection in markerless Geometry/Texture modes avoids
        // distracting false blobs and saves ~3–5 ms/frame on CPU.
        let use_markers =
            self.state.device.tracking_mode == TrackingMode::Marker || !self.marker_map.is_empty();
        let blobs = if use_markers {
            self.pipeline
                .detect_blobs(gray8, width, height, self.calibration.as_ref())
        } else {
            self.state.device.detected_markers = 0;
            self.state.markers.clear();
            Vec::new()
        };
        let left_ids = self.ir1_tracks.update(&blob_uv(&blobs));
        let front_offset_mm = self.state.device.capabilities.optical_to_front_mm as f64;
        let mut stereo_marker_zs: Vec<f64> = Vec::new();
        let mut frame_stereo_markers = None;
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
                                DetectedMarker {
                                    image_uv: [0.5, 0.5],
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
                        let map = &self.marker_map;
                        self.reloc.step(
                            timestamp_us,
                            |cand| {
                                map.verify_relocalize_with_diameters(
                                    &markers_3d,
                                    Some(&diameters_mm),
                                    cand,
                                    tol,
                                    min_reloc_markers,
                                )
                                .filter(|m| pose_matches_gravity_with(gravity_prior, &m.pose))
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
                            },
                        )
                    } else {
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
                        if was_empty && !self.marker_map_preloaded {
                            // Lock world +Y to the exact gravity vector at frame-0 when the scan
                            // seeds (not an earlier desk/arming pose) with identity scan_start_rot
                            // so orbiting around the physical vertical Y axis rotates around +Y.
                            if let Some(a) = self.latest_accel_cad {
                                self.gravity_rot = rotation_align_to_plus_y(a);
                                self.gravity_locked = true;
                            }
                            self.scan_start_rot = Some(Pose3::identity().r);
                        } else {
                            let r_rel = self.current_imu_rel_rot();
                            self.scan_start_rot.get_or_insert(r_rel);
                        }
                        self.current_marker_pose = Some(m.pose);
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
                match self.pipeline.reconstruct_laser_points_masked(
                    gray8, g2, width, height, &mask_ir1, &mask_ir2, cal, 25.0, 700.0,
                ) {
                    Ok(labeled) => {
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

        // Filter points to the calibrated working volume before registration & TSDF fusion
        // (prevents background desk, cables, and distant clutter from polluting NIR ICP/TSDF).
        let (pts_mm, precomputed_normals, filtered_laser_pts) = if is_laser_mode {
            let filtered: Vec<TriangulatedLaserPoint> = labeled_laser_pts
                .into_iter()
                .filter(|p| (120.0..=500.0).contains(&p.point_mm[2]))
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
            self.laser_profile.update(&filtered_laser_pts, height);
        }

        let rgb_max_age = self.pipeline.profile.quirks.rgb_max_age_us;
        let colors = self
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
        let marker_pose = self.current_marker_pose.filter(|_| {
            self.last_marker_timestamp
                .is_some_and(|t| timestamp_us >= t && timestamp_us - t <= 40_000)
        });
        let registration_start = Instant::now();
        let compute_normals =
            !is_laser_mode || self.state.device.tracking_mode != TrackingMode::Marker;
        let r_rel_now = self.current_imu_rel_rot();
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
        let registered = self.registration.register_with_prior_and_normals(
            &pts_mm,
            precomputed_normals.as_deref(),
            marker_pose,
            imu_prior_pose,
            self.state.device.tracking_mode == TrackingMode::Marker,
            compute_normals,
        );
        self.performance
            .record(Stage::Registration, registration_start.elapsed());
        let Some(registered) = registered else {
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
            let lost_threshold = if acquiring_markers { 10 } else { 8 };
            let prev_health = self.state.device.tracking_health;
            self.state.device.tracking_health = if self.consecutive_reg_failures >= lost_threshold {
                self.current_marker_pose = None;
                self.registration.clear_pose();
                self.marker_map.clear_pending();
                self.visible_marker_indices.clear();
                self.sync_persistent_markers_to_state();
                self.state.laser_lines.clear();
                self.laser_profile.clear();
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
        for (idx, p) in pts_mm.iter().enumerate() {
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
            points.push(pw);
            normals.push(nw);
        }
        let (min_weight, min_obs_frames, _) = self.pipeline.profile.tsdf.surface_filter();
        let marker_holes = self.current_marker_holes();
        let _ = self.fusion.try_integrate(IntegrateJob {
            points,
            normals,
            colors,
            marker_holes,
            tsdf: self.pipeline.tsdf_integrator(),
            tsdf_cfg: self.pipeline.profile.tsdf.clone(),
            frame_index: self.frame_index,
            prune_noise_voxels: self.pipeline.profile.tsdf.prune_noise_voxels,
            min_weight,
            min_obs_frames,
            max_voxels: self.pipeline.profile.tsdf.max_voxels,
        });
        self.poll_fusion_updates();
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
    bins: [[LaserBinState; LASER_PROFILE_BINS]; MAX_LASER_PLANES],
}

impl Default for LaserProfileState {
    fn default() -> Self {
        Self {
            bins: [[LaserBinState::default(); LASER_PROFILE_BINS]; MAX_LASER_PLANES],
        }
    }
}

impl LaserProfileState {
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
                    } else {
                        state.z_mm = mean_z;
                    }
                    state.confidence = (state.confidence + 0.55).min(1.0);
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
            if plane.a.abs() <= 1e-6 {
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
        let tick_start = Instant::now();
        if let Some(completion) = self.mesh_jobs.poll() {
            match completion {
                JobCompletion::Finished { outcome } => {
                    apply_mesh_job(&mut self.store, &mut self.state, &mut self.events, outcome);
                }
                JobCompletion::Cancelled { label } => {
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Info,
                        format!("{label} cancelled"),
                    );
                }
                JobCompletion::Failed { label, error } => {
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Error,
                        format!("{label} failed: {error}"),
                    );
                }
            }
        }
        self.poll_fusion_updates();
        let capturing = self.session.is_some();
        self.elapsed_secs += dt_secs as f64;
        self.fps_accum += dt_secs;
        if self.fps_accum >= 0.5 {
            self.state.device.fps = self.fps_frames as f32 / self.fps_accum;
            self.fps_accum = 0.0;
            self.fps_frames = 0;
        }

        // Keep polling USB presence and physical Start button even when idle (not scanning / not armed)
        if self.session.is_none() {
            self.poll_idle_buttons();
            self.usb_poll_accum += dt_secs;
            if self.usb_poll_accum >= 1.5 {
                self.usb_poll_accum = 0.0;
                if let Ok(found) = self.registry.discover_all() {
                    let present = !found.is_empty();
                    if present != self.state.device.connected
                        || found.len() != self.discovered.len()
                    {
                        let _ = self.refresh_device();
                    }
                }
            }
        } else {
            self.usb_poll_accum = 0.0;
        }

        if let Some(sess) = &self.session {
            let health = sess.health();
            let counts = (health.dropped_packets, health.rejected_frames);
            self.performance_capture_counts = counts;
            if counts != self.last_health_counts && self.fps_accum < dt_secs {
                self.last_health_counts = counts;
                push_log(
                    &mut self.state,
                    &mut self.events,
                    LogLevel::Warn,
                    format!(
                        "Capture totals: {} dropped packets, {} rejected frames ({} decode errors); last decode error: {}",
                        counts.0,
                        counts.1,
                        health.decode_errors,
                        health.last_decode_error.as_deref().unwrap_or("none")
                    ),
                );
            }
            if let Some(error) = health.recording_error
                && self.recorder.is_some()
            {
                let _ = self.stop_recording();
                push_log(&mut self.state, &mut self.events, LogLevel::Error, error);
            }
            if let Some(error) = health.fatal_error {
                let _ = self.stop_recording();
                self.session = None;
                self.clear_stream_preview_state();
                self.open_idle_hid();
                self.state.device.session_state = ScanSessionState::Ready;
                self.state.device.laser_enabled = false;
                self.state.device.tracking_health = TrackingHealth::Lost;
                push_log(&mut self.state, &mut self.events, LogLevel::Error, error);
            }
        }
        self.process_capture_packets(|backend| backend.session.as_ref()?.try_recv_timed());
        if self.session.is_some() {
            self.update_scanner_pose();
            if !self.marker_map.is_empty() {
                self.sync_persistent_markers_to_state();
            }
        } else {
            self.state.scanner_pose = None;
            self.state.laser_lines.clear();
        }
        if capturing {
            self.performance.record(Stage::Tick, tick_start.elapsed());
        }
    }

    fn snapshot(&self) -> AppStateSnapshot {
        let mut state = self.state.clone();
        state.active_job = self.mesh_jobs.active_job();
        state
    }

    fn send(&mut self, cmd: UiCommand) -> Result<(), String> {
        match cmd {
            UiCommand::Capture(c) => match c {
                CaptureCmd::RefreshDevice => self.refresh_device()?,
                CaptureCmd::SelectScanner(id) => self.select_scanner(&id)?,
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
                    self.state.device.scan_mode = mode;
                    self.state
                        .device
                        .capabilities
                        .apply_mode_distance_bounds(mode);
                    if matches!(
                        mode,
                        ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines
                    ) {
                        self.state.device.color_mapping = false;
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
                CaptureCmd::SetAutoExposure(en) => {
                    self.state.device.auto_exposure = en;
                    if en {
                        self.auto_exposure.reset();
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
                CaptureCmd::SetFusionRamMb(mb) => {
                    let clamped =
                        mb.clamp(scan_api::FUSION_RAM_MIN_MB, scan_api::FUSION_RAM_MAX_MB);
                    self.state.device.fusion_ram_mb = clamped;
                    self.pipeline.profile.tsdf.max_voxels =
                        scan_api::max_voxels_for_ram_mb(clamped);
                }
                CaptureCmd::SetPruneNoiseVoxels(en) => {
                    if self.state.device.prune_noise_voxels != en {
                        self.state.device.prune_noise_voxels = en;
                        self.pipeline.profile.tsdf.prune_noise_voxels = en;
                        if self.fusion.voxel_count() > 0 {
                            let (min_weight, min_obs_frames, _) =
                                self.pipeline.profile.tsdf.surface_filter();
                            if self.state.device.session_state == ScanSessionState::Scanning {
                                self.fusion.rebuild_live_surface(min_weight, min_obs_frames);
                            } else {
                                self.publish_surface();
                            }
                        }
                    }
                }
                CaptureCmd::StartScan => self.arm_scanner()?,
                CaptureCmd::PauseScan => self.pause_to_armed()?,
                CaptureCmd::StopScan => {
                    let mut result = self.stop_recording();
                    if let Some(mut sess) = self.session.take() {
                        sess.stop();
                        let health = sess.health();
                        self.performance_capture_counts =
                            (health.dropped_packets, health.rejected_frames);
                        if let Some(error) = health.fatal_error {
                            result = Err(error);
                        }
                    }
                    self.publish_surface();
                    self.clear_stream_preview_state();
                    self.open_idle_hid();
                    self.state.device.session_state = if self.device.is_some() {
                        ScanSessionState::Ready
                    } else {
                        ScanSessionState::Disconnected
                    };
                    self.state.device.laser_enabled = false;
                    self.state.device.tracking_health = TrackingHealth::Idle;
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Info,
                        "Stopped live scan session",
                    );
                    result?;
                }
                CaptureCmd::ToggleRawRecording(path) => {
                    self.stop_recording()?;
                    if let Some(path) = path {
                        let sess = self
                            .session
                            .as_ref()
                            .ok_or("Arm scanner before recording")?;
                        let recorder = RawRecorder::create(&path).map_err(|e| e.to_string())?;
                        let sink = recorder.sink();
                        for (id, blob) in &self.calibration_records {
                            sink.submit(RawRecord {
                                kind: StreamKind::CalibBlob,
                                width: 0,
                                height: 0,
                                fourcc: 0,
                                sequence: *id,
                                timestamp_us: 0,
                                payload: blob.clone(),
                            })
                            .map_err(|e| e.to_string())?;
                        }
                        sink.submit(RawRecord {
                            kind: StreamKind::ScannerMeta,
                            width: 0,
                            height: 0,
                            fourcc: 0,
                            sequence: 0,
                            timestamp_us: 0,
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
                            timestamp_us: 0,
                            payload: vec![
                                1,
                                match self.state.device.scan_mode {
                                    ScanMode::BlueLaser7Line => 0,
                                    ScanMode::NirStructuredLight => 1,
                                    ScanMode::NirBinned => 2,
                                    ScanMode::BlueLaserCrossLines => 3,
                                },
                                u8::from(self.state.device.tracking_mode == TrackingMode::Marker),
                            ],
                        })
                        .map_err(|e| e.to_string())?;
                        sess.set_record_sink(Some(Box::new(move |r| {
                            sink.submit(RawRecord {
                                kind: StreamKind::from_u8(r.kind)
                                    .ok_or_else(|| std::io::Error::other("unknown stream"))?,
                                width: r.width,
                                height: r.height,
                                fourcc: r.fourcc,
                                sequence: r.sequence,
                                timestamp_us: r.timestamp_us,
                                payload: r.payload,
                            })
                        })));
                        self.recorder = Some(recorder);
                        self.state.recording_raw = true;
                    }
                }
                CaptureCmd::StartBoardCalibration { .. } => {
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Info,
                        "Board calibration ready",
                    );
                }
                CaptureCmd::SaveGlobalMarkers(path) => {
                    if self.marker_map.is_empty() {
                        return Err("No scanned markers in GlobalMarkerMap to save".into());
                    }
                    self.marker_map
                        .save_to_file(&path)
                        .map_err(|e| format!("Save global markers failed: {e}"))?;
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Info,
                        format!(
                            "Saved {} global markers -> {}",
                            self.marker_map.len(),
                            path.display()
                        ),
                    );
                }
                CaptureCmd::LoadGlobalMarkers(path) => {
                    let loaded = GlobalMarkerMap::load_from_file(&path)
                        .map_err(|e| format!("Load global markers failed: {e}"))?;
                    let count = loaded.len();
                    self.marker_map = loaded;
                    self.marker_curvatures_cad = vec![[0.0; 3]; count];
                    self.marker_map_preloaded = true;
                    self.visible_marker_indices.clear();
                    self.current_marker_pose = None;
                    self.reloc.abort();
                    self.registration.clear_pose();
                    if self.world_origin_mm.is_none() {
                        self.world_origin_mm = Some([66.8, 0.0, 275.0]);
                    }
                    self.sync_persistent_markers_to_state();
                    self.sync_markers_to_active_cloud();
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Info,
                        format!("Loaded {count} frozen global markers <- {}", path.display()),
                    );
                }
            },
            UiCommand::Scene(s) => match s {
                SceneCmd::SelectNode(id) => self.state.active_node = id,
                SceneCmd::SetNodeVisible(id, vis) => {
                    if let Some(n) = self.state.scene.iter_mut().find(|n| n.id == id) {
                        n.visible = vis;
                    }
                }
                SceneCmd::DeleteNode(id) => {
                    if self.session.is_some() && self.active_scan_node == Some(id) {
                        return Err("Stop scanning before deleting the active scan".into());
                    }
                    self.state.scene.retain(|n| n.id != id);
                    self.store.clouds.remove(&id);
                    self.store.meshes.remove(&id);
                    self.store.cross_sections.remove(&id);
                    if self.state.active_node == Some(id) {
                        self.state.active_node = self.state.scene.first().map(|n| n.id);
                    }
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
                }
                SceneCmd::Redo => {
                    if self.session.is_some() {
                        return Err("Stop scanning before redoing edits".into());
                    }
                    self.store.redo(&mut self.state, &mut self.events);
                }
            },
            UiCommand::Edit(cmd) => {
                handle_edit_cmd(&mut self.store, &mut self.state, &mut self.events, cmd)?;
            }
            UiCommand::Mesh(cmd) => match cmd {
                MeshCmd::CancelJob => {
                    if self.mesh_jobs.cancel() {
                        push_log(
                            &mut self.state,
                            &mut self.events,
                            LogLevel::Info,
                            "Cancelling mesh job…".to_string(),
                        );
                    } else {
                        return Err("No background job to cancel".into());
                    }
                }
                MeshCmd::FuseAndMesh { source, params } => {
                    let Some(cloud) = self.store.clouds.get(&source).cloned() else {
                        return Err("Source node is not a point cloud".into());
                    };
                    self.mesh_jobs.start_fuse(source, cloud, params)?;
                }
                MeshCmd::SmoothMesh {
                    target,
                    iterations,
                    lambda,
                } => {
                    let Some(mesh) = self.store.meshes.get(&target).cloned() else {
                        return Err("Target node is not a mesh".into());
                    };
                    self.mesh_jobs.start_smooth(target, mesh, iterations, lambda)?;
                }
                MeshCmd::DecimateMesh { target, params } => {
                    let Some(mesh) = self.store.meshes.get(&target).cloned() else {
                        return Err("Target node is not a mesh".into());
                    };
                    self.mesh_jobs.start_decimate(target, mesh, params)?;
                }
                other => {
                    handle_mesh_cmd(&mut self.store, &mut self.state, &mut self.events, other)?;
                }
            },
            UiCommand::Metrology(cmd) => {
                handle_metrology_cmd(&mut self.store, &mut self.state, &mut self.events, cmd)?;
            }
            UiCommand::Project(cmd) => {
                if self.session.is_some() {
                    return Err("Stop scanning before project operations".into());
                }
                handle_project_cmd(&mut self.store, &mut self.state, &mut self.events, cmd)?;
            }
        }
        Ok(())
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

impl LiveScannerBackend {
    pub(super) fn point_cloud_arc(&self, id: SceneNodeId) -> Option<Arc<PointCloudBuffer>> {
        self.store.clouds.get(&id).cloned()
    }

    pub(super) fn mesh_arc(&self, id: SceneNodeId) -> Option<Arc<MeshBuffer>> {
        self.store.meshes.get(&id).cloned()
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
        b.poll_fusion_updates();
        assert!(b.fusion.voxel_count() > 0);
        assert!(!b.store.clouds[&id].positions.is_empty());
        let report = b
            .performance
            .report(Instant::now() + Duration::from_secs(5))
            .unwrap();
        for stage in [
            "depth=",
            "registration=",
            "tsdf_gpu=",
            "fusion=",
            "surface_copy=",
            "surface_mesh=",
            "surface_publish=",
        ] {
            assert!(report.contains(stage), "{report}");
        }
        let count = b.fusion.voxel_count();
        b.process_pair(pair(140_000));
        assert_eq!(b.fusion.voxel_count(), count);
    }
}

#[cfg(test)]
mod scheduling_tests {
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
        let usb = scan_driver::usb::UsbDeviceInfo {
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
        };
        let found = backend.registry.discover_from_usb(&[usb]);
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
    fn armed_camera_matches_scanning_and_yaws_around_cad_y() {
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
        // eye Y height must stay invariant while X/Z orbit around CAD +Y.
        backend.current_marker_pose = None;
        backend.scan_start_rot = None;
        let a_cad = [-8.95f64, 1.02, 3.27];
        let a_norm = (a_cad[0] * a_cad[0] + a_cad[1] * a_cad[1] + a_cad[2] * a_cad[2]).sqrt();
        // Raw gyro along gravity axis in raw IMU frame (undo imu_to_cad y/z negation):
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
            (yawed_pose.eye_mm[1] - armed_pose.eye_mm[1]).abs() < 2.0,
            "yaw around physical vertical should preserve CAD Y height: before={} after={}",
            armed_pose.eye_mm[1],
            yawed_pose.eye_mm[1]
        );
        let dx = yawed_pose.eye_mm[0] - armed_pose.eye_mm[0];
        let dz = yawed_pose.eye_mm[2] - armed_pose.eye_mm[2];
        assert!(
            (dx * dx + dz * dz).sqrt() > 50.0,
            "yaw should move eye horizontally in CAD XZ plane"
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
        backend
            .send(UiCommand::Capture(CaptureCmd::PauseScan))
            .unwrap();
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
                plane_index: 0,
                row: 360,
                point_mm: [50.0, 0.0, 260.0],
            },
            TriangulatedLaserPoint {
                plane_index: 0,
                row: 400,
                point_mm: [50.0, 4.0, 260.0],
            },
            TriangulatedLaserPoint {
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

        backend.clear_stream_preview_state();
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
}

