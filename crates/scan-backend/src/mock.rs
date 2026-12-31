//! Deterministic in-memory mock backend for UI & 3D viewport development without hardware.
//!
//! Provides a realistic simulated CR-Scan Raptor (FW 1.5.7, 60 fps), an animated 7-line
//! blue-laser IR preview frame, a synthetic 3D point cloud with normals/colors/deviations,
//! and real `raptor-slam` / `raptor-geom-cpp` / `raptor-io` processing via [`super::ops`].

use std::f32::consts::TAU;
use std::sync::Arc;
use std::time::Instant;

use scan_api::{
    AppStateSnapshot, BackendEvent, CameraPreviewFrame, CaptureCmd, DetectedMarker, DeviceStatus,
    LaserLineSegment, LogEntry, LogLevel, MeshBuffer, PointCloudBuffer, PreviewCamera, ScanMode,
    ScanSessionState, ScannerBackend, SceneCmd, SceneNode, SceneNodeId, SceneNodeKind,
    TrackingHealth, TrackingMode, UiCommand, MarkerMode, MarkerRole,
};
use scan_slam::evaluate_distance_z;

use super::auto_exposure::{AeInput, AutoExposureController};
use super::ops::{
    SceneStore, handle_edit_cmd, handle_mesh_cmd, handle_metrology_cmd, handle_project_cmd,
    identity_mat4, push_log,
};

pub struct MockScannerBackend {
    state: AppStateSnapshot,
    events: Vec<BackendEvent>,
    initial_demo: Option<SceneNodeId>,
    marker_setup: super::live::scan_markers::MarkerSetup,
    store: SceneStore,
    ir1_preview: CameraPreviewFrame,
    ir2_preview: CameraPreviewFrame,
    rgb_preview: CameraPreviewFrame,
    elapsed: f32,
    ae: AutoExposureController,
}

impl Default for MockScannerBackend {
    fn default() -> Self {
        Self::new()
    }
}

impl MockScannerBackend {
    pub fn new() -> Self {
        let mut backend = Self {
            state: AppStateSnapshot {
                device: DeviceStatus {
                    connected: true,
                    product_name: "CR-Scan Raptor (Mock)".into(),
                    firmware_version: "1.5.7".into(),
                    hardware_version: "V1.0".into(),
                    sdk_version: "1.0.2".into(),
                    usb_speed_mbps: "5000".into(),
                    scan_mode: ScanMode::BlueLaser7Line,
                    tracking_mode: TrackingMode::Marker,
                    session_state: ScanSessionState::Ready,
                    tracking_health: TrackingHealth::Locked,
                    laser_enabled: false,
                    laser_power: 4,
                    led_level: 0,
                    exposure_us: 2403,
                    fps: 60.0,
                    working_distance_mm: Some(275.0),
                    distance_histogram: [
                        0.0, 0.02, 0.05, 0.12, 0.25, 0.55, 0.92, 1.0, 0.78, 0.42, 0.18, 0.06, 0.02,
                        0.0, 0.0, 0.0,
                    ],
                    total_points: 0,
                    detected_markers: 14,
                    imu_temp_c: Some(36.4),
                    ..DeviceStatus::default()
                },
                logs: vec![LogEntry {
                    level: LogLevel::Info,
                    message: "MockScannerBackend initialized (synthetic 7-line laser + test cloud)"
                        .into(),
                }],
                ..Default::default()
            },
            events: Vec::new(),
            initial_demo: None,
            marker_setup: Default::default(),
            store: SceneStore::new(),
            ir1_preview: make_laser_preview(320, 200, 0.0),
            ir2_preview: make_laser_preview(320, 200, 0.4),
            rgb_preview: make_rgb_preview(320, 200),
            elapsed: 0.0,
            ae: AutoExposureController::new(),
        };

        let d = &mut backend.state.device;
        let info = scan_api::DiscoveredScannerInfo {
            id: scan_api::ScannerId("mock:raptor".into()),
            driver_id: d.driver_id.clone(),
            product_name: d.product_name.clone(),
            usb_speed_mbps: d.usb_speed_mbps.clone(),
            verified: false,
            capabilities: d.capabilities.clone(),
        };
        d.active_scanner_id = Some(info.id.clone());
        super::live::apply_initial_profile(&mut backend.state, &mut backend.events, &info);
        backend.state.available_scanners.push(info);
        backend.seed_demo_scene().expect("initial local demo scene");
        backend.initial_demo = backend.state.active_node;
        backend
    }

    fn begin_demo_scan(&mut self) -> Result<(), String> {
        if self.state.device.session_state != ScanSessionState::Ready { return Ok(()); }
        let mode = self.state.marker_mode;
        if mode != MarkerMode::Local && self.state.device.tracking_mode != TrackingMode::Marker {
            return Err("Select marker tracking first".into());
        }
        // The pre-seeded demo is the first local session, never a reusable
        // destination. Subsequent scans each own a new cloud.
        if mode != MarkerMode::Local || self.state.project_epoch != 0
            || self.initial_demo.is_none() || self.initial_demo != self.state.active_node
        {
            self.seed_demo_scene()?;
        }
        self.initial_demo = None;
        Ok(())
    }

    fn seed_demo_scene(&mut self) -> Result<(), String> {
        // Seed a synthetic scanned hemisphere + floor ring (~4,800 points, 80 mm radius)
        let cloud_id = self.store.alloc_id();
        let mut positions = Vec::new();
        let mut normals = Vec::new();
        let mut colors_rgba = Vec::new();
        let mut deviation_mm = Vec::new();

        let rings = 60;
        let sectors = 80;
        let radius = 80.0f32;
        for r in 1..=rings {
            let phi = (r as f32 / rings as f32) * (std::f32::consts::FRAC_PI_2);
            for s in 0..sectors {
                let theta = (s as f32 / sectors as f32) * TAU;
                let nx = phi.sin() * theta.cos();
                let ny = phi.cos();
                let nz = phi.sin() * theta.sin();
                let ripple = 0.25 * (theta * 6.0).sin() * phi.sin();
                let rad = radius + ripple;
                positions.push([nx * rad, ny * rad, nz * rad]);
                normals.push([nx, ny, nz]);
                colors_rgba.push([180, 210, 240, 255]);
                deviation_mm.push(ripple);
            }
        }

        let count = positions.len();
        let mode = self.state.marker_mode;
        let mut demo_markers = if mode == MarkerMode::Local { Vec::new() } else { self.marker_setup.mock_references() };
        let mut roles = vec![MarkerRole::Reference; demo_markers.len()];
        if mode != MarkerMode::Reference {
            let mut local = make_demo_markers(275.0);
            if mode == MarkerMode::Hybrid {
                // Simulate an object above the empty turntable.
                for marker in &mut local { marker.position_mm[1] += 100.; }
            }
            demo_markers.extend(local);
            roles.resize(demo_markers.len(), if mode == MarkerMode::Local { MarkerRole::Object } else { MarkerRole::Local });
        }
        if mode != MarkerMode::Local {
            self.store.record_marker_roles(cloud_id, mode, &demo_markers, &roles)?;
        }
        self.state.scan_marker_mode = mode;
        self.state.marker_roles = roles;
        self.store.clouds.insert(
            cloud_id,
            Arc::new(PointCloudBuffer {
                positions,
                normals,
                colors_rgba,
                deviation_mm: Some(deviation_mm),
                quality: None,
                selected: Vec::new(),
                markers: demo_markers.clone(),
                point_spacing_mm: 0.8,
                unchanged_prefix_len: 0,
                revision: 1,
            }),
        );
        self.state.device.total_points = count;
        self.state.scene.push(SceneNode {
            id: cloud_id,
            name: format!("Scan_{:02}_BlueLaser", self.state.scene.len() + 1),
            kind: SceneNodeKind::PointCloud,
            visible: true,
            locked: false,
            vertex_count: count,
            triangle_count: 0,
            bounds_mm: [[-80.5, 0.0, -80.5], [80.5, 80.5, 80.5]],
            transform: identity_mat4(),
        });
        self.state.active_node = Some(cloud_id);
        self.state.markers = demo_markers;
        self.state.device.detected_markers = self.state.markers.len();
        self.store.retain_original(&mut self.state, cloud_id, true);
        Ok(())
    }

    /// Drive the real AE controller from a synthetic scene-brightness signal so the
    /// exposure/gain sliders reflect live auto-exposure feedback without hardware.
    fn simulate_auto_exposure(&mut self) {
        if !self.state.device.auto_exposure {
            return;
        }
        // Simulated scene brightness sweeps slowly between dark and bright (12.5 s period),
        // crossing the AE deadband in both directions like an object moving in view.
        let level = (128.0 + 110.0 * (TAU * self.elapsed * 0.08).sin()).clamp(0.0, 255.0) as u8;
        let (w, h) = (64u32, 40u32);
        let frame = vec![level; (w * h) as usize];
        let input = AeInput {
            scan_mode: self.state.device.scan_mode,
            scanning: self.state.device.session_state == ScanSessionState::Scanning,
            exposure_us: self.state.device.exposure_us,
            gain: self.state.device.gain,
            exposure_range_us: self.state.device.capabilities.exposure_range_us,
            ae_laser_range_us: self.state.device.capabilities.ae_laser_range_us,
            ae_nir_max_us: self.state.device.capabilities.ae_nir_max_us,
            gain_range: self.state.device.capabilities.gain_range,
        };
        if let Some(upd) = self.ae.evaluate(&frame, w, h, input, Instant::now()) {
            self.state.device.exposure_us = upd.exposure_us;
            self.state.device.gain = upd.gain;
        }
    }
}

impl ScannerBackend for MockScannerBackend {
    fn tick(&mut self, dt_secs: f32) {
        self.elapsed += dt_secs;
        self.simulate_auto_exposure();
        if self.state.device.session_state == ScanSessionState::Scanning {
            self.ir1_preview = make_laser_preview(320, 200, self.elapsed);
            self.ir2_preview = make_laser_preview(320, 200, self.elapsed + 0.4);
            let center_z = 275.0 + 135.0 * (self.elapsed * 0.55).sin();
            let samples: Vec<f64> = (-6..=6)
                .map(|i| (center_z + i as f32 * 5.0) as f64)
                .collect();
            let telem = evaluate_distance_z(&samples);
            self.state.device.working_distance_mm = telem.median_mm;
            self.state.device.distance_histogram = telem.histogram;
            for (i, marker) in self.state.markers.iter_mut().enumerate() {
                marker.distance_mm = (center_z + (i as f32 - 4.5) * 14.).clamp(110., 480.);
            }
            self.state.device.detected_markers = self.state.markers.len();
            self.state.device.tracking_health = if center_z < 145.0 || center_z > 410.0 {
                TrackingHealth::Lost
            } else if center_z < 170.0 || center_z > 380.0 {
                TrackingHealth::Degraded
            } else {
                TrackingHealth::Locked
            };
            self.state.laser_lines = if self.state.device.tracking_health == TrackingHealth::Lost {
                Vec::new()
            } else {
                make_mock_laser_lines(self.elapsed)
            };
            self.events.push(BackendEvent::CameraFrameUpdated);
        } else {
            self.state.laser_lines.clear();
        }
    }

    fn snapshot(&self) -> AppStateSnapshot {
        let mut s = self.state.clone();
        self.store.sync_marker_roles(&mut s);
        for (&node, log) in &self.store.timelines {
            if let Ok(t) = log.lock() && t.cursor > 0 {
                s.timelines.push(scan_api::ScanTimeline {
                    node, cursor: t.cursor, frames: t.frames.len(), steps: t.preview(),
                    voxel_mm: t.voxel, noise: t.noise,
                });
            }
        }
        s.active_oriented_import = s.active_node.is_some_and(|id| self.store.oriented_import(id));
        s.cloud_sources = self.store.cloud_inputs(&s);
        s.active_cloud_revision = s.active_node.and_then(|id| self.store.clouds.get(&id)).map(|c| c.revision);
        s
    }

    fn send(&mut self, cmd: UiCommand) -> Result<(), String> {
        super::live::scan_markers::guard_marker_command(&self.state, &cmd, false)?;
        match cmd {
            UiCommand::Capture(c) => match c {
                CaptureCmd::RefreshPresence | CaptureCmd::RefreshDevice => {
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Info,
                        "Refreshed Mock CR-Scan Raptor (FW 1.5.7)",
                    );
                }
                CaptureCmd::SelectScanner(id) => {
                    if self.state.device.session_state != ScanSessionState::Ready
                        || self.state.device.active_scanner_id.as_ref() != Some(&id)
                    {
                        return Err("Mock scanner unavailable or busy".into());
                    }
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Info,
                        format!("Selected mock scanner {id}"),
                    );
                }
                CaptureCmd::ReloadScannerProfile(id) => {
                    let info = self.state.available_scanners.first().ok_or("No mock scanner")?;
                    super::live::reload_scanner_profile(&mut self.state.device, info, &id)?;
                    self.ae.reset();
                }
                CaptureCmd::SetScanMode(mode) => {
                    if mode != ScanMode::BlueLaser7Line { self.state.device.hybrid_tracking = false; }
                    self.state.device.scan_mode = mode;
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Info,
                        format!("Switched scan mode to {mode:?}"),
                    );
                }
                CaptureCmd::SetTrackingMode(mode) => {
                    if mode != TrackingMode::Marker { self.state.device.hybrid_tracking = false; }
                    self.state.device.tracking_mode = mode;
                }
                CaptureCmd::SetHybridTracking(on) => {
                    super::live::set_hybrid(&mut self.state.device, on)?;
                }
                CaptureCmd::SetColorMapping(en) => {
                    self.state.device.color_mapping = en;
                }
                CaptureCmd::SetLaserEnabled(en) => {
                    self.state.device.laser_enabled = en;
                }
                CaptureCmd::SetBlueOptions { mask, marker_light } => {
                    if !(1..=0x7f).contains(&mask) { return Err("Invalid blue line selection".into()); }
                    self.state.device.blue_line_mask = mask;
                    self.state.device.blue_marker_light = marker_light;
                }
                CaptureCmd::SetLaserPower(p) => {
                    self.state.device.laser_power = p.min(4);
                }
                CaptureCmd::SetLedLevel(l) => {
                    self.state.device.led_level = l.min(6);
                }
                CaptureCmd::SetWhiteLedLevel(l) => {
                    self.state.device.white_led_level = l.min(4);
                }
                CaptureCmd::SetAutoExposure(en) => {
                    self.state.device.auto_exposure = en;
                    if en {
                        self.ae.reset();
                    }
                }
                CaptureCmd::AutoExposeOnce => {
                    self.state.device.auto_exposure = false;
                    self.state.device.exposure_us = 2000;
                    self.state.device.gain = self.state.device.capabilities.gain_range.0;
                }
                CaptureCmd::SetExposureUs(us) => {
                    let (lo, hi) = self.state.device.capabilities.exposure_range_us;
                    self.state.device.auto_exposure = false;
                    self.state.device.exposure_us = us.clamp(lo, hi);
                }
                CaptureCmd::SetRecording(options) => {
                    options.validate()?;
                    if self.state.recording_raw || matches!(self.state.device.session_state,
                        scan_api::ScanSessionState::Scanning | scan_api::ScanSessionState::Paused) {
                        return Err("Stop capture before changing recording settings".into());
                    }
                    self.state.recording = options;
                }
                CaptureCmd::SetGain(g) => {
                    let (lo, hi) = self.state.device.capabilities.gain_range;
                    self.state.device.auto_exposure = false;
                    self.state.device.gain = g.clamp(lo, hi);
                }
                CaptureCmd::SetFusionRamMb(manual_mb) => {
                    return self.send(UiCommand::Capture(CaptureCmd::SetMemoryPolicy {
                        automatic:false,manual_mb,reserve_pct:self.state.device.reserve_pct,
                    }));
                }
                CaptureCmd::SetMemoryPolicy {automatic,manual_mb,reserve_pct} => {
                    if matches!(self.state.device.session_state,ScanSessionState::Scanning|ScanSessionState::Paused) {
                        return Err("Disarm before changing the volume budget".into());
                    }
                    self.state.device.set_memory_policy(automatic,manual_mb,reserve_pct);
                    self.state.device.volume_budget_mb=if automatic {scan_api::DEFAULT_FUSION_RAM_MB} else {self.state.device.fusion_ram_mb};
                }
                CaptureCmd::SetPruneNoiseVoxels(en) => {
                    return self.send(UiCommand::Capture(CaptureCmd::SetNoiseFilter(if en {scan_api::NoiseFilter::Classic} else {scan_api::NoiseFilter::Off})));
                }
                CaptureCmd::SetNoiseFilter(filter) => {
                    if matches!(self.state.device.session_state,ScanSessionState::Scanning|ScanSessionState::Paused) {
                        return Err("Disarm before changing the noise filter".into());
                    }
                    self.state.device.noise_filter=filter;
                    self.state.device.prune_noise_voxels=filter!=scan_api::NoiseFilter::Off;
                }
                CaptureCmd::SetManualResolution(max_mm) => {
                    let mode = scan_api::ResolutionMode::Adaptive { min_mm: max_mm * 0.5, max_mm };
                    self.send(UiCommand::Capture(CaptureCmd::SetLiveResolution(mode)))?;
                    self.state.device.manual_mode = true;
                }
                CaptureCmd::SetLiveResolution(mode) => {
                    if matches!(self.state.device.session_state, ScanSessionState::Scanning | ScanSessionState::Paused) {
                        return Err("Disarm scanner before changing live resolution".into());
                    }
                    if let scan_api::ResolutionMode::Adaptive { min_mm, max_mm } = mode {
                        scan_api::AdaptiveRange { min_mm, max_mm }.two_level_mm()?;
                    }
                    self.state.device.manual_mode = false;
                    self.state.device.detail_active = false;
                    self.state.device.live_resolution = mode;
                }
                CaptureCmd::SetDetectionTuning(tuning) => {
                    self.state.device.tuning = tuning;
                }
                CaptureCmd::SetButtonConfig(cfg) => {
                    self.state.device.button_config = cfg;
                }
                CaptureCmd::BalanceScan { node, epoch, cursor, cap } => {
                    self.store.balance_cloud(&mut self.state, &mut self.events, node, epoch, cursor, cap)?;
                }
                CaptureCmd::DeleteScanMarkers { node, epoch, expected, indices } => {
                    self.store.delete_scan_markers(&mut self.state, &mut self.events,
                        epoch, node, &expected, indices)?;
                }
                CaptureCmd::ContinueScan { .. } | CaptureCmd::SeekScan { .. } => {
                    return Err("Timeline requires a recorded live marker scan".into());
                }
                CaptureCmd::StartScan => {
                    self.begin_demo_scan()?;
                    self.state.device.session_state = ScanSessionState::Scanning;
                    self.state.device.laser_enabled =
                        self.state.device.scan_mode == ScanMode::BlueLaser7Line;
                    self.state.device.tracking_health = TrackingHealth::Locked;
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Info,
                        "Started mock scanning session",
                    );
                }
                CaptureCmd::PauseScan => {
                    self.state.device.session_state = ScanSessionState::Paused;
                    self.state.device.laser_enabled = false;
                }
                CaptureCmd::ToggleScan => {
                    // Mirror the physical Start button semantics in the mock too.
                    if self.state.device.session_state == ScanSessionState::Scanning {
                        self.state.device.session_state = ScanSessionState::Paused;
                        self.state.device.laser_enabled = false;
                    } else {
                        self.begin_demo_scan()?;
                        self.state.device.session_state = ScanSessionState::Scanning;
                        self.state.device.laser_enabled =
                            self.state.device.scan_mode == ScanMode::BlueLaser7Line;
                        self.state.device.tracking_health = TrackingHealth::Locked;
                    }
                }
                CaptureCmd::StopScan => {
                    if let Some(cloud) = self.state.active_node.and_then(|id| self.store.clouds.get(&id)) {
                        self.state.markers = cloud.markers.clone();
                        self.state.device.detected_markers = self.state.markers.len();
                    }
                    self.state.device.session_state = ScanSessionState::Ready;
                    self.state.device.laser_enabled = false;
                    self.state.device.tracking_health = TrackingHealth::Idle;
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Info,
                        "Stopped scanning session",
                    );
                }
                CaptureCmd::ToggleRawRecording(path) => {
                    let rec = path.is_some();
                    self.state.recording_raw = rec;
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Info,
                        if rec {
                            "Started .raptor-raw recording"
                        } else {
                            "Stopped .raptor-raw recording"
                        },
                    );
                }
                CaptureCmd::StartBoardCalibration { .. } => {
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Info,
                        "Board calibration wizard started (mock)",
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
                CaptureCmd::SetQuietFan { .. } => return Err("No physical fan in mock mode".into()),
                CaptureCmd::SetIdleButtonsSuspended(_) | CaptureCmd::ListenForStart(_)
                | CaptureCmd::CancelStartListener => {}
            },
            UiCommand::Scene(s) => match s {
                SceneCmd::SelectNode(id) => {
                    self.state.active_node = id;
                    if self.state.device.session_state == ScanSessionState::Ready {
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
                    self.store.undo(&mut self.state, &mut self.events);
                    self.state.device.detected_markers = self.state.markers.len();
                }
                SceneCmd::Redo => {
                    self.store.redo(&mut self.state, &mut self.events);
                    self.state.device.detected_markers = self.state.markers.len();
                }
            },
            UiCommand::Edit(cmd) => {
                handle_edit_cmd(&mut self.store, &mut self.state, &mut self.events, cmd)?;
            }
            bound @ UiCommand::WithCloudSource { .. } => {
                self.store.run_cloud_input(&mut self.state, &mut self.events, bound)?;
            }
            UiCommand::Mesh(cmd) => {
                handle_mesh_cmd(&mut self.store, &mut self.state, &mut self.events, cmd)?;
            }
            UiCommand::Metrology(cmd) => {
                handle_metrology_cmd(&mut self.store, &mut self.state, &mut self.events, cmd)?;
            }
            UiCommand::Project(cmd) => {
                // Mock sessions have no recovery worker; mirror its discard guards.
                let cmd = if let scan_api::ProjectCmd::DiscardProject { epoch } = cmd {
                    if epoch != self.state.project_epoch || self.state.recording_raw
                        || self.state.active_job.is_some()
                        || !matches!(self.state.device.session_state, ScanSessionState::Ready | ScanSessionState::Disconnected)
                    {
                        return Err("Project changed or busy".into());
                    }
                    scan_api::ProjectCmd::NewProject
                } else {
                    cmd
                };
                handle_project_cmd(&mut self.store, &mut self.state, &mut self.events, cmd)?;
            }
        }
        Ok(())
    }

    fn poll_events(&mut self) -> Vec<BackendEvent> {
        std::mem::take(&mut self.events)
    }

    fn camera_preview(&self, cam: PreviewCamera) -> Option<&CameraPreviewFrame> {
        Some(match cam {
            PreviewCamera::Ir1 => &self.ir1_preview,
            PreviewCamera::Ir2 => &self.ir2_preview,
            PreviewCamera::Rgb => &self.rgb_preview,
        })
    }

    fn point_cloud_buffer(&self, id: SceneNodeId) -> Option<&PointCloudBuffer> {
        self.store.clouds.get(&id).map(Arc::as_ref)
    }

    fn mesh_buffer(&self, id: SceneNodeId) -> Option<&MeshBuffer> {
        self.store.meshes.get(&id).map(Arc::as_ref)
    }
}

fn make_demo_markers(center_z_mm: f32) -> Vec<DetectedMarker> {
    let radius = 81.0f32;
    let mut markers = Vec::with_capacity(10);
    for i in 0..10 {
        let theta = (i as f32 / 10.0) * TAU + 0.2;
        let phi = 0.35 + (i % 3) as f32 * 0.35;
        let x = radius * phi.sin() * theta.cos();
        let y = radius * phi.cos();
        let z = radius * phi.sin() * theta.sin();
        let uv_x = (0.5 + x / 220.0).clamp(0.08, 0.92);
        let uv_y = (0.5 - (y - 40.0) / 160.0).clamp(0.08, 0.92);
        // Spread marker depths slightly around center_z_mm so near/optimal/far colors are exercised
        let dist = (center_z_mm + (i as f32 - 4.5) * 14.0).clamp(110.0, 480.0);
        let len = (x * x + y * y + z * z).sqrt().max(1e-4);
        markers.push(DetectedMarker {
            image_uv: [uv_x, uv_y],
            position_mm: [x, y, z],
            normal: [x / len, y / len, z / len],
            curvature: [0.0; 3],
            distance_mm: dist,
            diameter_mm: 6.0,
            visible: true,
        });
    }
    markers
}

fn make_laser_preview(width: u32, height: u32, phase: f32) -> CameraPreviewFrame {
    let mut rgba8 = vec![0u8; (width * height * 4) as usize];
    for y in 0..height {
        let wave = ((y as f32 / height as f32) * TAU + phase * 2.0).sin() * 14.0;
        for x in 0..width {
            let mut intensity = 16u8;
            for line in 0..7 {
                let cx = 55.0 + line as f32 * 35.0 + wave;
                let dx = (x as f32 - cx).abs();
                if dx < 2.2 {
                    intensity = intensity.max((255.0 * (1.0 - dx / 2.2)) as u8);
                }
            }
            let idx = ((y * width + x) * 4) as usize;
            rgba8[idx] = intensity / 4;
            rgba8[idx + 1] = intensity / 2;
            rgba8[idx + 2] = intensity;
            rgba8[idx + 3] = 255;
        }
    }
    CameraPreviewFrame {
        width,
        height,
        rgba8,
        timestamp_us: (phase * 1_000_000.0) as i64,
    }
}

fn make_rgb_preview(width: u32, height: u32) -> CameraPreviewFrame {
    let mut rgba8 = vec![0u8; (width * height * 4) as usize];
    for y in 0..height {
        for x in 0..width {
            let idx = ((y * width + x) * 4) as usize;
            rgba8[idx] = ((x * 255) / width) as u8;
            rgba8[idx + 1] = ((y * 255) / height) as u8;
            rgba8[idx + 2] = 64;
            rgba8[idx + 3] = 255;
        }
    }
    CameraPreviewFrame {
        width,
        height,
        rgba8,
        timestamp_us: 0,
    }
}

/// Generate 7 animated synthetic blue laser stripes draped over the 80 mm demo hemisphere.
fn make_mock_laser_lines(phase: f32) -> Vec<LaserLineSegment> {
    let mut out = Vec::new();
    let radius = 80.0_f32;
    let sweep = (phase * 0.9).sin() * 22.0;
    let color = [0.12, 0.70, 1.0, 0.96];
    let steps = 28;
    for line in -3..=3 {
        let x = sweep + line as f32 * 10.5;
        let max_z2 = radius * radius - x * x;
        if max_z2 <= 4.0 {
            continue;
        }
        let z_lim = max_z2.sqrt() * 0.96;
        let mut prev: Option<[f32; 3]> = None;
        for s in 0..=steps {
            let t = (s as f32 / steps as f32) * 2.0 - 1.0;
            let z = t * z_lim;
            let y2 = (radius * radius - x * x - z * z).max(0.0);
            let y = y2.sqrt();
            let cur = [x, y, z];
            if let Some(p) = prev {
                out.push(LaserLineSegment {
                    start_mm: p,
                    end_mm: cur,
                    color,
                });
            }
            prev = Some(cur);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    #[test]
    fn discard_requires_current_idle_project() {
        let mut b = MockScannerBackend::new();
        let epoch = b.state.project_epoch;
        let discard = UiCommand::Project(scan_api::ProjectCmd::DiscardProject { epoch });
        b.state.device.session_state = ScanSessionState::Paused;
        assert!(b.send(discard.clone()).is_err());
        assert_eq!(b.state.project_epoch, epoch);
        b.state.device.session_state = ScanSessionState::Ready;
        b.send(discard.clone()).unwrap();
        assert!(b.state.scene.is_empty());
        assert_ne!(b.state.project_epoch, epoch);
        assert!(b.send(discard).is_err());
    }

    use super::*;
    use scan_api::{MeshCmd, MeshParams};

    #[test]
    fn scanner_profile_mock_has_its_own_stable_identity() {
        let mut b = MockScannerBackend::new();
        let id = b.state.device.active_scanner_id.clone().unwrap();
        assert_eq!(b.state.available_scanners[0].id, id);
        assert!(b.send(UiCommand::Capture(CaptureCmd::SelectScanner(
            scan_api::ScannerId("unknown".into()),
        ))).is_err());
        assert_eq!(b.state.device.active_scanner_id, Some(id));
    }

    #[test]
    fn delete_scan_clears_fusion_state_and_is_undoable() {
        let mut b = MockScannerBackend::new();
        let id = b.state.scene[0].id;
        b.store.volumes.insert(
            id,
            Arc::new(std::sync::Mutex::new(scan_slam::TsdfVolume::new(1.0))),
        );
        b.store.volume_poses.insert(
            id,
            scan_slam::Pose3 {
                t: [5.0, 0.0, 0.0],
                ..Default::default()
            },
        );
        b.send(UiCommand::Scene(SceneCmd::DeleteNode(id))).unwrap();
        assert!(b.store.volumes.is_empty());
        assert!(b.store.volume_poses.is_empty());
        assert_eq!(b.state.device.total_points, 0);
        b.send(UiCommand::Scene(SceneCmd::Undo)).unwrap();
        assert!(b.store.volumes.contains_key(&id));
        assert_eq!(b.store.volume_poses[&id].t[0], 5.0);
        b.send(UiCommand::Scene(SceneCmd::Redo)).unwrap();
        assert!(b.store.volumes.is_empty());
    }

    #[test]
    fn bound_merge_rejects_replaced_sources_before_dispatch() {
        let mut b = MockScannerBackend::new();
        let s = b.snapshot();
        let info = s.cloud_sources[0];
        let merge = |epoch, rev| UiCommand::Edit(scan_api::EditCmd::MergeCloudInputs {
            project_epoch: epoch, sources: vec![(info.node, rev)], voxel_mm: 0.3,
        });
        for (epoch, rev) in [(s.project_epoch + 1, info.revision), (s.project_epoch, info.revision+1)] {
            assert!(b.send(merge(epoch, rev)).unwrap_err().contains("Quelle"));
        }
        assert!(!b.snapshot().can_undo);
    }

    #[test]
    fn independent_cloud_source_survives_hide_without_retargeting() {
        let mut b = MockScannerBackend::new();
        let id = b.snapshot().scene[0].id;
        b.state.scene[0].visible = false;
        b.state.active_node = None;
        let snap = b.snapshot();
        let info = snap.cloud_sources.iter().find(|c| c.node == id).unwrap();
        assert_eq!(info.revision, b.store.clouds[&id].revision);
        assert_eq!(snap.active_node, None);
        let command = |project_epoch, revision, cmd| UiCommand::WithCloudSource {
            source: id, project_epoch, revision, command: Box::new(cmd),
        };
        let mesh = UiCommand::Mesh(MeshCmd::GoalMesh {
            source: id, goals: scan_api::MeshGoals::METROLOGY, topology: None, method: None,
        });
        let epoch = snap.project_epoch;
        let rev = info.revision;
        assert!(b.send(command(epoch+1, rev, mesh.clone())).is_err());
        assert!(b.send(command(epoch, rev+1, mesh.clone())).is_err());
        assert!(b.send(command(epoch, rev, UiCommand::Scene(SceneCmd::Undo))).is_err());
        b.state.scene[0].locked = true;
        assert!(b.send(command(epoch, rev, mesh.clone())).is_err());
        assert_eq!(b.state.scene.len(), 1);
        b.state.scene[0].locked = false;
        b.send(command(epoch, rev, mesh.clone())).unwrap();
        let first = b.state.active_node.unwrap();
        b.send(command(epoch, rev, mesh)).unwrap();
        assert_ne!(b.state.active_node, Some(first));
        assert_eq!(b.state.scene.len(), 3);
        assert!(!b.state.scene[0].visible);
        b.send(UiCommand::Scene(SceneCmd::Undo)).unwrap();
        assert_eq!(b.state.active_node, Some(first));
        assert!(!b.state.scene[0].visible);
    }

    #[test]
    fn mock_backend_handles_scan_and_mesh_lifecycle() {
        let mut b = MockScannerBackend::new();
        let snap = b.snapshot();
        assert!(snap.device.connected);
        assert_eq!(snap.scene.len(), 1);

        let cloud_id = snap.scene[0].id;
        assert!(b.point_cloud_buffer(cloud_id).is_some());

        b.send(UiCommand::Capture(CaptureCmd::StartScan)).unwrap();
        b.tick(0.016);
        assert_eq!(
            b.snapshot().device.session_state,
            ScanSessionState::Scanning
        );

        b.send(UiCommand::Mesh(MeshCmd::FuseAndMesh {
            source: cloud_id,
            params: MeshParams {
                resolution: scan_api::ResolutionMode::Fixed { voxel_mm: 1.0 },
                ..Default::default()
            },
        }))
        .unwrap();
        assert_eq!(b.snapshot().scene.len(), 2);
    }

    #[test]
    fn mock_auto_exposure_drives_slider_feedback() {
        let mut b = MockScannerBackend::new();
        // Keep the AE fixture independent of saved mock mode, gain and exposure.
        scan_api::scanner_profile::ScannerProfile::from_device(&DeviceStatus::default())
            .apply(&mut b.state.device);
        assert!(b.snapshot().device.auto_exposure);
        let before = b.snapshot().device.exposure_us;
        // ~10 s of simulated scene time: brightness sweeps across the AE deadband.
        for _ in 0..200 {
            b.tick(0.05);
        }
        assert_ne!(
            b.snapshot().device.exposure_us,
            before,
            "AE should adjust exposure while auto is on so sliders track live settings"
        );
        // Manual exposure write disables AE, matching hardware behavior.
        b.send(UiCommand::Capture(CaptureCmd::SetExposureUs(1500)))
            .unwrap();
        assert!(!b.snapshot().device.auto_exposure);
    }

    #[test]
    fn mesh_resolution_state_stores_requested_mode_without_silent_clamping() {
        let mut b = MockScannerBackend::new();

        // Fine resolution below the historical silent 1.0 mm floor must be stored as-is.
        b.send(UiCommand::Mesh(MeshCmd::SetResolution {
            mode: scan_api::ResolutionMode::Fixed { voxel_mm: 0.1 },
        }))
        .unwrap();
        assert_eq!(
            b.snapshot().mesh_resolution,
            scan_api::ResolutionMode::Fixed { voxel_mm: 0.1 }
        );

        // Out-of-range fixed request on FuseAndMesh is clamped with a warning log, and
        // the mesh name must carry the effective (not the requested) resolution.
        let cloud_id = b.snapshot().scene[0].id;
        b.send(UiCommand::Mesh(MeshCmd::FuseAndMesh {
            source: cloud_id,
            params: MeshParams {
                resolution: scan_api::ResolutionMode::Fixed { voxel_mm: 5.0 },
                ..Default::default()
            },
        }))
        .unwrap();
        let snap = b.snapshot();
        let mesh = snap
            .scene
            .iter()
            .find(|n| n.kind == SceneNodeKind::Mesh)
            .expect("mesh node created");
        assert!(
            mesh.name.contains("2.00mm"),
            "mesh name must report effective resolution, got: {}",
            mesh.name
        );
        assert!(
            snap.logs
                .iter()
                .any(|l| l.level == LogLevel::Warn
                    && l.message.contains("outside supported")
                    && l.message.contains("2.00 mm")),
            "clamped resolution must be reported: {:?}",
            snap.logs.iter().map(|l| &l.message).collect::<Vec<_>>()
        );

        // Adaptive fusion is not implemented: refuse explicitly instead of pretending.
        let err = b
            .send(UiCommand::Mesh(MeshCmd::FuseAndMesh {
                source: cloud_id,
                params: MeshParams {
                    resolution: scan_api::ResolutionMode::Adaptive {
                        min_mm: 0.2,
                        max_mm: 0.5,
                    },
                    ..Default::default()
                },
            }))
            .unwrap_err();
        assert!(
            err.contains("not implemented"),
            "adaptive must be refused explicitly, got: {err}"
        );

        // Invalid adaptive bounds are rejected at SetResolution time.
        assert!(b
            .send(UiCommand::Mesh(MeshCmd::SetResolution {
                mode: scan_api::ResolutionMode::Adaptive {
                    min_mm: 0.6,
                    max_mm: 0.5
                },
            }))
            .is_err());

        // Valid adaptive bounds are stored (interfaces prepared, fusion still absent).
        b.send(UiCommand::Mesh(MeshCmd::SetResolution {
            mode: scan_api::ResolutionMode::Adaptive {
                min_mm: 0.2,
                max_mm: 0.5,
            },
        }))
        .unwrap();
        assert_eq!(
            b.snapshot().mesh_resolution,
            scan_api::ResolutionMode::Adaptive {
                min_mm: 0.2,
                max_mm: 0.5
            }
        );
    }
}
