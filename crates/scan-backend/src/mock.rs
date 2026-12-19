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
    TrackingHealth, TrackingMode, UiCommand,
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
            store: SceneStore::new(),
            ir1_preview: make_laser_preview(320, 200, 0.0),
            ir2_preview: make_laser_preview(320, 200, 0.4),
            rgb_preview: make_rgb_preview(320, 200),
            elapsed: 0.0,
            ae: AutoExposureController::new(),
        };

        backend.seed_demo_scene();
        backend
    }

    fn seed_demo_scene(&mut self) {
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
        let demo_markers = make_demo_markers(275.0);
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
            name: "Scan_01_BlueLaser".into(),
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
            self.state.markers = make_demo_markers(center_z);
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
        self.state.clone()
    }

    fn send(&mut self, cmd: UiCommand) -> Result<(), String> {
        match cmd {
            UiCommand::Capture(c) => match c {
                CaptureCmd::RefreshDevice => {
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Info,
                        "Refreshed Mock CR-Scan Raptor (FW 1.5.7)",
                    );
                }
                CaptureCmd::SelectScanner(id) => {
                    self.state.device.active_scanner_id = Some(id.clone());
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Info,
                        format!("Selected mock scanner {id}"),
                    );
                }
                CaptureCmd::SetScanMode(mode) => {
                    self.state.device.scan_mode = mode;
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Info,
                        format!("Switched scan mode to {mode:?}"),
                    );
                }
                CaptureCmd::SetTrackingMode(mode) => {
                    self.state.device.tracking_mode = mode;
                }
                CaptureCmd::SetColorMapping(en) => {
                    self.state.device.color_mapping = en;
                }
                CaptureCmd::SetLaserEnabled(en) => {
                    self.state.device.laser_enabled = en;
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
                CaptureCmd::SetGain(g) => {
                    let (lo, hi) = self.state.device.capabilities.gain_range;
                    self.state.device.auto_exposure = false;
                    self.state.device.gain = g.clamp(lo, hi);
                }
                CaptureCmd::SetFusionRamMb(mb) => {
                    self.state.device.fusion_ram_mb =
                        mb.clamp(scan_api::FUSION_RAM_MIN_MB, scan_api::FUSION_RAM_MAX_MB);
                }
                CaptureCmd::SetPruneNoiseVoxels(en) => {
                    self.state.device.prune_noise_voxels = en;
                }
                CaptureCmd::SetDetectionTuning(tuning) => {
                    self.state.device.tuning = tuning;
                }
                CaptureCmd::SetButtonConfig(cfg) => {
                    self.state.device.button_config = cfg;
                }
                CaptureCmd::StartScan => {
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
                CaptureCmd::StopScan => {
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
                CaptureCmd::SaveGlobalMarkers(path) => {
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Info,
                        format!("Saved mock global markers -> {}", path.display()),
                    );
                }
                CaptureCmd::LoadGlobalMarkers(path) => {
                    push_log(
                        &mut self.state,
                        &mut self.events,
                        LogLevel::Info,
                        format!("Loaded mock global markers <- {}", path.display()),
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
                    self.store.undo(&mut self.state, &mut self.events);
                }
                SceneCmd::Redo => {
                    self.store.redo(&mut self.state, &mut self.events);
                }
            },
            UiCommand::Edit(cmd) => {
                handle_edit_cmd(&mut self.store, &mut self.state, &mut self.events, cmd)?;
            }
            UiCommand::Mesh(cmd) => {
                handle_mesh_cmd(&mut self.store, &mut self.state, &mut self.events, cmd)?;
            }
            UiCommand::Metrology(cmd) => {
                handle_metrology_cmd(&mut self.store, &mut self.state, &mut self.events, cmd)?;
            }
            UiCommand::Project(cmd) => {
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
    use super::*;
    use scan_api::{MeshCmd, MeshParams};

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
                resolution_mm: 5.0,
                ..Default::default()
            },
        }))
        .unwrap();
        assert_eq!(b.snapshot().scene.len(), 2);
    }

    #[test]
    fn mock_auto_exposure_drives_slider_feedback() {
        let mut b = MockScannerBackend::new();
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
}
