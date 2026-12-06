//! Deterministic in-memory mock backend for UI & 3D viewport development without hardware.
//!
//! Provides a realistic simulated CR-Scan Raptor (FW 1.5.7, 60 fps), an animated 7-line
//! blue-laser IR preview frame, a synthetic 3D point cloud with normals/colors/deviations,
//! and a synthetic triangle mesh so every UI panel and viewport shading mode can be verified.

use std::collections::HashMap;
use std::f32::consts::TAU;

use raptor_api::{
    AppStateSnapshot, BackendEvent, CameraPreviewFrame, CaptureCmd, DeviceStatus, LogEntry,
    LogLevel, MeshBuffer, MeshCmd, MeshParams, PointCloudBuffer, PreviewCamera, RaptorBackend,
    ScanMode, ScanSessionState, SceneCmd, SceneNode, SceneNodeId, SceneNodeKind, TrackingHealth,
    TrackingMode, UiCommand,
};

pub struct MockRaptorBackend {
    state: AppStateSnapshot,
    events: Vec<BackendEvent>,
    clouds: HashMap<SceneNodeId, PointCloudBuffer>,
    meshes: HashMap<SceneNodeId, MeshBuffer>,
    ir1_preview: CameraPreviewFrame,
    ir2_preview: CameraPreviewFrame,
    rgb_preview: CameraPreviewFrame,
    next_id: u64,
    elapsed: f32,
}

impl Default for MockRaptorBackend {
    fn default() -> Self {
        Self::new()
    }
}

impl MockRaptorBackend {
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
                    working_distance_mm: Some(285.0),
                    distance_histogram: [
                        0.0, 0.02, 0.05, 0.12, 0.25, 0.55, 0.92, 1.0, 0.78, 0.42, 0.18, 0.06, 0.02,
                        0.0, 0.0, 0.0,
                    ],
                    total_points: 0,
                    detected_markers: 14,
                    imu_temp_c: Some(36.4),
                },
                logs: vec![LogEntry {
                    level: LogLevel::Info,
                    message: "MockRaptorBackend initialized (synthetic 7-line laser + test cloud)"
                        .into(),
                }],
                ..Default::default()
            },
            events: Vec::new(),
            clouds: HashMap::new(),
            meshes: HashMap::new(),
            ir1_preview: make_laser_preview(320, 200, 0.0),
            ir2_preview: make_laser_preview(320, 200, 0.4),
            rgb_preview: make_rgb_preview(320, 200),
            next_id: 1,
            elapsed: 0.0,
        };

        backend.seed_demo_scene();
        backend
    }

    fn alloc_id(&mut self) -> SceneNodeId {
        let id = SceneNodeId(self.next_id);
        self.next_id += 1;
        id
    }

    fn seed_demo_scene(&mut self) {
        // Seed a synthetic scanned hemisphere point cloud (~4,800 points, 80 mm radius)
        let cloud_id = self.alloc_id();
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
        self.clouds.insert(
            cloud_id,
            PointCloudBuffer {
                positions,
                normals,
                colors_rgba,
                deviation_mm: Some(deviation_mm),
                revision: 1,
            },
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
    }

    fn log(&mut self, level: LogLevel, msg: impl Into<String>) {
        let message = msg.into();
        self.state.logs.push(LogEntry {
            level,
            message: message.clone(),
        });
        match level {
            LogLevel::Info => self.events.push(BackendEvent::ToastInfo(message)),
            LogLevel::Warn => self.events.push(BackendEvent::ToastWarning(message)),
            LogLevel::Error => self.events.push(BackendEvent::ToastError(message)),
        }
    }
}

impl RaptorBackend for MockRaptorBackend {
    fn tick(&mut self, dt_secs: f32) {
        self.elapsed += dt_secs;
        if self.state.device.session_state == ScanSessionState::Scanning {
            self.ir1_preview = make_laser_preview(320, 200, self.elapsed);
            self.ir2_preview = make_laser_preview(320, 200, self.elapsed + 0.4);
            self.state.device.working_distance_mm = Some(280.0 + 18.0 * (self.elapsed * 1.3).sin());
            self.events.push(BackendEvent::CameraFrameUpdated);
        }
    }

    fn snapshot(&self) -> AppStateSnapshot {
        self.state.clone()
    }

    fn send(&mut self, cmd: UiCommand) -> Result<(), String> {
        match cmd {
            UiCommand::Capture(c) => match c {
                CaptureCmd::RefreshDevice => {
                    self.log(LogLevel::Info, "Refreshed Mock CR-Scan Raptor (FW 1.5.7)");
                }
                CaptureCmd::SetScanMode(mode) => {
                    self.state.device.scan_mode = mode;
                    self.log(LogLevel::Info, format!("Switched scan mode to {mode:?}"));
                }
                CaptureCmd::SetTrackingMode(mode) => {
                    self.state.device.tracking_mode = mode;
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
                CaptureCmd::SetExposureUs(us) => {
                    self.state.device.exposure_us = us.clamp(100, 6000);
                }
                CaptureCmd::StartScan => {
                    self.state.device.session_state = ScanSessionState::Scanning;
                    self.state.device.laser_enabled =
                        self.state.device.scan_mode == ScanMode::BlueLaser7Line;
                    self.log(LogLevel::Info, "Started mock scanning session");
                }
                CaptureCmd::PauseScan => {
                    self.state.device.session_state = ScanSessionState::Paused;
                    self.state.device.laser_enabled = false;
                }
                CaptureCmd::StopScan => {
                    self.state.device.session_state = ScanSessionState::Ready;
                    self.state.device.laser_enabled = false;
                    self.log(LogLevel::Info, "Stopped scanning session");
                }
                CaptureCmd::ToggleRawRecording(path) => {
                    self.state.recording_raw = path.is_some();
                }
                other => {
                    self.log(LogLevel::Info, format!("Mock handled capture cmd: {other:?}"));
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
                    self.clouds.remove(&id);
                    self.meshes.remove(&id);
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
                other => {
                    self.log(LogLevel::Info, format!("Mock handled scene cmd: {other:?}"));
                }
            },
            UiCommand::Mesh(MeshCmd::FuseAndMesh { source, params }) => {
                let mesh_id = self.alloc_id();
                let mesh = make_demo_cube_mesh(60.0);
                let vcount = mesh.positions.len();
                let tcount = mesh.indices.len();
                self.meshes.insert(mesh_id, mesh);
                self.state.scene.push(SceneNode {
                    id: mesh_id,
                    name: format!("Mesh_from_{} ({:.2}mm)", source.0, params.resolution_mm),
                    kind: SceneNodeKind::Mesh,
                    visible: true,
                    locked: false,
                    vertex_count: vcount,
                    triangle_count: tcount,
                    bounds_mm: [[-60.0, -60.0, -60.0], [60.0, 60.0, 60.0]],
                    transform: identity_mat4(),
                });
                self.state.active_node = Some(mesh_id);
                self.events.push(BackendEvent::NodeCreated(mesh_id));
                self.log(LogLevel::Info, format!("Generated mock mesh ({tcount} tris)"));
            }
            other => {
                self.log(LogLevel::Info, format!("Mock handled command: {other:?}"));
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
        self.clouds.get(&id)
    }

    fn mesh_buffer(&self, id: SceneNodeId) -> Option<&MeshBuffer> {
        self.meshes.get(&id)
    }
}

fn identity_mat4() -> [[f32; 4]; 4] {
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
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

fn make_demo_cube_mesh(half: f32) -> MeshBuffer {
    let positions = vec![
        [-half, -half, half],
        [half, -half, half],
        [half, half, half],
        [-half, half, half],
        [-half, -half, -half],
        [half, -half, -half],
        [half, half, -half],
        [-half, half, -half],
    ];
    let normals = positions
        .iter()
        .map(|p| {
            let l = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
            [p[0] / l, p[1] / l, p[2] / l]
        })
        .collect();
    let uvs = vec![[0.0, 0.0]; 8];
    let indices = vec![
        [0, 1, 2],
        [0, 2, 3],
        [5, 4, 7],
        [5, 7, 6],
        [4, 0, 3],
        [4, 3, 7],
        [1, 5, 6],
        [1, 6, 2],
        [3, 2, 6],
        [3, 6, 7],
        [4, 5, 1],
        [4, 1, 0],
    ];
    MeshBuffer {
        positions,
        normals,
        uvs,
        indices,
        deviation_mm: None,
        revision: 1,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mock_backend_handles_scan_and_mesh_lifecycle() {
        let mut b = MockRaptorBackend::new();
        let snap = b.snapshot();
        assert!(snap.device.connected);
        assert_eq!(snap.scene.len(), 1);

        let cloud_id = snap.scene[0].id;
        assert!(b.point_cloud_buffer(cloud_id).is_some());

        b.send(UiCommand::Capture(CaptureCmd::StartScan)).unwrap();
        b.tick(0.016);
        assert_eq!(b.snapshot().device.session_state, ScanSessionState::Scanning);

        b.send(UiCommand::Mesh(MeshCmd::FuseAndMesh {
            source: cloud_id,
            params: MeshParams::default(),
        }))
        .unwrap();
        assert_eq!(b.snapshot().scene.len(), 2);
    }
}
