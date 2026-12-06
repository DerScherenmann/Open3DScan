//! Live hardware backend adapter bridging [`RaptorBackend`] to `raptor-usb` & `raptor-cal`.

use raptor_api::{
    AppStateSnapshot, BackendEvent, CameraPreviewFrame, CaptureCmd, MeshBuffer, PointCloudBuffer,
    PreviewCamera, RaptorBackend, ScanSessionState, SceneCmd, SceneNodeId, UiCommand,
};
use raptor_usb::discovery::{self, CameraRole, RaptorDevice};
use raptor_usb::orbbec_xu::{
    OrbbecXuClient, PROP_BLUE_LASER_MODE, PROP_LASER_ENABLE, PROP_LASER_EXPOSURE, PROP_LASER_POWER,
    PROP_LED_LEVEL, PROP_VERSION_INFO,
};
use raptor_usb::xu::XuHandle;

pub struct LiveRaptorBackend {
    state: AppStateSnapshot,
    events: Vec<BackendEvent>,
    device: Option<RaptorDevice>,
}

impl Default for LiveRaptorBackend {
    fn default() -> Self {
        Self::new()
    }
}

impl LiveRaptorBackend {
    pub fn new() -> Self {
        let mut this = Self {
            state: AppStateSnapshot::default(),
            events: Vec::new(),
            device: None,
        };
        let _ = this.refresh_device();
        this
    }

    fn refresh_device(&mut self) -> Result<(), String> {
        let found = discovery::discover()
            .map_err(|e| format!("USB discovery failed: {e}"))?
            .into_iter()
            .next();

        let Some(dev) = found else {
            self.device = None;
            self.state.device.connected = false;
            self.state.device.session_state = ScanSessionState::Disconnected;
            return Ok(());
        };

        self.state.device.connected = true;
        self.state.device.product_name = format!("{} {}", dev.manufacturer, dev.product);
        self.state.device.usb_speed_mbps = dev.speed_mbps.clone();
        self.state.device.session_state = ScanSessionState::Ready;

        if let Some(ir1) = dev.camera(CameraRole::Ir1)
            && let Ok(xu) = XuHandle::open(&ir1.dev_path)
        {
            let client = OrbbecXuClient::new(&xu);
            if let Ok(ver) = client.get_struct(PROP_VERSION_INFO) {
                self.state.device.firmware_version = cstr(&ver[..ver.len().min(16)]);
                if ver.len() >= 32 {
                    self.state.device.hardware_version = cstr(&ver[16..32]);
                }
                if ver.len() >= 48 {
                    self.state.device.sdk_version = cstr(&ver[32..48]);
                }
            }
        }

        self.device = Some(dev);
        self.events.push(BackendEvent::ToastInfo(format!(
            "Connected {} (FW {})",
            self.state.device.product_name, self.state.device.firmware_version
        )));
        Ok(())
    }

    fn with_xu(&self, f: impl FnOnce(&OrbbecXuClient<'_>) -> std::io::Result<()>) -> Result<(), String> {
        let dev = self
            .device
            .as_ref()
            .ok_or_else(|| "CR-Scan Raptor not connected".to_string())?;
        let ir1 = dev
            .camera(CameraRole::Ir1)
            .ok_or_else(|| "IR1 camera node missing".to_string())?;
        let xu = XuHandle::open(&ir1.dev_path).map_err(|e| e.to_string())?;
        let client = OrbbecXuClient::new(&xu);
        f(&client).map_err(|e| e.to_string())
    }
}

fn cstr(b: &[u8]) -> String {
    let end = b.iter().position(|&c| c == 0).unwrap_or(b.len());
    String::from_utf8_lossy(&b[..end]).to_string()
}

impl RaptorBackend for LiveRaptorBackend {
    fn tick(&mut self, _dt_secs: f32) {}

    fn snapshot(&self) -> AppStateSnapshot {
        self.state.clone()
    }

    fn send(&mut self, cmd: UiCommand) -> Result<(), String> {
        match cmd {
            UiCommand::Capture(CaptureCmd::RefreshDevice) => self.refresh_device()?,
            UiCommand::Capture(CaptureCmd::SetLaserEnabled(en)) => {
                let v = i32::from(en);
                self.with_xu(|c| {
                    c.set_int(PROP_BLUE_LASER_MODE, v)?;
                    c.set_int(PROP_LASER_ENABLE, v)
                })?;
                self.state.device.laser_enabled = en;
            }
            UiCommand::Capture(CaptureCmd::SetLaserPower(p)) => {
                let clamped = p.min(4);
                self.with_xu(|c| c.set_int(PROP_LASER_POWER, clamped as i32))?;
                self.state.device.laser_power = clamped;
            }
            UiCommand::Capture(CaptureCmd::SetLedLevel(l)) => {
                let clamped = l.min(6);
                self.with_xu(|c| c.set_int(PROP_LED_LEVEL, clamped as i32))?;
                self.state.device.led_level = clamped;
            }
            UiCommand::Capture(CaptureCmd::SetExposureUs(us)) => {
                let clamped = us.clamp(100, 6000);
                self.with_xu(|c| c.set_int(PROP_LASER_EXPOSURE, clamped as i32))?;
                self.state.device.exposure_us = clamped;
            }
            UiCommand::Scene(SceneCmd::SetSelectionTool(tool)) => self.state.selection_tool = tool,
            UiCommand::Scene(SceneCmd::SetShadingMode(mode)) => self.state.shading_mode = mode,
            UiCommand::Scene(SceneCmd::SelectNode(id)) => self.state.active_node = id,
            other => {
                self.events.push(BackendEvent::ToastWarning(format!(
                    "Command not yet wired in LiveRaptorBackend: {other:?}"
                )));
            }
        }
        Ok(())
    }

    fn poll_events(&mut self) -> Vec<BackendEvent> {
        std::mem::take(&mut self.events)
    }

    fn camera_preview(&self, _cam: PreviewCamera) -> Option<&CameraPreviewFrame> {
        None
    }

    fn point_cloud_buffer(&self, _id: SceneNodeId) -> Option<&PointCloudBuffer> {
        None
    }

    fn mesh_buffer(&self, _id: SceneNodeId) -> Option<&MeshBuffer> {
        None
    }
}
