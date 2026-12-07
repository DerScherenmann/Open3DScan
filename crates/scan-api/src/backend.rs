//! Trait contract implemented by live, worker, and mock scanner backends.

use super::commands::{BackendEvent, UiCommand};
use super::types::{
    AppStateSnapshot, CameraPreviewFrame, MeshBuffer, PointCloudBuffer, SceneNodeId,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PreviewCamera {
    Ir1,
    Ir2,
    Rgb,
}

/// Main UI ↔ Backend boundary.
///
/// The UI (`eframe`/`egui` + `wgpu` viewport) holds a `Box<dyn ScannerBackend>`, calls
/// [`Self::tick`] once per frame, renders from [`Self::snapshot`] + GPU buffers, and dispatches
/// user interactions via [`Self::send`].
pub trait ScannerBackend: Send {
    /// Advance animations, poll background worker threads, and pull new scanner frames.
    fn tick(&mut self, dt_secs: f32);

    /// Read-only snapshot of device telemetry, scene tree, active tools, and job progress.
    fn snapshot(&self) -> AppStateSnapshot;

    /// Dispatch a user action to the backend.
    fn send(&mut self, cmd: UiCommand) -> Result<(), String>;

    /// Drain pending asynchronous notifications (toasts, geometry updates).
    fn poll_events(&mut self) -> Vec<BackendEvent>;

    /// Latest RGBA8 preview texture for the IR1 / IR2 / RGB picture-in-picture panel.
    fn camera_preview(&self, cam: PreviewCamera) -> Option<&CameraPreviewFrame>;

    /// Hint which preview camera is currently displayed so the backend can skip downsampling
    /// hidden camera feeds.
    fn set_preview_camera(&self, _cam: PreviewCamera) {}

    /// Flat point-cloud buffers for zero-copy upload to the `wgpu` 3D viewport.
    fn point_cloud_buffer(&self, id: SceneNodeId) -> Option<&PointCloudBuffer>;

    /// Flat triangle-mesh buffers for zero-copy upload to the `wgpu` 3D viewport.
    fn mesh_buffer(&self, id: SceneNodeId) -> Option<&MeshBuffer>;
}
