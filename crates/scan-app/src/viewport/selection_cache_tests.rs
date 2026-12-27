use super::ViewportWidget;
use scan_api::*;

struct CloudBackend(PointCloudBuffer);
impl ScannerBackend for CloudBackend {
    fn tick(&mut self, _: f32) {}
    fn snapshot(&self) -> AppStateSnapshot {
        Default::default()
    }
    fn send(&mut self, _: UiCommand) -> Result<(), String> {
        Ok(())
    }
    fn poll_events(&mut self) -> Vec<BackendEvent> {
        vec![]
    }
    fn camera_preview(&self, _: PreviewCamera) -> Option<&CameraPreviewFrame> {
        None
    }
    fn point_cloud_buffer(&self, _: SceneNodeId) -> Option<&PointCloudBuffer> {
        Some(&self.0)
    }
    fn mesh_buffer(&self, _: SceneNodeId) -> Option<&MeshBuffer> {
        None
    }
}

#[test]
fn roi_count_cache_keys_epoch_node_and_revision() {
    let mut backend = CloudBackend(PointCloudBuffer {
        positions: vec![[0.; 3]; 3],
        selected: vec![true, false, false],
        ..Default::default()
    });
    let mut viewport = ViewportWidget::new(None);
    assert_eq!(
        viewport.selected_point_count(1, Some(SceneNodeId(1)), &backend),
        1
    );
    backend.0.selected.fill(true); // deliberately unchanged revision proves cache hit
    assert_eq!(
        viewport.selected_point_count(1, Some(SceneNodeId(1)), &backend),
        1
    );
    backend.0.revision += 1;
    assert_eq!(
        viewport.selected_point_count(1, Some(SceneNodeId(1)), &backend),
        3
    );
    backend.0.selected[0] = false;
    assert_eq!(
        viewport.selected_point_count(2, Some(SceneNodeId(1)), &backend),
        2
    );
    backend.0.selected[1] = false;
    assert_eq!(
        viewport.selected_point_count(2, Some(SceneNodeId(2)), &backend),
        1
    );
    assert_eq!(viewport.selected_point_count(2, None, &backend), 0);
}
