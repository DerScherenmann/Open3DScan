//! Scan picks refer to the ordered capture snapshot, never Studio's cloud buffer.
use scan_api::{AppStateSnapshot, DetectedMarker, ScanSessionState, SceneNodeId, SceneNodeKind};

#[derive(Debug, PartialEq)]
struct Target {
    epoch: u64,
    node: SceneNodeId,
    revision: Option<u64>,
    cursor: Option<usize>,
    session: ScanSessionState,
    mode: scan_api::MarkerMode,
}

#[derive(Debug, Default)]
pub(crate) struct Selection {
    target: Option<Target>,
    expected: Vec<DetectedMarker>,
    roles: Vec<scan_api::MarkerRole>,
    pub generation: u64,
    pub indices: Vec<usize>,
    pub confirming: bool,
    pub reveal: Option<usize>,
    pub pressed: Option<usize>,
}

impl Selection {
    pub fn sync(&mut self, snap: &AppStateSnapshot, preview: bool) {
        let target = snap
            .scene
            .iter()
            .find(|n| {
                Some(n.id) == snap.active_node
                    && n.kind == SceneNodeKind::PointCloud
                    && !n.locked
                    && !preview
                    && snap.timeline_preview.is_none()
                    && snap.active_job.is_none()
                    && !snap.recording_raw
                    && snap.device.session_state != ScanSessionState::Scanning
            })
            .map(|n| Target {
                epoch: snap.project_epoch,
                node: n.id,
                revision: snap.active_cloud_revision,
                cursor: snap
                    .timelines
                    .iter()
                    .find(|t| t.node == n.id)
                    .map(|t| t.cursor),
                session: snap.device.session_state,
                mode: snap.scan_marker_mode,
            });
        if self.target != target
            || (target.is_some()
                && (self.expected != snap.markers || self.roles != snap.marker_roles))
        {
            *self = Self {
                target,
                generation: self.generation.wrapping_add(1),
                ..Default::default()
            };
            if self.target.is_some() {
                self.expected.clone_from(&snap.markers);
                self.roles.clone_from(&snap.marker_roles);
            }
        }
    }

    pub fn selectable(&self) -> bool {
        self.target.is_some()
    }

    pub fn toggle(&mut self, index: usize) {
        self.confirming = false;
        match self.indices.binary_search(&index) {
            Ok(i) => {
                self.indices.remove(i);
            }
            Err(i) => self.indices.insert(i, index),
        }
    }
}
