//! Immutable scene children. Only their working nodes appear in the renderer,
//! selection and editing maps. Point edits detach buffers via Arc::make_mut.
use super::{sources::TsdfSource, *};
use scan_api::{CloudOriginalInfo, ScanSessionState};
mod codec;
mod pool;
pub(super) use pool::{PoolReader, PoolWriter};
mod region;

pub(super) type Originals = HashMap<SceneNodeId, Arc<Original>>;

pub(super) struct Original {
    pub(super) cloud: Arc<PointCloudBuffer>,
    bounds: [[f32; 3]; 2],
    transform: [[f32; 4]; 4],
    from_scan: bool,
    // Only a node loaded without an envelope can be saved as-is. Created
    // baselines and clones may carry marker attributes or TSDF policy that
    // the legacy working-node fields do not represent.
    implicit_owner: Option<SceneNodeId>,
    pub(super) sources: Arc<Vec<TsdfSource>>,
}

impl SceneStore {
    /// An untouched fallback is already represented by its legacy node. Keep
    /// the reconstruction byte-stable until the first copy-on-write edit.
    pub(super) fn original_to_save(&self, id: SceneNodeId) -> Option<&Original> {
        let original = self.originals.get(&id)?;
        if original.implicit_owner == Some(id)
            && self
                .clouds
                .get(&id)
                .is_some_and(|c| Arc::ptr_eq(c, &original.cloud))
        {
            return None;
        }
        Some(original)
    }

    pub(super) fn restore_originals(
        &mut self,
        state: &mut AppStateSnapshot,
        mut originals: Originals,
    ) {
        for node in &state.scene {
            if node.kind == SceneNodeKind::PointCloud
                && let Some(cloud) = self
                    .clouds
                    .get(&node.id)
                    .filter(|c| !c.positions.is_empty())
            {
                originals.entry(node.id).or_insert_with(|| {
                    Arc::new(Original {
                        cloud: cloud.clone(),
                        bounds: node.bounds_mm,
                        transform: node.transform,
                        from_scan: false,
                        implicit_owner: Some(node.id),
                        sources: self.shared_sources(node.id),
                    })
                });
            }
        }
        self.originals = originals;
        self.refresh_originals(state);
    }

    pub(crate) fn retain_original(
        &mut self,
        state: &mut AppStateSnapshot,
        id: SceneNodeId,
        from_scan: bool,
    ) {
        // Seeking a different measurement step must not replace the first surface.
        if self.originals.contains_key(&id) {
            return;
        }
        let Some(node) = state
            .scene
            .iter()
            .find(|n| n.id == id && n.kind == SceneNodeKind::PointCloud)
        else {
            return;
        };
        let Some(cloud) = self.clouds.get(&id).filter(|c| !c.positions.is_empty()) else {
            return;
        };
        let original = Original {
            cloud: cloud.clone(),
            bounds: compute_bounds(&cloud.positions),
            transform: node.transform,
            from_scan,
            implicit_owner: None,
            sources: self.shared_sources(id),
        };
        self.originals.insert(id, Arc::new(original));
        self.refresh_originals(state);
    }

    pub(super) fn refresh_originals(&self, state: &mut AppStateSnapshot) {
        state.cloud_originals = state
            .scene
            .iter()
            .filter_map(|n| {
                let original = self.originals.get(&n.id)?;
                Some(CloudOriginalInfo {
                    node: n.id,
                    points: original.cloud.positions.len(),
                    from_scan: original.from_scan,
                })
            })
            .collect();
    }

    pub(super) fn clone_original(
        &mut self,
        state: &mut AppStateSnapshot,
        events: &mut Vec<BackendEvent>,
        id: SceneNodeId,
        epoch: u64,
    ) -> Result<(), String> {
        if state.project_epoch != epoch
            || state.recording_raw
            || matches!(
                state.device.session_state,
                ScanSessionState::Scanning | ScanSessionState::Paused
            )
        {
            return Err("Project changed or capture in progress".into());
        }
        let source = self
            .originals
            .get(&id)
            .cloned()
            .ok_or("Missing original point cloud")?;
        let index = state
            .scene
            .iter()
            .position(|n| n.id == id && n.kind == SceneNodeKind::PointCloud)
            .ok_or("Missing cloud owner")?;
        self.publish_branch(state, events, index, source, "Clone original", "")
    }

    fn publish_branch(
        &mut self,
        state: &mut AppStateSnapshot,
        events: &mut Vec<BackendEvent>,
        index: usize,
        source: Arc<Original>,
        label: &str,
        suffix: &str,
    ) -> Result<(), String> {
        if self.next_id >= u64::MAX - 1 {
            return Err("No remaining node ID capacity".into());
        }
        let fusion = super::fusion::branch(self, state.scene[index].id)?;
        let before = self.capture_snapshot(state, label);
        self.inherit_marker_roles(state.scene[index].id, SceneNodeId(self.next_id),
            &source.cloud.markers, true, fusion.as_ref().map(|r| r.len()))?;
        let new_id = self.alloc_id();
        let mut node = state.scene[index].clone();
        let id = node.id;
        node.id = new_id;
        node.name = format!("{} · {suffix}#{}", node.name, new_id.0);
        node.visible = true;
        node.locked = false;
        node.transform = source.transform;
        node.bounds_mm = source.bounds;
        node.vertex_count = source.cloud.positions.len();
        state.scene[index].visible = false;
        state.scene.push(node);
        let mut cloud = source.cloud.clone();
        if !cloud.selected.is_empty() {
            Arc::make_mut(&mut cloud).selected.clear();
        }
        state.device.total_points = state
            .scene
            .iter()
            .filter(|n| n.kind == SceneNodeKind::PointCloud)
            .map(|n| n.vertex_count)
            .sum();
        state.active_node = Some(new_id);
        state.markers = cloud.markers.clone();
        state.device.detected_markers = state.markers.len();
        self.clouds.insert(new_id, cloud);
        // A branch has independent support/poses but no mutable acquisition cursor.
        if !source.sources.is_empty() {
            self.merged_sources.insert(new_id, source.sources.clone());
        }
        self.originals.insert(new_id, source);
        if let Some(record) = fusion {
            self.branch_recipes.push(record);
        }
        self.refresh_originals(state);
        self.push_undo(before, state);
        events.push(BackendEvent::NodeUpdated(id));
        events.push(BackendEvent::NodeCreated(new_id));
        Ok(())
    }
}
