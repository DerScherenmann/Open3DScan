//! A region is a real working node, not a viewport clip. All downstream tools
//! see its local arrays and local fusion support, never the hidden parent.
use super::*;
use std::sync::Mutex;

impl SceneStore {
    pub(in crate::ops) fn check_selection(
        &self,
        state: &AppStateSnapshot,
        id: SceneNodeId,
        epoch: u64,
        revision: u64,
    ) -> Result<usize, String> {
        if state.active_node != Some(id)
            || state.project_epoch != epoch
            || state.recording_raw
            || matches!(
                state.device.session_state,
                ScanSessionState::Scanning | ScanSessionState::Paused
            )
        {
            return Err("Selection no longer active or capture in progress".into());
        }
        let index = state
            .scene
            .iter()
            .position(|n| {
                n.id == id && n.kind == SceneNodeKind::PointCloud && n.visible && !n.locked
            })
            .ok_or("Select a visible, unlocked point cloud")?;
        let cloud = self.clouds.get(&id).ok_or("Selection source missing")?;
        if revision != cloud.revision
            || cloud.selected.len() != cloud.positions.len()
            || !cloud.selected.contains(&true)
        {
            return Err("Point selection is empty or out of date".into());
        }
        Ok(index)
    }

    pub(in crate::ops) fn extract_selection(
        &mut self,
        state: &mut AppStateSnapshot,
        events: &mut Vec<BackendEvent>,
        id: SceneNodeId,
        epoch: u64,
        revision: u64,
    ) -> Result<(), String> {
        let index = self.check_selection(state, id, epoch, revision)?;
        let cloud = &self.clouds[&id];
        let selected: Vec<_> = cloud
            .selected
            .iter()
            .enumerate()
            .filter_map(|(i, &v)| v.then_some(i))
            .collect();
        if selected.len() < 3 {
            return Err("Select at least three points".into());
        }
        let mut part = cloud_subset(cloud, &selected);
        part.selected = Vec::new();
        // Scan-wide marker correspondence and timeline do not belong to a crop.
        part.markers = Vec::new();
        part.revision = 1;
        let sources = self.region_sources(id, &selected, &part.positions)?;
        let baseline = Arc::new(Original {
            bounds: compute_bounds(&part.positions),
            transform: state.scene[index].transform,
            cloud: Arc::new(part),
            from_scan: false,
            implicit_owner: None,
            sources: Arc::new(sources),
        });
        self.publish_branch(state, events, index, baseline, "Extract selection", "ROI ")
    }

    fn region_sources(
        &self,
        id: SceneNodeId,
        selected: &[usize],
        positions: &[[f32; 3]],
    ) -> Result<Vec<TsdfSource>, String> {
        let mut out = Vec::new();
        if let Some(sources) = self.merged_sources.get(&id) {
            for mut source in
                sources::subset_bindings(sources, &self.clouds[&id].positions, selected, positions)
            {
                if source.support.is_empty() {
                    continue;
                }
                let volume = source
                    .volume
                    .lock()
                    .map_err(|_| "Source unavailable")?
                    .subset_for_support(&source.support);
                source.volume = Arc::new(Mutex::new(volume));
                out.push(source);
            }
            if !sources.is_empty() && out.is_empty() {
                return Err("Selection has no retained support".into());
            }
        } else if let Some(volume) = self.volumes.get(&id) {
            let pose = self.volume_poses.get(&id).copied().unwrap_or_default();
            let inverse = pose.inverse();
            let support: Vec<_> = positions
                .iter()
                .map(|p| inverse.transform_point(p.map(f64::from)).map(|v| v as f32))
                .collect();
            let subset = volume
                .lock()
                .map_err(|_| "Source unavailable")?
                .subset_for_support(&support);
            out.push(TsdfSource {
                origin: id,
                original: true,
                smoothing: None,
                pose,
                owners: positions.to_vec(),
                support,
                volume: Arc::new(Mutex::new(subset)),
            });
        }
        Ok(out)
    }
}
