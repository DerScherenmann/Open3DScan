//! Stopped-scan reference edits. Never modify the measured marker footprints:
//! they also drive hole filling and a seek can precede a marker's first appearance.
use super::history::geometry;
use super::*;
use std::sync::Mutex;

// Opaque versioned project branch recipe: owner, calibration binding, then
// packed CAD positions (f32 triples). Undo snapshots already own these records.
const MAGIC: &[u8] = b"MARKEX01";
const NO_TIMELINE: [u8; 32] = [0xff; 32];
fn header(id: SceneNodeId, binding: &[u8; 32]) -> Vec<u8> {
    [MAGIC, &id.0.to_le_bytes(), binding].concat()
}

impl SceneStore {
    pub(crate) fn forget_deleted_scan(&mut self, node: SceneNodeId) {
        if !self.clouds.contains_key(&node) {
            let owner = [MAGIC, &node.0.to_le_bytes()].concat();
            self.branch_recipes.retain(|r| !r.starts_with(&owner));
        }
    }

    pub(super) fn exclusions(&self, node: SceneNodeId, binding: &[u8; 32]) -> Vec<[f64; 3]> {
        let prefix = header(node, binding);
        self.branch_recipes
            .iter()
            .filter_map(|r| r.strip_prefix(prefix.as_slice()))
            .flat_map(|bytes| bytes.as_chunks::<12>().0)
            .map(|p| {
                std::array::from_fn(|i| {
                    f32::from_le_bytes(p[i * 4..i * 4 + 4].try_into().unwrap()) as f64
                })
            })
            .filter(|p: &[f64; 3]| p.iter().all(|v| v.is_finite()))
            .collect()
    }

    pub(crate) fn delete_scan_markers(
        &mut self,
        state: &mut AppStateSnapshot,
        events: &mut Vec<BackendEvent>,
        epoch: u64,
        node: SceneNodeId,
        expected: &[DetectedMarker],
        mut indices: Vec<usize>,
    ) -> Result<(), String> {
        if state.recording_raw
            || state.active_job.is_some()
            || state.timeline_preview.is_some()
            || !matches!(
                state.device.session_state,
                ScanSessionState::Ready | ScanSessionState::Disconnected
            )
        {
            return Err("Finish capture and processing before deleting scan markers".into());
        }
        if epoch != state.project_epoch
            || state.active_node != Some(node)
            || !state
                .scene
                .iter()
                .any(|n| n.id == node && !n.locked && n.kind == SceneNodeKind::PointCloud)
            || expected != state.markers
            || self.clouds.get(&node).is_none_or(|c| c.markers != expected)
        {
            return Err("Scan or marker list changed; select the markers again".into());
        }
        indices.sort_unstable();
        if indices.is_empty()
            || indices.last().is_some_and(|&i| i >= expected.len())
            || indices.windows(2).any(|p| p[0] == p[1])
        {
            return Err("Invalid scan marker selection".into());
        }
        if expected.len().saturating_sub(indices.len()) < 4 {
            return Err("Keep at least four tracking markers".into());
        }
        // Never bless prior geometry edits. Fork the seal, not the measurements:
        // Undo and the immutable original can still own the previous timeline.
        let (binding, sealed) = self
            .timelines
            .get(&node)
            .map_or((NO_TIMELINE, None), |log| {
                let t = log.lock().unwrap();
                let sealed = (geometry(&self.clouds[&node]) == t.geometry).then(|| t.clone());
                (t.binding, sealed)
            });
        // Tracker history needs exclusions even when continuation is unavailable.
        let mut record = header(node, &binding);
        for i in &indices {
            for x in expected[*i].position_mm {
                if !x.is_finite() {
                    return Err("Invalid marker position".into());
                }
                record.extend(x.to_le_bytes());
            }
        }
        if self.branch_recipes.len() >= 4096
            || 16
                + record.len()
                + self
                    .branch_recipes
                    .iter()
                    .map(|r| r.len() + 4)
                    .sum::<usize>()
                > scan_io::project::MAX_CYLINDER_BYTES
        {
            return Err("No space for scan marker history".into());
        }
        handle_edit_cmd(
            self,
            state,
            events,
            scan_api::EditCmd::DeleteMarkers {
                target: node,
                indices,
            },
        )?;
        self.branch_recipes.push(record.into());
        if let Some(mut t) = sealed {
            t.geometry = geometry(&self.clouds[&node]);
            self.timelines.insert(node, Arc::new(Mutex::new(t)));
        }
        state.device.marker_assessments.clear();
        Ok(())
    }
}

impl LiveScannerBackend {
    pub(super) fn map_matches(&self, markers: &[DetectedMarker]) -> bool {
        let origin = self.world_origin_mm.unwrap_or([66.8, 0., 275.]);
        let rot = self.world_rot();
        self.marker_map.len() == markers.len()
            && self
                .marker_map
                .markers_world
                .iter()
                .zip(markers)
                .all(|(m, stored)| {
                    let local = [m[0] - origin[0], origin[1] - m[1], origin[2] - m[2]];
                    mat3_mul_vec(&rot, local).map(|x| x as f32) == stored.position_mm
                })
    }

    fn reset_marker_indices(&mut self) {
        self.clear_tracking_aids();
        self.current_marker_pose = None;
        self.registration.clear_pose();
        self.visible_marker_indices.clear();
        self.observed_marker_holes.clear();
        self.marker_curvatures_cad = self.state.markers.iter().map(|m| m.curvature).collect();
    }

    pub(super) fn delete_references(
        &mut self,
        epoch: u64,
        node: SceneNodeId,
        expected: Vec<DetectedMarker>,
        indices: Vec<usize>,
    ) -> Result<(), String> {
        if self.session.is_some()
            || self.recorder.is_some()
            || self.resuming
            || self.pending_resume.is_some()
            || self.final_surface.is_some()
            || self.capture_finish.is_some()
            || self.emitter_shutdown_unconfirmed
        {
            return Err("Finish capture before deleting scan markers".into());
        }
        // Stage tracker edits privately so a stale command cannot partially apply.
        let mut map = self.marker_map.clone();
        if !map.is_empty() {
            if !self.map_matches(&expected) {
                return Err("Tracking map changed; select the markers again".into());
            }
            map.exclude_indices(&indices)?;
        }
        self.store.delete_scan_markers(
            &mut self.state,
            &mut self.events,
            epoch,
            node,
            &expected,
            indices,
        )?;
        self.marker_map = map;
        self.reset_marker_indices();
        Ok(())
    }

    pub(super) fn restore_marker_indices(&mut self) {
        self.state.device.detected_markers = self.state.markers.len();
        if self.marker_map.is_empty() || self.map_matches(&self.state.markers) {
            return;
        }
        self.reset_marker_indices();
        self.marker_map.reset();
        if self.state.active_node != self.active_scan_node || self.state.markers.is_empty() {
            self.marker_map_preloaded = false;
            return;
        }
        // Scene history has CAD references, not evidence from a past session.
        // Restore in the original optical frame, without reusing stale scores.
        let origin = self.world_origin_mm.unwrap_or([66.8, 0., 275.]);
        let inverse = mat3_transpose_mul(&self.world_rot(), &Pose3::identity().r);
        let opt = |v| {
            let [x, y, z] = mat3_mul_vec(&inverse, v);
            [x, -y, -z]
        };
        let world = |p| {
            let v = opt(p);
            std::array::from_fn(|i| v[i] + origin[i])
        };
        for m in &self.state.markers {
            self.marker_map.insert_frozen(
                world(m.position_mm.map(f64::from)),
                opt(m.normal.map(f64::from)),
                m.diameter_mm.into(),
            );
        }
        if let Some(id) = self.active_scan_node {
            let binding = self
                .store
                .timelines
                .get(&id)
                .map_or(NO_TIMELINE, |log| log.lock().unwrap().binding);
            let excluded: Vec<_> = self
                .store
                .exclusions(id, &binding)
                .into_iter()
                .map(world)
                .collect();
            self.marker_map.exclude_positions(&excluded);
        }
    }
}
