//! Marker eligibility belongs to a scan, not its tracker or the global map.
use super::{sources::point_key, *};
use scan_api::{MarkerMode, MarkerRole, ScanSessionState};

// Header: magic, owner u64, mode. Rows: current CAD and original CAD f32 triples, then role.
// Moving a cloud must not change the eligibility of its immutable original.
const ROW: usize = 25;
const MAGIC: &[u8; 8] = b"MARKRL01";
const MODES: [MarkerMode; 3] = [MarkerMode::Local, MarkerMode::Reference, MarkerMode::Hybrid];
const ROLES: [MarkerRole; 3] = [MarkerRole::Reference, MarkerRole::Local, MarkerRole::Object];

pub(super) fn owner(bytes: &[u8]) -> Option<SceneNodeId> {
    Some(SceneNodeId(u64::from_le_bytes(
        bytes.strip_prefix(MAGIC)?.get(..8)?.try_into().ok()?,
    )))
}

fn position(row: &[u8]) -> [f32; 3] {
    std::array::from_fn(|i| f32::from_le_bytes(row[i * 4..i * 4 + 4].try_into().unwrap()))
}

pub(super) fn validate(bytes: &[u8]) -> Result<(), String> {
    let bad = "Invalid scan marker role history";
    if bytes.get(16).is_none_or(|&b| b as usize >= MODES.len())
        || !(bytes.len() - 17).is_multiple_of(ROW)
    {
        return Err(bad.into());
    }
    for row in bytes[17..].as_chunks::<ROW>().0 {
        if row[24] as usize >= ROLES.len()
            || !position(row)
                .into_iter()
                .chain(position(&row[12..]))
                .all(f32::is_finite)
        {
            return Err(bad.into());
        }
    }
    Ok(())
}

pub(super) fn is_recipe(bytes: &[u8]) -> bool {
    bytes.starts_with(MAGIC)
}

impl SceneStore {
    pub(crate) fn forget_marker_roles(&mut self, node: SceneNodeId) {
        self.branch_recipes.retain(|b| owner(b) != Some(node));
    }

    pub(crate) fn record_marker_roles(
        &mut self,
        node: SceneNodeId,
        mode: MarkerMode,
        markers: &[DetectedMarker],
        roles: &[MarkerRole],
    ) -> Result<(), String> {
        self.write_roles(node, mode, markers, markers, roles, None)
    }

    fn write_roles(
        &mut self,
        node: SceneNodeId,
        mode: MarkerMode,
        markers: &[DetectedMarker],
        originals: &[DetectedMarker],
        roles: &[MarkerRole],
        extra: Option<usize>,
    ) -> Result<(), String> {
        if markers.len() != roles.len() || markers.len() != originals.len() {
            return Err("Marker role count mismatch".into());
        }
        let others = self
            .branch_recipes
            .iter()
            .filter(|b| owner(b) != Some(node));
        if others.clone().count() + usize::from(extra.is_some()) >= 4096
            || 16
                + 17
                + ROW * markers.len()
                + extra.map_or(0, |n| n + 4)
                + others.map(|b| b.len() + 4).sum::<usize>()
                > scan_io::project::MAX_CYLINDER_BYTES
        {
            return Err("No space for scan marker roles".into());
        }
        let mut bytes = MAGIC.to_vec();
        bytes.extend(node.0.to_le_bytes());
        bytes.push(MODES.iter().position(|m| *m == mode).unwrap() as u8);
        let mut seen = HashMap::new();
        for ((marker, original), &role) in markers.iter().zip(originals).zip(roles) {
            let p = marker.position_mm;
            if !p.iter().chain(&original.position_mm).all(|v| v.is_finite())
                || seen.insert(point_key(p), role).is_some_and(|r| r != role)
            {
                return Err("Invalid or ambiguous marker position".into());
            }
            for v in p.into_iter().chain(original.position_mm) {
                bytes.extend(v.to_le_bytes());
            }
            bytes.push(ROLES.iter().position(|r| *r == role).unwrap() as u8);
        }
        self.forget_marker_roles(node);
        self.branch_recipes.push(bytes.into());
        Ok(())
    }

    pub(super) fn transform_marker_roles(&mut self, node: SceneNodeId, pose: &Pose3) {
        if let Some(record) = self
            .branch_recipes
            .iter_mut()
            .find(|r| owner(r) == Some(node))
        {
            for row in Arc::make_mut(record)[17..].as_chunks_mut::<ROW>().0 {
                let p = pose.transform_point(position(row).map(f64::from));
                for (chunk, v) in row[..12].as_chunks_mut::<4>().0.iter_mut().zip(p) {
                    chunk.copy_from_slice(&(v as f32).to_le_bytes());
                }
            }
        }
    }

    pub(crate) fn inherit_marker_roles(
        &mut self,
        parent: SceneNodeId,
        node: SceneNodeId,
        markers: &[DetectedMarker],
        original: bool,
        extra: Option<usize>,
    ) -> Result<(), String> {
        if markers.is_empty() || !self.has_marker_roles(parent) {
            return Ok(());
        }
        let (mode, roles) = self.lookup_roles(parent, markers, original);
        self.write_roles(node, mode, markers, markers, &roles, extra)
    }

    pub(super) fn has_marker_roles(&self, node: SceneNodeId) -> bool {
        self.branch_recipes.iter().any(|r| owner(r) == Some(node))
    }

    pub(crate) fn marker_roles(
        &self,
        node: SceneNodeId,
        markers: &[DetectedMarker],
    ) -> (MarkerMode, Vec<MarkerRole>) {
        self.lookup_roles(node, markers, false)
    }

    fn lookup_roles(
        &self,
        node: SceneNodeId,
        markers: &[DetectedMarker],
        original: bool,
    ) -> (MarkerMode, Vec<MarkerRole>) {
        let Some(bytes) = self.branch_recipes.iter().find(|r| owner(r) == Some(node)) else {
            return (MarkerMode::Local, vec![MarkerRole::Object; markers.len()]);
        };
        let mode = MODES[bytes[16] as usize];
        let offset = if original { 12 } else { 0 };
        let mut by_position = HashMap::new();
        for row in bytes[17..].as_chunks::<ROW>().0 {
            by_position
                .entry(point_key(position(&row[offset..])))
                .and_modify(|r: &mut u8| *r = (*r).min(row[24]))
                .or_insert(row[24]);
        }
        let roles = markers
            .iter()
            .map(|m| {
                by_position
                    .get(&point_key(m.position_mm))
                    .map_or(MarkerRole::Reference, |&i| ROLES[i as usize])
            })
            .collect();
        (mode, roles)
    }

    pub(crate) fn sync_marker_roles(&self, state: &mut AppStateSnapshot) {
        (state.scan_marker_mode, state.marker_roles) = state.active_node.map_or_else(
            || {
                (
                    MarkerMode::Local,
                    vec![MarkerRole::Object; state.markers.len()],
                )
            },
            |id| self.marker_roles(id, &state.markers),
        );
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn set_marker_role(
        &mut self,
        state: &mut AppStateSnapshot,
        events: &mut Vec<BackendEvent>,
        epoch: u64,
        node: SceneNodeId,
        expected: &[DetectedMarker],
        mut indices: Vec<usize>,
        role: MarkerRole,
    ) -> Result<(), String> {
        if state.recording_raw
            || state.active_job.is_some()
            || state.timeline_preview.is_some()
            || !matches!(
                state.device.session_state,
                ScanSessionState::Ready | ScanSessionState::Disconnected
            )
        {
            return Err("Finish capture and processing before editing scan markers".into());
        }
        if state.project_epoch != epoch
            || state.active_node != Some(node)
            || !state
                .scene
                .iter()
                .any(|n| n.id == node && !n.locked && n.kind == SceneNodeKind::PointCloud)
            || state.markers != expected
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
        let (mode, mut roles) = self.marker_roles(node, expected);
        if role == MarkerRole::Reference
            || indices.iter().any(|&i| roles[i] == MarkerRole::Reference)
        {
            return Err("Reference markers cannot be reassigned".into());
        }
        if indices.iter().all(|&i| roles[i] == role) {
            return Ok(());
        }
        let before = self.capture_snapshot(state, "Change marker role");
        if let Some(record) = self
            .branch_recipes
            .iter_mut()
            .find(|r| owner(r) == Some(node))
        {
            // Preserve deleted markers for the immutable original and timeline.
            let selected: std::collections::HashSet<_> = indices
                .iter()
                .map(|&i| point_key(expected[i].position_mm))
                .collect();
            let matches = record[17..]
                .as_chunks::<ROW>()
                .0
                .iter()
                .filter(|row| selected.contains(&point_key(position(*row))))
                .count();
            if matches != indices.len()
                || expected
                    .iter()
                    .filter(|m| selected.contains(&point_key(m.position_mm)))
                    .count()
                    != indices.len()
            {
                return Err("Select all markers at the same position".into());
            }
            for row in Arc::make_mut(record)[17..].as_chunks_mut::<ROW>().0 {
                if selected.contains(&point_key(position(row))) {
                    row[24] = ROLES.iter().position(|r| *r == role).unwrap() as u8;
                }
            }
        } else {
            for i in indices {
                roles[i] = role;
            }
            // Alignment moves markers in place without reordering them. After
            // deletions the indices no longer correspond, so keep position lookup.
            let original = self.originals.get(&node).cloned();
            let originals = original
                .as_ref()
                .map(|o| o.cloud.markers.as_slice())
                .filter(|m| m.len() == expected.len())
                .unwrap_or(expected);
            self.write_roles(node, mode, expected, originals, &roles, None)?;
        }
        self.sync_marker_roles(state);
        self.push_undo(before, state);
        events.push(BackendEvent::NodeUpdated(node));
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::super::*;
    use scan_api::{AlignMethod, DetectedMarker, MarkerMode, MarkerRole::*};

    fn scan(s: &mut SceneStore, a: &mut AppStateSnapshot, dx: f32) -> SceneNodeId {
        let points = [
            [0., 0., 0.],
            [35., 4., 2.],
            [12., 48., -5.],
            [62., 55., 18.],
        ]
        .map(|[x, y, z]| [x + dx, y, z]);
        let markers = points.map(|position_mm| DetectedMarker {
            position_mm,
            image_uv: [0.; 2],
            normal: [0., 0., 1.],
            curvature: [0.; 3],
            distance_mm: 300.,
            diameter_mm: 6.,
            visible: true,
        });
        super::super::tests::make_cloud_node(s, a, "scan", points.to_vec(), markers.to_vec())
    }

    #[test]
    fn full_and_compact_reopen_preserve_eligibility() {
        use scan_api::ProjectCmd::*;
        let mut s = SceneStore::new();
        let mut a = AppStateSnapshot::default();
        let id = scan(&mut s, &mut a, 0.);
        a.active_node = Some(id);
        let m = s.clouds[&id].markers.clone();
        let roles = [Reference, Local, Object, Local];
        s.record_marker_roles(id, MarkerMode::Hybrid, &m, &roles)
            .unwrap();
        handle_project_cmd(
            &mut s,
            &mut a,
            &mut vec![],
            EstimateProject {
                request: 1,
                epoch: 0,
            },
        )
        .unwrap();
        let sizes = a.project_sizes.unwrap();
        for compact in [false, true] {
            let path = std::env::temp_dir()
                .join(format!("role-{}-{compact}.raptor-proj", std::process::id()));
            let cmd = if compact {
                SaveCompactCopy {
                    path: path.clone(),
                    epoch: a.project_epoch,
                }
            } else {
                SaveProject(path.clone())
            };
            handle_project_cmd(&mut s, &mut a, &mut vec![], cmd).unwrap();
            assert_eq!(
                path.metadata().unwrap().len(),
                if compact {
                    sizes.compact_bytes
                } else {
                    sizes.full_bytes
                }
            );
            let mut loaded = SceneStore::new();
            let mut snapshot = AppStateSnapshot::default();
            handle_project_cmd(
                &mut loaded,
                &mut snapshot,
                &mut vec![],
                OpenProject(path.clone()),
            )
            .unwrap();
            std::fs::remove_file(path).unwrap();
            assert_eq!(
                loaded.marker_roles(id, &snapshot.markers),
                (MarkerMode::Hybrid, roles.to_vec())
            );
            assert_eq!(snapshot.marker_roles, roles);
        }
    }

    #[test]
    fn malformed_role_history_cannot_be_saved() {
        let mut s = SceneStore::new();
        let mut a = AppStateSnapshot::default();
        let id = scan(&mut s, &mut a, 0.);
        let mut bytes = b"MARKRL01".to_vec();
        bytes.extend(id.0.to_le_bytes());
        bytes.push(255);
        s.branch_recipes.push(bytes.into());
        assert!(
            handle_project_cmd(
                &mut s,
                &mut a,
                &mut vec![],
                scan_api::ProjectCmd::EstimateProject {
                    request: 1,
                    epoch: 0
                }
            )
            .is_err()
        );
    }

    #[test]
    fn merge_keeps_strictest_role_for_duplicate_positions() {
        let mut s = SceneStore::new();
        let mut a = AppStateSnapshot::default();
        let x = scan(&mut s, &mut a, 0.);
        let y = scan(&mut s, &mut a, 0.);
        let m = s.clouds[&y].markers.clone();
        let roles = [Reference, Local, Object, Local];
        s.record_marker_roles(y, MarkerMode::Hybrid, &m, &roles)
            .unwrap();
        handle_edit_cmd(
            &mut s,
            &mut a,
            &mut vec![],
            EditCmd::MergeScans {
                sources: vec![x, y],
                voxel_mm: 1.,
            },
        )
        .unwrap();
        let merged = a.active_node.unwrap();
        assert_eq!(s.marker_roles(merged, &s.clouds[&merged].markers).1, roles);
    }

    #[test]
    fn pair_rejects_tracking_markers_and_clone_keeps_roles_after_pose() {
        let mut s = SceneStore::new();
        let mut a = AppStateSnapshot::default();
        let x = scan(&mut s, &mut a, 0.);
        let y = scan(&mut s, &mut a, 40.);
        let m = s.clouds[&y].markers.clone();
        let roles = [Reference, Object, Object, Object];
        s.record_marker_roles(y, MarkerMode::Hybrid, &m, &roles)
            .unwrap();
        s.retain_original(&mut a, y, true);
        let pairs: Vec<_> = s.clouds[&x]
            .markers
            .iter()
            .zip(&m)
            .map(|(r, p)| (r.position_mm, p.position_mm))
            .collect();
        let pair = |i| EditCmd::AlignPairByPoints {
            reference: x,
            moving: y,
            pairs: pairs[i..].to_vec(),
            refine_icp: false,
        };
        assert!(handle_edit_cmd(&mut s, &mut a, &mut vec![], pair(0)).is_err());
        handle_edit_cmd(&mut s, &mut a, &mut vec![], pair(1)).unwrap();
        assert_ne!(s.clouds[&y].markers, m);
        assert_eq!(s.marker_roles(y, &s.clouds[&y].markers).1, roles);
        s.clone_original(&mut a, &mut vec![], y, 0).unwrap();
        assert_eq!(s.marker_roles(a.active_node.unwrap(), &a.markers).1, roles);
    }

    #[test]
    fn first_role_edit_after_alignment_survives_clone_original() {
        let mut s = SceneStore::new();
        let mut a = AppStateSnapshot::default();
        let x = scan(&mut s, &mut a, 0.);
        let y = scan(&mut s, &mut a, 40.);
        s.retain_original(&mut a, y, true);
        let original = s.clouds[&y].markers.clone();
        handle_edit_cmd(
            &mut s,
            &mut a,
            &mut vec![],
            EditCmd::AlignScans {
                sources: vec![x, y],
                method: AlignMethod::MarkerBased,
            },
        )
        .unwrap();
        let moved = s.clouds[&y].markers.clone();
        assert_ne!(moved, original);
        a.active_node = Some(y);
        a.markers = moved.clone();
        s.set_marker_role(&mut a, &mut vec![], 0, y, &moved, vec![1], Local)
            .unwrap();
        assert_eq!(a.marker_roles, [Object, Local, Object, Object]);
        s.clone_original(&mut a, &mut vec![], y, 0).unwrap();
        assert_eq!(a.markers, original);
        assert_eq!(
            s.marker_roles(a.active_node.unwrap(), &a.markers).1,
            [Object, Local, Object, Object]
        );
    }

    #[test]
    fn coincident_markers_require_a_complete_selection() {
        let mut s = SceneStore::new();
        let mut a = AppStateSnapshot::default();
        let id = scan(&mut s, &mut a, 0.);
        let markers = &mut Arc::make_mut(s.clouds.get_mut(&id).unwrap()).markers;
        markers[1].position_mm = markers[0].position_mm;
        let m = markers.clone();
        a.active_node = Some(id);
        a.markers = m.clone();
        let roles = [Local, Local, Local, Object];
        s.record_marker_roles(id, MarkerMode::Hybrid, &m, &roles)
            .unwrap();
        let mut events = vec![];
        assert!(
            s.set_marker_role(&mut a, &mut events, 0, id, &m, vec![0, 2], Object)
                .is_err()
        );
        assert_eq!(s.marker_roles(id, &m).1, roles);
        assert!(!a.can_undo && events.is_empty());
        s.set_marker_role(&mut a, &mut events, 0, id, &m, vec![0, 1], Object)
            .unwrap();
        assert_eq!(a.marker_roles, [Object, Object, Local, Object]);
    }

    #[test]
    fn edits_are_atomic_undoable_and_bound_to_cad_positions() {
        let mut s = SceneStore::new();
        let mut a = AppStateSnapshot::default();
        let id = scan(&mut s, &mut a, 0.);
        let m = s.clouds[&id].markers.clone();
        a.active_node = Some(id);
        a.markers = m.clone();
        let mut e = vec![];
        assert_eq!(s.marker_roles(id, &m), (MarkerMode::Local, vec![Object; 4]));
        let roles = [Reference, Local, Object, Local];
        s.record_marker_roles(id, MarkerMode::Hybrid, &m, &roles)
            .unwrap();
        assert_eq!(
            s.marker_roles(id, &[m[3], m[0]]),
            (MarkerMode::Hybrid, vec![Local, Reference])
        );
        for (epoch, indices, role) in [
            (0, vec![0, 1], Object),
            (0, vec![1], Reference),
            (1, vec![1], Object),
            (0, vec![1, 1], Object),
            (0, vec![4], Object),
        ] {
            assert!(
                s.set_marker_role(&mut a, &mut e, epoch, id, &m, indices, role)
                    .is_err()
            );
        }
        assert!(!a.can_undo && e.is_empty());
        s.set_marker_role(&mut a, &mut e, 0, id, &m, vec![1], Object)
            .unwrap();
        assert_eq!(a.marker_roles, [Reference, Object, Object, Local]);
        assert!(s.undo(&mut a, &mut e));
        assert_eq!(a.marker_roles, roles);
        assert!(s.redo(&mut a, &mut e));
        assert_eq!(a.marker_roles, [Reference, Object, Object, Local]);
        s.delete_node(id, &mut a, &mut e);
        assert_eq!(s.marker_roles(id, &m), (MarkerMode::Local, vec![Object; 4]));
        assert!(s.undo(&mut a, &mut e));
        assert_eq!(a.scan_marker_mode, MarkerMode::Hybrid);
        s.forget_marker_roles(id);
        assert_eq!(s.marker_roles(id, &m).1, [Object; 4]);
    }

    #[test]
    fn registration_uses_only_object_markers() {
        let mut s = SceneStore::new();
        let mut a = AppStateSnapshot::default();
        let x = scan(&mut s, &mut a, 0.);
        let y = scan(&mut s, &mut a, 40.);
        let m = s.clouds[&y].markers.clone();
        s.record_marker_roles(
            y,
            MarkerMode::Hybrid,
            &m,
            &[Reference, Local, Object, Object],
        )
        .unwrap();
        let cmd = EditCmd::AlignScans {
            sources: vec![x, y],
            method: AlignMethod::MarkerBased,
        };
        assert!(handle_edit_cmd(&mut s, &mut a, &mut vec![], cmd.clone()).is_err());
        assert!(!a.can_undo);
        a.active_node = Some(y);
        a.markers = m.clone();
        s.set_marker_role(&mut a, &mut vec![], 0, y, &m, vec![1], Object)
            .unwrap();
        handle_edit_cmd(&mut s, &mut a, &mut vec![], cmd).unwrap();
        assert_ne!(s.clouds[&y].markers, m);
        assert_eq!(
            s.marker_roles(y, &s.clouds[&y].markers).1,
            [Reference, Object, Object, Object]
        );
    }
}
