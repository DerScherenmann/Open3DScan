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

pub(crate) fn guard_marker_command(
    state: &AppStateSnapshot,
    cmd: &UiCommand,
    busy: bool,
) -> Result<(), String> {
    if matches!(
        cmd,
        UiCommand::Capture(
            CaptureCmd::SaveGlobalMarkers(_)
                | CaptureCmd::LoadGlobalMarkers(_)
                | CaptureCmd::ClearGlobalMarkers
                | CaptureCmd::SetTurntablePlane(_)
                | CaptureCmd::SetMarkerMode(_)
                | CaptureCmd::SetMarkerRole { .. }
        )
    ) && (busy
        || state.active_job.is_some()
        || state.timeline_preview.is_some()
        || state.recording_raw
        || !matches!(
            state.device.session_state,
            ScanSessionState::Ready | ScanSessionState::Disconnected
        ))
    {
        return Err("Finish capture and processing before changing the marker setup".into());
    }
    Ok(())
}

/// Frozen optical coordinates, never the active tracker. A fresh copy isolates
/// evidence, exclusions and additions even when several scans use one setup.
#[derive(Default)]
pub(crate) struct MarkerSetup {
    active: GlobalMarkerMap,
    original: Option<GlobalMarkerMap>,
}

pub(crate) fn optical<T: Into<f64>>([x, y, z]: [T; 3]) -> [f64; 3] {
    // Inverse of the fixed optical → CAD map, for both points and normals.
    [x.into(), -z.into(), y.into()]
}

#[test]
fn turntable_mock_and_live_use_the_same_cad_axes() {
    let mut setup = MarkerSetup::default();
    setup.active.insert_frozen(optical([12., 24., 36.]), optical([0., 0., 1.]), 6.);
    let marker = &setup.mock_references()[0];
    assert_eq!(marker.position_mm, [12., 24., 36.]);
    assert_eq!(marker.normal, [0., 0., 1.]);
}

#[test]
fn turntable_fit_is_rigid_reversible_and_only_seeds_new_scans() {
    use scan_slam::math::{norm, sub};
    let mut b = LiveScannerBackend::disconnected();
    for (x, y, error) in [(-50., -50., 0.1), (50., -50., -0.1),
                           (-50., 50., -0.1), (50., 50., 0.1)] {
        let p = [x + 20., 0.8*y - 0.6*error, 120. + 0.6*y + 0.8*error];
        b.marker_setup.active.insert_frozen(optical(p), optical([0., -0.6, 0.8]), 6.);
    }
    let original = b.marker_setup.active.markers_world.clone();
    b.state.reference_count = 4;
    b.state.marker_mode = MarkerMode::Hybrid;
    let toggle = |on| UiCommand::Capture(CaptureCmd::SetTurntablePlane(on));
    b.send_inner(toggle(true)).unwrap();
    assert!((b.state.turntable_plane_rms_mm.unwrap() - 0.1).abs() < 1e-8);
    assert!(b.state.markers.is_empty());
    b.begin_marker_scan();
    assert_eq!(b.state.markers.len(), 4);
    for (i, m) in b.state.markers.iter().enumerate() {
        assert!((m.position_mm[2].abs() - 0.1).abs() < 1e-5);
        assert!(m.normal[2] > 0.99999);
        let distance = |p: &[[f64; 3]]| norm(sub(p[i], p[0]));
        assert!((distance(&original) - distance(&b.marker_map.markers_world)).abs() < 1e-8);
    }
    b.state.device.session_state = ScanSessionState::Paused;
    assert!(b.send_inner(toggle(false)).is_err());
    b.state.device.session_state = ScanSessionState::Ready;
    b.send_inner(toggle(false)).unwrap();
    assert_eq!(b.marker_setup.active.markers_world, original);
    assert!(b.state.turntable_plane_rms_mm.is_none());
}

#[test]
fn turntable_rejects_collinear_and_mixed_height_maps_atomically() {
    for heights in [[0.; 4], [0., 0., 0., 40.]] {
        let mut setup = MarkerSetup::default();
        for (i, z) in heights.into_iter().enumerate() {
            let y = if heights[3] == 0. { 0. } else { (i % 2) as f64 * 70. };
            setup.active.insert_frozen(optical([i as f64 * 30., y, z]), optical([0., 0., 1.]), 6.);
        }
        let before = setup.active.markers_world.clone();
        let mut s = AppStateSnapshot::default();
        assert!(setup.set_turntable_plane(&mut s, true).is_err());
        assert_eq!(setup.active.markers_world, before);
        assert!(s.turntable_plane_rms_mm.is_none());
    }
}

impl MarkerSetup {
    pub(crate) fn mock_references(&self) -> Vec<DetectedMarker> {
        let cad = |[x, y, z]: [f64; 3]| [x as f32, z as f32, -y as f32];
        self.active
            .markers_world
            .iter()
            .enumerate()
            .map(|(i, &p)| DetectedMarker {
                position_mm: cad(p),
                normal: cad(self.active.normals_world[i]),
                diameter_mm: self.active.diameters_world[i] as f32,
                curvature: [0.; 3],
                image_uv: [0.5; 2],
                distance_mm: 275.,
                visible: true,
            })
            .collect()
    }

    pub(crate) fn set_turntable_plane(
        &mut self,
        state: &mut AppStateSnapshot,
        enabled: bool,
    ) -> Result<(), String> {
        use scan_slam::math::{cross, dot, norm, normalize, scale, sub};
        if !enabled {
            if let Some(original) = self.original.take() {
                self.active = original;
            }
            state.turntable_plane_rms_mm = None;
            return Ok(());
        }
        if self.original.is_some() {
            return Ok(());
        }
        let map = &self.active;
        if map.len() < 4 {
            return Err("Drehteller: mindestens vier Vorlagenmarker laden".into());
        }
        // Fit all centers in optical coordinates. Never project the observations
        // onto the plane: their measured heights must survive registration.
        let ids: Vec<_> = (0..map.len() as u32).collect();
        let (plane, stats) = scan_geom::gauss_fit::fit_plane(&map.markers_world, &ids)
            .map_err(|e| format!("Drehtellerebene: {}", e.reason()))?;
        let peak = stats.min_mm.abs().max(stats.max_mm.abs());
        if !stats.rms_mm.is_finite() || peak > 1.0 {
            return Err(format!("Drehteller: maximale Abweichung {peak:.3} mm (Grenze 1 mm). Nur Plattenmarker verwenden."));
        }
        // The marked side faces +Z. Retain the template's X heading in the
        // plane rather than inferring a rotation axis from sticker distribution.
        let mut z = plane.normal;
        let facing = map.normals_world.iter().map(|&n| dot(n, z)).sum::<f64>() / map.len() as f64;
        if facing.abs() < 0.1 {
            return Err("Drehteller: Oberseite anhand der Markernormalen nicht eindeutig".into());
        }
        if facing < 0. { z = scale(z, -1.); }
        let mut y = cross(z, [1., 0., 0.]);
        if norm(y) < 1e-6 { y = cross(z, [0., 0., 1.]); }
        let y = normalize(y);
        let rotation = [cross(y, z), y, z];
        let mut leveled = GlobalMarkerMap::new();
        for (i, &p) in map.markers_world.iter().enumerate() {
            let position = mat3_mul_vec(&rotation, sub(p, plane.point));
            let normal = mat3_mul_vec(&rotation, map.normals_world[i]);
            leveled.insert_frozen(optical(position), optical(normal), map.diameters_world[i]);
        }
        self.original = Some(std::mem::replace(&mut self.active, leveled));
        state.turntable_plane_rms_mm = Some(stats.rms_mm);
        Ok(())
    }

    pub(crate) fn set_mode(
        &self,
        state: &mut AppStateSnapshot,
        mode: MarkerMode,
    ) -> Result<(), String> {
        if mode != MarkerMode::Local && self.active.len() < 4 {
            return Err("Load at least four reference markers first".into());
        }
        state.marker_mode = mode;
        Ok(())
    }

    pub(crate) fn load(
        &mut self,
        state: &mut AppStateSnapshot,
        path: &std::path::Path,
    ) -> Result<(), String> {
        let map = GlobalMarkerMap::load_from_file(path)
            .map_err(|e| format!("Load global markers failed: {e}"))?;
        if map.len() < 4
            || map
                .markers_world
                .iter()
                .chain(&map.normals_world)
                .flatten()
                .chain(&map.diameters_world)
                .any(|&v| !(v as f32).is_finite())
        {
            return Err("A setup needs at least four valid markers".into());
        }
        state.reference_count = map.len();
        state.marker_mode = MarkerMode::Hybrid;
        self.active = map;
        self.original = None;
        state.turntable_plane_rms_mm = None;
        Ok(())
    }

    pub(crate) fn clear(&mut self, state: &mut AppStateSnapshot) {
        *self = Self::default();
        state.turntable_plane_rms_mm = None;
        state.reference_count = 0;
        state.marker_mode = MarkerMode::Local;
    }
}

impl SceneStore {
    pub(crate) fn save_marker_setup(
        &self,
        state: &AppStateSnapshot,
        path: &std::path::Path,
    ) -> Result<(), String> {
        let id = state.active_node.ok_or("Select a local scan")?;
        let markers = &self.clouds.get(&id).ok_or("Select a local scan")?.markers;
        if markers.len() < 4 || self.marker_roles(id, markers).0 != MarkerMode::Local {
            return Err("Select a local scan with at least four markers".into());
        }
        // Export from the selected cloud, including after a project reload. The
        // reusable frame is CAD with optical axes, just like continuation.
        let mut map = GlobalMarkerMap::new();
        for m in markers {
            map.insert_frozen(
                optical(m.position_mm),
                optical(m.normal),
                m.diameter_mm.into(),
            );
        }
        map.save_to_file(path)
            .map_err(|e| format!("Save global markers failed: {e}"))
    }

    pub(crate) fn select_scan_markers(&self, state: &mut AppStateSnapshot) {
        state.markers = state
            .active_node
            .and_then(|id| self.clouds.get(&id))
            .map(|c| c.markers.clone())
            .unwrap_or_default();
        state.device.detected_markers = state.markers.len();
        state.device.marker_assessments.clear();
        self.sync_marker_roles(state);
    }

    pub(crate) fn forget_deleted_scan(&mut self, node: SceneNodeId) {
        if !self.clouds.contains_key(&node) {
            self.forget_marker_roles(node);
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
    pub(super) fn begin_marker_scan(&mut self) {
        let mode = self.state.marker_mode;
        self.state.scan_marker_mode = mode;
        self.marker_map_preloaded = mode != MarkerMode::Local;
        self.marker_map = if self.marker_map_preloaded {
            self.marker_setup.active.clone()
        } else {
            GlobalMarkerMap::new()
        };
        self.marker_map
            .set_growth_enabled(mode != MarkerMode::Reference);
        self.state.markers.clear();
        self.state.marker_roles.clear();
        self.marker_curvatures_cad.clear();
        self.visible_marker_indices.clear();
        // Never rotate a reusable frame by the scanner orientation at arming.
        self.gravity_locked = self.marker_map_preloaded;
        self.gravity_rot = Z_UP;
        self.scan_start_rot = self.marker_map_preloaded.then_some(Pose3::identity().r);
        if self.marker_map_preloaded {
            self.world_origin_mm = Some([0.; 3]);
            self.sync_persistent_markers_to_state();
        }
    }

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
        let mut map = (self.active_scan_node == Some(node) && !self.marker_map.is_empty())
            .then(|| self.marker_map.clone());
        if let Some(map) = &mut map {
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
        if let Some(map) = map {
            self.marker_map = map;
            self.reset_marker_indices();
        }
        self.store.sync_marker_roles(&mut self.state);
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
        self.store.sync_marker_roles(&mut self.state);
        self.marker_map
            .set_growth_enabled(self.state.scan_marker_mode != MarkerMode::Reference);
        for (i, m) in self.state.markers.iter().enumerate() {
            self.marker_map.insert_frozen(
                world(m.position_mm.map(f64::from)),
                opt(m.normal.map(f64::from)),
                m.diameter_mm.into(),
            );
            self.marker_map
                .set_reference(i, self.state.marker_roles[i] == MarkerRole::Reference);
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
