//! Shared offline geometry, editing, alignment, metrology, and project/export command handlers
//! used by both [`super::LiveScannerBackend`] and [`super::MockScannerBackend`].

mod cloud_input;
mod align;
mod fusion;
#[cfg(test)] mod fusion_tests;
#[cfg(test)] mod solid_tests;
#[cfg(test)] mod connectivity_tests;
mod edit;
mod cuts;
mod merge_history;
mod features;
#[cfg(test)]
mod goal_stress_tests;
pub(crate) mod mesh;
mod metrology;
mod marker_roles;
mod originals;
mod parametric;
mod parametric_storage;
mod overlap_storage;
#[cfg(test)]
pub(crate) mod metrology_fit_tests;
mod precision;
mod project;
#[cfg(test)]
pub(crate) mod source_workflow_tests;
#[cfg(test)]
mod t2_sensor_stream_tests;
// T14 is preserved for explicit diagnostic builds, not the capture RC.
#[cfg(feature = "experimental-t14")]
pub mod derived_fusion;
mod sources;
mod undo_disk;

use std::collections::HashMap;
use std::sync::Arc;

use scan_api::{
    AppStateSnapshot, BackendEvent, DetectedMarker, EditCmd, LogEntry, LogLevel, MeshBuffer,
    PointCloudBuffer, ResolutionMode, SceneNode, SceneNodeId, SceneNodeKind,
};
use scan_slam::Pose3;

pub use mesh::handle_mesh_cmd;
pub use metrology::handle_metrology_cmd;
pub use project::{clean_unused_recovery, handle_project_cmd};
pub(crate) use project::retire_recovery;

const MAX_UNDO_STEPS: usize = 32;

fn edit_undo_label(cmd: &EditCmd) -> Option<&'static str> {
    match cmd {
        EditCmd::OnSelection { command, .. } => edit_undo_label(command),
        EditCmd::SelectBody { .. } | EditCmd::SelectPoints { .. }
        | EditCmd::InvertSelection { .. }
        | EditCmd::ClearSelection { .. }
        | EditCmd::PreviewCleanup { .. } => None,
        EditCmd::DeleteSelectedPoints => Some("Delete Selected Points"),
        EditCmd::ReviseCut { .. } => Some("Revise floor cut"),
        EditCmd::AutoRemoveFloor { .. } => Some("Auto Remove Floor"),
        EditCmd::RemoveFloorPlane { .. } => Some("Remove Floor Plane"),
        EditCmd::DeleteMarkers { .. } => Some("Delete Markers"),
        EditCmd::RemoveOutliers { .. } => Some("Remove Outliers"),
        EditCmd::RemoveIsolatedComponents { .. } => Some("Remove Isolated Components"),
        EditCmd::RemoveLowQualityPoints { .. } => Some("Remove Low-Quality Points"),
        EditCmd::AlignToCoordSystem { .. } => Some("Align to Coordinate System"),
        EditCmd::AlignScans { .. } => Some("Align Scans"),
        EditCmd::AlignPairByPoints { .. } => Some("Align Pair by Points"),
        EditCmd::RebuildMerge { .. } | EditCmd::MergeCloudInputs { .. } | EditCmd::MergeScans { .. } => Some("Merge Scans"),
    }
}

/// Route `EditCmd` to the dedicated editing or alignment handler.
pub fn handle_edit_cmd(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    cmd: EditCmd,
) -> Result<(), String> {
    let cmd = match cmd {
        EditCmd::MergeCloudInputs { project_epoch, sources, voxel_mm } => {
            if project_epoch != state.project_epoch || state.active_job.is_some() || state.recording_raw
                || matches!(state.device.session_state, scan_api::ScanSessionState::Scanning | scan_api::ScanSessionState::Paused)
                || sources.iter().any(|&(id, rev)| {
                    store.clouds.get(&id).is_none_or(|c| c.revision != rev || c.positions.is_empty())
                        || !state.scene.iter().any(|n| n.id == id && n.kind == SceneNodeKind::PointCloud && !n.locked)
                }) {
                return Err("Quellen nicht verfügbar oder geändert. Auswahl erneut prüfen.".into());
            }
            EditCmd::MergeScans { sources: sources.into_iter().map(|(id, _)| id).collect(), voxel_mm }
        }
        other => other,
    };
    let filtered = match &cmd {
        EditCmd::OnSelection { target, epoch, revision, command } => {
            if !matches!(command.as_ref(), EditCmd::AutoRemoveFloor { target: id, .. }
                | EditCmd::RemoveFloorPlane { target: id, .. }
                | EditCmd::RemoveOutliers { target: id, .. }
                | EditCmd::RemoveIsolatedComponents { target: id, .. }
                | EditCmd::PreviewCleanup { target: id, .. }
                | EditCmd::RemoveLowQualityPoints { target: id, .. } if id == target) {
                return Err("Unsupported or mismatched selection filter".into());
            }
            store.check_selection(state, *target, *epoch, *revision)?;
            Some(*target)
        }
        EditCmd::DeleteSelectedPoints => state.active_node,
        EditCmd::ReviseCut { history, .. } => Some(history.target),
        EditCmd::AutoRemoveFloor { target, .. } | EditCmd::RemoveFloorPlane { target, .. }
        | EditCmd::RemoveOutliers { target, .. } | EditCmd::RemoveIsolatedComponents { target, .. }
        | EditCmd::RemoveLowQualityPoints { target, .. } => Some(*target),
        _ => None,
    };
    let protected = |id: &SceneNodeId| precision::protected(state, *id);
    let blocked = match &cmd {
        EditCmd::AlignToCoordSystem { target, .. }
        | EditCmd::AlignPairByPoints { moving: target, .. } => protected(target),
        EditCmd::AlignScans { sources, .. } => sources.iter().skip(1).any(protected),
        _ => filtered.as_ref().is_some_and(protected),
    };
    if blocked {
        return Err(precision::LOCKED.into());
    }
    let before = edit_undo_label(&cmd).map(|label| store.capture_snapshot(state, label));
    let events_before = events.len();
    let scene_len_before = state.scene.len();
    let cut = cuts::prepare(store, state, &cmd);
    let selection_only = before.is_none();

    let res = match cmd {
        EditCmd::AlignToCoordSystem { .. }
        | EditCmd::AlignScans { .. }
        | EditCmd::AlignPairByPoints { .. }
        | EditCmd::RebuildMerge { .. }
        | EditCmd::MergeScans { .. } => align::handle_align_cmd(store, state, events, cmd),
        _ => edit::handle_point_edit_cmd(store, state, events, cmd),
    };

    if res.is_ok() && selection_only {
        for r in &mut state.merges {
            if let Some(c) = store.clouds.get(&r.target) && r.revision != c.revision {
                r.revision = c.revision;
                for mesh in &mut state.parametric {
                    if mesh.source == r.target && mesh.pending_merge.is_some() {
                        mesh.pending_merge = Some(r.revision);
                        state.rebuild_preview = None;
                    }
                }
            }
        }
        for event in &events[events_before..] {
            if let BackendEvent::NodeUpdated(id) = event
                && let Some(h) = state.cuts.iter_mut().find(|h| h.target == *id)
                && let Some(cloud) = store.clouds.get(id)
            {
                h.revision = cloud.revision;
            }
        }
    }
    if res.is_ok()
        && let Some(snap) = before
    {
        let mutated = state.scene.len() != scene_len_before
            || events[events_before..]
                .iter()
                .any(|e| matches!(e, BackendEvent::NodeUpdated(_)));
        if mutated {
            if let Some(history) = cut {
                cuts::bind(store, state, history);
            }
            store.push_undo(snap, state);
        }
    }
    res
}

#[derive(Clone)]
pub(crate) struct SceneSnapshot {
    cold: undo_disk::Assets,
    originals: originals::Originals,
    timelines: HashMap<SceneNodeId, crate::timeline::Shared>,
    label: String,
    volumes: HashMap<SceneNodeId, Arc<std::sync::Mutex<scan_slam::TsdfVolume>>>,
    volume_poses: HashMap<SceneNodeId, Pose3>,
    merged_sources: HashMap<SceneNodeId, Arc<Vec<sources::TsdfSource>>>,
    clouds: HashMap<SceneNodeId, Arc<PointCloudBuffer>>,
    meshes: HashMap<SceneNodeId, Arc<MeshBuffer>>,
    cross_sections: HashMap<SceneNodeId, Vec<[f64; 2]>>,
    scene: Vec<SceneNode>,
    active_node: Option<SceneNodeId>,
    markers: Vec<DetectedMarker>,
    iterations: HashMap<SceneNodeId, Vec<scan_io::project::ProjectIteration>>,
    branch_recipes: Vec<Arc<[u8]>>,
    mesh_report: Option<scan_api::MeshQualityReport>,
    mesh_report_node: Option<SceneNodeId>,
    parametric: Vec<scan_api::ParametricMesh>,
    overlap_maps: Vec<scan_api::OverlapMap>,
    merges: Vec<scan_api::MergeRecipe>,
    cuts: Vec<scan_api::CutHistory>,
    precision_history: Vec<scan_api::PrecisionRevision>,
    feature_maps: Vec<Arc<scan_api::FeatureMap>>,
    feature_meshes: Vec<scan_api::FeatureMesh>,
    selected_archived_variant: Option<scan_api::ArchivedVariantSelection>,
    selected_archive_detail: Option<scan_api::ArchivedVariantDetail>,
    archived_variants: Vec<scan_api::ArchivedVariantSummary>,
    shading_mode: scan_api::ShadingMode,
}

/// Mutable scene store shared by both live and mock backends.
#[derive(Default)]
pub struct SceneStore {
    // Synchronous dispatch only; never saved or included in undo.
    bound_input: Option<SceneNodeId>,
    pending_fusion: Option<fusion::Pending>,
    smoothing_draft: Option<mesh::fusion::Draft>,
    originals: originals::Originals,
    pub(crate) timelines: HashMap<SceneNodeId, crate::timeline::Shared>,
    pub clouds: HashMap<SceneNodeId, Arc<PointCloudBuffer>>,
    pub meshes: HashMap<SceneNodeId, Arc<MeshBuffer>>,
    pub cross_sections: HashMap<SceneNodeId, Vec<[f64; 2]>>,
    /// Retained scan-time TSDF volumes per scan node (live hardware backend only).
    /// These hold the *original, unedited* fusion with all quality fields (weights,
    /// observation counts, residual EMAs, view-direction masks) so goal-directed
    /// meshing reconstructs from the scan-time volume instead of rebuilding a
    /// second volume from the extracted point cloud. Empty for the mock backend and
    /// imported clouds.
    pub volumes: HashMap<SceneNodeId, Arc<std::sync::Mutex<scan_slam::tsdf::TsdfVolume>>>,
    /// Original fusion coordinates to the baked cloud coordinate frame.
    pub volume_poses: HashMap<SceneNodeId, Pose3>,
    pub(crate) merged_sources: HashMap<SceneNodeId, Arc<Vec<sources::TsdfSource>>>,
    /// Rich retained archives are result-owned; legacy scalar histories remain
    /// source-owned. Save/Open preserve both without inventing legacy details.
    pub(crate) iterations: HashMap<SceneNodeId, Vec<scan_io::project::ProjectIteration>>,
    pub(crate) iteration_seq: u64,
    /// Origin for literal relative rich-archive bindings; SaveAs must not rebase
    /// historical references merely because the destination path changed.
    pub(crate) iteration_base_path: Option<std::path::PathBuf>,
    /// Immutable completed captures belong to the project even without a scene
    /// node/iteration (for example Arm → Stop before scanning). Absolute paths in
    /// memory; portable serialization rewrites them to bundled entry names.
    pub(crate) capture_dependencies: Vec<scan_io::project::ProjectDependency>,
    /// Immutable capture evidence, independent of geometry undo/redo and crop masks.
    pub(crate) color_keyframes: Vec<scan_io::project::ColorKeyframe>,
    /// Append-only recipes, independent of geometry undo. Validate with Branch::restore before use.
    pub branch_recipes: Vec<Arc<[u8]>>,
    /// Shared TSDF mesh resolution mode (see `scan_api::resolution`). Adaptive fusion
    /// is not implemented yet: the mode is stored, persisted and displayed only.
    pub mesh_resolution: ResolutionMode,
    pub next_id: u64,
    undo_disk: undo_disk::Worker,
    undo_stack: Vec<SceneSnapshot>,
    redo_stack: Vec<SceneSnapshot>,
}

impl SceneStore {
    pub(crate) fn select_archived_variant(
        &self,
        state: &mut AppStateSnapshot,
        selection: scan_api::ArchivedVariantSelection,
    ) -> Result<(), String> {
        let (report, selected_detail) = self.archived_variant_report(state, selection)?;
        state.mesh_report = Some(report);
        state.mesh_report_node = Some(selection.result_node);
        state.selected_archived_variant = Some(selection);
        state.selected_archive_detail = selected_detail;
        state.active_node = Some(selection.result_node);
        state.markers.clear();
        state.device.detected_markers = 0;
        Ok(())
    }

    pub(crate) fn show_archived_variant(
        &self,
        state: &mut AppStateSnapshot,
        request: scan_api::ArchivedVariantShow,
    ) -> Result<(), String> {
        if let Some(peer) = request.peer {
            if peer.result_node == request.selection.result_node {
                return Err("Archived self-comparison is not supported".into());
            }
            // Reuse the full selection validator/conversions before any mutation.
            self.archived_variant_report(state, peer)?;
        }
        self.select_archived_variant(state, request.selection)?;
        for node in &mut state.scene {
            if node.id == request.selection.result_node {
                node.visible = true;
            } else if request.peer.is_some_and(|p| p.result_node == node.id) {
                node.visible = false;
            }
        }
        state.archived_variant_show = Some(request);
        Ok(())
    }

    fn archived_variant_report(
        &self,
        state: &AppStateSnapshot,
        selection: scan_api::ArchivedVariantSelection,
    ) -> Result<
        (
            scan_api::MeshQualityReport,
            Option<scan_api::ArchivedVariantDetail>,
        ),
        String,
    > {
        if selection.project_epoch != state.project_epoch {
            return Err("Stale archived selection from another project generation".into());
        }
        let record = self
            .iterations
            .get(&selection.result_node)
            .and_then(|records| records.iter().find(|r| r.id == selection.iteration_id))
            .ok_or("Archived result/iteration not found in current project")?;
        let detail = record
            .detail
            .as_ref()
            .ok_or("Iteration has no archived detail")?;
        if detail.result_node_id != selection.result_node.0
            || !self.meshes.contains_key(&selection.result_node)
            || !state.scene.iter().any(|n| n.id == selection.result_node)
        {
            return Err("Archived result binding missing in current project".into());
        }
        let decoded =
            scan_io::variant_codec::Report::decode(&detail.report).map_err(|e| e.to_string())?;
        let report = mesh::archive_codec::report_api(&decoded)?;
        let selected_detail = mesh::archive_codec::selected_detail(record)?;
        Ok((report, selected_detail))
    }

    /// Historical result geometry, deviation and transform are immutable.
    pub(crate) fn require_editable_result(&self, id: SceneNodeId) -> Result<(), String> {
        if self
            .iterations
            .get(&id)
            .is_some_and(|records| records.iter().any(|r| r.detail.is_some()))
        {
            return Err("Archived variant; create a new variant or editable copy before modifying historical geometry, deviation or transform".into());
        }
        Ok(())
    }

    /// Delete only this node's ownership. Merged children retain their own source
    /// references and remain reconstructible after an original scan is deleted.
    pub(crate) fn delete_node(
        &mut self,
        id: SceneNodeId,
        state: &mut AppStateSnapshot,
        events: &mut Vec<BackendEvent>,
    ) {
        if !state.scene.iter().any(|n| n.id == id) {
            return;
        }
        if precision::protected(state, id) {
            events.push(BackendEvent::ToastWarning(precision::LOCKED.into()));
            return;
        }
        let before = self.capture_snapshot(state, "Delete Node");
        state.scene.retain(|n| n.id != id);
        state.parametric.retain(|r| r.target != id);
        state.overlap_maps.retain(|m| m.node != id);
        state.cuts.retain(|h| h.target != id);
        for map in state.overlap_maps.iter_mut().filter(|m| m.source == id) {
            map.replayable = false;
        }
        for r in &mut state.parametric {
            if r.source == id || r.fusion.is_some_and(|f| f.source == id) {
                r.enabled = false;
            }
        }
        state.rebuild_preview = None;
        self.clouds.remove(&id);
        self.originals.remove(&id);
        state.cloud_originals.retain(|entry| entry.node != id);
        self.meshes.remove(&id);
        self.cross_sections.remove(&id);
        self.volumes.remove(&id);
        self.volume_poses.remove(&id);
        self.merged_sources.remove(&id);
        self.timelines.remove(&id);
        self.forget_marker_roles(id);
        // Result-owned rich archives are deleted with their geometry; legacy
        // source-owned scalar records remain readable when a source is removed.
        self.iterations.remove(&id);
        self.branch_recipes.retain(|r| project::recipe_owner(r) != Some(id));
        state.archived_variants.retain(|v| v.result_node != id);
        if state.mesh_report_node == Some(id) {
            state.mesh_report = None;
            state.mesh_report_node = None;
            state.selected_archived_variant = None;
            state.selected_archive_detail = None;
        }
        if state.active_node == Some(id) {
            state.active_node = state.scene.first().map(|n| n.id);
        }
        state.markers = state
            .active_node
            .and_then(|id| self.clouds.get(&id))
            .map(|c| c.markers.clone())
            .unwrap_or_default();
        state.device.detected_markers = state.markers.len();
        state.device.total_points = self.clouds.values().map(|c| c.positions.len()).sum();
        self.push_undo(before, state);
        events.push(BackendEvent::NodeUpdated(id));
    }

    pub fn new() -> Self {
        Self {
            next_id: 1,
            ..Default::default()
        }
    }

    pub fn alloc_id(&mut self) -> SceneNodeId {
        let id = SceneNodeId(self.next_id);
        self.next_id += 1;
        id
    }

    pub(crate) fn capture_snapshot(
        &self,
        state: &AppStateSnapshot,
        label: impl Into<String>,
    ) -> SceneSnapshot {
        SceneSnapshot {
            cold: undo_disk::Assets::default(),
            originals: self.originals.clone(),
            timelines: self.timelines.clone(),
            label: label.into(),
            volumes: self.volumes.clone(),
            volume_poses: self.volume_poses.clone(),
            merged_sources: self.merged_sources.clone(),
            clouds: self.clouds.clone(),
            meshes: self.meshes.clone(),
            cross_sections: self.cross_sections.clone(),
            scene: state.scene.clone(),
            active_node: state.active_node,
            markers: state.markers.clone(),
            iterations: self.iterations.clone(),
            branch_recipes: self.branch_recipes.clone(),
            mesh_report: state.mesh_report.clone(),
            mesh_report_node: state.mesh_report_node,
            parametric: state.parametric.clone(),
            merges: state.merges.clone(),
            cuts: state.cuts.clone(),
            overlap_maps: state.overlap_maps.iter().filter(|m| {
                m.epoch == state.project_epoch && self.meshes.get(&m.node).is_some_and(|mesh| m.matches(m.node, mesh))
            }).cloned().collect(),
            precision_history: state.precision_history.clone(),
            feature_maps: state.feature_maps.clone(),
            feature_meshes: state.feature_meshes.clone(),
            selected_archived_variant: state.selected_archived_variant,
            selected_archive_detail: state.selected_archive_detail.clone(),
            archived_variants: state.archived_variants.clone(),
            shading_mode: state.shading_mode,
        }
    }

    pub(crate) fn push_undo(&mut self, snap: SceneSnapshot, state: &mut AppStateSnapshot) {
        self.clear_smoothing_preview(state);
        metrology::refresh(self, state);
        parametric_storage::invalidate(self, state, &snap);
        state.cuts.retain_mut(|h| {
            let Some(cloud) = self.clouds.get(&h.target) else { return false };
            if h.revision != cloud.revision {
                if !snap.clouds.get(&h.target).is_some_and(|old| old.positions == cloud.positions) { return false; }
                h.revision = cloud.revision;
            }
            true
        });
        cuts::registration::invalidate(self, state, &snap);
        merge_history::invalidate(self,state,&snap);
        state.overlap_maps.retain(|m| self.meshes.get(&m.node).is_some_and(|mesh| m.matches(m.node, mesh)));
        self.undo_stack.push(snap);
        if self.undo_stack.len() > MAX_UNDO_STEPS {
            self.undo_stack.remove(0);
        }
        self.redo_stack.clear();
        self.sync_history_flags(state);
        self.poll_undo_disk();
    }

    fn clear_smoothing_preview(&mut self, state: &mut AppStateSnapshot) {
        self.smoothing_draft = None;
        state.smoothing_preview = None;
    }

    pub fn clear_history(&mut self, state: &mut AppStateSnapshot) {
        self.clear_smoothing_preview(state);
        state.rebuild_preview = None;
        self.undo_stack.clear();
        self.redo_stack.clear();
        self.sync_history_flags(state);
    }

    fn sync_history_flags(&self, state: &mut AppStateSnapshot) {
        state.can_undo = !self.undo_stack.is_empty();
        state.can_redo = !self.redo_stack.is_empty();
    }

    fn restore_snapshot(
        &mut self,
        snap: SceneSnapshot,
        state: &mut AppStateSnapshot,
        events: &mut Vec<BackendEvent>,
    ) {
        fusion::cancel(self, state);
        self.clear_smoothing_preview(state);
        self.clouds = snap.clouds;
        self.originals = snap.originals;
        self.volumes = snap.volumes;
        self.volume_poses = snap.volume_poses;
        self.merged_sources = snap.merged_sources;
        self.timelines = snap.timelines;
        self.meshes = snap.meshes;
        self.cross_sections = snap.cross_sections;
        state.scene = snap.scene;
        self.refresh_originals(state);
        state.active_node = snap.active_node;
        state.markers = snap.markers;
        self.iterations = snap.iterations;
        self.branch_recipes = snap.branch_recipes;
        self.sync_marker_roles(state);
        state.mesh_report = snap.mesh_report;
        state.mesh_report_node = snap.mesh_report_node;
        state.parametric = snap.parametric;
        state.merges = snap.merges;
        state.cuts = snap.cuts;
        overlap_storage::restore(self, state, snap.overlap_maps, false);
        state.rebuild_preview = None;
        state.precision_history = snap.precision_history;
        state.feature_maps = snap.feature_maps;
        state.feature_meshes = snap.feature_meshes;
        state.precision_preview = None;
        state.selected_archived_variant = snap.selected_archived_variant;
        state.selected_archive_detail = snap.selected_archive_detail;
        state.archived_variants = snap.archived_variants;
        state.shading_mode = snap.shading_mode;
        metrology::refresh(self, state);
        state.device.detected_markers = state.markers.len();
        state.device.total_points = state
            .scene
            .iter()
            .filter(|n| n.kind == SceneNodeKind::PointCloud)
            .map(|n| n.vertex_count)
            .sum();
        for node in &state.scene {
            events.push(BackendEvent::NodeUpdated(node.id));
        }
    }

    pub fn undo(&mut self, state: &mut AppStateSnapshot, events: &mut Vec<BackendEvent>) -> bool {
        let prev = match undo_disk::pop(&mut self.undo_stack) {
            Ok(Some(snap)) => snap,
            Ok(None) => return false,
            Err(e) => {
                push_log(state, events, LogLevel::Error, format!("Cannot undo: {e}"));
                return false;
            }
        };
        let label = prev.label.clone();
        let current = self.capture_snapshot(state, label.clone());
        self.redo_stack.push(current);
        self.restore_snapshot(prev, state, events);
        self.sync_history_flags(state);
        self.poll_undo_disk();
        push_log(state, events, LogLevel::Info, format!("Undid: {label}"));
        true
    }

    pub fn redo(&mut self, state: &mut AppStateSnapshot, events: &mut Vec<BackendEvent>) -> bool {
        let next = match undo_disk::pop(&mut self.redo_stack) {
            Ok(Some(snap)) => snap,
            Ok(None) => return false,
            Err(e) => {
                push_log(state, events, LogLevel::Error, format!("Cannot redo: {e}"));
                return false;
            }
        };
        let label = next.label.clone();
        let current = self.capture_snapshot(state, label.clone());
        self.undo_stack.push(current);
        self.restore_snapshot(next, state, events);
        self.sync_history_flags(state);
        self.poll_undo_disk();
        push_log(state, events, LogLevel::Info, format!("Redid: {label}"));
        true
    }
}

pub fn identity_mat4() -> [[f32; 4]; 4] {
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

pub fn compute_bounds(points: &[[f32; 3]]) -> [[f32; 3]; 2] {
    if points.is_empty() {
        return [[0.0; 3], [0.0; 3]];
    }
    let mut mn = [f32::INFINITY; 3];
    let mut mx = [f32::NEG_INFINITY; 3];
    for p in points {
        for k in 0..3 {
            mn[k] = mn[k].min(p[k]);
            mx[k] = mx[k].max(p[k]);
        }
    }
    [mn, mx]
}

pub(crate) fn compute_bounds64(points: &[[f64; 3]]) -> ([f64; 3], [f64; 3]) {
    let mut mn = [f64::INFINITY; 3];
    let mut mx = [f64::NEG_INFINITY; 3];
    for p in points {
        for k in 0..3 {
            mn[k] = mn[k].min(p[k]);
            mx[k] = mx[k].max(p[k]);
        }
    }
    (mn, mx)
}

pub fn push_log(
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    level: LogLevel,
    msg: impl Into<String>,
) {
    let message = msg.into();
    state.logs.push(LogEntry {
        level,
        message: message.clone(),
    });
    if state.logs.len() > 256 {
        let drain = state.logs.len() - 256;
        state.logs.drain(..drain);
    }
    match level {
        LogLevel::Info => events.push(BackendEvent::ToastInfo(message)),
        LogLevel::Warn => events.push(BackendEvent::ToastWarning(message)),
        LogLevel::Error => events.push(BackendEvent::ToastError(message)),
    }
}

pub(crate) fn filter_cloud_by_indices(buf: &mut PointCloudBuffer, keep: &[usize]) {
    *buf = cloud_subset(buf, keep);
}

pub(crate) fn cloud_subset(buf: &PointCloudBuffer, keep: &[usize]) -> PointCloudBuffer {
    let new_pos: Vec<[f32; 3]> = keep.iter().map(|&i| buf.positions[i]).collect();
    let new_nrm: Vec<[f32; 3]> = if buf.normals.len() == buf.positions.len() {
        keep.iter().map(|&i| buf.normals[i]).collect()
    } else {
        Vec::new()
    };
    let new_col: Vec<[u8; 4]> = if buf.colors_rgba.len() == buf.positions.len() {
        keep.iter().map(|&i| buf.colors_rgba[i]).collect()
    } else {
        Vec::new()
    };
    let new_dev: Option<Vec<f32>> = buf.deviation_mm.as_ref().map(|d| {
        if d.len() == buf.positions.len() {
            keep.iter().map(|&i| d[i]).collect()
        } else {
            Vec::new()
        }
    });
    let new_qual: Option<Vec<f32>> = buf.quality.as_ref().map(|q| {
        if q.len() == buf.positions.len() {
            keep.iter().map(|&i| q[i]).collect()
        } else {
            Vec::new()
        }
    });
    let new_sel: Vec<bool> = if buf.selected.len() == buf.positions.len() {
        keep.iter().map(|&i| buf.selected[i]).collect()
    } else {
        Vec::new()
    };
    PointCloudBuffer {
        positions: new_pos, normals: new_nrm, colors_rgba: new_col,
        deviation_mm: new_dev, quality: new_qual, selected: new_sel,
        markers: buf.markers.clone(), point_spacing_mm: buf.point_spacing_mm,
        unchanged_prefix_len: 0, revision: buf.revision + 1,
    }
}

pub(crate) fn update_node_cloud_stats(
    state: &mut AppStateSnapshot,
    id: SceneNodeId,
    buf: &PointCloudBuffer,
) {
    if let Some(node) = state.scene.iter_mut().find(|n| n.id == id) {
        node.vertex_count = buf.positions.len();
        node.bounds_mm = compute_bounds(&buf.positions);
    }
    state.device.total_points = state
        .scene
        .iter()
        .filter(|n| n.kind == SceneNodeKind::PointCloud)
        .map(|n| n.vertex_count)
        .sum();
}

pub(crate) fn collect_node_points64(store: &SceneStore, id: SceneNodeId) -> Option<Vec<[f64; 3]>> {
    if let Some(c) = store.clouds.get(&id) {
        return Some(
            c.positions
                .iter()
                .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
                .collect(),
        );
    }
    if let Some(m) = store.meshes.get(&id) {
        return Some(
            m.positions
                .iter()
                .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
                .collect(),
        );
    }
    None
}

pub(crate) fn compute_planar_uvs(positions: &[[f32; 3]]) -> Vec<[f32; 2]> {
    let [mn, mx] = compute_bounds(positions);
    let sx = (mx[0] - mn[0]).max(1e-3);
    let sz = (mx[2] - mn[2]).max(1e-3);
    positions
        .iter()
        .map(|p| [(p[0] - mn[0]) / sx, (p[2] - mn[2]) / sz])
        .collect()
}

fn transform_markers(markers: &mut [DetectedMarker], pose: &Pose3) {
    for m in markers {
        let mp = pose.transform_point([
            m.position_mm[0] as f64,
            m.position_mm[1] as f64,
            m.position_mm[2] as f64,
        ]);
        let mn =
            pose.transform_normal([m.normal[0] as f64, m.normal[1] as f64, m.normal[2] as f64]);
        m.position_mm = [mp[0] as f32, mp[1] as f32, mp[2] as f32];
        m.normal = [mn[0] as f32, mn[1] as f32, mn[2] as f32];
    }
}

pub(crate) fn apply_pose_to_node(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    target: SceneNodeId,
    pose: &Pose3,
) -> Result<(), String> {
    store.require_editable_result(target)?;
    if let Some(buf_arc) = store.clouds.get_mut(&target) {
        if let Some(sources) = store.merged_sources.get_mut(&target) {
            for source in Arc::make_mut(sources) {
                source.pose = pose.compose(&source.pose);
                for owner in &mut source.owners {
                    *owner = pose.transform_point(owner.map(f64::from)).map(|v| v as f32);
                }
            }
        }
        if store.volumes.contains_key(&target) {
            let previous = store.volume_poses.entry(target).or_default();
            *previous = pose.compose(previous);
        }
        let buf = Arc::make_mut(buf_arc);
        for p in &mut buf.positions {
            let q = pose.transform_point([p[0] as f64, p[1] as f64, p[2] as f64]);
            *p = [q[0] as f32, q[1] as f32, q[2] as f32];
        }
        for n in &mut buf.normals {
            let q = pose.transform_normal([n[0] as f64, n[1] as f64, n[2] as f64]);
            *n = [q[0] as f32, q[1] as f32, q[2] as f32];
        }
        transform_markers(&mut buf.markers, pose);
        buf.unchanged_prefix_len = 0;
        buf.revision += 1;
        if let Some(node) = state.scene.iter_mut().find(|n| n.id == target) {
            node.bounds_mm = compute_bounds(&buf.positions);
            node.transform = identity_mat4();
        }
        if state.active_node == Some(target) && !buf.markers.is_empty() {
            state.markers = buf.markers.clone();
        }
        store.transform_marker_roles(target, pose);
        events.push(BackendEvent::NodeUpdated(target));
        return Ok(());
    }
    if let Some(mesh_arc) = store.meshes.get_mut(&target) {
        let mesh = Arc::make_mut(mesh_arc);
        for p in &mut mesh.positions {
            let q = pose.transform_point([p[0] as f64, p[1] as f64, p[2] as f64]);
            *p = [q[0] as f32, q[1] as f32, q[2] as f32];
        }
        for n in &mut mesh.normals {
            let q = pose.transform_normal([n[0] as f64, n[1] as f64, n[2] as f64]);
            *n = [q[0] as f32, q[1] as f32, q[2] as f32];
        }
        mesh.revision += 1;
        if let Some(node) = state.scene.iter_mut().find(|n| n.id == target) {
            node.bounds_mm = compute_bounds(&mesh.positions);
            node.transform = identity_mat4();
        }
        events.push(BackendEvent::NodeUpdated(target));
        return Ok(());
    }
    Err("Target node not found".into())
}

#[cfg(test)]
mod tests {
    use super::*;
    use scan_api::{CoordAlignAction, DetectedMarker, SceneNode};

    pub(super) fn make_cloud_node(
        store: &mut SceneStore,
        state: &mut AppStateSnapshot,
        name: &str,
        positions: Vec<[f32; 3]>,
        markers: Vec<DetectedMarker>,
    ) -> SceneNodeId {
        let id = store.alloc_id();
        let bounds = compute_bounds(&positions);
        let count = positions.len();
        store.clouds.insert(
            id,
            Arc::new(PointCloudBuffer {
                positions,
                normals: vec![[0.0, 1.0, 0.0]; count],
                colors_rgba: vec![[200, 210, 220, 255]; count],
                deviation_mm: None,
                quality: None,
                selected: Vec::new(),
                markers,
                point_spacing_mm: 1.0,
                unchanged_prefix_len: 0,
                revision: 1,
            }),
        );
        state.scene.push(SceneNode {
            id,
            name: name.into(),
            kind: SceneNodeKind::PointCloud,
            visible: true,
            locked: false,
            vertex_count: count,
            triangle_count: 0,
            bounds_mm: bounds,
            transform: identity_mat4(),
        });
        id
    }

    #[test]
    fn align_pair_by_points_and_merge_scans_recovers_rigid_transform() {
        let mut store = SceneStore::new();
        let mut state = AppStateSnapshot::default();
        let mut events = Vec::new();

        let ref_pts = vec![
            [0.0, 0.0, 0.0],
            [40.0, 0.0, 0.0],
            [0.0, 30.0, 0.0],
            [20.0, 15.0, 25.0],
            [40.0, 30.0, 10.0],
        ];
        let mov_pts: Vec<[f32; 3]> = ref_pts
            .iter()
            .map(|p| [p[2] + 100.0, p[1] - 20.0, -p[0] + 50.0])
            .collect();

        let id_ref = make_cloud_node(&mut store, &mut state, "Ref", ref_pts.clone(), Vec::new());
        let id_mov = make_cloud_node(&mut store, &mut state, "Mov", mov_pts.clone(), Vec::new());

        let pairs = vec![
            (ref_pts[0], mov_pts[0]),
            (ref_pts[1], mov_pts[1]),
            (ref_pts[2], mov_pts[2]),
            (ref_pts[3], mov_pts[3]),
        ];
        handle_edit_cmd(
            &mut store,
            &mut state,
            &mut events,
            EditCmd::AlignPairByPoints {
                reference: id_ref,
                moving: id_mov,
                pairs,
                refine_icp: false,
            },
        )
        .expect("pair align succeeds");

        let aligned = &store.clouds[&id_mov].positions;
        for (a, r) in aligned.iter().zip(ref_pts.iter()) {
            let err =
                ((a[0] - r[0]).powi(2) + (a[1] - r[1]).powi(2) + (a[2] - r[2]).powi(2)).sqrt();
            assert!(err < 1e-3, "aligned point error too large: {err}");
        }

        handle_edit_cmd(
            &mut store,
            &mut state,
            &mut events,
            EditCmd::MergeScans {
                sources: vec![id_ref, id_mov],
                voxel_mm: 0.5,
            },
        )
        .expect("merge succeeds");
        assert_eq!(state.scene.len(), 3);
        let merged_id = state.active_node.unwrap();
        assert_eq!(store.clouds[&merged_id].positions.len(), 5);
    }

    #[test]
    fn coord_align_and_three_point_floor_plane_work_end_to_end() {
        let mut store = SceneStore::new();
        let mut state = AppStateSnapshot::default();
        let mut events = Vec::new();

        let pts = vec![
            [10.0, 5.0, 20.0],
            [50.0, 5.0, 20.0],
            [10.0, 5.0, 60.0],
            [30.0, 35.0, 40.0],
            [30.0, 0.0, 40.0],
        ];
        let markers = vec![
            DetectedMarker {
                image_uv: [0.5, 0.5],
                position_mm: [10.0, 5.0, 20.0],
                normal: [0.0, 1.0, 0.0],
                curvature: [0.0; 3],
                distance_mm: 250.0,
                diameter_mm: 6.0,
                visible: true,
            },
            DetectedMarker {
                image_uv: [0.5, 0.5],
                position_mm: [50.0, 5.0, 20.0],
                normal: [0.0, 1.0, 0.0],
                curvature: [0.0; 3],
                distance_mm: 250.0,
                diameter_mm: 6.0,
                visible: true,
            },
        ];
        let id = make_cloud_node(&mut store, &mut state, "Scan", pts, markers);

        handle_edit_cmd(
            &mut store,
            &mut state,
            &mut events,
            EditCmd::RemoveFloorPlane {
                target: id,
                plane_normal: [0.0, 1.0, 0.0],
                plane_d: -5.0,
                distance_mm: 1.0,
                remove_below: true,
            },
        )
        .expect("floor plane cut succeeds");
        assert_eq!(store.clouds[&id].positions.len(), 1);

        handle_edit_cmd(
            &mut store,
            &mut state,
            &mut events,
            EditCmd::DeleteMarkers {
                target: id,
                indices: vec![0],
            },
        )
        .expect("marker delete succeeds");
        assert_eq!(store.clouds[&id].markers.len(), 1);

        handle_edit_cmd(
            &mut store,
            &mut state,
            &mut events,
            EditCmd::AlignToCoordSystem {
                target: id,
                action: CoordAlignAction::PlaceOnXzPlane,
            },
        )
        .expect("place on xz succeeds");
        handle_edit_cmd(
            &mut store,
            &mut state,
            &mut events,
            EditCmd::AlignToCoordSystem {
                target: id,
                action: CoordAlignAction::CenterOnYAxis,
            },
        )
        .expect("center y succeeds");
        let p = store.clouds[&id].positions[0];
        assert!(p[0].abs() < 1e-4 && p[1].abs() < 1e-4 && p[2].abs() < 1e-4);
    }

    #[test]
    fn revise_floor_cut_replays_later_steps() {
        let mut store = SceneStore::new();
        let mut state = AppStateSnapshot::default();
        let mut events = Vec::new();
        let pts = vec![[0.,0.,0.], [1.,0.,0.], [1.,1.,0.], [0.,1.,0.]];
        let id = make_cloud_node(&mut store, &mut state, "Scan", pts.clone(), Vec::new());
        store.retain_original(&mut state, id, true);
        state.active_node = Some(id);
        for plane_normal in [[1.,0.,0.],[0.,1.,0.]] {
            handle_edit_cmd(&mut store, &mut state, &mut events, EditCmd::RemoveFloorPlane {
                target:id, plane_normal, plane_d:0., distance_mm:0.1, remove_below:true,
            }).unwrap();
        }
        assert_eq!(store.clouds[&id].positions, vec![pts[2]]);
        let history = state.cuts[0].clone();
        assert_eq!(history.steps.len(), 2);
        let path = std::env::temp_dir().join(format!("cuts-{}.raptor-proj", std::process::id()));
        for cmd in [scan_api::ProjectCmd::SaveProject(path.clone()), scan_api::ProjectCmd::OpenProject(path.clone())] {
            if matches!(cmd, scan_api::ProjectCmd::OpenProject(_)) { state.cuts.clear(); }
            handle_project_cmd(&mut store, &mut state, &mut events, cmd).unwrap();
        }
        let _ = std::fs::remove_file(path);
        assert_eq!(state.cuts[0].steps, history.steps);
        handle_edit_cmd(&mut store, &mut state, &mut events, EditCmd::InvertSelection { target:id }).unwrap();
        let history = state.cuts[0].clone();
        assert_eq!(history.revision, store.clouds[&id].revision);
        let mut step = history.steps[0].clone();
        step.enabled = false;
        let cmd = EditCmd::ReviseCut { epoch:state.project_epoch, history, index:0, step };
        handle_edit_cmd(&mut store, &mut state, &mut events, cmd.clone()).unwrap();
        assert_eq!(store.clouds[&id].positions, vec![pts[2], pts[3]]);
        assert!(handle_edit_cmd(&mut store, &mut state, &mut events, cmd).is_err());
        assert!(store.undo(&mut state, &mut events));
        assert!(state.cuts[0].steps[0].enabled);
        assert_eq!(store.clouds[&id].positions, vec![pts[2]]);
    }

    #[test]
    fn auto_floor_uses_world_z_not_the_largest_wall_and_replays_locally() {
        let mut store = SceneStore::new();
        let mut state = AppStateSnapshot::default();
        let mut events = Vec::new();
        let mut pts: Vec<_> = (0..100).map(|i| [(i%10) as f32, -3., (i/10) as f32]).collect();
        let wall: Vec<_> = (0..140).map(|i| [20., -10. - (i%10) as f32, (i/10) as f32]).collect();
        pts.extend_from_slice(&wall);
        let id = make_cloud_node(&mut store, &mut state, "Scan", pts, Vec::new());
        // World Z = 50 - local Y.
        state.scene[0].transform = [[1.,0.,0.,0.],[0.,0.,-1.,0.],[0.,1.,0.,0.],[4.,5.,50.,1.]];
        store.retain_original(&mut state, id, true);
        handle_edit_cmd(&mut store, &mut state, &mut events, EditCmd::AutoRemoveFloor {
            target: id, distance_mm: 0.2,
        }).unwrap();
        assert_eq!(store.clouds[&id].positions.len(), wall.len());
        let history = state.cuts[0].clone();
        let mut step = history.steps[0].clone();
        assert_eq!(step.plane_normal, [0., -1., 0.]);
        assert_eq!(step.plane_d, -3.);
        step.remove_below = true;
        handle_edit_cmd(&mut store, &mut state, &mut events, EditCmd::ReviseCut {
            epoch: 0, history, index: 0, step,
        }).unwrap();
        assert_eq!(store.clouds[&id].positions, wall);
    }

    #[test]
    fn scoped_floor_preserves_prior_cut_and_masks_only_removed_indices() {
        let mut store = SceneStore::new();
        let mut state = AppStateSnapshot::default();
        let mut events = Vec::new();
        let pts = vec![[0.,0.,0.], [1.,0.,0.], [1.,1.,0.], [1.,0.,4.]];
        let id = make_cloud_node(&mut store, &mut state, "Scan", pts.clone(), Vec::new());
        store.retain_original(&mut state, id, true);
        state.active_node = Some(id);
        for cmd in [EditCmd::RemoveFloorPlane { target:id, plane_normal:[1.,0.,0.], plane_d:0., distance_mm:0.1, remove_below:true },
            EditCmd::SelectPoints {target:id, indices:vec![0,2], additive:false, deselect:false}] {
            handle_edit_cmd(&mut store, &mut state, &mut events, cmd).unwrap();
        }
        let revision = store.clouds[&id].revision;
        handle_edit_cmd(&mut store, &mut state, &mut events, EditCmd::OnSelection {
            target:id, epoch:0, revision, command:Box::new(EditCmd::RemoveFloorPlane {
                target:id, plane_normal:[0.,0.,1.], plane_d:0., distance_mm:0.1, remove_below:true,
            }),
        }).unwrap();
        assert_eq!(store.clouds[&id].positions, pts[2..]);
        let history = state.cuts[0].clone();
        assert_eq!(history.steps.len(), 2);
        assert_eq!(history.steps[1].original_ids.as_deref(), Some(&[1][..]));
        let mut step = history.steps[0].clone();
        step.enabled = false;
        handle_edit_cmd(&mut store, &mut state, &mut events, EditCmd::ReviseCut {
            epoch:0, history, index:0, step,
        }).unwrap();
        assert_eq!(store.clouds[&id].positions, vec![pts[0], pts[2], pts[3]]);
    }

    #[test]
    fn revise_floor_cut_keeps_detected_plane_fixed() {
        let mut store = SceneStore::new();
        let mut state = AppStateSnapshot::default();
        let mut events = Vec::new();
        let mut pts: Vec<_> = (0..100).map(|i| [(i%10) as f32, (i/10) as f32, 0.]).collect();
        pts.push([1., 1., 4.]);
        let id = make_cloud_node(&mut store, &mut state, "Scan", pts.clone(), Vec::new());
        store.retain_original(&mut state, id, true);
        handle_edit_cmd(&mut store, &mut state, &mut events, EditCmd::AutoRemoveFloor {
            target: id, distance_mm: 0.2,
        }).unwrap();
        assert_eq!(store.clouds[&id].positions.len(), 1);
        let history = state.cuts[0].clone();
        let mut step = history.steps[0].clone();
        assert!(!step.remove_below);
        step.distance_mm = 5.;
        let revise = |step| EditCmd::ReviseCut { epoch: 0, history: history.clone(), index: 0, step };
        assert!(handle_edit_cmd(&mut store, &mut state, &mut events, revise(step.clone())).is_err());
        assert_eq!(store.clouds[&id].positions.len(), 1);
        step.enabled = false;
        handle_edit_cmd(&mut store, &mut state, &mut events, revise(step)).unwrap();
        assert_eq!(store.clouds[&id].positions, pts);
    }

    #[test]
    fn revise_floor_cut_keeps_mask_bound_to_original_indices() {
        let mut store = SceneStore::new();
        let mut state = AppStateSnapshot::default();
        let mut events = Vec::new();
        let pts = vec![[0.,0.,0.], [1.,0.,0.], [1.,0.,0.], [2.,0.,0.]];
        let id = make_cloud_node(&mut store, &mut state, "Scan", pts.clone(), Vec::new());
        Arc::make_mut(store.clouds.get_mut(&id).unwrap()).quality = Some(vec![0.1,0.2,0.3,0.4]);
        store.retain_original(&mut state, id, true);
        state.active_node = Some(id);
        for cmd in [EditCmd::RemoveFloorPlane { target:id, plane_normal:[1.,0.,0.], plane_d:0., distance_mm:0.1, remove_below:true },
            EditCmd::SelectPoints {target:id, indices:vec![1], additive:false, deselect:false}, EditCmd::DeleteSelectedPoints] {
            handle_edit_cmd(&mut store, &mut state, &mut events, cmd).unwrap();
        }
        assert_eq!(state.cuts.len(), 1);
        assert_eq!(state.cuts[0].steps.len(), 2);
        let path = std::env::temp_dir().join(format!("mask-cuts-{}.raptor-proj", std::process::id()));
        handle_project_cmd(&mut store, &mut state, &mut events, scan_api::ProjectCmd::SaveProject(path.clone())).unwrap();
        state.cuts.clear();
        handle_project_cmd(&mut store, &mut state, &mut events, scan_api::ProjectCmd::OpenProject(path.clone())).unwrap();
        let _ = std::fs::remove_file(path);
        for index in 0..2 {
            let history = state.cuts[0].clone();
            let mut step = history.steps[index].clone();
            step.enabled = false;
            let cmd = EditCmd::ReviseCut { epoch:state.project_epoch, history, index, step };
            handle_edit_cmd(&mut store, &mut state, &mut events, cmd).unwrap();
            if index == 0 {
                assert_eq!(store.clouds[&id].quality.as_deref(), Some(&[0.1,0.2,0.4][..]));
            }
        }
        assert_eq!(store.clouds[&id].positions, pts);
    }

    #[test]
    fn revise_floor_cut_recomputes_quality_on_restored_points() {
        let mut store = SceneStore::new();
        let mut state = AppStateSnapshot::default();
        let mut events = Vec::new();
        let pts = vec![[0.,0.,0.], [0.,1.,0.], [1.,0.,0.], [2.,0.,0.]];
        let id = make_cloud_node(&mut store, &mut state, "Scan", pts.clone(), Vec::new());
        Arc::make_mut(store.clouds.get_mut(&id).unwrap()).quality = Some(vec![0.1,0.9,0.3,0.8]);
        store.retain_original(&mut state, id, true);
        for cmd in [EditCmd::RemoveFloorPlane { target:id, plane_normal:[1.,0.,0.], plane_d:0., distance_mm:0.1, remove_below:true },
            EditCmd::RemoveLowQualityPoints {target:id,min_quality:0.5}] {
            handle_edit_cmd(&mut store, &mut state, &mut events, cmd).unwrap();
        }
        assert_eq!(store.clouds[&id].positions, vec![pts[3]]);
        assert_eq!(state.cuts.len(), 1);
        let path = std::env::temp_dir().join(format!("quality-cuts-{}.raptor-proj", std::process::id()));
        handle_project_cmd(&mut store, &mut state, &mut events, scan_api::ProjectCmd::SaveProject(path.clone())).unwrap();
        state.cuts.clear();
        handle_project_cmd(&mut store, &mut state, &mut events, scan_api::ProjectCmd::OpenProject(path.clone())).unwrap();
        let _ = std::fs::remove_file(path);
        let history = state.cuts[0].clone();
        assert_eq!(history.steps.len(), 2);
        let mut step = history.steps[0].clone();
        step.enabled = false;
        let cmd = EditCmd::ReviseCut { epoch:state.project_epoch, history, index:0, step };
        handle_edit_cmd(&mut store, &mut state, &mut events, cmd).unwrap();
        assert_eq!(store.clouds[&id].positions, vec![pts[1],pts[3]]);
    }

    #[test]
    fn revise_floor_cut_filters_roundtrip_with_mask_and_support() {
        use scan_api::CloudFilterKind;
        let mut store = SceneStore::new();
        let mut state = AppStateSnapshot::default();
        let mut events = Vec::new();
        let mut pts: Vec<_> = (0..100).map(|i| [(i%10) as f32, (i/10) as f32, 0.]).collect();
        pts.extend([[50.,50.,0.], [80.,80.,0.]]);
        let id = make_cloud_node(&mut store, &mut state, "Scan", pts.clone(), Vec::new());
        let mut q = vec![0.1; pts.len()];
        q[101] = 0.9;
        Arc::make_mut(store.clouds.get_mut(&id).unwrap()).quality = Some(q);
        store.retain_original(&mut state, id, true);
        state.active_node = Some(id);
        for cmd in [EditCmd::SelectPoints {target:id, indices:vec![0], additive:false, deselect:false},
            EditCmd::DeleteSelectedPoints, EditCmd::RemoveOutliers {target:id,std_ratio:1.0},
            EditCmd::RemoveIsolatedComponents {target:id,min_ratio:0.1}] {
            handle_edit_cmd(&mut store, &mut state, &mut events, cmd).unwrap();
        }
        assert_eq!(store.clouds[&id].positions, pts[1..100]);
        let mut records = vec![];
        cuts::append(&mut records, &state, &store).unwrap();
        let decoded = cuts::take(&mut records).unwrap();
        cuts::restore(&store, &mut state, decoded);
        let history = state.cuts[0].clone();
        assert_eq!(history.steps.len(), 3);
        assert_eq!(history.steps[1].filter, Some((CloudFilterKind::Outliers, 1.)));
        let mut step = history.steps[2].clone();
        step.filter = Some((CloudFilterKind::Islands, 0.01));
        let cmd = EditCmd::ReviseCut { epoch:state.project_epoch, history, index:2, step };
        handle_edit_cmd(&mut store, &mut state, &mut events, cmd).unwrap();
        let result = &store.clouds[&id].positions;
        assert_eq!(result.len(), 100);
        assert_eq!(result.last(), Some(&pts[101]));
        assert!(!result.contains(&pts[100]));
    }

    #[test]
    fn revise_floor_cut_selection_filter_stays_on_original_domain() {
        let mut store = SceneStore::new();
        let mut state = AppStateSnapshot::default();
        let mut events = Vec::new();
        let pts = vec![[0.,0.,0.], [1.,0.,0.], [1.,0.,0.], [2.,0.,0.]];
        let id = make_cloud_node(&mut store, &mut state, "Scan", pts.clone(), Vec::new());
        Arc::make_mut(store.clouds.get_mut(&id).unwrap()).quality = Some(vec![0.1,0.2,0.3,0.8]);
        store.retain_original(&mut state, id, true);
        state.active_node = Some(id);
        for cmd in [EditCmd::RemoveFloorPlane {target:id,plane_normal:[1.,0.,0.],plane_d:0.,distance_mm:0.1,remove_below:true},
            EditCmd::SelectPoints {target:id,indices:vec![1,2],additive:false,deselect:false}] {
            handle_edit_cmd(&mut store,&mut state,&mut events,cmd).unwrap();
        }
        let cmd=EditCmd::OnSelection { target:id,epoch:state.project_epoch,revision:store.clouds[&id].revision,
            command:Box::new(EditCmd::RemoveLowQualityPoints {target:id,min_quality:0.5}) };
        handle_edit_cmd(&mut store,&mut state,&mut events,cmd).unwrap();
        assert_eq!(store.clouds[&id].quality.as_deref(),Some(&[0.2,0.8][..]));
        assert_eq!(state.cuts.len(),1);
        let mut records=vec![];
        cuts::append(&mut records,&state,&store).unwrap();
        let decoded=cuts::take(&mut records).unwrap();
        cuts::restore(&store,&mut state,decoded);
        for index in 0..2 {
            let history=state.cuts[0].clone();
            let mut step=history.steps[index].clone();
            if index==0 {step.enabled=false;} else {step.filter=Some((scan_api::CloudFilterKind::Quality,0.9));}
            let cmd=EditCmd::ReviseCut {epoch:state.project_epoch,history,index,step};
            handle_edit_cmd(&mut store,&mut state,&mut events,cmd).unwrap();
            let expected:&[f32]=if index==0 {&[0.1,0.2,0.8]} else {&[0.1,0.2]};
            assert_eq!(store.clouds[&id].quality.as_deref(),Some(expected));
        }
    }

    #[test]
    fn revise_floor_cut_local_neighbours_ignore_unselected_cluster() {
        use scan_api::CloudFilterKind;
        for kind in [CloudFilterKind::Islands, CloudFilterKind::Outliers] {
            let mut store = SceneStore::new();
            let mut state = AppStateSnapshot::default();
            let mut events = Vec::new();
            let mut pts: Vec<_> = (0..100).map(|i| [(i%10) as f32, (i/10) as f32, 0.]).collect();
            pts.extend([[50.,50.,0.]; 101]);
            let id = make_cloud_node(&mut store, &mut state, "Scan", pts.clone(), Vec::new());
            store.retain_original(&mut state, id, true);
            state.active_node = Some(id);
            let select = EditCmd::SelectPoints {target:id,indices:(0..101).collect(),additive:false,deselect:false};
            handle_edit_cmd(&mut store,&mut state,&mut events,select).unwrap();
            let command = if kind == CloudFilterKind::Islands {
                EditCmd::RemoveIsolatedComponents { target:id,min_ratio:0.1 }
            } else { EditCmd::RemoveOutliers {target:id,std_ratio:1.} };
            let cmd=EditCmd::OnSelection { target:id,epoch:state.project_epoch,revision:store.clouds[&id].revision,command:Box::new(command) };
            handle_edit_cmd(&mut store,&mut state,&mut events,cmd).unwrap();
            assert_eq!(store.clouds[&id].positions.len(),200);
            for enabled in [false,true] {
                let history=state.cuts[0].clone();
                let mut step=history.steps[0].clone();
                step.enabled=enabled;
                let cmd=EditCmd::ReviseCut {epoch:state.project_epoch,history,index:0,step};
                handle_edit_cmd(&mut store,&mut state,&mut events,cmd).unwrap();
                assert_eq!(store.clouds[&id].positions.len(),if enabled {200} else {201});
            }
        }
    }

    #[test]
    fn undo_and_redo_restore_point_edits_and_markers() {
        let mut store = SceneStore::new();
        let mut state = AppStateSnapshot::default();
        let mut events = Vec::new();

        let pts = vec![
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [20.0, 0.0, 0.0],
            [30.0, 0.0, 0.0],
        ];
        let id = make_cloud_node(&mut store, &mut state, "Scan", pts, Vec::new());
        state.active_node = Some(id);

        assert!(!state.can_undo);
        assert!(!state.can_redo);

        // Selection alone does not push an undo entry
        handle_edit_cmd(
            &mut store,
            &mut state,
            &mut events,
            EditCmd::SelectPoints {
                target: id,
                indices: vec![1, 2],
                additive: false,
                deselect: false,
            },
        )
        .expect("select succeeds");
        assert!(!state.can_undo);

        // Deleting selected points pushes undo
        handle_edit_cmd(
            &mut store,
            &mut state,
            &mut events,
            EditCmd::DeleteSelectedPoints,
        )
        .expect("delete succeeds");
        assert_eq!(store.clouds[&id].positions.len(), 2);
        assert_eq!(state.scene[0].vertex_count, 2);
        assert!(state.can_undo);
        assert!(!state.can_redo);

        // Undo restores all 4 points
        assert!(store.undo(&mut state, &mut events));
        assert_eq!(store.clouds[&id].positions.len(), 4);
        assert_eq!(state.scene[0].vertex_count, 4);
        assert!(!state.can_undo);
        assert!(state.can_redo);

        // Redo reapplies deletion
        assert!(store.redo(&mut state, &mut events));
        assert_eq!(store.clouds[&id].positions.len(), 2);
        assert_eq!(state.scene[0].vertex_count, 2);
        assert!(state.can_undo);
        assert!(!state.can_redo);
    }

    #[test]
    fn save_and_open_project_preserves_scans_meshes_transforms_and_markers() {
        use scan_api::ProjectCmd;

        let mut store = SceneStore::new();
        let mut state = AppStateSnapshot::default();
        let mut events = Vec::new();

        let markers = vec![DetectedMarker {
            image_uv: [0.5, 0.5],
            position_mm: [5.0, 10.0, 15.0],
            normal: [0.0, 1.0, 0.0],
            curvature: [0.0; 3],
            distance_mm: 200.0,
            diameter_mm: 6.0,
            visible: true,
        }];
        let cloud_id = make_cloud_node(
            &mut store,
            &mut state,
            "Scan_A",
            vec![[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]],
            markers,
        );
        Arc::make_mut(store.clouds.get_mut(&cloud_id).unwrap()).deviation_mm =
            Some(vec![0.1, -0.2]);
        state.scene[0].transform[3] = [12.0, -4.0, 8.0, 1.0];

        let mesh_id = store.alloc_id();
        store.meshes.insert(
            mesh_id,
            Arc::new(MeshBuffer {
                positions: vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0]],
                normals: vec![[0.0, 0.0, 1.0]; 3],
                colors_rgba: vec![[200, 200, 200, 255]; 3],
                uvs: vec![[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]],
                indices: vec![[0, 1, 2]],
                quad_indices: None,
                deviation_mm: None,
                revision: 1,
            }),
        );
        state.scene.push(SceneNode {
            id: mesh_id,
            name: "Mesh_A".into(),
            kind: SceneNodeKind::Mesh,
            visible: true,
            locked: true,
            vertex_count: 3,
            triangle_count: 1,
            bounds_mm: compute_bounds(&[[0.0, 0.0, 0.0], [10.0, 10.0, 0.0]]),
            transform: identity_mat4(),
        });
        state.active_node = Some(cloud_id);

        let path = std::env::temp_dir().join(format!(
            "raptor_proj_roundtrip_{}.raptor-proj",
            std::process::id()
        ));
        handle_project_cmd(
            &mut store,
            &mut state,
            &mut events,
            ProjectCmd::SaveProject(path.clone()),
        )
        .expect("save project succeeds");

        let mut store2 = SceneStore::new();
        let mut state2 = AppStateSnapshot::default();
        let mut events2 = Vec::new();
        handle_project_cmd(
            &mut store2,
            &mut state2,
            &mut events2,
            ProjectCmd::OpenProject(path.clone()),
        )
        .expect("open project succeeds");
        let _ = std::fs::remove_file(&path);

        assert_eq!(state2.scene.len(), 2);
        assert_eq!(state2.active_node, Some(cloud_id));
        assert_eq!(state2.scene[0].transform[3], [12.0, -4.0, 8.0, 1.0]);
        assert!(state2.scene[1].locked);
        assert_eq!(store2.clouds[&cloud_id].markers.len(), 1);
        assert_eq!(
            store2.clouds[&cloud_id].markers[0].position_mm,
            [5.0, 10.0, 15.0]
        );
        assert_eq!(
            store2.clouds[&cloud_id].deviation_mm.as_deref(),
            Some(&[0.1, -0.2][..])
        );
        assert_eq!(store2.meshes[&mesh_id].indices, vec![[0, 1, 2]]);
        assert_eq!(state2.markers.len(), 1);
        assert_eq!(state2.device.total_points, 2);
    }
}

#[cfg(test)]
mod atomic_save_tests {
    use super::*;
    use scan_api::ProjectCmd;

    #[test]
    fn t10_atomic_save_leaves_no_tmp_and_survives_stale_tmp() {
        let mut store = SceneStore::new();
        let mut state = AppStateSnapshot::default();
        let mut events = Vec::new();
        let id = store.alloc_id();
        store.clouds.insert(
            id,
            Arc::new(scan_api::PointCloudBuffer {
                positions: vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0]],
                point_spacing_mm: 1.0,
                revision: 1,
                ..Default::default()
            }),
        );
        state.scene.push(scan_api::SceneNode {
            id,
            name: "cloud".into(),
            kind: scan_api::SceneNodeKind::PointCloud,
            visible: true,
            locked: false,
            vertex_count: 3,
            triangle_count: 0,
            bounds_mm: compute_bounds(&[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0]]),
            transform: identity_mat4(),
        });
        let dir = std::env::temp_dir().join(format!("raptor-atomic-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("project.raptor-proj");
        // Simulate a stale temp file from an interrupted earlier save.
        std::fs::write(
            dir.join("project.raptor-proj.tmp"),
            b"garbage from interrupted save",
        )
        .unwrap();
        handle_project_cmd(
            &mut store,
            &mut state,
            &mut events,
            ProjectCmd::SaveProject(path.clone()),
        )
        .unwrap();
        assert!(path.exists());
        assert_eq!(
            std::fs::read(dir.join("project.raptor-proj.tmp")).unwrap(),
            b"garbage from interrupted save",
            "stale staging belongs to another operation and must remain untouched"
        );
        assert!(
            !std::fs::read_dir(&dir).unwrap().any(|entry| {
                entry
                    .unwrap()
                    .file_name()
                    .to_string_lossy()
                    .contains(".tmp-")
            }),
            "this save must clean up its own unique staging file"
        );
        // The project still opens cleanly afterwards.
        let mut fresh = SceneStore::new();
        let mut opened = AppStateSnapshot::default();
        handle_project_cmd(
            &mut fresh,
            &mut opened,
            &mut Vec::new(),
            ProjectCmd::OpenProject(path.clone()),
        )
        .unwrap();
        assert_eq!(opened.scene.len(), 1);
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
