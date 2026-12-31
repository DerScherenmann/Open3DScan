//! Offline input authorization. Neither selection nor visibility is rewritten for dispatch.
use super::{SceneStore, handle_mesh_cmd};
use scan_api::{
    AppStateSnapshot, BackendEvent, CloudSourceInfo, CloudSourceKind, MeshCmd, ScanSessionState,
    SceneNodeId, SceneNodeKind, UiCommand,
};

impl SceneStore {
    pub(crate) fn cloud_inputs(&self, state: &AppStateSnapshot) -> Vec<CloudSourceInfo> {
        use CloudSourceKind::*;
        // Never materialize sources_for here: that would copy every support point per frame.
        state
            .scene
            .iter()
            .filter(|n| n.kind == SceneNodeKind::PointCloud)
            .filter_map(|n| {
                let node = n.id;
                let cloud = self.clouds.get(&node)?;
                let kind = if let Some(fields) = self.merged_sources.get(&node) {
                    if fields.is_empty() {
                        Derived
                    } else if fields.iter().all(|f| f.original) {
                        Original
                    } else if self.is_smoothed(node) {
                        Smoothed
                    } else if fields.iter().any(|f| f.original || f.smoothing.is_some()) {
                        Mixed
                    } else {
                        Derived
                    }
                } else if self.volumes.contains_key(&node) {
                    Original
                } else if self.timelines.contains_key(&node)
                    || state
                        .cloud_originals
                        .iter()
                        .any(|o| o.node == node && o.from_scan)
                {
                    Derived
                } else {
                    Imported
                };
                Some(CloudSourceInfo {
                    retained_fields: self.merged_sources.get(&node).map_or_else(
                        || usize::from(self.volumes.contains_key(&node)),
                        |fields| super::sources::independent_fields(fields),
                    ),
                    node,
                    revision: cloud.revision,
                    kind,
                    oriented_import: self.oriented_import(node),
                    has_selection: cloud.selected.contains(&true),
                })
            })
            .collect()
    }

    pub(super) fn input_allowed(&self, state: &AppStateSnapshot, id: SceneNodeId) -> bool {
        self.bound_input == Some(id)
            || (state.active_node == Some(id)
                && state.scene.iter().any(|n| n.id == id && n.visible))
    }

    pub(crate) fn run_cloud_input(
        &mut self,
        state: &mut AppStateSnapshot,
        events: &mut Vec<BackendEvent>,
        envelope: UiCommand,
    ) -> Result<(), String> {
        let UiCommand::WithCloudSource {
            source,
            project_epoch,
            revision,
            command,
        } = envelope
        else {
            return Err("Missing cloud binding".into());
        };
        let UiCommand::Mesh(cmd) = *command else {
            return Err("Only offline mesh and fusion commands accept a cloud binding".into());
        };
        // Do not unwrap arbitrary commands: in particular never bypass live acquisition,
        // scene editing, job or archive guards through a nested envelope.
        let valid = match &cmd {
            MeshCmd::QualityMerge { source: id, .. }
            | MeshCmd::PartMesh { source: id, .. }
            | MeshCmd::GoalMesh { source: id, .. } => *id == source,
            MeshCmd::WithHoleLimit { command, .. } => {
                matches!(command.as_ref(), MeshCmd::GoalMesh{source:id,..} if *id == source)
            }
            MeshCmd::SmoothFusion {
                source: id,
                project_epoch: e,
                ..
            } => *id == source && *e == project_epoch,
            MeshCmd::FusionPreview(r, _) | MeshCmd::FusionModel(r, _) | MeshCmd::FusionApply(r) => {
                r.source == source && r.epoch == project_epoch && r.revision == revision
            }
            _ => false,
        };
        if !valid
            || self.bound_input.is_some()
            || state.project_epoch != project_epoch
            || !state
                .scene
                .iter()
                .any(|n| n.id == source && n.kind == SceneNodeKind::PointCloud && !n.locked)
            || self.clouds.get(&source).is_none_or(|c| {
                c.revision != revision || c.positions.len() < 3 || c.selected.contains(&true)
            })
        {
            return Err(
                "Quelle ungültig, gesperrt oder geändert. Vollständige Punktwolke erneut wählen."
                    .into(),
            );
        }
        if state.recording_raw
            || state.active_job.is_some()
            || matches!(
                state.device.session_state,
                ScanSessionState::Scanning | ScanSessionState::Paused
            )
        {
            return Err("Aufnahme oder Verarbeitung zuerst beenden".into());
        }
        self.bound_input = Some(source);
        let result = handle_mesh_cmd(self, state, events, cmd);
        self.bound_input = None;
        result
    }
}
