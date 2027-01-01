//! Surface reconstruction, hole filling, Taubin smoothing, QEM decimation, and UV generation.

use sha2::{Digest, Sha256};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use crate::worker::job_checkpoint;
use crate::mesh_job::{MeshJobError, MeshJobOutcome, MeshJobRunner};
#[path = "variant_codec.rs"]
pub(super) mod archive_codec;
#[path = "mesh_safety.rs"]
mod safety;
mod components;
mod quality_merge;
mod holes;
pub(super) mod fusion;
#[cfg(test)]
mod solid_tests;
#[cfg(test)]
pub(super) mod fusion_tests;
#[cfg(feature = "experimental-t14")]
mod measured;

use scan_api::resolution::{
    AdaptiveRange, MAX_VOXEL_MM, MIN_VOXEL_MM, NormalizedVoxel, normalize_voxel_mm,
};
use scan_api::{
    AppStateSnapshot, BackendEvent, LogLevel, MeshBuffer, MeshCmd, ResolutionMode, SceneNode,
    SceneNodeKind, ShadingMode,
};
use scan_slam::{Pose3, TsdfVolume, multiscan};

use super::{SceneStore, compute_bounds, compute_planar_uvs, identity_mat4, push_log};

#[cfg(test)]
mod selected_hole_tests {
    use super::*;

    #[test]
    fn a_bad_rim_does_not_block_safe_neighbors() {
        let mut p = vec![[1.2,1.3,-1.],[1.2,1.3,1.],[1.8,1.7,1.]];
        let mut t = vec![[0,1,2]];
        let mut q = Vec::new();
        for x in [0., 5.] {
            let start = p.len() as u32;
            p.extend([[x,0.,0.],[x+3.,0.,0.],[x+3.,3.,0.],[x,3.,0.],
                [x+1.,1.,0.],[x+2.,1.,0.],[x+2.,2.,0.],[x+1.,2.,0.]]);
            for f in [[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7]] { q.push(f.map(|v|v+start)); }
        }
        assert_eq!(holes::fill(&mut p, &mut t, &q, 4., true), 1);
        assert_eq!(p.len(), 20);
        assert!(t[1..].iter().flatten().all(|&i| (15..20).contains(&i)));
        assert!(!holes::collides(&p, &t[..1], &q, &t[1..]));
    }

    #[test]
    fn a_patch_must_not_pierce_an_unrelated_face() {
        let mut p = vec![[0.,0.,0.],[3.,0.,0.],[3.,3.,0.],[0.,3.,0.],
            [1.,1.,0.],[2.,1.,0.],[2.,2.,0.],[1.,2.,0.],
            [1.2,1.3,-1.],[1.2,1.3,1.],[1.8,1.7,1.]];
        let mut t = vec![[8,9,10]];
        let q = [[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7]];
        let original = p.clone();
        for curved in [false, true] {
            assert_eq!(holes::fill(&mut p, &mut t, &q, 4., curved), 0);
            assert_eq!(p, original);
            assert_eq!(t, [[8,9,10]]);
        }
    }

    #[test]
    fn repair_copy_fills_only_small_inner_quad_rim_and_undo_restores_it() {
        let mut store = SceneStore::new();
        let target = store.alloc_id();
        let mut state = AppStateSnapshot { active_node: Some(target), ..Default::default() };
        let positions = vec![[0.,0.,0.],[3.,0.,0.],[3.,3.,0.],[0.,3.,0.],
                             [1.,1.,0.],[2.,1.,0.],[2.,2.,0.],[1.,2.,0.]];
        state.scene.push(SceneNode {id:target,name:"Ring".into(),kind:SceneNodeKind::Mesh,visible:true,locked:false,
            vertex_count:8,triangle_count:8,transform:identity_mat4(),bounds_mm:compute_bounds(&positions)});
        let quads = vec![[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7]];
        // Same geometry through the reconstruction pipeline, including safety rollback.
        for (limit, expected) in [(0.,0),(3.9,0),(4.,1)] {
            let mut candidate = scan_geom::RepairMesh { positions: positions.clone(), tri_faces: vec![],
                quad_faces: quads.clone(), quality: vec![Default::default();8] };
            let mut recipe = scan_api::derive_mesh_recipe(&scan_api::MeshGoals::METROLOGY,0.5);
            recipe.hole_fill_max_perimeter_mm = limit;
            recipe.decimate_keep_ratio = 1.;
            let params = scan_geom::RepairParams {smooth_iterations_flat:0,smooth_iterations_round:0,
                artifact_extra_iterations:0,sharpen_iterations:0,spike_max_pull_mm:0.,..Default::default()};
            let result = safety::run(&mut candidate,recipe,params,0.1,true,0.,|_,_| Ok(())).unwrap();
            assert_eq!(result.holes,expected);
            assert_eq!(candidate.tri_faces.len(),2*expected);
            assert_eq!(candidate.quad_faces,quads);
        }
        store.meshes.insert(target,Arc::new(MeshBuffer {positions,quad_indices:Some(quads.clone()),..Default::default()}));
        let mut events = vec![];
        handle_mesh_cmd(&mut store,&mut state,&mut events,MeshCmd::RepairCopy {target,project_epoch:0}).unwrap();
        let copy = state.active_node.unwrap();
        assert_ne!(copy,target);
        let fill = |max_perimeter_mm| MeshCmd::FillHoles {target:copy,params:scan_api::HoleFillParams {max_perimeter_mm,curvature_continuous:false}};
        handle_mesh_cmd(&mut store,&mut state,&mut events,fill(3.9)).unwrap();
        assert!(store.meshes[&copy].indices.is_empty());
        handle_mesh_cmd(&mut store,&mut state,&mut events,fill(4.)).unwrap();
        assert_eq!(store.meshes[&copy].indices.len(),2);
        assert!(store.meshes[&target].indices.is_empty());
        assert!(store.undo(&mut state,&mut events));
        assert!(store.meshes[&copy].indices.is_empty());
        handle_mesh_cmd(&mut store,&mut state,&mut events,fill(20.)).unwrap();
        assert_eq!(store.meshes[&copy].indices.len(),2);
    }

    #[test]
    fn selected_hole_applies_exact_preview_and_undo_restores_both_rims() {
        use scan_geom::hole_patch::{boundary_rims, preview};
        let mut store = SceneStore::new();
        let id = store.alloc_id();
        let mut state = AppStateSnapshot { project_epoch: 7, active_node: Some(id), ..Default::default() };
        let positions = vec![
            [0., 0., 0.], [2., 0., 0.], [2., 2., 0.], [0., 2., 0.],
            [0., 0., 3.], [2., 0., 3.], [2., 2., 3.], [0., 2., 3.],
        ];
        let quads = vec![[0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];
        let mesh = MeshBuffer { positions, quad_indices: Some(quads.clone()), revision: 3, ..Default::default() };
        state.scene.push(SceneNode {
            id, name: "Two holes".into(), kind: SceneNodeKind::Mesh, visible: true, locked: false,
            vertex_count: mesh.positions.len(), triangle_count: 8,
            transform: identity_mat4(), bounds_mm: compute_bounds(&mesh.positions),
        });
        let rims = boundary_rims(&mesh.positions, &mesh.indices, &quads);
        let patch = preview(&mesh.positions, &mesh.normals, &rims[1], 0.0).unwrap();
        let rim: Vec<_> = rims[1].vertices.iter().map(|&i| (i, mesh.positions[i as usize])).collect();
        store.meshes.insert(id, Arc::new(mesh));
        let cmd = |project_epoch, max_perimeter_mm| MeshCmd::FillSelectedHole {
            target: id, project_epoch, revision: 3, rim: rim.clone(), max_perimeter_mm,
            follow: 0.0, preview_center: patch.center,
        };
        let mut events = Vec::new();
        assert!(handle_mesh_cmd(&mut store, &mut state, &mut events, cmd(6, 9.0)).is_err());
        assert!(handle_mesh_cmd(&mut store, &mut state, &mut events, cmd(7, 7.0)).is_err());
        assert!(events.is_empty());
        assert!(store.meshes[&id].indices.is_empty());
        handle_mesh_cmd(&mut store, &mut state, &mut events, cmd(7, 9.0)).unwrap();
        let mesh = &store.meshes[&id];
        assert_eq!(mesh.indices, patch.triangles);
        assert_eq!(mesh.quad_indices.as_ref(), Some(&quads));
        assert_eq!(boundary_rims(&mesh.positions, &mesh.indices, &quads), rims[..1]);
        assert!(store.undo(&mut state, &mut events));
        let mesh = &store.meshes[&id];
        assert_eq!(boundary_rims(&mesh.positions, &mesh.indices, &quads), rims);
        assert!(store.redo(&mut state, &mut events));
        assert_eq!(store.meshes[&id].indices, patch.triangles);
    }
}

fn digest(bytes: &[u8]) -> [u8; 32] {
    Sha256::digest(bytes).into()
}

/// Resolve a fixed-resolution request into the actually used voxel size, reporting
/// clamp/experimental deviations instead of silently changing the resolution.
fn resolve_fixed_voxel(
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    voxel_mm: f32,
) -> NormalizedVoxel {
    let res = normalize_voxel_mm(voxel_mm);
    if res.clamped {
        push_log(
            state,
            events,
            LogLevel::Warn,
            format!(
                "Requested voxel resolution {:.2} mm outside supported {MIN_VOXEL_MM:.2}–{MAX_VOXEL_MM:.2} mm — using {:.2} mm",
                res.requested_mm, res.effective_mm
            ),
        );
    }
    if res.experimental {
        push_log(
            state,
            events,
            LogLevel::Warn,
            format!(
                "Voxel resolution {:.2} mm is experimental (< 0.10 mm): accuracy benefit and performance are not yet validated",
                res.effective_mm
            ),
        );
    }
    res
}

pub fn handle_mesh_cmd(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    cmd: MeshCmd,
) -> Result<(), String> {
    dispatch_mesh_job(store, state, events, cmd, None)
}

fn run_job(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    jobs: Option<&mut MeshJobRunner>,
    label: &str,
    compute: impl FnOnce(Arc<AtomicBool>, Arc<AtomicU8>) -> Result<MeshJobOutcome, MeshJobError> + Send + 'static,
) -> Result<(), String> {
    if let Some(jobs) = jobs {
        return jobs.start(label, compute);
    }
    match compute(Default::default(), Default::default()) {
        Ok(outcome) => { apply_mesh_job(store, state, events, outcome); Ok(()) }
        Err(MeshJobError::Cancelled) => Err("Cancelled".into()),
        Err(MeshJobError::Failed(error)) => Err(error),
    }
}

pub(crate) fn apply_mesh_job(
    store: &mut SceneStore, state: &mut AppStateSnapshot, events: &mut Vec<BackendEvent>,
    outcome: MeshJobOutcome,
) {
    let before = store.capture_snapshot(state, "Mesh processing");
    let log = match outcome {
        MeshJobOutcome::FuseCreated { mesh, resolution_mm, solid_mm3, log } => {
            let id = store.alloc_id();
            let suffix = if normalize_voxel_mm(resolution_mm).experimental { " exp" } else { "" };
            state.scene.push(SceneNode {
                id, name: solid_mm3.map_or_else(|| format!("Mesh_{} ({resolution_mm:.2}mm{suffix})", id.0),
                    |v| format!("Solid #{} · {v:.3} mm³", id.0)),
                kind: SceneNodeKind::Mesh, visible: true, locked: false,
                vertex_count: mesh.positions.len(), triangle_count: mesh.indices.len(),
                bounds_mm: compute_bounds(&mesh.positions), transform: identity_mat4(),
            });
            store.meshes.insert(id, Arc::new(mesh));
            state.active_node = Some(id);
            events.push(BackendEvent::NodeCreated(id));
            log
        }
        MeshJobOutcome::MeshReplaced { target, mesh, log } => {
            if let Some(n) = state.scene.iter_mut().find(|n| n.id == target) {
                n.vertex_count = mesh.positions.len();
                n.triangle_count = mesh.indices.len();
                n.bounds_mm = compute_bounds(&mesh.positions);
            }
            store.meshes.insert(target, Arc::new(mesh));
            events.push(BackendEvent::NodeUpdated(target));
            log
        }
    };
    store.push_undo(before, state);
    push_log(state, events, LogLevel::Info, log);
}

pub(crate) fn dispatch_mesh_job(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    cmd: MeshCmd,
    jobs: Option<&mut MeshJobRunner>,
) -> Result<(), String> {
    let mut precision = None;
    let mut features = None;
    let offline = |epoch| {
        if epoch != state.project_epoch || matches!(state.device.session_state, scan_api::ScanSessionState::Scanning | scan_api::ScanSessionState::Paused) {
            Err("Projekt gewechselt oder Scan aktiv".to_string())
        } else { Ok(()) }
    };
    let part_mesh = matches!(cmd, MeshCmd::PartMesh { .. });
    let main_only = matches!(cmd, MeshCmd::PartMesh { main_only: true, solid: false, .. });
    let mut require_solid = false;
    let mut rounding = 0.;
    let (cmd, hole_limit) = match cmd {
        MeshCmd::PartMesh { source, goals, topology, method, max_perimeter_mm, solid, .. } => {
            offline(state.project_epoch)?;
            if !store.input_allowed(state, source) || state.recording_raw
                || !state.scene.iter().any(|n| n.id == source && !n.locked && n.kind == SceneNodeKind::PointCloud)
                || store.clouds.get(&source).is_none_or(|c| c.selected.contains(&true)) {
                return Err("Sichtbare Punktwolke ohne Teilauswahl wählen".into());
            }
            if !(0.0..=50.).contains(&max_perimeter_mm) || (0..8).any(|k| !(0.0..=1.).contains(&goals.get(k))) {
                return Err("Ungültige Netzparameter".into());
            }
            require_solid = solid;
            rounding = 1. - goals.edge_sharpness;
            let topology = if solid { scan_api::MeshOutputTopology::Triangles } else { topology };
            (MeshCmd::GoalMesh { source, goals, topology: Some(topology), method: Some(method) }, Some(max_perimeter_mm))
        }
        MeshCmd::WithHoleLimit { max_perimeter_mm, command } => {
            offline(state.project_epoch)?;
            if !(0.0..=50.).contains(&max_perimeter_mm) || !matches!(*command,
                MeshCmd::GoalMesh { .. } | MeshCmd::FeatureMesh { .. } |
                MeshCmd::Precision { action: scan_api::PrecisionAction::Mesh, .. }) {
                return Err("Ungültiger Lochumfang oder Vernetzungsauftrag".into());
            }
            (*command, Some(max_perimeter_mm))
        }
        other => (other,None),
    };
    let cmd = match cmd {
        MeshCmd::SmoothFusion { .. } | MeshCmd::SolidCopy { .. } if state.recording_raw => {
            return Err("RAW-Aufnahme vor der Offline-Verarbeitung beenden".into());
        }
        MeshCmd::SmoothFusion { source, project_epoch, recipe, action } => {
            offline(project_epoch)?;
            return fusion::handle(store, state, events, source, recipe, action);
        }
        MeshCmd::SolidCopy { target, project_epoch, grid_mm, base_mm, trim_mm, keep, gap_mm, preserve, pca, end_arc } => {
            offline(project_epoch)?;
            let mut node = state.scene.iter().find(|n| n.id == target && !n.locked && n.visible
                && n.kind == SceneNodeKind::Mesh && state.active_node == Some(target))
                .ok_or("Sichtbares, entsperrtes Netz auswählen")?.clone();
            store.next_id.checked_add(1).ok_or("Node ID capacity exhausted")?;
            let source = store.meshes.get(&target).ok_or("Netz fehlt")?;
            let mut faces = source.indices.clone();
            if let Some(quads) = &source.quad_indices {
                for &[a,b,c,d] in quads { faces.extend([[a,b,c],[a,c,d]]); }
            }
            let settings = scan_geom::solid_copy::Settings { grid_mm, base_mm, trim_mm, keep, gap_mm, preserve, pca, end_arc };
            let ((positions,indices),report) = scan_geom::solid_copy::reconstruct(&source.positions,&faces,&settings)?;
            node.vertex_count = positions.len();
            node.triangle_count = indices.len();
            node.bounds_mm = compute_bounds(&positions);
            let mesh = Arc::new(MeshBuffer {
                normals: scan_geom::recompute_normals(&positions,&indices),
                uvs: compute_planar_uvs(&positions), colors_rgba: vec![[164,190,204,255];positions.len()],
                positions, indices, revision: 1, ..Default::default()
            });
            let before = store.capture_snapshot(state, "Körper als Kopie");
            let id = store.alloc_id();
            node.id = id;
            node.name = format!("{} · Körper {} (rekonstruiert)",node.name,id.0);
            store.meshes.insert(id,mesh);
            state.scene.iter_mut().find(|n| n.id == target).unwrap().visible = false;
            state.scene.push(node);
            state.active_node = Some(id);
            state.selected_archived_variant = None;
            state.selected_archive_detail = None;
            state.shading_mode = ShadingMode::Solid;
            store.push_undo(before,state);
            events.push(BackendEvent::NodeUpdated(target));
            events.push(BackendEvent::NodeCreated(id));
            push_log(state,events,LogLevel::Info,format!("Körper {} · {report}",id.0));
            return Ok(());
        }
        MeshCmd::RepairCopy { target, project_epoch } => {
            offline(project_epoch)?;
            let mut node = state.scene.iter().find(|n| n.id == target && !n.locked && n.visible
                && n.kind == SceneNodeKind::Mesh && state.active_node == Some(target))
                .ok_or("Sichtbares, entsperrtes Netz auswählen")?.clone();
            let mesh = store.meshes.get(&target).ok_or("Netz fehlt")?.clone();
            store.next_id.checked_add(1).ok_or("Node ID capacity exhausted")?;
            let before = store.capture_snapshot(state, "Reparaturkopie");
            let id = store.alloc_id();
            node.id = id;
            node.name = format!("{} · Reparatur {}",node.name,id.0);
            store.meshes.insert(id,mesh);
            state.scene.iter_mut().find(|n| n.id == target).unwrap().visible = false;
            state.scene.push(node);
            state.active_node = Some(id);
            state.selected_archived_variant = None;
            state.selected_archive_detail = None;
            state.shading_mode = ShadingMode::Solid;
            store.push_undo(before,state);
            events.push(BackendEvent::NodeUpdated(target));
            events.push(BackendEvent::NodeCreated(id));
            return Ok(());
        }
        MeshCmd::DetectFeatures { source, project_epoch } => {
            offline(project_epoch)?;
            if state.feature_maps.iter().any(|m| m.source == source) { return Err("Feature-Zuordnung bereits vorhanden".into()); }
            let cloud = store.clouds.get(&source).ok_or("Quellwolke fehlt")?;
            let map = super::features::detect(source, cloud)?;
            let before = store.capture_snapshot(state, "Features erkennen");
            state.feature_maps.push(Arc::new(map));
            store.push_undo(before, state);
            return Ok(());
        }
        MeshCmd::RemoveFeatures { source, project_epoch } => {
            offline(project_epoch)?;
            if !state.feature_maps.iter().any(|m| m.source == source) { return Err("Zuordnung fehlt".into()); }
            let before = store.capture_snapshot(state, "Feature-Zuordnung lösen");
            state.feature_maps.retain(|m| m.source != source);
            state.feature_meshes.retain(|m| m.recipe.source != source);
            store.push_undo(before, state);
            return Ok(());
        }
        MeshCmd::FeatureMesh { recipe, project_epoch } => {
            offline(project_epoch)?;
            let cloud = store.clouds.get(&recipe.source).ok_or("Quellwolke fehlt")?;
            job_checkpoint()?;
            features = Some(super::features::Plan::new(state,cloud,recipe)?);
            MeshCmd::GoalMesh { source: recipe.source, goals: scan_api::MeshGoals::METROLOGY,
                topology: Some(scan_api::MeshOutputTopology::Triangles), method: Some(scan_api::ReconstructionMethod::SurfaceNets) }
        }
        other => other,
    };
    match &cmd {
        MeshCmd::AnalyzeDeviation { mesh: target, .. } | MeshCmd::FillHoles { target, .. }
        | MeshCmd::FillSelectedHole { target, .. } | MeshCmd::SmoothMesh { target, .. }
        | MeshCmd::DecimateMesh { target, .. } | MeshCmd::ComputeTexture { target }
            if super::precision::protected(state, *target) => return Err(super::precision::LOCKED.into()),
        _ => {}
    }
    let cmd = if let MeshCmd::Precision { project_epoch, recipe, action } = cmd {
        use scan_api::PrecisionAction;
        if project_epoch != state.project_epoch || matches!(state.device.session_state, scan_api::ScanSessionState::Scanning | scan_api::ScanSessionState::Paused) {
            return Err("Präzision: Projekt gewechselt oder Scan aktiv".into());
        }
        if action == PrecisionAction::Preview { state.precision_preview = None; }
        job_checkpoint()?;
        let wall = super::precision::fit(store, state, recipe)?;
        if action == PrecisionAction::Preview {
            state.precision_preview = Some(wall.preview);
            return Ok(());
        }
        if !state.precision_preview.as_ref().is_some_and(|p| p.recipe == recipe && p.revision == wall.preview.revision) {
            return Err("Präzision: Vorschau zuerst aktualisieren".into());
        }
        if action == PrecisionAction::Save {
            let before = store.capture_snapshot(state, "Präzisionsrezept");
            state.precision_history.push(scan_api::PrecisionRevision { recipe, result: None });
            store.push_undo(before, state);
            return Ok(());
        }
        let source = wall.source;
        precision = Some(wall);
        MeshCmd::GoalMesh { source, goals: recipe.goals, topology: Some(recipe.topology), method: Some(recipe.method) }
    } else { cmd };
    match cmd {
        MeshCmd::Rebuild { project_epoch, expected, draft, action } => {
            offline(project_epoch)?;
            return super::parametric::rebuild(store, state, events, *expected, *draft, action);
        }
        MeshCmd::QualityMerge { source, tolerance_mm, seam } => {
            offline(state.project_epoch)?;
            return quality_merge::run(store, state, events, source, tolerance_mm, seam);
        }
        MeshCmd::CancelJob => return Err("No mesh job running".into()),
        MeshCmd::FusionCancel => super::fusion::cancel(store, state),
        MeshCmd::FusionPreview(r, stop) => return super::fusion::preview(store, state, r, stop),
        MeshCmd::FusionApply(r) => return super::fusion::apply(store, state, events, r, None),
        MeshCmd::FusionModel(r, rev) => return super::fusion::apply(store, state, events, r, Some(rev)),
        MeshCmd::WithHoleLimit { .. } | MeshCmd::PartMesh { .. } => unreachable!(),
        MeshCmd::SmoothFusion { .. } | MeshCmd::SolidCopy { .. } => unreachable!(),
        MeshCmd::RepairCopy { .. } | MeshCmd::Precision { .. } | MeshCmd::FeatureMesh { .. } | MeshCmd::DetectFeatures { .. } | MeshCmd::RemoveFeatures { .. } => unreachable!(),
        MeshCmd::DetachPrecision { project_epoch, index, expected } => {
            if state.project_epoch != project_epoch || state.precision_history.get(index) != Some(&expected) {
                return Err("Präzisionsrezept geändert".into());
            }
            let before = store.capture_snapshot(state, "Präzisionsrezept lösen");
            state.precision_history.remove(index);
            store.push_undo(before, state);
        }
        #[cfg(feature = "experimental-t14")]
        MeshCmd::ReconstructMeasured { raw, derived, mode, project_epoch, method } => {
            measured::reconstruct(store, state, events, &raw, &derived, mode, project_epoch, method)?;
        }
        #[cfg(not(feature = "experimental-t14"))]
        MeshCmd::ReconstructMeasured { .. } => return Err("Measured reconstruction unavailable in this build".into()),
        MeshCmd::SetResolution { mode } => {
            if let ResolutionMode::Adaptive { min_mm, max_mm } = mode {
                AdaptiveRange { min_mm, max_mm }.validate()?;
            }
            let description = mode.effective_description();
            #[cfg(feature = "experimental-t14")]
            let description = match mode {
                ResolutionMode::Adaptive { min_mm, max_mm } => match (AdaptiveRange { min_mm, max_mm }).two_level_mm() {
                    Ok((fine, coarse)) => format!("measured offline replay: {fine:.3}/{coarse:.3} mm (fine/coarse)"),
                    Err(err) => format!("measured offline replay not yet runnable: {err}"),
                },
                _ => description,
            };
            store.mesh_resolution = mode;
            state.mesh_resolution = mode;
            push_log(
                state,
                events,
                LogLevel::Info,
                format!("Mesh resolution mode set: {description}"),
            );
        }
        MeshCmd::FuseAndMesh { source, params } => {
            if super::fusion::recipe(store, source).is_some() {
                return Err("Fusionsmodell: Netz → Vernetzen verwendet die vollständige Oberfläche.".into());
            }
            let Some(cloud) = store.clouds.get(&source) else {
                return Err("Source node is not a point cloud".into());
            };
            if cloud.positions.is_empty() {
                return Err("Cannot mesh an empty point cloud".into());
            }

            // Adaptive reconstruction is not implemented yet: refuse explicitly instead
            // of silently degrading to a fixed resolution (research Stage 3 pending).
            let ResolutionMode::Fixed {
                voxel_mm: requested,
            } = params.resolution
            else {
                return Err(
                    "Adaptive resolution fusion is not implemented yet (research branch precision-adaptive-tsdf, Stage 3). Use fixed resolution.".into(),
                );
            };
            let res = resolve_fixed_voxel(state, events, requested);
            let voxel_mm = res.effective_mm;
            let cloud = Arc::clone(cloud);
            return run_job(store, state, events, jobs, "Fusing mesh", move |cancel, progress| {
            progress.store(2, Ordering::Relaxed);
            let pts64: Vec<[f64; 3]> = cloud
                .positions
                .iter()
                .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
                .collect();
            if cancel.load(Ordering::Relaxed) { return Err(MeshJobError::Cancelled); }
            progress.store(8, Ordering::Relaxed);
            let nrms64: Vec<[f64; 3]> = if cloud.normals.len() == cloud.positions.len() {
                cloud
                    .normals
                    .iter()
                    .map(|n| [n[0] as f64, n[1] as f64, n[2] as f64])
                    .collect()
            } else {
                multiscan::estimate_normals(&pts64, (voxel_mm * 3.0).max(2.0) as f64)
            };
            let cols: Vec<[u8; 3]> = cloud
                .colors_rgba
                .iter()
                .map(|c| [c[0], c[1], c[2]])
                .collect();

            let mut tsdf = TsdfVolume::new(voxel_mm);
            if cancel.load(Ordering::Relaxed) { return Err(MeshJobError::Cancelled); }
            let done = tsdf.integrate_points_with_progress(
                &pts64,
                &nrms64,
                if cols.len() == pts64.len() {
                    Some(&cols)
                } else {
                    None
                },
                &Pose3::identity(),
                &mut |i| {
                    progress.store((15 + 60 * i / pts64.len()) as u8, Ordering::Relaxed);
                    !cancel.load(Ordering::Relaxed)
                },
            );
            if !done || cancel.load(Ordering::Relaxed) { return Err(MeshJobError::Cancelled); }
            progress.store(78, Ordering::Relaxed);
            let mut extracted = tsdf.extract_mesh(0.5);
            if extracted.indices.is_empty() {
                return Err(MeshJobError::Failed(format!(
                    "TSDF Surface Nets produced 0 triangles at {voxel_mm:.2} mm voxel size — try coarser resolution"
                )));
            }
            if cancel.load(Ordering::Relaxed) { return Err(MeshJobError::Cancelled); }
            progress.store(84, Ordering::Relaxed);
            let solid_mm3 = if params.watertight {
                let report = scan_geom::solid::close(&extracted.vertices, &mut extracted.indices, 6.)
                    .map_err(MeshJobError::Failed)?;
                Some(report.volume_mm3)
            } else { None };
            let normals = scan_geom::recompute_normals(&extracted.vertices, &extracted.indices);
            let colors_rgba: Vec<[u8; 4]> = extracted
                .colors
                .into_iter()
                .map(|c| [c[0], c[1], c[2], 255])
                .collect();
            let uvs = compute_planar_uvs(&extracted.vertices);
            let vcount = extracted.vertices.len();
            let tcount = extracted.indices.len();
            Ok(MeshJobOutcome::FuseCreated {
                mesh: MeshBuffer {
                    positions: extracted.vertices,
                    normals,
                    colors_rgba,
                    uvs,
                    indices: extracted.indices,
                    quad_indices: None,
                    deviation_mm: None,
                    revision: 1,
                },
                resolution_mm: voxel_mm,
                solid_mm3,
                log: format!("Fused TSDF mesh: {vcount} verts, {tcount} tris ({voxel_mm:.2} mm)"),
            })
            });
        }
        MeshCmd::GoalMesh {
            source,
            goals,
            topology,
            method,
        } => {
            job_checkpoint()?;
            let cloud_positions: Option<Vec<[f32; 3]>> =
                // This copy belongs to the synchronous offline command.
                store.clouds.get(&source).map(|c| c.positions.clone());
            let started = std::time::Instant::now();
            if (0..scan_api::MeshGoals::AXIS_COUNT).any(|axis| !goals.get(axis).is_finite()) {
                return Err("Mesh goals must be finite".into());
            }
            let source_name = state
                .scene
                .iter()
                .find(|n| n.id == source)
                .map(|n| n.name.clone())
                .unwrap_or_else(|| format!("Node #{}", source.0));

            // 1. Extraction: retained scan-time TSDF volume (with edit mask) — or the
            //    documented point-cloud fallback for imported nodes without a volume.
            enum Source {
                Retained(scan_slam::TsdfMesh, f32),
                Fallback(scan_slam::TsdfMesh, f32),
            }
            let slam_topology = |t: scan_api::MeshOutputTopology| match t {
                scan_api::MeshOutputTopology::Triangles => scan_slam::MeshTopology::Triangles,
                scan_api::MeshOutputTopology::Quads => scan_slam::MeshTopology::Quads,
            };
            let slam_method = |m: scan_api::ReconstructionMethod| match m {
                scan_api::ReconstructionMethod::SurfaceNets => {
                    scan_slam::SurfaceMethod::SurfaceNets
                }
                scan_api::ReconstructionMethod::DualContouring => {
                    scan_slam::SurfaceMethod::DualContouring
                }
            };
            let topology_api = topology.unwrap_or(scan_api::MeshOutputTopology::Triangles);

            job_checkpoint()?;
            let sources = store.shared_sources(source);
            // Freeze the exact retained source bytes before extraction.  This is
            // intentionally not a later save-time view of mutable scene state.
            let frozen_sources = if sources.is_empty() {
                None
            } else {
                Some(
                    super::sources::freeze_sources(&sources)
                        .map_err(|e| format!("Freeze retained sources failed: {e}"))?,
                )
            };
            // Extraction and deviation must consume the decoded frozen snapshot,
            // never the mutable Arc<Mutex<TsdfVolume>> handles captured above.
            job_checkpoint()?;
            let frozen_decoded = frozen_sources
                .as_deref()
                .map(super::sources::decode_sources)
                .transpose()
                .map_err(|e| format!("Decode frozen retained sources failed: {e}"))?;
            job_checkpoint()?;
            let retained_sources = frozen_decoded.as_deref().unwrap_or(&[]);
            use super::sources::ArchiveInput;
            let archive_input = ArchiveInput::classify(retained_sources);
            let fusion = super::fusion::recipe(store, source);
            let src = if let Some(record) = fusion {
                let (mesh, voxel) = super::fusion::extract(retained_sources, record, slam_topology(topology_api))?;
                Source::Retained(mesh, voxel)
            } else if !retained_sources.is_empty() {
                let (mut mesh, voxel) = super::sources::extract_sources(
                    retained_sources,
                    &goals,
                    slam_topology(topology_api),
                    method,
                );
                if let ([base], Some(log), Some(cloud)) =
                    (retained_sources, store.timelines.get(&source), store.clouds.get(&source))
                    && base.original && base.origin == source
                {
                    let timeline = log.lock().map_err(|_| "Zeitleiste gesperrt")?.clone();
                    if crate::live::history::geometry(cloud) != timeline.geometry {
                        super::sources::clip_scan(&mut mesh, base, &timeline)?;
                    }
                }
                Source::Retained(mesh, voxel)
            } else if let Some(pts) = cloud_positions.as_ref() {
                if pts.is_empty() {
                    return Err("Source node is empty".into());
                }
                // Imported-cloud fallback uses the shared resolution domain selector.
                let voxel = if let Some(plan) = &features {
                    scan_api::resolution::normalize_voxel_mm(plan.1.import_mm).effective_mm
                } else if let Some(wall) = &precision {
                    scan_api::resolution::normalize_voxel_mm(wall.preview.recipe.import_mm).effective_mm
                } else { match store.mesh_resolution {
                    scan_api::ResolutionMode::Fixed { voxel_mm } => voxel_mm,
                    scan_api::ResolutionMode::Adaptive { max_mm, .. } => max_mm,
                }
                .max(0.2) };
                let recipe = scan_api::derive_mesh_recipe(&goals, voxel);
                let method_api = method.unwrap_or(recipe.method);
                let pts64: Vec<[f64; 3]> = pts
                    .iter()
                    .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
                    .collect();
                job_checkpoint()?;
                let nrms64 = match store.clouds.get(&source) {
                    Some(c) if c.normals.len() == pts.len() && c.normals.iter().all(|n| {
                        (0.99..=1.01).contains(&n.iter().map(|x| x*x).sum::<f32>())
                    }) => c.normals.iter().map(|n| n.map(f64::from)).collect(),
                    _ => multiscan::estimate_normals(&pts64, (voxel * 3.0).max(2.0) as f64),
                };
                job_checkpoint()?;
                let mut vol = scan_slam::TsdfVolume::new(voxel);
                vol.integrate_oriented_cloud(&pts64, &nrms64, None, 2.5)
                    .map_err(|error| format!("imported-cloud TSDF fusion rejected: {error}"))?;
                let opts = scan_slam::ExtractOptions {
                    min_weight: 1.,
                    // A cloud import has exactly one integration, not multiple scan frames.
                    min_obs_frames: 1,
                    min_component_faces: 0,
                    topology: slam_topology(topology_api),
                    method: slam_method(method_api),
                    edit_mask: None,
                };
                job_checkpoint()?;
                let mesh = vol.extract_mesh_opts(&opts);
                Source::Fallback(mesh, voxel)
            } else {
                return Err(
                    "Source node has neither a retained TSDF volume nor a point cloud".into(),
                );
            };
            job_checkpoint()?;
            let (mut extracted, voxel_mm, used_retained) = match src {
                Source::Retained(m, v) => (m, v, true),
                Source::Fallback(m, v) => (m, v, false),
            };
            if extracted.vertices.is_empty() {
                return Err("Extraction produced 0 vertices — scan may be too sparse".into());
            }
            let mut selection = None;
            if main_only {
                let parts = components::Components::measure(&extracted.indices, &extracted.quads);
                let total = extracted.face_count();
                parts.select_main(&mut extracted)?;
                selection = Some(format!("Hauptfläche: {} von {total} Flächen, {} getrennte Teile ausgelassen", parts.largest, parts.count - 1));
            }
            let mut recipe = if part_mesh {
                scan_api::derive_part_recipe(&goals, voxel_mm)
            } else {
                scan_api::derive_mesh_recipe(&goals, voxel_mm)
            };
            if let Some(limit) = hole_limit {
                recipe.hole_fill_max_perimeter_mm = limit;
            } else if features.is_some() || store.timelines.contains_key(&source) {
                // A scan cut is not an inferred hole. Filling needs an explicit limit.
                recipe.hole_fill_max_perimeter_mm = 0.;
            }
            if goals.burr_suppression == 0. {
                recipe.spike_max_pull_mm = 0.;
            }
            job_checkpoint()?;
            let extracted_at = started.elapsed();
            let method_api = if let Some(record) = fusion {
                recipe.hole_fill_max_perimeter_mm = hole_limit.unwrap_or(0.);
                recipe.min_weight = 1.;
                recipe.min_obs_frames = super::fusion::support(record)?;
                scan_api::ReconstructionMethod::SurfaceNets
            } else {
                method.unwrap_or(recipe.method)
            };
            recipe.method = method_api;

            // 2. Quality-adaptive repair on the extracted mesh (region classification,
            //    burr suppression, edge-preserving smoothing, edge sharpening).
            let quality: Vec<scan_geom::VertexQuality> = extracted
                .quality
                .iter()
                .zip(extracted.stats.iter())
                .map(|(q, s)| scan_geom::VertexQuality {
                    quality: *q,
                    residual: s.residual_ema,
                    view_diversity: s.view_diversity,
                })
                .collect();
            let mut rmesh = scan_geom::RepairMesh {
                positions: extracted.vertices,
                tri_faces: extracted.indices,
                quad_faces: extracted.quads,
                quality,
            };
            let mut repair_params = scan_geom::RepairParams {
                smooth_iterations_flat: recipe.smooth_iterations_flat,
                smooth_iterations_round: recipe.smooth_iterations_round,
                smooth_lambda: recipe.smooth_lambda,
                round_strength: recipe.round_strength,
                edge_angle_deg: recipe.edge_angle_deg,
                sharpen_iterations: recipe.sharpen_iterations,
                sharpen_max_snap_mm: recipe.sharpen_max_snap_mm,
                sharpen_snap_range_mm: (voxel_mm * 4.0).max(1.0),
                spike_sigma: recipe.spike_sigma,
                spike_abs_mm: recipe.spike_abs_mm,
                spike_max_pull_mm: recipe.spike_max_pull_mm,
                artifact_residual: recipe.artifact_residual,
                ..Default::default()
            };
            // The repair default adds two smoothing passes even when both
            // smoothing controls are off. Keep zero an actual opt-out.
            if recipe.smooth_iterations_flat == 0 && recipe.smooth_iterations_round == 0 {
                repair_params.artifact_extra_iterations = 0;
            }
            let budget_mm =
                voxel_mm * (0.25 + 1.75 * (1.0 - goals.dimensional_accuracy.clamp(0.0, 1.0)));
            let mut effective = recipe;
            // Do not collapse edges or fill by profile before the solid audit.
            if require_solid {
                // Repair changes positions, not edge incidence. Fail early on
                // non-manifold scans instead of running all surface retries.
                scan_geom::solid::preflight(&rmesh.positions, &rmesh.tri_faces)?;
                effective.decimate_keep_ratio = 1.;
                effective.hole_fill_max_perimeter_mm = 0.;
            }
            if features.is_some() {
                // Only feature interiors may move. Filling requires explicit opt-in.
                repair_params.smooth_iterations_flat = 0;
                repair_params.smooth_iterations_round = 0;
                repair_params.artifact_extra_iterations = 0;
                repair_params.spike_max_pull_mm = 0.;
                repair_params.sharpen_iterations = 0;
                effective.decimate_keep_ratio = 1.;
            }
            if !used_retained { effective.min_obs_frames = 1; effective.min_weight = 1.; }
            job_checkpoint()?;
            let mut safe = safety::run(&mut rmesh, effective, repair_params, budget_mm, hole_limit.is_some(), rounding, |reference, mesh| {
                job_checkpoint()?;
                if let Some(plan) = &features {
                    mesh.positions.clone_from(&reference.positions);
                    plan.apply(reference,mesh,&store.clouds[&source],voxel_mm,budget_mm)?;
                }
                if let Some(wall) = &precision {
                    wall.apply(reference, mesh, &store.clouds[&source], voxel_mm, budget_mm)?;
                }
                Ok(())
            })?;
            job_checkpoint()?;
            let solid_volume = if require_solid {
                let limit = recipe.hole_fill_max_perimeter_mm;
                let report = scan_geom::solid::close(&rmesh.positions, &mut rmesh.tri_faces, limit)?;
                safe.effective.hole_fill_max_perimeter_mm = limit;
                safe.holes = report.filled;
                safety::record(&mut safe.attempts, "solid", 0, &rmesh, limit, Ok(()));
                if let Some(audit) = safe.attempts.last_mut() {
                    audit.reason = format!("Solid · {:.6} mm³ · {} inferred patches", report.volume_mm3, report.filled);
                }
                Some(report.volume_mm3)
            } else { None };
            job_checkpoint()?;
            if part_mesh && !require_solid {
                let parts = components::Components::measure(&rmesh.tri_faces, &rmesh.quad_faces);
                if main_only && parts.count != 1 {
                    return Err("Nachbearbeitung trennt die Hauptfläche. Vereinfachung reduzieren.".into());
                }
                if let Some(first) = safe.attempts.first_mut() {
                    first.reason = selection.clone().unwrap_or_else(|| format!("{} Netzteile, größtes: {} Flächen",parts.count,parts.largest));
                }
            }
            let repaired_at = started.elapsed();
            let repair = safe.repair;
            let holes_filled = safe.holes;
            let decimated_to = safe.ratio;

            // 5. Normals + deviation against the original scan surface.
            job_checkpoint()?;
            let normals = scan_geom::recompute_normals_mixed(
                &rmesh.positions,
                &rmesh.tri_faces,
                &rmesh.quad_faces,
            );
            job_checkpoint()?;
            let deviation: Vec<f32> = if used_retained {
                let mut samples = Vec::with_capacity(rmesh.positions.len());
                for batch in rmesh.positions.chunks(4096) {
                    job_checkpoint()?;
                    samples.extend(batch.iter().map(|p| {
                        super::sources::sample_sources(retained_sources, *p).unwrap_or(f32::NAN)
                    }));
                }
                samples
            } else if let Some(pts) = cloud_positions.as_ref() {
                scan_geom::deviation_to_cloud(&rmesh.positions, &normals, pts)
            } else {
                vec![0.0; rmesh.positions.len()]
            };
            job_checkpoint()?;
            let mut dev_sorted: Vec<f32> = deviation
                .iter()
                .filter(|d| d.is_finite())
                .map(|d| d.abs())
                .collect();
            if std::env::var_os("SCAN_MESH_TIMING").is_some() {
                eprintln!(
                    "GoalMesh timings: extraction={:.3}s safety+repair={:.3}s normals+deviation={:.3}s total={:.3}s",
                    extracted_at.as_secs_f64(),
                    (repaired_at - extracted_at).as_secs_f64(),
                    (started.elapsed() - repaired_at).as_secs_f64(),
                    started.elapsed().as_secs_f64()
                );
            }
            dev_sorted.sort_unstable_by(f32::total_cmp);
            let dev_mean = dev_sorted.iter().sum::<f32>() / dev_sorted.len().max(1) as f32;
            let dev_rms = (dev_sorted.iter().map(|d| d * d).sum::<f32>()
                / dev_sorted.len().max(1) as f32)
                .sqrt();
            let dev_p95 = dev_sorted
                .get((dev_sorted.len() as f32 * 0.95) as usize)
                .copied()
                .unwrap_or(0.0);
            let dev_max = dev_sorted.last().copied().unwrap_or(0.0);

            // 6. Scene node + report.
            let colors_rgba: Vec<[u8; 4]> = extracted
                .colors
                .into_iter()
                .map(|c| [c[0], c[1], c[2], 255])
                .collect();
            let colors_rgba = if safe.effective.decimate_keep_ratio >= 0.999
                && colors_rgba.len() == rmesh.positions.len()
            {
                colors_rgba
            } else {
                vec![[204, 218, 234, 255]; rmesh.positions.len()]
            };
            let uvs = compute_planar_uvs(&rmesh.positions);
            let bounds = compute_bounds(&rmesh.positions);
            let vcount = rmesh.positions.len();
            let tcount = rmesh.tri_faces.len();
            let qcount = rmesh.quad_faces.len();

            // Validate an unpublished candidate before consuming IDs or state.
            let next_node = store.next_id.checked_add(1).ok_or("Node ID capacity exhausted")?;
            let next_iteration = store.iteration_seq.checked_add(1).ok_or("Iteration ID capacity exhausted")?;
            let mesh_id = scan_api::SceneNodeId(store.next_id);
            let result = Arc::new(MeshBuffer {
                positions: rmesh.positions,
                normals,
                colors_rgba,
                uvs,
                indices: rmesh.tri_faces,
                quad_indices: if qcount > 0 {
                    Some(rmesh.quad_faces)
                } else {
                    None
                },
                deviation_mm: Some(deviation),
                revision: 1,
            });
            let result_node = SceneNode {
                id: mesh_id,
                name: if let Some(volume) = solid_volume {
                    format!("Solid #{} · {volume:.3} mm³", mesh_id.0)
                } else { format!(
                    "Mesh_Ziel_{:02} ({}/{}, {:.2}mm)",
                    mesh_id.0,
                    match method_api {
                        scan_api::ReconstructionMethod::SurfaceNets => "SN",
                        scan_api::ReconstructionMethod::DualContouring => "DC",
                    },
                    match topology_api {
                        scan_api::MeshOutputTopology::Triangles => "Tri",
                        scan_api::MeshOutputTopology::Quads => "Quad",
                    },
                    voxel_mm
                ) },
                kind: SceneNodeKind::Mesh,
                visible: true,
                locked: false,
                vertex_count: vcount,
                triangle_count: tcount + qcount,
                bounds_mm: bounds,
                transform: identity_mat4(),
            };
            let report = scan_api::MeshQualityReport {
                requested_goals: goals,
                requested_recipe: Some(recipe),
                effective_recipe: Some(safe.effective),
                safety_attempts: safe.attempts,
                deviation_observed_count: dev_sorted.len(),
                deviation_unknown_count: vcount - dev_sorted.len(),
                source_name,
                used_retained_volume: used_retained && archive_input == Some(ArchiveInput::Original),
                method: method_api,
                topology: topology_api,
                voxel_mm,
                vertex_count: vcount,
                triangle_count: tcount,
                quad_count: qcount,
                flat_count: repair.flat_count,
                round_count: repair.round_count,
                edge_count: repair.edge_count,
                artifact_count: repair.artifact_count,
                spikes_suppressed: repair.spikes_suppressed,
                holes_filled,
                edge_dihedral_deg: repair.edge_dihedral_deg,
                deviation_mean_mm: dev_mean,
                deviation_rms_mm: dev_rms,
                deviation_p95_mm: dev_p95,
                deviation_max_mm: dev_max,
                decimated_to_ratio: decimated_to,
            };

            // Rich retained-source variants are owned by their result mesh so
            // deleting the source cannot discard a surviving archive. Point
            // fallback remains honestly legacy/unarchived.
            job_checkpoint()?;
            let detail = if let Some(input) = archive_input {
                let frozen_sources: Arc<[u8]> =
                    Arc::from(frozen_sources.ok_or("Archive candidate has no retained snapshot")?);
                let parameters = archive_codec::parameters(
                    &report,
                    &repair_params,
                    safe.applied_repair.as_ref(),
                    &safe.repair_attempts,
                    budget_mm,
                )
                .encode();
                let report_bytes = archive_codec::report(&report).encode();
                let detail = scan_io::project::ProjectIterationDetail {
                    version: 2,
                    result_node_id: mesh_id.0,
                    source_node_id: source.0,
                    source_revision: store.clouds.get(&source).map(|cloud| cloud.revision),
                    algorithm_version: input.algorithm().into(),
                    input_sha256: digest(&frozen_sources),
                    parameter_sha256: digest(&parameters),
                    result_sha256: scan_io::variant_result::ResultMesh {
                        positions: &result.positions,
                        normals: &result.normals,
                        triangles: &result.indices,
                        quads: result.quad_indices.as_deref().unwrap_or(&[]),
                        deviation: result.deviation_mm.as_deref(),
                    }
                    .digest()
                    .map_err(|e| format!("Archive candidate result invalid: {e}"))?,
                    frozen_sources,
                    parameters,
                    report: report_bytes,
                };
                job_checkpoint()?;
                detail.validate().map_err(|e| format!("Archive candidate is not representable: {e}"))?;
                u32::try_from(vcount)
                    .map_err(|_| "Archive candidate vertex count exceeds project format")?;
                u32::try_from(tcount + qcount)
                    .map_err(|_| "Archive candidate face count exceeds project format")?;
                Some(detail)
            } else {
                None
            };
            // All fallible archive checks have succeeded; publish atomically.
            let iteration = scan_io::project::ProjectIteration {
                id: next_iteration,
                created_us: scan_driver::monotonic_us(),
                algorithm: format!("goal-mesh/1:{method_api:?}:{topology_api:?}{}", if require_solid { ":solid/1" } else if main_only { ":main/1" } else if features.is_some() { ":features/1" } else if precision.is_some() { ":precision/1" } else { "" }),
                calibration_ref: "unknown (not bound to retained TSDF)".into(),
                source_raw: None,
                goals: [goals.edge_sharpness, goals.surface_smoothness, goals.burr_suppression,
                    goals.detail_preservation, goals.dimensional_accuracy, goals.roundness,
                    goals.contour_closing, goals.simplification],
                vertex_count: vcount as u32, face_count: (tcount + qcount) as u32,
                deviation_rms_mm: dev_rms, edge_dihedral_deg: repair.edge_dihedral_deg, detail,
            };
            job_checkpoint()?;
            let selected_detail = archive_codec::selected_detail(&iteration)?;
            let before = store.capture_snapshot(state, "Goal Mesh");
            job_checkpoint()?;
            if part_mesh {
                state.parametric.push(scan_api::ParametricMesh {
                    pending_merge: None,
                    paint: Default::default(),
                    direct: false, import_mm: retained_sources.is_empty().then_some(voxel_mm),
                    target: mesh_id, version: next_iteration, source, goals,
                    method: method_api, topology: topology_api,
                    max_perimeter_mm: hole_limit.unwrap_or(0.), solid: require_solid, main_only,
                    fusion: super::parametric::upstream(store, state, source), enabled: true,
                });
            }
            if let Some(plan) = features {
                state.feature_meshes.push(scan_api::FeatureMesh { recipe: plan.1, result: mesh_id });
            }
            if let Some(wall) = precision {
                state.precision_history.push(scan_api::PrecisionRevision { recipe: wall.preview.recipe, result: Some(mesh_id) });
                state.precision_preview = None;
            }
            store.next_id = next_node;
            store.meshes.insert(mesh_id, result);
            state.scene.push(result_node);
            state.active_node = Some(mesh_id);
            state.shading_mode = ShadingMode::DeviationHeatmap;
            state.mesh_report = Some(report.clone());
            state.mesh_report_node = Some(mesh_id);
            state.selected_archived_variant = iteration.detail.as_ref().map(|_| scan_api::ArchivedVariantSelection {
                project_epoch: state.project_epoch, result_node: mesh_id, iteration_id: next_iteration,
            });
            state.selected_archive_detail = selected_detail;
            events.push(BackendEvent::NodeCreated(mesh_id));
            store.iteration_seq = next_iteration;
            if part_mesh && !require_solid && let Some(first) = report.safety_attempts.first() {
                push_log(state, events, LogLevel::Info, first.reason.clone());
            }
            for attempt in report.safety_attempts.iter().filter(|a| !a.accepted) {
                push_log(
                    state,
                    events,
                    LogLevel::Warn,
                    format!(
                        "Automatischer Abstrich: {} Versuch {} verworfen: {}",
                        attempt.stage,
                        attempt.attempt + 1,
                        attempt.reason
                    ),
                );
            }
            store
                .iterations
                .entry(if iteration.detail.is_some() { mesh_id } else { source })
                .or_default()
                .push(iteration);
            if let Some(detail) = store
                .iterations
                .get(&mesh_id)
                .and_then(|v| v.last())
                .and_then(|r| r.detail.as_ref())
            {
                state
                    .archived_variants
                    .push(scan_api::ArchivedVariantSummary {
                        iteration_id: store.iteration_seq,
                        result_node: mesh_id,
                        source_node: source,
                        input_sha256: detail.input_sha256,
                        voxel_mm,
                        observed_count: report.deviation_observed_count,
                        unknown_count: report.deviation_unknown_count,
                        deviation_rms_mm: report.deviation_rms_mm,
                    });
            }
            store.push_undo(before, state);
            push_log(
                state,
                events,
                LogLevel::Info,
                format!(
                    "Zielgerichtet rekonstruiert ({}): {} V, {} Gesichter | Ecken {}° | Abw. RMS {:.3} mm",
                    if used_retained && sources.iter().all(|s| s.original) {
                        "TSDF-Volume"
                    } else if used_retained {
                        "Abgeleitetes TSDF oder Mischquelle (keine Originalmessreferenz)"
                    } else {
                        "Punktwolke"
                    },
                    vcount,
                    tcount + qcount,
                    repair.edge_dihedral_deg,
                    dev_rms
                ),
            );
        }
        MeshCmd::AnalyzeDeviation {
            mesh: mesh_id,
            reference,
        } => {
            store.require_editable_result(mesh_id)?;
            let sources = store.shared_sources(reference);
            let Some(mesh_arc) = store.meshes.get_mut(&mesh_id) else {
                return Err("Target node is not a mesh".into());
            };
            let mesh = Arc::make_mut(mesh_arc);
            let normals = if mesh.normals.len() == mesh.positions.len() {
                mesh.normals.clone()
            } else {
                scan_geom::recompute_normals_mixed(
                    &mesh.positions,
                    &mesh.indices,
                    mesh.quad_indices.as_deref().unwrap_or(&[]),
                )
            };
            let deviation: Vec<f32> = if !sources.is_empty() {
                mesh.positions
                    .iter()
                    .map(|p| super::sources::sample_sources(&sources, *p).unwrap_or(f32::NAN))
                    .collect()
            } else if let Some(cloud) = store.clouds.get(&reference) {
                scan_geom::deviation_to_cloud(&mesh.positions, &normals, &cloud.positions)
            } else {
                return Err("Reference node has neither a TSDF volume nor a point cloud".into());
            };
            let dev_rms = (deviation.iter().map(|d| d * d).sum::<f32>()
                / deviation.len().max(1) as f32)
                .sqrt();
            mesh.deviation_mm = Some(deviation);
            mesh.revision += 1;
            state.shading_mode = ShadingMode::DeviationHeatmap;
            if state.mesh_report_node == Some(mesh_id)
                && let Some(rep) = state.mesh_report.as_mut() {
                let mut sorted = mesh.deviation_mm.clone().unwrap_or_default();
                sorted
                    .sort_unstable_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
                rep.deviation_rms_mm = dev_rms;
                rep.deviation_max_mm = sorted.last().copied().unwrap_or(0.0);
            }
            events.push(BackendEvent::NodeUpdated(mesh_id));
            push_log(
                state,
                events,
                LogLevel::Info,
                format!("Abweichungsanalyse aktualisiert (RMS {dev_rms:.3} mm)"),
            );
        }
        MeshCmd::FillHoles { target, params } => {
            store.require_editable_result(target)?;
            offline(state.project_epoch)?;
            // Batch commands explicitly identify their target; only picked previews depend on selection.
            if !(0.1..=2000.).contains(&params.max_perimeter_mm)
                || !state.scene.iter().any(|n| n.id == target && n.visible && !n.locked) {
                return Err("Lochumfang oder Netzauswahl ungültig".into());
            }
            let mut mesh = store.meshes.get(&target).ok_or("Netz fehlt")?.as_ref().clone();
            let quads = mesh.quad_indices.as_deref().unwrap_or(&[]);
            let added = holes::fill(&mut mesh.positions, &mut mesh.indices, quads,
                params.max_perimeter_mm, params.curvature_continuous);
            if added == 0 {
                push_log(state, events, LogLevel::Info,"Keine geeigneten Lücken innerhalb des Umfangs gefunden");
                return Ok(());
            }
            mesh.normals = scan_geom::recompute_normals_mixed(&mesh.positions, &mesh.indices,quads);
            if !mesh.colors_rgba.is_empty() && mesh.colors_rgba.len() < mesh.positions.len() {
                mesh.colors_rgba
                    .resize(mesh.positions.len(), [204, 218, 234, 255]);
            }
            if !mesh.uvs.is_empty() { mesh.uvs.resize(mesh.positions.len(),[0.;2]); }
            mesh.revision = mesh.revision.checked_add(1).ok_or("Mesh revision exhausted")?;
            mesh.deviation_mm = None;
            let before = store.capture_snapshot(state,"Löcher automatisch schließen");
            if let Some(n) = state.scene.iter_mut().find(|n| n.id == target) {
                n.vertex_count = mesh.positions.len();
                n.triangle_count = mesh.indices.len()+2*quads.len();
                n.bounds_mm = compute_bounds(&mesh.positions);
            }
            store.meshes.insert(target,Arc::new(mesh));
            if state.mesh_report_node == Some(target) {
                state.mesh_report_node = None;
                state.mesh_report = None;
            }
            if state.active_node == Some(target) && state.shading_mode == ShadingMode::DeviationHeatmap { state.shading_mode = ShadingMode::Solid; }
            store.push_undo(before,state);
            events.push(BackendEvent::NodeUpdated(target));
            push_log(
                state,
                events,
                LogLevel::Info,
                format!("{added} Lücken geschlossen · ergänzte Flächen sind geschätzt"),
            );
        }
        MeshCmd::FillSelectedHole {
            target, project_epoch, revision, rim, max_perimeter_mm, follow, preview_center,
        } => {
            use scan_geom::hole_patch;
            store.require_editable_result(target)?;
            offline(project_epoch)?;
            if project_epoch != state.project_epoch
                || state.active_node != Some(target)
                || !state.scene.iter().any(|n| n.id == target && n.visible && !n.locked)
                || state.device.session_state == scan_api::ScanSessionState::Scanning
            {
                return Err("Lochvorschau ist nicht mehr aktuell oder das Netz ist gesperrt.".into());
            }
            if !(3..=1024).contains(&rim.len()) || !(0.0..=2000.0).contains(&max_perimeter_mm) {
                return Err("Ungültiger Lochrand oder maximaler Umfang.".into());
            }
            let mesh = store.meshes.get(&target).ok_or("Kein Netz ausgewählt.")?;
            if mesh.revision != revision || rim.iter().any(|(i, p)| mesh.positions.get(*i as usize) != Some(p)) {
                return Err("Netz geändert. Lochrand bitte erneut auswählen.".into());
            }
            let quads = mesh.quad_indices.as_deref().unwrap_or(&[]);
            let found = hole_patch::boundary_rims(&mesh.positions, &mesh.indices, quads)
                .into_iter().find(|r| r.perimeter_mm <= f64::from(max_perimeter_mm)
                    && r.vertices.iter().copied().eq(rim.iter().map(|(i, _)| *i)))
                .ok_or("Lochrand ist nicht mehr offen oder liegt über dem maximalen Umfang.")?;
            let patch = hole_patch::preview(&mesh.positions, &mesh.normals, &found, follow)?;
            if patch.center != preview_center || !hole_patch::compatible(&found, &patch, &mesh.indices, quads) {
                return Err("Lochvorschau passt nicht mehr zur Geometrie.".into());
            }
            let mut points = mesh.positions.clone();
            points.extend(patch.center);
            if holes::collides(&points, &mesh.indices, quads, &patch.triangles) {
                return Err("Füllfläche schneidet das Netz. Loch bleibt offen.".into());
            }
            let next_revision = revision.checked_add(1).ok_or("Mesh revision exhausted")?;
            let before = store.capture_snapshot(state, "Loch füllen");
            let mesh = Arc::make_mut(store.meshes.get_mut(&target).unwrap());
            if let Some(center) = patch.center {
                let count = mesh.positions.len();
                if mesh.colors_rgba.len() == count {
                    let color = std::array::from_fn(|k| (found.vertices.iter()
                        .map(|&i| u32::from(mesh.colors_rgba[i as usize][k])).sum::<u32>()
                        / found.vertices.len() as u32) as u8);
                    mesh.colors_rgba.push(color);
                }
                if mesh.uvs.len() == count {
                    let uv = std::array::from_fn(|k| found.vertices.iter()
                        .map(|&i| mesh.uvs[i as usize][k]).sum::<f32>() / found.vertices.len() as f32);
                    mesh.uvs.push(uv);
                }
                mesh.positions.push(center);
            }
            mesh.indices.extend(patch.triangles);
            let quads = mesh.quad_indices.as_deref().unwrap_or(&[]);
            mesh.normals = scan_geom::recompute_normals_mixed(&mesh.positions, &mesh.indices, quads);
            mesh.deviation_mm = None;
            mesh.revision = next_revision;
            if let Some(node) = state.scene.iter_mut().find(|n| n.id == target) {
                node.vertex_count = mesh.positions.len();
                node.triangle_count = mesh.indices.len() + 2 * quads.len();
                node.bounds_mm = super::compute_bounds(&mesh.positions);
            }
            if state.mesh_report_node == Some(target) {
                state.mesh_report = None;
                state.mesh_report_node = None;
                if state.shading_mode == ShadingMode::DeviationHeatmap {
                    state.shading_mode = ShadingMode::Solid;
                }
            }
            store.push_undo(before, state);
            events.push(BackendEvent::NodeUpdated(target));
            push_log(state, events, LogLevel::Info, "Ausgewähltes Loch gefüllt");
        }
        MeshCmd::SmoothMesh { target, .. } | MeshCmd::DecimateMesh { target, .. } => {
            store.require_editable_result(target)?;
            let input = store.meshes.get(&target).ok_or("Target node is not a mesh")?.clone();
            let revision = input.revision.checked_add(1).ok_or("Mesh revision exhausted")?;
            let label = if matches!(cmd, MeshCmd::SmoothMesh { .. }) {
                "Smoothing mesh"
            } else {
                "Decimating mesh"
            };
            return run_job(store, state, events, jobs, label, move |cancel, progress| {
                if cancel.load(Ordering::Relaxed) { return Err(MeshJobError::Cancelled); }
                progress.store(5, Ordering::Relaxed);
                let (mut mesh, log) = match cmd {
                    MeshCmd::SmoothMesh { iterations, lambda, .. } => {
                        let mut mesh = (*input).clone();
                        scan_geom::taubin_smooth(&mut mesh.positions, &mesh.indices, iterations, lambda, -(lambda + 0.03));
                        mesh.deviation_mm = None;
                        (mesh, format!("Taubin smoothed mesh ({iterations} iters, λ={lambda:.2})"))
                    }
                    MeshCmd::DecimateMesh { params, .. } => {
                        let (positions, indices) = scan_geom::decimate_qem(&input.positions, &input.indices, params.keep_ratio);
                        let log = format!("QEM decimated mesh: {} -> {} tris", input.indices.len(), indices.len());
                        let uvs = compute_planar_uvs(&positions);
                        (MeshBuffer { positions, indices, uvs, ..Default::default() }, log)
                    }
                    _ => unreachable!(),
                };
                if cancel.load(Ordering::Relaxed) { return Err(MeshJobError::Cancelled); }
                progress.store(75, Ordering::Relaxed);
                mesh.normals = scan_geom::recompute_normals(&mesh.positions, &mesh.indices);
                mesh.revision = revision;
                Ok(MeshJobOutcome::MeshReplaced { target, mesh, log })
            });
        }
        MeshCmd::ComputeTexture { target } => {
            let Some(mesh_arc) = store.meshes.get_mut(&target) else {
                return Err("Target node is not a mesh".into());
            };
            let mesh = Arc::make_mut(mesh_arc);
            mesh.uvs = compute_planar_uvs(&mesh.positions);
            mesh.revision += 1;
            state.shading_mode = ShadingMode::Textured;
            events.push(BackendEvent::NodeUpdated(target));
            push_log(
                state,
                events,
                LogLevel::Info,
                "Computed UV coordinates on mesh",
            );
        }
    }
    Ok(())
}
