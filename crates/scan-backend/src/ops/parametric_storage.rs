//! Versioned records in RAPTBR01. Only AppStateSnapshot owns the live recipes;
//! epoch and buffer revisions are session-local and never trusted from disk.
use super::{AppStateSnapshot, SceneNodeId, SceneSnapshot, SceneStore};
use scan_api::{
    FusionRequest, MeshGoals, MeshOutputTopology, ParametricMesh, ReconstructionMethod,
};
use scan_io::project::{ProjectNode, ProjectNodeKind};
use std::{
    collections::{HashMap, HashSet},
    sync::Arc,
};

const MAGIC: &[u8] = b"RAPTPM01";
// V2 adds an optional radius and two independent rejection switches.
type Integration = (u64, usize, f32, f32, u16, bool, f32, bool, bool, bool, bool, Option<(f32, bool, bool, bool, bool)>);
// target, version, source, goals, dual, quads, perimeter, solid, main_only, fusion, enabled, direct, import_mm
type Stroke = (bool, f32, Vec<([f32; 3], [f32; 3])>);
type Layers = (u8, Vec<(String, bool, Vec<Stroke>, Option<f32>)>);
type Recipe = (
    u64,
    u64,
    u64,
    [f32; 8],
    bool,
    bool,
    f32,
    bool,
    bool,
    Option<Integration>,
    bool,
    bool,
    Option<f32>,
    Layers,
    bool,
);

fn validate(records: &[ParametricMesh], nodes: &[ProjectNode]) -> Result<(), String> {
    if records.is_empty() {
        return Ok(());
    }
    let meshes: HashSet<_> = nodes
        .iter()
        .filter(|n| n.kind == ProjectNodeKind::Mesh)
        .map(|n| n.id)
        .collect();
    let mut seen = HashSet::new();
    for r in records {
        if !meshes.contains(&r.target.0)
            || !r.paint.valid()
            || !seen.insert(r.target)
            || r.target == r.source
            || r.import_mm.is_some_and(|mm| {
                !mm.is_finite() || mm < 0.2 || scan_api::normalize_voxel_mm(mm).clamped
            })
            || (r.direct && r.fusion.is_none())
            || !(0.0..=50.).contains(&r.max_perimeter_mm)
            || (0..8).any(|i| !(0.0..=1.).contains(&r.goals.get(i)))
        {
            return Err("Invalid or duplicate parametric mesh".into());
        }
        if let Some(f) = r.fusion
            && (f.source == r.source
                || f.source == r.target
                || !f.voxel.is_finite()
                || scan_api::normalize_voxel_mm(f.voxel).clamped
                || !(0.5..=8.).contains(&(f.band / f.voxel))
                || f.support == 0
                || (f.local_normals && f.cursor == 0)
                || f.v2.is_some_and(|v| f.cursor < 2 || !v.valid_for(f.voxel))
                || !(f.raster == 0. || (f.voxel..=50.).contains(&f.raster)))
        {
            return Err("Invalid parametric fusion".into());
        }
    }
    Ok(())
}

pub(super) fn append(
    branches: &mut Vec<Arc<[u8]>>,
    state: &AppStateSnapshot,
    nodes: &[ProjectNode],
) -> Result<(), String> {
    validate(&state.parametric, nodes)?;
    for r in &state.parametric {
        let recipe: Recipe = (
            r.target.0,
            r.version,
            r.source.0,
            std::array::from_fn(|i| r.goals.get(i)),
            r.method == ReconstructionMethod::DualContouring,
            r.topology == MeshOutputTopology::Quads,
            r.max_perimeter_mm,
            r.solid,
            r.main_only,
            r.fusion.map(|f| {
                (
                    f.source.0,
                    f.cursor,
                    f.voxel,
                    f.band,
                    f.support,
                    f.filter,
                    f.raster,
                    f.optimize,
                    f.robust,
                    f.balance,
                    f.local_normals,
                    f.v2.map(|v| (v.radius_mm, v.isolated, v.outliers, v.ultra, v.supported)),
                )
            }),
            r.enabled,
            r.direct,
            r.import_mm,
            (
                r.paint.iterations,
                r.paint
                    .regions
                    .iter()
                    .map(|r| {
                        (
                            r.name.clone(),
                            r.protect,
                            r.strokes
                                .iter()
                                .map(|s| (s.erase, s.radius_mm, s.samples.clone()))
                                .collect(),
                            r.detail_mm,
                        )
                    })
                    .collect(),
            ),
            r.pending_merge.is_some(),
        );
        let mut bytes = MAGIC.to_vec();
        serde_json::to_writer(&mut bytes, &recipe).map_err(|e| e.to_string())?;
        branches.push(bytes.into());
    }
    Ok(())
}

pub(super) fn take(
    branches: &mut Vec<Arc<[u8]>>,
    nodes: &[ProjectNode],
) -> Result<Vec<ParametricMesh>, String> {
    let mut records = Vec::new();
    for data in branches.iter().filter_map(|b| b.strip_prefix(MAGIC)) {
        // Original records predate local normals (10) or V2 (11).
        let mut recipe: serde_json::Value =
            serde_json::from_slice(data).map_err(|e| format!("Invalid parametric mesh: {e}"))?;
        if let Some(fields) = recipe.get_mut(9).and_then(serde_json::Value::as_array_mut) {
            if fields.len() == 10 {
                fields.push(serde_json::Value::Bool(false));
            }
            if fields.len() == 11 {
                fields.push(serde_json::Value::Null);
            }
            // Preserve old V2 and Ultra settings; missing switches stay off.
            if let Some(v2) = fields.get_mut(11).and_then(serde_json::Value::as_array_mut)
                && (3..=4).contains(&v2.len())
            {
                v2.resize(5, serde_json::Value::Bool(false));
            }
        }
        if let Some(fields) = recipe.as_array_mut()
            && fields.len() == 13
        {
            fields.push(serde_json::json!([0, []]));
        }
        if let Some(fields) = recipe.as_array_mut()
            && fields.len() == 14
        {
            fields.push(serde_json::Value::Bool(false));
        }
        if let Some(layers) = recipe
            .pointer_mut("/13/1")
            .and_then(serde_json::Value::as_array_mut)
        {
            for layer in layers {
                if let Some(parts) = layer.as_array_mut()
                    && parts.len() == 3
                {
                    parts.push(serde_json::Value::Null);
                }
            }
        }
        let (
            target,
            version,
            source,
            axes,
            dual,
            quads,
            max_perimeter_mm,
            solid,
            main_only,
            integration,
            enabled,
            direct,
            import_mm,
            (iterations, layers),
            pending_merge,
        ): Recipe =
            serde_json::from_value(recipe).map_err(|e| format!("Invalid parametric mesh: {e}"))?;
        let mut goals = MeshGoals::default();
        for (i, x) in axes.into_iter().enumerate() {
            if !(0.0..=1.).contains(&x) {
                return Err("Invalid mesh goal".into());
            }
            goals.set(i, x);
        }
        let fusion = integration.map(
            |(
                source,
                cursor,
                voxel,
                band,
                support,
                filter,
                raster,
                optimize,
                robust,
                balance,
                local_normals,
                v2,
            )| {
                FusionRequest {
                    source: SceneNodeId(source),
                    epoch: 0,
                    revision: 0,
                    cursor,
                    voxel,
                    band,
                    support,
                    filter,
                    raster,
                    optimize,
                    robust,
                    balance,
                    local_normals,
                    v2: v2.map(|(radius_mm, isolated, outliers, ultra, supported)| scan_api::FusionV2 {
                        radius_mm, isolated, outliers, ultra, supported,
                    }),
                }
            },
        );
        records.push(ParametricMesh {
            pending_merge: pending_merge.then_some(0),
            paint: scan_api::PaintPlan {
                iterations,
                regions: layers
                    .into_iter()
                    .map(
                        |(name, protect, strokes, detail_mm)| scan_api::PaintRegion {
                            detail_mm,
                            name,
                            protect,
                            strokes: strokes
                                .into_iter()
                                .map(|(erase, radius_mm, samples)| scan_api::PaintStroke {
                                    erase,
                                    radius_mm,
                                    samples,
                                })
                                .collect(),
                        },
                    )
                    .collect(),
            },
            direct,
            import_mm,
            target: SceneNodeId(target),
            version,
            source: SceneNodeId(source),
            goals,
            method: if dual {
                ReconstructionMethod::DualContouring
            } else {
                ReconstructionMethod::SurfaceNets
            },
            topology: if quads {
                MeshOutputTopology::Quads
            } else {
                MeshOutputTopology::Triangles
            },
            max_perimeter_mm,
            solid,
            main_only,
            fusion,
            enabled,
        });
    }
    validate(&records, nodes)?;
    branches.retain(|b| !b.starts_with(MAGIC));
    Ok(records)
}

pub(super) fn rebind(store: &SceneStore, state: &mut AppStateSnapshot) {
    for r in &mut state.parametric {
        r.enabled &= store
            .clouds
            .get(&r.source)
            .is_some_and(|c| !c.positions.is_empty());
        if r.pending_merge.is_some() {
            r.pending_merge = state
                .merges
                .iter()
                .find(|m| m.target == r.source)
                .map(|m| m.revision);
            r.enabled &= r.pending_merge.is_some() && r.fusion.is_none();
        }
        if let Some(f) = &mut r.fusion {
            f.epoch = state.project_epoch;
            let Some(cloud) = store.clouds.get(&f.source) else {
                r.enabled = false;
                continue;
            };
            f.revision = cloud.revision;
            r.enabled &= if f.cursor == 0 {
                store.oriented_import(f.source)
            } else {
                store
                    .timelines
                    .get(&f.source)
                    .is_some_and(|log| log.lock().is_ok_and(|t| t.cursor == f.cursor))
            };
        }
    }
}

pub(super) fn invalidate(store: &SceneStore, state: &mut AppStateSnapshot, before: &SceneSnapshot) {
    if state.parametric.is_empty() {
        return;
    }
    let prior: HashMap<_, _> = before.parametric.iter().map(|r| (r.target, r)).collect();
    let mut changed = HashMap::new();
    for r in &mut state.parametric {
        if !r.enabled || prior.get(&r.target).copied() != Some(&*r) {
            continue;
        }
        let mesh_changed = before
            .meshes
            .get(&r.target)
            .zip(store.meshes.get(&r.target))
            .is_none_or(|(a, b)| !Arc::ptr_eq(a, b));
        // Selection updates also clone the cloud and advance the render revision.
        // Compare geometry only for those candidates, once per shared input.
        let source_changed = changed.entry(r.source).or_insert_with(|| {
            before
                .clouds
                .get(&r.source)
                .zip(store.clouds.get(&r.source))
                .is_none_or(|(a, b)| {
                    !Arc::ptr_eq(a, b)
                        && (a.selected == b.selected
                            || a.positions != b.positions
                            || a.normals != b.normals
                            || a.colors_rgba != b.colors_rgba
                            || a.point_spacing_mm != b.point_spacing_mm
                            || a.quality != b.quality)
                })
        });
        if mesh_changed || *source_changed {
            r.enabled = false;
            state.rebuild_preview = None;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::{tests::make_cloud_node, *};
    use scan_api::{
        FusionRequest, MeshGoals, MeshOutputTopology, ParametricMesh, ProjectCmd, RebuildPreview,
        ReconstructionMethod,
    };

    #[test]
    fn parametric_round_trip_delete_undo_redo_and_reset() {
        let mut store = SceneStore::new();
        let mut state = AppStateSnapshot::default();
        let mut events = Vec::new();
        let points = vec![[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]];
        let upstream = make_cloud_node(&mut store, &mut state, "Import", points.clone(), vec![]);
        let source = make_cloud_node(&mut store, &mut state, "Fusion", points.clone(), vec![]);
        let target = store.alloc_id();
        store.meshes.insert(
            target,
            Arc::new(MeshBuffer {
                positions: points,
                normals: vec![[0., 0., 1.]; 3],
                colors_rgba: vec![[255; 4]; 3],
                uvs: vec![[0., 0.]; 3],
                indices: vec![[0, 1, 2]],
                quad_indices: None,
                deviation_mm: None,
                revision: 10,
            }),
        );
        state.scene.push(SceneNode {
            id: target,
            kind: SceneNodeKind::Mesh,
            name: "Mesh".into(),
            triangle_count: 1,
            ..state.scene[1].clone()
        });
        let mut record = ParametricMesh {
            pending_merge: None,
            paint: Default::default(),
            direct: false,
            import_mm: None,
            target,
            source,
            version: 7,
            goals: MeshGoals::METROLOGY,
            method: ReconstructionMethod::DualContouring,
            topology: MeshOutputTopology::Quads,
            max_perimeter_mm: 2.7,
            solid: true,
            main_only: false,
            enabled: true,
            fusion: Some(FusionRequest {
                source: upstream,
                epoch: state.project_epoch,
                cursor: 0,
                revision: 1,
                voxel: 0.25,
                band: 0.75,
                support: 1,
                filter: true,
                raster: 0.5,
                optimize: false,
                robust: false,
                balance: false,
                v2: None,
                local_normals: false,
            }),
        };
        record.paint = scan_api::PaintPlan {
            iterations: 3,
            regions: vec![scan_api::PaintRegion {
                detail_mm: Some(0.3),
                name: "Schrift".into(),
                protect: true,
                strokes: vec![scan_api::PaintStroke {
                    erase: false,
                    radius_mm: 2.,
                    samples: vec![([1., 2., 3.], [0., 0., 1.])],
                }],
            }],
        };
        state.parametric.push(record.clone());
        let preview = RebuildPreview {
            detail_probe: None,
            detail_scores: vec![],
            detail_status: Default::default(),
            displacement: Default::default(),
            draft: record.clone(),
            vertices: 3,
            triangles: 1,
            open_edges: 3,
            overfull_edges: 0,
            old_open_edges: 3,
            old_overfull_edges: 0,
        };
        state.rebuild_preview = Some(preview.clone());
        let path =
            std::env::temp_dir().join(format!("parametric-{}.raptor-proj", std::process::id()));
        handle_project_cmd(
            &mut store,
            &mut state,
            &mut events,
            ProjectCmd::SaveProject(path.clone()),
        )
        .unwrap();
        let nodes = scan_io::project::RaptorProject::load(std::fs::File::open(&path).unwrap())
            .unwrap()
            .nodes;
        let mut branches = Vec::new();
        let mut frames = state.clone();
        frames.parametric[0].fusion.as_mut().unwrap().cursor = 3;
        frames.parametric[0].fusion.as_mut().unwrap().local_normals = true;
        frames.parametric[0].fusion.as_mut().unwrap().v2 = Some(Default::default());
        super::append(&mut branches, &frames, &nodes).unwrap();
        let mut value: serde_json::Value =
            serde_json::from_slice(branches[0].strip_prefix(super::MAGIC).unwrap()).unwrap();
        assert_eq!(value[9][10], true);
        let saved = super::take(&mut branches, &nodes).unwrap();
        assert!(saved[0].fusion.unwrap().local_normals);
        assert_eq!(saved[0].fusion.unwrap().v2, Some(scan_api::FusionV2::default()));
        value[9][11].as_array_mut().unwrap().truncate(3);
        let mut v2 = super::MAGIC.to_vec();
        serde_json::to_writer(&mut v2, &value).unwrap();
        branches.push(v2.into());
        let old = super::take(&mut branches, &nodes).unwrap();
        assert_eq!(old[0].fusion.unwrap().v2, Some(scan_api::FusionV2::default()));
        value[9].as_array_mut().unwrap().truncate(10);
        value.as_array_mut().unwrap().truncate(13);
        let mut legacy = super::MAGIC.to_vec();
        serde_json::to_writer(&mut legacy, &value).unwrap();
        branches.push(legacy.into());
        let old = super::take(&mut branches, &nodes).unwrap();
        assert!(!old[0].fusion.unwrap().local_normals);
        assert_eq!(old[0].fusion.unwrap().v2, None);
        assert_eq!(old[0].paint, scan_api::PaintPlan::default());
        state.parametric.clear();
        handle_project_cmd(
            &mut store,
            &mut state,
            &mut events,
            ProjectCmd::OpenProject(path.clone()),
        )
        .unwrap();
        let r = record.fusion.as_mut().unwrap();
        r.epoch = state.project_epoch;
        r.revision = store.clouds[&upstream].revision;
        assert_eq!(state.parametric, [record.clone()]);
        assert!(state.rebuild_preview.is_none());
        let before = store.capture_snapshot(&state, "Selection");
        let c = Arc::make_mut(store.clouds.get_mut(&source).unwrap());
        c.selected = vec![true; 3];
        c.revision += 1;
        store.push_undo(before, &mut state);
        assert!(state.parametric[0].enabled);
        let before = store.capture_snapshot(&state, "Edit source");
        Arc::make_mut(store.clouds.get_mut(&source).unwrap()).positions[0][0] += 1.;
        store.push_undo(before, &mut state);
        assert!(!state.parametric[0].enabled);
        assert!(store.undo(&mut state, &mut events));
        let before = store.capture_snapshot(&state, "Edit mesh");
        Arc::make_mut(store.meshes.get_mut(&target).unwrap()).revision += 1;
        store.push_undo(before, &mut state);
        assert!(!state.parametric[0].enabled);
        assert!(store.undo(&mut state, &mut events));
        let before = store.capture_snapshot(&state, "Rebuild mesh");
        Arc::make_mut(store.meshes.get_mut(&target).unwrap()).revision += 1;
        state.parametric[0].version += 1;
        store.push_undo(before, &mut state);
        assert!(state.parametric[0].enabled);
        assert!(store.undo(&mut state, &mut events));
        store.delete_node(upstream, &mut state, &mut events);
        assert!(!state.parametric[0].enabled);
        assert!(store.meshes.contains_key(&target));
        state.rebuild_preview = Some(preview.clone());
        assert!(store.undo(&mut state, &mut events));
        assert!(state.rebuild_preview.is_none());
        assert_eq!(state.parametric, [record]);
        assert!(store.redo(&mut state, &mut events));
        assert!(!state.parametric[0].enabled);
        store.delete_node(target, &mut state, &mut events);
        assert!(state.parametric.is_empty());
        assert!(store.undo(&mut state, &mut events));
        assert_eq!(state.parametric.len(), 1);
        // An unavailable input remains identifiable, never rebound by ID reuse.
        let missing = SceneNodeId(999);
        state.parametric[0].source = missing;
        state.parametric[0].fusion = None;
        state.parametric[0].enabled = true;
        handle_project_cmd(
            &mut store,
            &mut state,
            &mut events,
            ProjectCmd::SaveProject(path.clone()),
        )
        .unwrap();
        handle_project_cmd(
            &mut store,
            &mut state,
            &mut events,
            ProjectCmd::OpenProject(path.clone()),
        )
        .unwrap();
        std::fs::remove_file(path).unwrap();
        assert_eq!(state.parametric[0].source, missing);
        assert!(!state.parametric[0].enabled);
        assert!(store.alloc_id().0 > missing.0);
        state.rebuild_preview = Some(preview);
        handle_project_cmd(&mut store, &mut state, &mut events, ProjectCmd::NewProject).unwrap();
        assert!(state.parametric.is_empty() && state.rebuild_preview.is_none());
    }
}
