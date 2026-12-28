//! Backend regression tests for the AP 1b first-slice cylinder measurement:
//! click seed → region growing → free Gauß fit → signed residual map →
//! report. Runs the real command handler on synthetic reference bodies with
//! known nominal values; verifies non-destructiveness (positions stay
//! bit-identical), the residual map, revision bump and the report figures.

use std::sync::Arc;

use scan_api::{
    AppStateSnapshot, BackendEvent, MetrologyCmd, PointCloudBuffer, PrimitiveKind, SceneNode,
    SceneNodeKind, ShadingMode, UiCommand,
};

use super::SceneStore;
use super::metrology::handle_metrology_cmd;
use scan_api::AxisConstraint::{ParallelToMeasurement, PerpendicularToDatum};
mod cross_node;
mod surface_project;
fn click(s: &AppStateSnapshot, target: scan_api::SceneNodeId, seed_mm: [f32; 3], constraint: scan_api::AxisConstraint, held_radius_mm: Option<f32>) -> MetrologyCmd {
    MetrologyCmd::FitConstrainedCylinderFromPoint {
        target, seed_mm, project_epoch: s.project_epoch, constraint,
        sigma_factor: 3., held_radius_mm, window_inset_mm: Some([0.5, 0.5]),
    }
}

/// Deterministic LCG (same convention as the gauss_fit tests).
struct Rng(u64);
impl Rng {
    fn next_f64(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((self.0 >> 11) as f64 / (1u64 << 53) as f64) * 2.0 - 1.0
    }
}

/// Bore wall (normals toward the axis), `arc_deg` of the circumference.
fn bore_wall(
    radius: f64,
    depth: f64,
    arc_deg: f64,
    rng: &mut Rng,
    noise: f64,
) -> (Vec<[f32; 3]>, Vec<[f32; 3]>) {
    let step_deg = 360.0 / 96.0;
    let n_arc = (arc_deg / step_deg).round() as usize;
    let n_ax = (depth / 0.5).round() as usize;
    let mut pts = Vec::new();
    let mut nrm = Vec::new();
    for k in 0..n_ax {
        let z = (k as f64 + 0.5) / n_ax as f64 * depth;
        for j in 0..n_arc {
            let phi = (j as f64 / n_arc as f64) * arc_deg.to_radians();
            let r = radius + rng.next_f64() * noise;
            pts.push([(r * phi.cos()) as f32, (r * phi.sin()) as f32, z as f32]);
            nrm.push([(-phi.cos()) as f32, (-phi.sin()) as f32, 0.0]);
        }
    }
    (pts, nrm)
}

fn insert_cloud_node(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    pts: Vec<[f32; 3]>,
    nrm: Vec<[f32; 3]>,
    name: &str,
) -> scan_api::SceneNodeId {
    let id = store.alloc_id();
    let count = pts.len();
    let mut mn = [f32::INFINITY; 3];
    let mut mx = [f32::NEG_INFINITY; 3];
    for p in &pts {
        for k in 0..3 {
            mn[k] = mn[k].min(p[k]);
            mx[k] = mx[k].max(p[k]);
        }
    }
    store.clouds.insert(
        id,
        Arc::new(PointCloudBuffer {
            positions: pts,
            normals: nrm,
            colors_rgba: vec![[180, 210, 240, 255]; count],
            deviation_mm: None,
            quality: None,
            selected: vec![false; count],
            markers: Vec::new(),
            point_spacing_mm: 0.0,
            unchanged_prefix_len: 0,
            revision: 1,
        }),
    );
    let transform = super::identity_mat4();
    state.scene.push(SceneNode {
        id,
        name: name.into(),
        kind: SceneNodeKind::PointCloud,
        visible: true,
        locked: false,
        vertex_count: count,
        triangle_count: 0,
        bounds_mm: [mn, mx],
        transform,
    });
    state.active_node = Some(id);
    id
}

#[test]
fn datum_without_measured_inputs_leaves_pose_unchanged() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let mut events = Vec::new();
    let target = insert_cloud_node(&mut store, &mut state, vec![[1.; 3]], vec![], "scan");
    state.scene[0].transform[3][0] = 15.;
    let before = state.scene[0].transform;
    let result = handle_metrology_cmd(
        &mut store, &mut state, &mut events, MetrologyCmd::DatumAlign321 { target },
    );
    assert_eq!(state.scene[0].transform, before);
    assert!(result.unwrap_err().contains("3-2-1"));
    assert!(events.is_empty());
}

#[test]
fn heatmap_compares_world_points_to_nearest_reference_vertex() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let mut events = Vec::new();
    let reference = insert_cloud_node(&mut store, &mut state, vec![[0., 0., 0.], [10., 0., 0.]], vec![], "reference");
    let scan = insert_cloud_node(&mut store, &mut state, vec![[3., -4., 0.], [11., 0., 0.]], vec![], "scan");
    state.scene[0].transform[3][0] = 8.;
    state.scene[1].transform[3][0] = 9.;
    let cmd = MetrologyCmd::ComputeDeviationMap { scan, reference };
    handle_metrology_cmd(&mut store, &mut state, &mut events, cmd.clone()).unwrap();
    let distances = || store.clouds[&scan].deviation_mm.clone().unwrap();
    assert_eq!(distances(), vec![32_f32.sqrt(), 2.]);
    state.scene[0].transform[3][0] = 10.;
    handle_metrology_cmd(&mut store, &mut state, &mut events, cmd).unwrap();
    assert_eq!(store.clouds[&scan].deviation_mm.as_deref().unwrap(), &[20_f32.sqrt(), 0.]);
    assert_eq!(state.shading_mode, ShadingMode::DeviationHeatmap);
    assert!(store.clouds[&reference].deviation_mm.is_none());
}

#[test]
fn search_points_unite_separate_walls_and_reject_other_bores() {
    let (mut pts,mut normals)=bore_wall(6.35,10.,360.,&mut Rng(51),0.008);
    let part=pts.len();
    for (x,z) in [(0.,15.),(25.,0.)] {
        for i in 0..part {
            let p=pts[i]; pts.push([p[0]+x,p[1],p[2]+z]); normals.push(normals[i]);
        }
    }
    let mut store=SceneStore::default(); let mut s=AppStateSnapshot::default();
    let target=insert_cloud_node(&mut store,&mut s,pts,normals,"Wand");
    let project_epoch=s.project_epoch;
    let fit=|seeds,automatic| MetrologyCmd::FitSurface {target,project_epoch,revision:1,seeds,automatic,
        plane:false,constraint:Some(scan_api::AxisConstraint::WorldAxis(2)),sigma_factor:0.,held_radius_mm:None,window_inset_mm:None};
    let start=[6.35,0.,5.];
    for cmd in [fit(vec![start,start,[6.35,0.,20.]],0),fit(vec![start],4)] {
        handle_metrology_cmd(&mut store,&mut s,&mut vec![],cmd).unwrap();
        let m=s.cylinder_measurements.last().unwrap();
        assert!(m.used.len()>part && m.used.iter().all(|&i| (i as usize)<2*part));
        assert!(m.used.windows(2).all(|p|p[0]<p[1]));
        assert!(m.axis[2].abs()>0.99999 && m.free_fit.is_some());
    }
    assert!(handle_metrology_cmd(&mut store,&mut s,&mut vec![],fit(vec![start,[31.35,0.,5.]],0)).is_err());
    assert_eq!(s.cylinder_measurements.len(),2);
    assert!(store.clouds[&target].deviation_mm.is_none());
}
#[test]
fn click_seed_measures_bore_and_colors_residuals() {
    let mut rng = Rng(0x5EED_BACC);
    let (pts, nrm) = bore_wall(6.35, 20.0, 360.0, &mut rng, 0.015);
    let positions_before = pts.clone();
    let mut store = SceneStore::default();
    let mut state = AppStateSnapshot::default();
    let id = insert_cloud_node(&mut store, &mut state, pts, nrm, "Bore");
    let count = store.clouds[&id].positions.len();

    // Seed near a mid-height wall point.
    let seed = [6.3f32, 0.2, 10.0];
    handle_metrology_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        MetrologyCmd::FitCylinderFromPoint {
            target: id,
            seed_mm: seed,
            sigma_factor: 3.0,
            held_radius_mm: None,
            window_inset_mm: None,
        },
    )
    .unwrap();

    let reports = &state.cylinder_measurements;
    assert_eq!(reports.len(), 1, "exactly one measurement report");
    let r = &reports[0];
    assert_eq!(r.node, id);
    assert_eq!(r.source_revision, 1);
    assert!((r.radius_mm - 6.35).abs() < 0.03, "radius {}", r.radius_mm);
    assert!(r.coverage_deg > 350.0);
    assert!(r.refine_converged);
    assert!(!r.poorly_determined);
    assert!(r.axis_uncertainty_deg < 0.1);
    assert!(r.radius_uncertainty_mm < 0.01);
    assert!(r.used_points > count / 2);

    // Non-destructive: the measurement never touches source positions.
    let cloud = store.clouds[&id].clone();
    assert_eq!(cloud.positions, positions_before);
    // Residual map written, region points signed, revision bumped once.
    let devs = cloud.deviation_mm.as_ref().expect("residual map");
    assert_eq!(devs.len(), count);
    assert!(cloud.revision == 2);
    let nonzero = devs.iter().filter(|d| d.abs() > 1e-6).count();
    assert!(
        nonzero > count / 2,
        "region points must carry signed residuals: {nonzero}/{count}"
    );
    assert_eq!(state.shading_mode, ShadingMode::DeviationHeatmap);

    // A second measurement on the same node appends, never overwrites.
    handle_metrology_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        MetrologyCmd::FitCylinderFromPoint {
            target: id,
            seed_mm: seed,
            sigma_factor: 3.0,
            held_radius_mm: None,
            window_inset_mm: None,
        },
    )
    .unwrap();
    assert_eq!(state.cylinder_measurements.len(), 2);
    // Both reports reproduce the same free measurement (same core, same data).
    let (a, b) = (
        &state.cylinder_measurements[0],
        &state.cylinder_measurements[1],
    );
    assert!((a.radius_mm - b.radius_mm).abs() < 1e-9);
}

#[test]
fn fit_primitive_cylinder_uses_same_kernel_on_whole_node() {
    let mut rng = Rng(0xBA_CC);
    let (pts, nrm) = bore_wall(4.5, 12.0, 300.0, &mut rng, 0.01);
    let mut store = SceneStore::default();
    let mut state = AppStateSnapshot::default();
    let id = insert_cloud_node(&mut store, &mut state, pts, nrm, "Bore2");
    handle_metrology_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        MetrologyCmd::FitPrimitive {
            target: id,
            kind: PrimitiveKind::Cylinder,
        },
    )
    .unwrap();
    let r = state
        .cylinder_measurements
        .last()
        .expect("primitive cylinder fit must report");
    assert!((r.radius_mm - 4.5).abs() < 0.03, "radius {}", r.radius_mm);
    assert!(store.clouds[&id].deviation_mm.is_none(),"The eye must hide the entire measurement, not leave a baked heatmap");
}

#[test]
fn search_points_plane_across_gap_with_other_plane() {
    let (mut pts,mut normals)=plane_patch(0.25,25,&mut Rng(8),0.002);
    let count=pts.len();
    for (x,y) in [(25.,0.),(50.,2.)]{for i in 0..count {
        let p=pts[i];pts.push([p[0]+x,p[1]+y,p[2]]);normals.push([0.,1.,0.]);
    }}
    let mut store=SceneStore::default(); let mut s=AppStateSnapshot::default();
    let target=insert_cloud_node(&mut store,&mut s,pts,normals,"Pads");
    let project_epoch=s.project_epoch;
    let run=|seeds,automatic,revision|MetrologyCmd::FitSurface {target,project_epoch,revision,seeds,automatic,plane:true,constraint:None,sigma_factor:0.,held_radius_mm:None,window_inset_mm:None};
    let a=[3.,0.,3.];let b=[28.,0.,3.];
    for cmd in [run(vec![a,b],0,1),run(vec![a],4,1)]{
        handle_metrology_cmd(&mut store,&mut s,&mut vec![],cmd).unwrap();
        let d=s.datums.last().unwrap();
        assert!(d.normal[1].abs()>0.999 && d.rms_mm<0.005);
        assert!(d.used.iter().any(|&i|i as usize>=count) && d.used.iter().all(|&i|(i as usize)<count*2));
    }
    for cmd in [run(vec![a,b],1,2),run(vec![a,[53.,2.,3.]],0,1)] {assert!(handle_metrology_cmd(&mut store,&mut s,&mut vec![],cmd).is_err());}
    assert_eq!(s.datums.len(),2);
}

#[test]
fn flat_cloud_is_refused_with_reason_not_measured() {
    // A flat patch has no determinable cylinder axis: the handler must log a
    // warning and produce no measurement — never a fabricated cylinder.
    let mut rng = Rng(0x000F_1A72);
    let mut pts = Vec::new();
    let mut nrm = Vec::new();
    for i in 0..40 {
        for j in 0..40 {
            pts.push([
                i as f32 * 0.25,
                (rng.next_f64() * 0.002) as f32,
                j as f32 * 0.25,
            ]);
            nrm.push([0.0, 1.0, 0.0]);
        }
    }
    let mut store = SceneStore::default();
    let mut state = AppStateSnapshot::default();
    let id = insert_cloud_node(&mut store, &mut state, pts.clone(), nrm, "Plane");
    let mut events = Vec::new();
    handle_metrology_cmd(
        &mut store,
        &mut state,
        &mut events,
        MetrologyCmd::FitCylinderFromPoint {
            target: id,
            seed_mm: [5.0, 0.0, 5.0],
            sigma_factor: 3.0,
            held_radius_mm: None,
            window_inset_mm: None,
        },
    )
    .unwrap();
    assert!(state.cylinder_measurements.is_empty());
    // Source geometry untouched, no deviation map written.
    assert_eq!(store.clouds[&id].positions, pts);
    assert!(store.clouds[&id].deviation_mm.is_none());
    assert_eq!(store.clouds[&id].revision, 1);
}

#[test]
fn command_routes_through_ui_envelope() {
    // The UI envelope must route the metrology command into the same
    // handler (regression guard for the command wiring).
    let mut rng = Rng(0x0CC_5EED);
    let (pts, nrm) = bore_wall(5.0, 10.0, 360.0, &mut rng, 0.01);
    let mut store = SceneStore::default();
    let mut state = AppStateSnapshot::default();
    let id = insert_cloud_node(&mut store, &mut state, pts, nrm, "Bore3");
    let cmd = UiCommand::Metrology(MetrologyCmd::FitCylinderFromPoint {
        target: id,
        seed_mm: [5.0, 0.0, 5.0],
        sigma_factor: 3.0,
        held_radius_mm: None,
        window_inset_mm: None,
    });
    // Route through the same entry the backends use.
    let mut events = Vec::new();
    if let UiCommand::Metrology(m) = cmd {
        handle_metrology_cmd(&mut store, &mut state, &mut events, m).unwrap();
    }
    assert_eq!(state.cylinder_measurements.len(), 1);
    assert!(
        events
            .iter()
            .any(|e| matches!(e, BackendEvent::NodeUpdated(n) if *n == id))
    );
}

#[test]
fn automatic_features_drive_mesh_and_survive_reopen() {
    use scan_api::*;
    let (mut pts, mut normals) = bore_wall(5., 12., 360., &mut Rng(87), 0.006);
    let wall_end = pts.len();
    for i in 0..28 { for j in 0..28 {
        pts.push([12. + i as f32 * 0.4, j as f32 * 0.4, (i%2) as f32 * 0.004]);
        normals.push([0., 0., 1.]);
    }}
    let mut store = SceneStore::default();
    let mut state = AppStateSnapshot::default();
    let id = insert_cloud_node(&mut store, &mut state, pts.clone(), normals, "Mixed");
    let mut events = vec![];
    let detect = MeshCmd::DetectFeatures { source: id, project_epoch: state.project_epoch };
    super::handle_mesh_cmd(&mut store, &mut state, &mut events, detect.clone()).unwrap();
    let map = state.feature_maps[0].clone();
    assert_eq!(map.regions.len(), 2);
    assert!(matches!(map.regions[0].shape, FeatureShape::Cylinder { radius, .. } if (radius-5.).abs()<0.01));
    assert!(matches!(map.regions[1].shape, FeatureShape::Plane { .. }));
    assert!(map.labels[..wall_end].iter().all(|&l| l == 0 || l == 1));
    assert!(map.labels[wall_end..].iter().all(|&l| l == 0 || l == 2));
    let mut recipe = FeatureRecipe::new(&map);
    let mut run = |recipe| {
        let cmd = MeshCmd::FeatureMesh { recipe, project_epoch: state.project_epoch };
        super::handle_mesh_cmd(&mut store, &mut state, &mut events, cmd).unwrap();
        store.meshes[&state.active_node.unwrap()].positions.clone()
    };
    let both = run(recipe);
    recipe.disabled = 1;
    let plane = run(recipe);
    assert!(both.iter().zip(&plane).any(|(a,b)| a[0]<6. && a != b));
    assert!(both.iter().zip(&plane).all(|(a,b)| a[0]<6. || a == b));
    assert_eq!(store.clouds[&id].positions, pts);
    let path = std::env::temp_dir().join(format!("feature-{}.raptor-proj", std::process::id()));
    super::project::handle_project_cmd(&mut store, &mut state, &mut events, ProjectCmd::SaveProject(path.clone())).unwrap();
    let mut store = SceneStore::default();
    let mut state = AppStateSnapshot::default();
    super::project::handle_project_cmd(&mut store, &mut state, &mut events, ProjectCmd::OpenProject(path.clone())).unwrap();
    std::fs::remove_file(path).unwrap();
    assert_eq!(state.feature_meshes[1].recipe, recipe);
    assert_eq!(state.feature_maps[0].labels, map.labels);
    assert!(super::handle_mesh_cmd(&mut store, &mut state, &mut events, detect).is_err());
    std::sync::Arc::make_mut(store.clouds.get_mut(&id).unwrap()).positions[0][0] += 1.;
    let cmd = MeshCmd::FeatureMesh { recipe, project_epoch: state.project_epoch };
    assert!(super::handle_mesh_cmd(&mut store, &mut state, &mut events, cmd).is_err());
    assert_eq!(store.meshes.len(), 2);
}

#[test]
fn precision_preview_and_recipe_survive_open_without_mutating_source() {
    use scan_api::*;
    let (pts, nrm) = bore_wall(5.0125, 12., 360., &mut Rng(12345), 0.006);
    let mut store = SceneStore::default();
    let mut state = AppStateSnapshot::default();
    let id = insert_cloud_node(&mut store, &mut state, pts.clone(), nrm, "Precision");
    let original = store.clouds[&id].clone();
    let mut events = vec![];
    handle_metrology_cmd(&mut store, &mut state, &mut events,
        MetrologyCmd::PickPrecision { target: id, project_epoch: 0, seed_mm: pts[500] }).unwrap();
    let recipe = PrecisionRecipe { report: 0, inset: [1., 1.], ..Default::default() };
    let cmd = |action, project_epoch| MeshCmd::Precision { recipe, action, project_epoch };
    let send = |store: &mut SceneStore, state: &mut AppStateSnapshot, cmd| {
        super::handle_mesh_cmd(store, state, &mut Vec::new(), cmd)
    };
    send(&mut store, &mut state, cmd(PrecisionAction::Preview, 0)).unwrap();
    let preview = state.precision_preview.clone().unwrap();
    assert!(!preview.samples.is_empty());
    assert!(state.precision_history.is_empty());
    assert!(std::sync::Arc::ptr_eq(&original, &store.clouds[&id]));
    send(&mut store, &mut state, cmd(PrecisionAction::Save, 0)).unwrap();
    assert!(store.undo(&mut state, &mut events));
    assert!(state.precision_history.is_empty());
    assert!(store.redo(&mut state, &mut events));
    let path = std::env::temp_dir().join(format!("precision-{}.raptor-proj", std::process::id()));
    super::project::handle_project_cmd(&mut store, &mut state, &mut events, ProjectCmd::SaveProject(path.clone())).unwrap();
    let mut store = SceneStore::default();
    let mut state = AppStateSnapshot::default();
    super::project::handle_project_cmd(&mut store, &mut state, &mut events, ProjectCmd::OpenProject(path.clone())).unwrap();
    let draft_path = path;
    assert_eq!(state.precision_history[0].recipe, recipe);
    assert!(state.precision_preview.is_none());
    assert!(send(&mut store, &mut state, cmd(PrecisionAction::Preview, 0)).is_err());
    let epoch = state.project_epoch;
    send(&mut store, &mut state, cmd(PrecisionAction::Preview, epoch)).unwrap();
    assert_eq!(preview.diameter, state.precision_preview.as_ref().unwrap().diameter);
    send(&mut store, &mut state, cmd(PrecisionAction::Mesh, epoch)).unwrap();
    let first = state.active_node.unwrap();
    assert_eq!(state.precision_history.last().unwrap().result, Some(first));
    let old = store.meshes[&first].clone();
    let changed = PrecisionRecipe { strength: 0.1, ..recipe };
    for action in [PrecisionAction::Preview, PrecisionAction::Mesh] {
        send(&mut store, &mut state, MeshCmd::Precision { project_epoch: epoch, recipe: changed, action }).unwrap();
    }
    assert!(std::sync::Arc::ptr_eq(&old, &store.meshes[&first]));
    assert_ne!(old.positions, store.meshes[&state.active_node.unwrap()].positions);
    assert_eq!(store.meshes.len(), 2);
    assert_eq!(store.clouds[&id].positions, pts);
    let path = std::env::temp_dir().join(format!("precision-versions-{}.raptor-proj", std::process::id()));
    super::project::handle_project_cmd(&mut store, &mut state, &mut events, ProjectCmd::SaveProject(path.clone())).unwrap();
    let mut store = SceneStore::default();
    let mut state = AppStateSnapshot::default();
    super::project::handle_project_cmd(&mut store, &mut state, &mut events, ProjectCmd::OpenProject(path.clone())).unwrap();
    std::fs::remove_file(path).unwrap();
    std::fs::remove_file(draft_path).unwrap();
    assert_eq!(state.precision_history.len(), 3);
    assert_eq!(state.precision_history[1].result, Some(first));
    assert_eq!(store.meshes[&first].positions, old.positions);
    let epoch = state.project_epoch;
    send(&mut store, &mut state, cmd(PrecisionAction::Preview, epoch)).unwrap();
    store.delete_node(id, &mut state, &mut events);
    assert!(store.clouds.contains_key(&id));
    assert!(super::handle_edit_cmd(&mut store, &mut state, &mut events, EditCmd::RemoveOutliers { target: id, std_ratio: 1. }).is_err());
    std::sync::Arc::make_mut(store.clouds.get_mut(&id).unwrap()).positions[0][0] += 1.;
    assert!(send(&mut store, &mut state, cmd(PrecisionAction::Mesh, epoch)).is_err());
    assert_eq!(store.meshes.len(), 2);
}

#[test]
fn cylinder_project_roundtrip() {
    use super::project::handle_project_cmd;
    use scan_api::ProjectCmd;
    let (pts, nrm) = bore_wall(5.0125, 12.0, 360.0, &mut Rng(12345), 0.006);
    let mut store = SceneStore::default();
    let mut state = AppStateSnapshot::default();
    let id = insert_cloud_node(&mut store, &mut state, pts.clone(), nrm, "Roundtrip");
    let mut events = Vec::new();
    for held in [None, Some(5.0)] {
        handle_metrology_cmd(
            &mut store,
            &mut state,
            &mut events,
            MetrologyCmd::FitCylinderFromPoint {
                target: id,
                seed_mm: pts[500],
                sigma_factor: 0.0,
                held_radius_mm: held,
                window_inset_mm: Some([1.0, 2.0]),
            },
        )
        .unwrap();
    }
    let before = state.cylinder_measurements.clone();
    assert_eq!(before.len(), 2);
    let path = std::env::temp_dir().join(format!("bore-{}.raptor-proj", std::process::id()));
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    handle_project_cmd(&mut store, &mut state, &mut events, ProjectCmd::NewProject).unwrap();
    assert!(state.cylinder_measurements.is_empty());
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    std::fs::remove_file(path).unwrap();
    assert_eq!(state.cylinder_measurements.len(), 2);
    let held = &state.cylinder_measurements[1];
    assert_eq!(held.radius_mm, 5.0);
    assert!((held.free_radius_mm.unwrap() - before[0].radius_mm).abs() < 1e-8);
    assert_eq!(store.clouds[&id].positions, pts);
    assert!(state.cylinder_measurements == before);
    let old_epoch = state.project_epoch - 1;
    assert!(
        handle_metrology_cmd(
            &mut store,
            &mut state,
            &mut events,
            MetrologyCmd::RefitCylinder {
                report_index: 0,
                project_epoch: old_epoch,
                sigma_factor: 0.0,
                held_radius_mm: None,
                window_inset_mm: None,
            }
        )
        .is_err()
    );
    let cmd = MetrologyCmd::RefitCylinder {
        report_index: 1,
        project_epoch: state.project_epoch,
        sigma_factor: 0.0,
        held_radius_mm: None,
        window_inset_mm: Some([1.0, 2.0]),
    };
    handle_metrology_cmd(&mut store, &mut state, &mut events, cmd.clone()).unwrap();
    let replay = &state.cylinder_measurements[2];
    assert!(replay.used == before[0].used);
    assert!((replay.radius_mm - before[0].radius_mm).abs() < 1e-9);
    std::sync::Arc::make_mut(store.clouds.get_mut(&id).unwrap()).positions[0][0] += 0.01;
    assert!(handle_metrology_cmd(&mut store, &mut state, &mut events, cmd).is_err());
    assert_eq!(state.cylinder_measurements.len(), 3);
}

// -----------------------------------------------------------------------
// Projektbezogene Bezugsebenen (Matrix-Zeile 16): Umbenennen ist reine
// Anzeige; Geometrieänderung markiert Abhängige — transitiv über die Kette
// B → Achse von A → Ebene. Löschung mit Abhängigen nur nach Bestätigung.
// -----------------------------------------------------------------------

/// Plane patch in X-Z at y ≈ noise, normals +Y (mm).
fn plane_patch(step: f64, n: usize, rng: &mut Rng, noise: f64) -> (Vec<[f32; 3]>, Vec<[f32; 3]>) {
    let mut pts = Vec::new();
    let mut nrm = Vec::new();
    for i in 0..n {
        for j in 0..n {
            pts.push([
                (i as f64 * step) as f32,
                (rng.next_f64() * noise) as f32,
                (j as f64 * step) as f32,
            ]);
            nrm.push([0.0, 1.0, 0.0]);
        }
    }
    (pts, nrm)
}

fn add_datum_from_seed(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    target: scan_api::SceneNodeId,
    seed: [f32; 3],
    name: &str,
) -> scan_api::DatumId {
    handle_metrology_cmd(
        store,
        state,
        &mut Vec::new(),
        MetrologyCmd::AddDatumFromSeed {
            target,
            seed_mm: seed,
            name: name.into(),
        },
    )
    .unwrap();
    state.datums.last().expect("datum added").id
}

/// Two measurements on one bore, then wire the dependency chain
/// A (perpendicular to `datum`) ← B (parallel to A's axis).
fn bore_with_chain(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    datum: scan_api::DatumId,
) {
    let mut rng = Rng(0x5EED_D416);
    let (pts, nrm) = bore_wall(6.35, 20.0, 360.0, &mut rng, 0.015);
    let id = insert_cloud_node(store, state, pts, nrm, "Bore");
    for seed in [[6.3f32, 0.2, 10.0], [-6.2, -0.3, 8.0]] {
        handle_metrology_cmd(
            store,
            state,
            &mut Vec::new(),
            MetrologyCmd::FitCylinderFromPoint {
                target: id,
                seed_mm: seed,
                sigma_factor: 3.0,
                held_radius_mm: None,
                window_inset_mm: None,
            },
        )
        .unwrap();
    }
    assert_eq!(state.cylinder_measurements.len(), 2);
    state.cylinder_measurements[0].axis_constraint =
        Some(scan_api::AxisConstraint::PerpendicularToDatum(datum));
    state.cylinder_measurements[1].axis_constraint =
        Some(scan_api::AxisConstraint::ParallelToMeasurement { report_index: 0 });
}

#[test]
fn rename_datum_changes_display_only() {
    // Matrix 16: Speichern → neu öffnen → umbenennen = reine Anzeige —
    // keine Geometrieänderung, kein Revisions-Bump, keine Veraltung.
    // (Der Speichern/neu-öffnen-Teil folgt mit der Persistenz in B2;
    // hier ist die In-Session-Semantik verankert.)
    let mut rng = Rng(0x5EED_D417);
    let (pts, nrm) = plane_patch(0.5, 24, &mut rng, 0.02);
    let mut store = SceneStore::default();
    let mut state = AppStateSnapshot::default();
    let id = insert_cloud_node(&mut store, &mut state, pts, nrm, "Auflage");
    let datum = add_datum_from_seed(&mut store, &mut state, id, [3.0, 0.0, 3.0], "Auflage");
    assert_eq!(state.datums.len(), 1);
    let d = &state.datums[0];
    assert_eq!(d.name, "Auflage");
    assert_eq!(d.id, datum);
    assert_eq!(d.source_revision, 1);
    assert_eq!(d.geometry_revision, 1);
    assert!(matches!(
        d.provenance,
        scan_api::DatumProvenance::FittedFromSeed { .. }
    ));
    assert!(d.normal[1].abs() > 0.999, "normal {:?}", d.normal);
    assert!(d.point[1].abs() < 0.05, "point {:?}", d.point);

    bore_with_chain(&mut store, &mut state, datum);
    let before = state.datums[0].clone();
    handle_metrology_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        MetrologyCmd::RenameDatum {
            datum,
            name: "Auflage neu".into(),
        },
    )
    .unwrap();
    let d = &state.datums[0];
    assert_eq!(d.name, "Auflage neu");
    assert_eq!(d.geometry_revision, before.geometry_revision);
    assert_eq!(d.point, before.point);
    assert_eq!(d.normal, before.normal);
    assert!(
        !state.cylinder_measurements[0].needs_recompute
            && !state.cylinder_measurements[1].needs_recompute,
        "rename must never mark dependents"
    );
}

#[test]
fn datum_move_marks_dependents_transitively() {
    // Matrix 16: Drehen/Verschieben ist eine Geometrieänderung —
    // Revisions-Bump, A direkt veraltet, B transitiv über As Achse.
    let mut rng = Rng(0x5EED_D418);
    let (pts, nrm) = plane_patch(0.5, 20, &mut rng, 0.02);
    let mut store = SceneStore::default();
    let mut state = AppStateSnapshot::default();
    let id = insert_cloud_node(&mut store, &mut state, pts, nrm, "Grundplatte");
    let datum = add_datum_from_seed(&mut store, &mut state, id, [2.0, 0.0, 2.0], "Grundplatte");
    bore_with_chain(&mut store, &mut state, datum);

    handle_metrology_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        MetrologyCmd::MoveDatum {
            datum,
            point: [10.0, 20.0, 30.0],
            normal: [0.0, 1.0, 1.0],
        },
    )
    .unwrap();
    let d = &state.datums[0];
    assert_eq!(d.geometry_revision, 2, "geometry change must bump the revision");
    assert_eq!(d.point, [10.0, 20.0, 30.0]);
    assert!(
        (d.normal[0]).abs() < 1e-12
            && (d.normal[1] - d.normal[2]).abs() < 1e-12
            && (d.normal[1] * d.normal[1] + d.normal[2] * d.normal[2] - 1.0).abs() < 1e-12,
        "normal must be the normalized input: {:?}",
        d.normal
    );
    assert!(
        state.cylinder_measurements[0].needs_recompute,
        "direct dependent (perpendicular) must be marked"
    );
    assert!(
        state.cylinder_measurements[1].needs_recompute,
        "transitive dependent (parallel to A) must be marked"
    );
}

#[test]
fn delete_datum_with_dependents_requires_force() {
    // Matrix 16: Löschung mit Abhängigen wird verweigert; mit force werden
    // die Abhängigen markiert und bleiben erhalten — nie still gelöscht.
    let mut rng = Rng(0x5EED_D419);
    let (pts, nrm) = plane_patch(0.5, 20, &mut rng, 0.02);
    let mut store = SceneStore::default();
    let mut state = AppStateSnapshot::default();
    let id = insert_cloud_node(&mut store, &mut state, pts, nrm, "Grundplatte");
    let datum = add_datum_from_seed(&mut store, &mut state, id, [2.0, 0.0, 2.0], "Grundplatte");
    bore_with_chain(&mut store, &mut state, datum);

    let err = handle_metrology_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        MetrologyCmd::DeleteDatum { datum, force: false },
    )
    .unwrap_err();
    assert!(err.contains("1"), "error must name the dependents: {err}");
    assert_eq!(state.datums.len(), 1, "refused delete must not remove the datum");
    assert!(
        !state.cylinder_measurements[0].needs_recompute,
        "refused delete must not mark anything"
    );

    handle_metrology_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        MetrologyCmd::DeleteDatum { datum, force: true },
    )
    .unwrap();
    assert!(state.datums.is_empty());
    assert_eq!(state.cylinder_measurements.len(), 2, "dependents stay");
    assert!(
        state.cylinder_measurements[0].needs_recompute
            && state.cylinder_measurements[1].needs_recompute,
        "force delete marks the dependents (source gone)"
    );
}
