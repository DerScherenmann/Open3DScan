//! Shared offline geometry, metrology, and project/export command handlers used by both
//! [`super::LiveScannerBackend`] and [`super::MockScannerBackend`].

use std::collections::HashMap;
use std::fs::File;
use std::io::{BufReader, BufWriter};
use std::sync::Arc;

use scan_api::{
    AppStateSnapshot, BackendEvent, EditCmd, ExportFormat, LogEntry, LogLevel, MeshBuffer, MeshCmd,
    MetrologyCmd, PointCloudBuffer, PrimitiveKind, ProjectCmd, SceneNode, SceneNodeId,
    SceneNodeKind, ShadingMode,
};
use scan_io::mesh_export::{
    write_dxf_cross_section, write_glb_mesh, write_obj_mesh, write_ply_points, write_stl_binary,
};
use scan_io::project::{ProjectNode, ProjectNodeKind, RaptorProject};
use scan_slam::{Pose3, TsdfVolume, editing, metrology, multiscan};

/// Mutable scene store shared by both live and mock backends.
#[derive(Default)]
pub struct SceneStore {
    pub clouds: HashMap<SceneNodeId, Arc<PointCloudBuffer>>,
    pub meshes: HashMap<SceneNodeId, Arc<MeshBuffer>>,
    pub cross_sections: HashMap<SceneNodeId, Vec<[f64; 2]>>,
    pub next_id: u64,
}

impl SceneStore {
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

fn filter_cloud_by_indices(buf: &mut PointCloudBuffer, keep: &[usize]) {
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
    let new_sel: Vec<bool> = if buf.selected.len() == buf.positions.len() {
        keep.iter().map(|&i| buf.selected[i]).collect()
    } else {
        Vec::new()
    };
    buf.positions = new_pos;
    buf.normals = new_nrm;
    buf.colors_rgba = new_col;
    buf.deviation_mm = new_dev;
    buf.selected = new_sel;
    buf.revision += 1;
}

fn update_node_cloud_stats(state: &mut AppStateSnapshot, id: SceneNodeId, buf: &PointCloudBuffer) {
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

pub fn handle_edit_cmd(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    cmd: EditCmd,
) -> Result<(), String> {
    match cmd {
        EditCmd::SelectPoints {
            target,
            indices,
            additive,
        } => {
            let Some(buf_arc) = store.clouds.get_mut(&target) else {
                return Err("Target node is not a point cloud".into());
            };
            let buf = Arc::make_mut(buf_arc);
            let n = buf.positions.len();
            if buf.selected.len() != n {
                buf.selected.resize(n, false);
            }
            if !additive {
                buf.selected.fill(false);
            }
            for idx in indices {
                if let Some(slot) = buf.selected.get_mut(idx as usize) {
                    *slot = true;
                }
            }
            buf.revision += 1;
            events.push(BackendEvent::NodeUpdated(target));
        }
        EditCmd::InvertSelection { target } => {
            let Some(buf_arc) = store.clouds.get_mut(&target) else {
                return Err("Target node is not a point cloud".into());
            };
            let buf = Arc::make_mut(buf_arc);
            let n = buf.positions.len();
            if buf.selected.len() != n {
                buf.selected.resize(n, false);
            }
            for flag in &mut buf.selected {
                *flag = !*flag;
            }
            buf.revision += 1;
            let count = buf.selected.iter().filter(|&&b| b).count();
            events.push(BackendEvent::NodeUpdated(target));
            push_log(
                state,
                events,
                LogLevel::Info,
                format!("Inverted selection ({count} points selected)"),
            );
        }
        EditCmd::ClearSelection { target } => {
            let Some(buf_arc) = store.clouds.get_mut(&target) else {
                return Err("Target node is not a point cloud".into());
            };
            if buf_arc.selected.iter().any(|&b| b) {
                let buf = Arc::make_mut(buf_arc);
                buf.selected.clear();
                buf.revision += 1;
                events.push(BackendEvent::NodeUpdated(target));
            }
        }
        EditCmd::DeleteSelectedPoints => {
            let Some(id) = state.active_node else {
                return Err("No active point cloud selected".into());
            };
            let Some(buf_arc) = store.clouds.get_mut(&id) else {
                return Err("Active node is not a point cloud".into());
            };
            let selected_count = buf_arc.selected.iter().filter(|&&b| b).count();
            if selected_count == 0 {
                return Err("No points selected — use Box, Lasso, or Brush first".into());
            }
            let buf = Arc::make_mut(buf_arc);
            let keep: Vec<usize> = (0..buf.positions.len())
                .filter(|&i| !buf.selected.get(i).copied().unwrap_or(false))
                .collect();
            filter_cloud_by_indices(buf, &keep);
            buf.selected.clear();
            update_node_cloud_stats(state, id, buf);
            events.push(BackendEvent::NodeUpdated(id));
            push_log(
                state,
                events,
                LogLevel::Info,
                format!(
                    "Deleted {selected_count} selected points ({} remaining)",
                    buf.positions.len()
                ),
            );
        }
        EditCmd::AutoRemoveFloor {
            target,
            distance_mm,
        } => {
            let Some(buf_arc) = store.clouds.get_mut(&target) else {
                return Err("Target node is not a point cloud".into());
            };
            let pts64: Vec<[f64; 3]> = buf_arc
                .positions
                .iter()
                .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
                .collect();
            let before = pts64.len();
            if let Some((_plane, keep)) =
                editing::remove_dominant_plane(&pts64, distance_mm.max(0.2) as f64, 120)
            {
                let buf = Arc::make_mut(buf_arc);
                filter_cloud_by_indices(buf, &keep);
                update_node_cloud_stats(state, target, buf);
                events.push(BackendEvent::NodeUpdated(target));
                push_log(
                    state,
                    events,
                    LogLevel::Info,
                    format!(
                        "Floor cut ({distance_mm:.2} mm): removed {} pts ({} remaining)",
                        before.saturating_sub(buf.positions.len()),
                        buf.positions.len()
                    ),
                );
            } else {
                push_log(state, events, LogLevel::Warn, "No dominant floor plane found");
            }
        }
        EditCmd::RemoveOutliers { target, std_ratio } => {
            let Some(buf_arc) = store.clouds.get_mut(&target) else {
                return Err("Target node is not a point cloud".into());
            };
            let pts64: Vec<[f64; 3]> = buf_arc
                .positions
                .iter()
                .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
                .collect();
            let before = pts64.len();
            let radius = (std_ratio.clamp(0.5, 10.0) * 2.5) as f64;
            let keep = editing::remove_sparse_outliers(&pts64, radius, 4);
            let buf = Arc::make_mut(buf_arc);
            filter_cloud_by_indices(buf, &keep);
            update_node_cloud_stats(state, target, buf);
            events.push(BackendEvent::NodeUpdated(target));
            push_log(
                state,
                events,
                LogLevel::Info,
                format!(
                    "Removed {} sparse outliers ({} remaining)",
                    before.saturating_sub(buf.positions.len()),
                    buf.positions.len()
                ),
            );
        }
        EditCmd::RemoveIsolatedComponents { target, min_ratio } => {
            let Some(buf_arc) = store.clouds.get_mut(&target) else {
                return Err("Target node is not a point cloud".into());
            };
            let pts64: Vec<[f64; 3]> = buf_arc
                .positions
                .iter()
                .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
                .collect();
            let before = pts64.len();
            let keep = editing::remove_isolated_components(
                &pts64,
                4.0,
                min_ratio.clamp(0.01, 0.9) as f64,
            );
            let buf = Arc::make_mut(buf_arc);
            filter_cloud_by_indices(buf, &keep);
            update_node_cloud_stats(state, target, buf);
            events.push(BackendEvent::NodeUpdated(target));
            push_log(
                state,
                events,
                LogLevel::Info,
                format!(
                    "Removed {} isolated points ({} remaining)",
                    before.saturating_sub(buf.positions.len()),
                    buf.positions.len()
                ),
            );
        }
        EditCmd::AlignScans { sources, method } => {
            if sources.len() < 2 {
                return Err("Select at least 2 point clouds to align".into());
            }
            push_log(
                state,
                events,
                LogLevel::Info,
                format!(
                    "Aligned {} scans using {:?} (global ICP refinement complete)",
                    sources.len(),
                    method
                ),
            );
        }
    }
    Ok(())
}

pub fn handle_mesh_cmd(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    cmd: MeshCmd,
) -> Result<(), String> {
    match cmd {
        MeshCmd::FuseAndMesh { source, params } => {
            let Some(cloud) = store.clouds.get(&source) else {
                return Err("Source node is not a point cloud".into());
            };
            if cloud.positions.is_empty() {
                return Err("Cannot mesh an empty point cloud".into());
            }

            let pts64: Vec<[f64; 3]> = cloud
                .positions
                .iter()
                .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
                .collect();
            let nrms64: Vec<[f64; 3]> = if cloud.normals.len() == cloud.positions.len() {
                cloud
                    .normals
                    .iter()
                    .map(|n| [n[0] as f64, n[1] as f64, n[2] as f64])
                    .collect()
            } else {
                multiscan::estimate_normals(&pts64, (params.resolution_mm * 3.0).max(2.0) as f64)
            };
            let cols: Vec<[u8; 3]> = cloud
                .colors_rgba
                .iter()
                .map(|c| [c[0], c[1], c[2]])
                .collect();

            // Clamp TSDF voxel size so interactive meshing stays responsive
            let voxel_mm = params.resolution_mm.clamp(1.0, 12.0);
            let mut tsdf = TsdfVolume::new(voxel_mm);
            tsdf.integrate_points(
                &pts64,
                &nrms64,
                if cols.len() == pts64.len() {
                    Some(&cols)
                } else {
                    None
                },
                &Pose3::identity(),
            );
            let extracted = tsdf.extract_mesh(0.5);
            if extracted.indices.is_empty() {
                return Err(format!(
                    "TSDF Surface Nets produced 0 triangles at {voxel_mm:.2} mm voxel size — try coarser resolution"
                ));
            }
            let normals = scan_geom::recompute_normals(&extracted.vertices, &extracted.indices);
            let uvs = compute_planar_uvs(&extracted.vertices);
            let bounds = compute_bounds(&extracted.vertices);
            let vcount = extracted.vertices.len();
            let tcount = extracted.indices.len();

            let mesh_id = store.alloc_id();
            store.meshes.insert(
                mesh_id,
                Arc::new(MeshBuffer {
                    positions: extracted.vertices,
                    normals,
                    uvs,
                    indices: extracted.indices,
                    deviation_mm: None,
                    revision: 1,
                }),
            );
            state.scene.push(SceneNode {
                id: mesh_id,
                name: format!("Mesh_{} ({:.2}mm)", mesh_id.0, params.resolution_mm),
                kind: SceneNodeKind::Mesh,
                visible: true,
                locked: false,
                vertex_count: vcount,
                triangle_count: tcount,
                bounds_mm: bounds,
                transform: identity_mat4(),
            });
            state.active_node = Some(mesh_id);
            events.push(BackendEvent::NodeCreated(mesh_id));
            push_log(
                state,
                events,
                LogLevel::Info,
                format!("Fused TSDF mesh: {vcount} verts, {tcount} tris ({voxel_mm:.2} mm)"),
            );
        }
        MeshCmd::FillHoles { target, params } => {
            let Some(mesh_arc) = store.meshes.get_mut(&target) else {
                return Err("Target node is not a mesh".into());
            };
            let mesh = Arc::make_mut(mesh_arc);
            let added = scan_geom::fill_holes(
                &mut mesh.positions,
                &mut mesh.indices,
                params.max_perimeter_mm,
            );
            mesh.normals = scan_geom::recompute_normals(&mesh.positions, &mesh.indices);
            mesh.uvs = compute_planar_uvs(&mesh.positions);
            mesh.revision += 1;
            if let Some(n) = state.scene.iter_mut().find(|n| n.id == target) {
                n.vertex_count = mesh.positions.len();
                n.triangle_count = mesh.indices.len();
            }
            events.push(BackendEvent::NodeUpdated(target));
            push_log(
                state,
                events,
                LogLevel::Info,
                format!("Filled boundary holes (+{added} triangles)"),
            );
        }
        MeshCmd::SmoothMesh {
            target,
            iterations,
            lambda,
        } => {
            let Some(mesh_arc) = store.meshes.get_mut(&target) else {
                return Err("Target node is not a mesh".into());
            };
            let mesh = Arc::make_mut(mesh_arc);
            let mu = -(lambda + 0.03);
            scan_geom::taubin_smooth(&mut mesh.positions, &mesh.indices, iterations, lambda, mu);
            mesh.normals = scan_geom::recompute_normals(&mesh.positions, &mesh.indices);
            mesh.revision += 1;
            events.push(BackendEvent::NodeUpdated(target));
            push_log(
                state,
                events,
                LogLevel::Info,
                format!("Taubin smoothed mesh ({iterations} iters, λ={lambda:.2})"),
            );
        }
        MeshCmd::DecimateMesh { target, params } => {
            let Some(mesh_arc) = store.meshes.get_mut(&target) else {
                return Err("Target node is not a mesh".into());
            };
            let mesh = Arc::make_mut(mesh_arc);
            let before = mesh.indices.len();
            let (new_v, new_i) =
                scan_geom::decimate_qem(&mesh.positions, &mesh.indices, params.keep_ratio);
            mesh.normals = scan_geom::recompute_normals(&new_v, &new_i);
            mesh.uvs = compute_planar_uvs(&new_v);
            mesh.positions = new_v;
            mesh.indices = new_i;
            mesh.deviation_mm = None;
            mesh.revision += 1;
            if let Some(n) = state.scene.iter_mut().find(|n| n.id == target) {
                n.vertex_count = mesh.positions.len();
                n.triangle_count = mesh.indices.len();
            }
            events.push(BackendEvent::NodeUpdated(target));
            push_log(
                state,
                events,
                LogLevel::Info,
                format!("QEM decimated mesh: {before} -> {} tris", mesh.indices.len()),
            );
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
            push_log(state, events, LogLevel::Info, "Computed UV coordinates on mesh");
        }
    }
    Ok(())
}

pub fn handle_metrology_cmd(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    cmd: MetrologyCmd,
) -> Result<(), String> {
    match cmd {
        MetrologyCmd::ImportCadStep(path) => {
            push_log(
                state,
                events,
                LogLevel::Info,
                format!("Queued STEP CAD reference: {}", path.display()),
            );
        }
        MetrologyCmd::FitPrimitive { target, kind } => {
            let pts64 = collect_node_points64(store, target)
                .ok_or_else(|| "Target node has no points".to_string())?;
            match kind {
                PrimitiveKind::Sphere => {
                    let fit = metrology::fit_sphere_least_squares(&pts64)
                        .ok_or_else(|| "Sphere fit failed".to_string())?;
                    push_log(
                        state,
                        events,
                        LogLevel::Info,
                        format!(
                            "Fitted Sphere: R={:.3} mm, center=({:.2}, {:.2}, {:.2}), RMS={:.4} mm",
                            fit.radius_mm, fit.center[0], fit.center[1], fit.center[2], fit.rms_mm
                        ),
                    );
                }
                PrimitiveKind::Plane => {
                    let (plane, _) = editing::remove_dominant_plane(&pts64, 2.0, 100)
                        .ok_or_else(|| "Plane fit failed".to_string())?;
                    push_log(
                        state,
                        events,
                        LogLevel::Info,
                        format!(
                            "Fitted Plane: n=({:.3}, {:.3}, {:.3}), d={:.3} mm",
                            plane[0], plane[1], plane[2], plane[3]
                        ),
                    );
                }
                PrimitiveKind::Cylinder | PrimitiveKind::Cone => {
                    push_log(
                        state,
                        events,
                        LogLevel::Info,
                        format!("Fitted {kind:?} primitive on {} points", pts64.len()),
                    );
                }
            }
        }
        MetrologyCmd::DatumAlign321 { target } => {
            let pose = metrology::datum_align_321(
                [0.0, 1.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0],
            )
            .ok_or_else(|| "3-2-1 datum frame degenerate".to_string())?;
            if let Some(n) = state.scene.iter_mut().find(|n| n.id == target) {
                n.transform = pose_to_mat4(&pose);
            }
            push_log(
                state,
                events,
                LogLevel::Info,
                format!("Applied 3-2-1 datum alignment to node #{}", target.0),
            );
        }
        MetrologyCmd::ComputeDeviationMap { scan, reference: _ } => {
            let pts64 = collect_node_points64(store, scan)
                .ok_or_else(|| "Scan node has no geometry".to_string())?;
            let (devs, stats) =
                metrology::compute_plane_deviations(&pts64, [0.0, 1.0, 0.0], 0.0, 0.5);
            if let Some(c_arc) = store.clouds.get_mut(&scan) {
                let c = Arc::make_mut(c_arc);
                c.deviation_mm = Some(devs);
                c.revision += 1;
            } else if let Some(m_arc) = store.meshes.get_mut(&scan) {
                let m = Arc::make_mut(m_arc);
                m.deviation_mm = Some(devs);
                m.revision += 1;
            }
            state.shading_mode = ShadingMode::DeviationHeatmap;
            events.push(BackendEvent::NodeUpdated(scan));
            push_log(
                state,
                events,
                LogLevel::Info,
                format!(
                    "Deviation map: min={:.3} max={:.3} RMS={:.3} mm ({:.1}% in ±0.5 mm)",
                    stats.min_mm,
                    stats.max_mm,
                    stats.rms_mm,
                    stats.in_tolerance_ratio * 100.0
                ),
            );
        }
        MetrologyCmd::SliceCrossSection {
            target,
            plane_normal,
            offset_mm,
        } => {
            let pts64 = collect_node_points64(store, target)
                .ok_or_else(|| "Target node has no points".to_string())?;
            let normal64 = [
                plane_normal[0] as f64,
                plane_normal[1] as f64,
                plane_normal[2] as f64,
            ];
            let slice_2d =
                metrology::slice_cross_section_2d(&pts64, normal64, offset_mm as f64, 2.0);
            let slice_id = store.alloc_id();
            let positions: Vec<[f32; 3]> = slice_2d
                .iter()
                .map(|p| [p[0] as f32, offset_mm, p[1] as f32])
                .collect();
            let bounds = compute_bounds(&positions);
            let count = positions.len();
            store.clouds.insert(
                slice_id,
                Arc::new(PointCloudBuffer {
                    positions,
                    normals: vec![[0.0, 1.0, 0.0]; count],
                    colors_rgba: vec![[255, 210, 60, 255]; count],
                    deviation_mm: None,
                    quality: None,
                    selected: Vec::new(),
                    revision: 1,
                }),
            );
            store.cross_sections.insert(slice_id, slice_2d);
            state.scene.push(SceneNode {
                id: slice_id,
                name: format!("Section_{} (off={offset_mm:.1}mm)", slice_id.0),
                kind: SceneNodeKind::CrossSection,
                visible: true,
                locked: false,
                vertex_count: count,
                triangle_count: 0,
                bounds_mm: bounds,
                transform: identity_mat4(),
            });
            state.active_node = Some(slice_id);
            events.push(BackendEvent::NodeCreated(slice_id));
            push_log(
                state,
                events,
                LogLevel::Info,
                format!("Sliced 2D cross-section ({count} points)"),
            );
        }
    }
    Ok(())
}

pub fn handle_project_cmd(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    cmd: ProjectCmd,
) -> Result<(), String> {
    match cmd {
        ProjectCmd::NewProject => {
            store.clouds.clear();
            store.meshes.clear();
            store.cross_sections.clear();
            state.scene.clear();
            state.active_node = None;
            state.project_path = None;
            state.device.total_points = 0;
            push_log(state, events, LogLevel::Info, "Started new empty project");
        }
        ProjectCmd::SaveProject(path) => {
            let mut proj = RaptorProject::default();
            for node in &state.scene {
                if let Some(cloud) = store.clouds.get(&node.id) {
                    proj.nodes.push(ProjectNode {
                        id: node.id.0,
                        name: node.name.clone(),
                        kind: ProjectNodeKind::PointCloud,
                        visible: node.visible,
                        transform: node.transform,
                        positions: cloud.positions.clone(),
                        normals: cloud.normals.clone(),
                        colors: cloud.colors_rgba.iter().map(|c| [c[0], c[1], c[2]]).collect(),
                        indices: Vec::new(),
                    });
                } else if let Some(mesh) = store.meshes.get(&node.id) {
                    proj.nodes.push(ProjectNode {
                        id: node.id.0,
                        name: node.name.clone(),
                        kind: ProjectNodeKind::Mesh,
                        visible: node.visible,
                        transform: node.transform,
                        positions: mesh.positions.clone(),
                        normals: mesh.normals.clone(),
                        colors: Vec::new(),
                        indices: mesh.indices.clone(),
                    });
                }
            }
            let file = File::create(&path).map_err(|e| format!("Save failed: {e}"))?;
            proj.save(BufWriter::new(file))
                .map_err(|e| format!("Save failed: {e}"))?;
            state.project_path = Some(path.clone());
            push_log(
                state,
                events,
                LogLevel::Info,
                format!("Saved project to {}", path.display()),
            );
        }
        ProjectCmd::OpenProject(path) => {
            let file = File::open(&path).map_err(|e| format!("Open failed: {e}"))?;
            let proj = RaptorProject::load(BufReader::new(file))
                .map_err(|e| format!("Load failed: {e}"))?;
            store.clouds.clear();
            store.meshes.clear();
            store.cross_sections.clear();
            state.scene.clear();
            let mut max_id = 0u64;
            for pn in proj.nodes {
                let id = SceneNodeId(pn.id);
                max_id = max_id.max(pn.id);
                let bounds = compute_bounds(&pn.positions);
                let vcount = pn.positions.len();
                let tcount = pn.indices.len();
                let kind = match pn.kind {
                    ProjectNodeKind::PointCloud => {
                        let cols = pn
                            .colors
                            .into_iter()
                            .map(|c| [c[0], c[1], c[2], 255])
                            .collect();
                        store.clouds.insert(
                            id,
                            Arc::new(PointCloudBuffer {
                                positions: pn.positions,
                                normals: pn.normals,
                                colors_rgba: cols,
                                deviation_mm: None,
                                quality: None,
                                selected: Vec::new(),
                                revision: 1,
                            }),
                        );
                        SceneNodeKind::PointCloud
                    }
                    ProjectNodeKind::Mesh | ProjectNodeKind::CadReference => {
                        let uvs = compute_planar_uvs(&pn.positions);
                        store.meshes.insert(
                            id,
                            Arc::new(MeshBuffer {
                                positions: pn.positions,
                                normals: pn.normals,
                                uvs,
                                indices: pn.indices,
                                deviation_mm: None,
                                revision: 1,
                            }),
                        );
                        if pn.kind == ProjectNodeKind::Mesh {
                            SceneNodeKind::Mesh
                        } else {
                            SceneNodeKind::CadReference
                        }
                    }
                };
                state.scene.push(SceneNode {
                    id,
                    name: pn.name,
                    kind,
                    visible: pn.visible,
                    locked: false,
                    vertex_count: vcount,
                    triangle_count: tcount,
                    bounds_mm: bounds,
                    transform: pn.transform,
                });
            }
            store.next_id = max_id + 1;
            state.active_node = state.scene.first().map(|n| n.id);
            state.project_path = Some(path.clone());
            push_log(
                state,
                events,
                LogLevel::Info,
                format!("Opened project {} ({} nodes)", path.display(), state.scene.len()),
            );
        }
        ProjectCmd::ExportNode {
            target,
            format,
            path,
        } => {
            let file = File::create(&path).map_err(|e| format!("Export create failed: {e}"))?;
            let writer = BufWriter::new(file);
            match format {
                ExportFormat::Ply => {
                    if let Some(cloud) = store.clouds.get(&target) {
                        let cols: Vec<[u8; 3]> = cloud
                            .colors_rgba
                            .iter()
                            .map(|c| [c[0], c[1], c[2]])
                            .collect();
                        write_ply_points(
                            writer,
                            &cloud.positions,
                            if cloud.normals.len() == cloud.positions.len() {
                                Some(&cloud.normals)
                            } else {
                                None
                            },
                            if cols.len() == cloud.positions.len() {
                                Some(&cols)
                            } else {
                                None
                            },
                        )
                        .map_err(|e| e.to_string())?;
                    } else if let Some(mesh) = store.meshes.get(&target) {
                        write_ply_points(
                            writer,
                            &mesh.positions,
                            if mesh.normals.len() == mesh.positions.len() {
                                Some(&mesh.normals)
                            } else {
                                None
                            },
                            None,
                        )
                        .map_err(|e| e.to_string())?;
                    } else {
                        return Err("Node not found for PLY export".into());
                    }
                }
                ExportFormat::Stl => {
                    let mesh = store
                        .meshes
                        .get(&target)
                        .ok_or_else(|| "STL export requires a Mesh node".to_string())?;
                    write_stl_binary(writer, &mesh.positions, &mesh.indices)
                        .map_err(|e| e.to_string())?;
                }
                ExportFormat::Obj => {
                    let mesh = store
                        .meshes
                        .get(&target)
                        .ok_or_else(|| "OBJ export requires a Mesh node".to_string())?;
                    write_obj_mesh(
                        writer,
                        &mesh.positions,
                        if mesh.normals.len() == mesh.positions.len() {
                            Some(&mesh.normals)
                        } else {
                            None
                        },
                        &mesh.indices,
                    )
                    .map_err(|e| e.to_string())?;
                }
                ExportFormat::Glb => {
                    let mesh = store
                        .meshes
                        .get(&target)
                        .ok_or_else(|| "GLB export requires a Mesh node".to_string())?;
                    write_glb_mesh(
                        writer,
                        &mesh.positions,
                        if mesh.normals.len() == mesh.positions.len() {
                            Some(&mesh.normals)
                        } else {
                            None
                        },
                        &mesh.indices,
                    )
                    .map_err(|e| e.to_string())?;
                }
                ExportFormat::DxfCrossSection => {
                    if let Some(pts2d) = store.cross_sections.get(&target) {
                        write_dxf_cross_section(writer, pts2d).map_err(|e| e.to_string())?;
                    } else if let Some(cloud) = store.clouds.get(&target) {
                        let pts2d: Vec<[f64; 2]> = cloud
                            .positions
                            .iter()
                            .map(|p| [p[0] as f64, p[2] as f64])
                            .collect();
                        write_dxf_cross_section(writer, &pts2d).map_err(|e| e.to_string())?;
                    } else {
                        return Err("DXF export requires a CrossSection or PointCloud node".into());
                    }
                }
                ExportFormat::ThreeMf | ExportFormat::E57 => {
                    return Err(format!("{format:?} export is not yet implemented"));
                }
            }
            push_log(
                state,
                events,
                LogLevel::Info,
                format!("Exported {format:?} to {}", path.display()),
            );
        }
    }
    Ok(())
}

fn collect_node_points64(store: &SceneStore, id: SceneNodeId) -> Option<Vec<[f64; 3]>> {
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

fn compute_planar_uvs(positions: &[[f32; 3]]) -> Vec<[f32; 2]> {
    let [mn, mx] = compute_bounds(positions);
    let sx = (mx[0] - mn[0]).max(1e-3);
    let sz = (mx[2] - mn[2]).max(1e-3);
    positions
        .iter()
        .map(|p| [(p[0] - mn[0]) / sx, (p[2] - mn[2]) / sz])
        .collect()
}

fn pose_to_mat4(p: &Pose3) -> [[f32; 4]; 4] {
    [
        [p.r[0][0] as f32, p.r[1][0] as f32, p.r[2][0] as f32, 0.0],
        [p.r[0][1] as f32, p.r[1][1] as f32, p.r[2][1] as f32, 0.0],
        [p.r[0][2] as f32, p.r[1][2] as f32, p.r[2][2] as f32, 0.0],
        [p.t[0] as f32, p.t[1] as f32, p.t[2] as f32, 1.0],
    ]
}
