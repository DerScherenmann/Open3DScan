//! Surface reconstruction, hole filling, Taubin smoothing, QEM decimation, and UV generation.

use std::sync::Arc;

use scan_api::{
    AppStateSnapshot, BackendEvent, LogLevel, MeshBuffer, MeshCmd, SceneNode, SceneNodeKind,
    ShadingMode,
};
use scan_slam::{Pose3, TsdfVolume, multiscan};

use super::{SceneStore, compute_bounds, compute_planar_uvs, identity_mat4, push_log};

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
            let colors_rgba: Vec<[u8; 4]> = extracted
                .colors
                .into_iter()
                .map(|c| [c[0], c[1], c[2], 255])
                .collect();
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
                    colors_rgba,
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
            if !mesh.colors_rgba.is_empty() && mesh.colors_rgba.len() < mesh.positions.len() {
                mesh.colors_rgba
                    .resize(mesh.positions.len(), [204, 218, 234, 255]);
            }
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
            mesh.colors_rgba.clear();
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
                format!(
                    "QEM decimated mesh: {before} -> {} tris",
                    mesh.indices.len()
                ),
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
