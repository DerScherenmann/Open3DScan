//! Project persistence (`NewProject`, `OpenProject`, `SaveProject`) and 3D/CAD file export.

use std::fs::File;
use std::io::{BufReader, BufWriter};
use std::sync::Arc;

use scan_api::{
    AppStateSnapshot, BackendEvent, DetectedMarker, ExportFormat, LogLevel, MeshBuffer,
    PointCloudBuffer, ProjectCmd, SceneNode, SceneNodeId, SceneNodeKind,
};
use scan_io::mesh_export::{
    write_dxf_cross_section, write_glb_mesh, write_obj_mesh, write_ply_points, write_stl_binary,
};
use scan_io::project::{ProjectMarker, ProjectNode, ProjectNodeKind, RaptorProject};

use super::{SceneStore, compute_bounds, compute_planar_uvs, push_log};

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
            store.clear_history(state);
            state.scene.clear();
            state.active_node = None;
            state.markers.clear();
            state.project_path = None;
            state.device.total_points = 0;
            state.device.detected_markers = 0;
            push_log(state, events, LogLevel::Info, "Started new empty project");
        }
        ProjectCmd::SaveProject(mut path) => {
            if path.extension().is_none() {
                path.set_extension("raptor-proj");
            }
            let mut proj = RaptorProject {
                active_node_id: state.active_node.map(|id| id.0),
                nodes: Vec::with_capacity(state.scene.len()),
            };
            for node in &state.scene {
                let kind = match node.kind {
                    SceneNodeKind::PointCloud => ProjectNodeKind::PointCloud,
                    SceneNodeKind::Mesh => ProjectNodeKind::Mesh,
                    SceneNodeKind::CadReference => ProjectNodeKind::CadReference,
                    SceneNodeKind::FittedPrimitive => ProjectNodeKind::FittedPrimitive,
                    SceneNodeKind::CrossSection => ProjectNodeKind::CrossSection,
                };
                if let Some(cloud) = store.clouds.get(&node.id) {
                    proj.nodes.push(ProjectNode {
                        id: node.id.0,
                        name: node.name.clone(),
                        kind,
                        visible: node.visible,
                        locked: node.locked,
                        transform: node.transform,
                        positions: cloud.positions.clone(),
                        normals: cloud.normals.clone(),
                        colors: cloud
                            .colors_rgba
                            .iter()
                            .map(|c| [c[0], c[1], c[2]])
                            .collect(),
                        indices: Vec::new(),
                        uvs: Vec::new(),
                        point_spacing_mm: cloud.point_spacing_mm,
                        markers: cloud
                            .markers
                            .iter()
                            .map(|m| ProjectMarker {
                                position_mm: m.position_mm,
                                normal: m.normal,
                                diameter_mm: m.diameter_mm,
                                visible: m.visible,
                            })
                            .collect(),
                        deviation_mm: cloud.deviation_mm.clone(),
                        cross_section: Vec::new(),
                    });
                } else if let Some(mesh) = store.meshes.get(&node.id) {
                    proj.nodes.push(ProjectNode {
                        id: node.id.0,
                        name: node.name.clone(),
                        kind,
                        visible: node.visible,
                        locked: node.locked,
                        transform: node.transform,
                        positions: mesh.positions.clone(),
                        normals: mesh.normals.clone(),
                        colors: mesh
                            .colors_rgba
                            .iter()
                            .map(|c| [c[0], c[1], c[2]])
                            .collect(),
                        indices: mesh.indices.clone(),
                        uvs: mesh.uvs.clone(),
                        point_spacing_mm: 0.0,
                        markers: Vec::new(),
                        deviation_mm: mesh.deviation_mm.clone(),
                        cross_section: Vec::new(),
                    });
                } else if let Some(cs) = store.cross_sections.get(&node.id) {
                    proj.nodes.push(ProjectNode {
                        id: node.id.0,
                        name: node.name.clone(),
                        kind,
                        visible: node.visible,
                        locked: node.locked,
                        transform: node.transform,
                        positions: Vec::new(),
                        normals: Vec::new(),
                        colors: Vec::new(),
                        indices: Vec::new(),
                        uvs: Vec::new(),
                        point_spacing_mm: 0.0,
                        markers: Vec::new(),
                        deviation_mm: None,
                        cross_section: cs.clone(),
                    });
                }
            }
            if let Some(parent) = path.parent()
                && !parent.as_os_str().is_empty()
            {
                std::fs::create_dir_all(parent).map_err(|e| format!("Save failed: {e}"))?;
            }
            let file = File::create(&path).map_err(|e| format!("Save failed: {e}"))?;
            proj.save(BufWriter::new(file))
                .map_err(|e| format!("Save failed: {e}"))?;
            state.project_path = Some(path.clone());
            push_log(
                state,
                events,
                LogLevel::Info,
                format!(
                    "Saved project ({} nodes) to {}",
                    proj.nodes.len(),
                    path.display()
                ),
            );
        }
        ProjectCmd::OpenProject(path) => {
            let file = File::open(&path).map_err(|e| format!("Open failed: {e}"))?;
            let proj = RaptorProject::load(BufReader::new(file))
                .map_err(|e| format!("Load failed: {e}"))?;
            let loaded_rev = store
                .clouds
                .values()
                .map(|c| c.revision)
                .chain(store.meshes.values().map(|m| m.revision))
                .max()
                .unwrap_or(0)
                + 1;
            store.clouds.clear();
            store.meshes.clear();
            store.cross_sections.clear();
            store.clear_history(state);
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
                        let markers = pn
                            .markers
                            .into_iter()
                            .map(|m| DetectedMarker {
                                image_uv: [0.5, 0.5],
                                position_mm: m.position_mm,
                                normal: m.normal,
                                curvature: [0.0; 3],
                                distance_mm: 0.0,
                                diameter_mm: m.diameter_mm,
                                visible: m.visible,
                            })
                            .collect();
                        store.clouds.insert(
                            id,
                            Arc::new(PointCloudBuffer {
                                positions: pn.positions,
                                normals: pn.normals,
                                colors_rgba: cols,
                                deviation_mm: pn.deviation_mm,
                                quality: None,
                                selected: Vec::new(),
                                markers,
                                point_spacing_mm: pn.point_spacing_mm,
                                unchanged_prefix_len: 0,
                                revision: loaded_rev,
                            }),
                        );
                        SceneNodeKind::PointCloud
                    }
                    ProjectNodeKind::Mesh
                    | ProjectNodeKind::CadReference
                    | ProjectNodeKind::FittedPrimitive => {
                        let uvs = if pn.uvs.len() == pn.positions.len() {
                            pn.uvs
                        } else {
                            compute_planar_uvs(&pn.positions)
                        };
                        let cols = pn
                            .colors
                            .into_iter()
                            .map(|c| [c[0], c[1], c[2], 255])
                            .collect();
                        store.meshes.insert(
                            id,
                            Arc::new(MeshBuffer {
                                positions: pn.positions,
                                normals: pn.normals,
                                colors_rgba: cols,
                                uvs,
                                indices: pn.indices,
                                deviation_mm: pn.deviation_mm,
                                revision: loaded_rev,
                            }),
                        );
                        match pn.kind {
                            ProjectNodeKind::Mesh => SceneNodeKind::Mesh,
                            ProjectNodeKind::CadReference => SceneNodeKind::CadReference,
                            _ => SceneNodeKind::FittedPrimitive,
                        }
                    }
                    ProjectNodeKind::CrossSection => {
                        store.cross_sections.insert(id, pn.cross_section);
                        SceneNodeKind::CrossSection
                    }
                };
                state.scene.push(SceneNode {
                    id,
                    name: pn.name,
                    kind,
                    visible: pn.visible,
                    locked: pn.locked,
                    vertex_count: vcount,
                    triangle_count: tcount,
                    bounds_mm: bounds,
                    transform: pn.transform,
                });
                events.push(BackendEvent::NodeUpdated(id));
            }
            store.next_id = max_id + 1;
            state.active_node = proj
                .active_node_id
                .map(SceneNodeId)
                .filter(|id| state.scene.iter().any(|n| n.id == *id))
                .or_else(|| state.scene.first().map(|n| n.id));
            state.markers = state
                .active_node
                .and_then(|id| store.clouds.get(&id))
                .map(|c| c.markers.clone())
                .unwrap_or_default();
            state.device.detected_markers = state.markers.len();
            state.device.total_points = state
                .scene
                .iter()
                .filter(|n| n.kind == SceneNodeKind::PointCloud)
                .map(|n| n.vertex_count)
                .sum();
            state.project_path = Some(path.clone());
            push_log(
                state,
                events,
                LogLevel::Info,
                format!(
                    "Opened project {} ({} nodes)",
                    path.display(),
                    state.scene.len()
                ),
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
                        let cols: Vec<[u8; 3]> = mesh
                            .colors_rgba
                            .iter()
                            .map(|c| [c[0], c[1], c[2]])
                            .collect();
                        write_ply_points(
                            writer,
                            &mesh.positions,
                            if mesh.normals.len() == mesh.positions.len() {
                                Some(&mesh.normals)
                            } else {
                                None
                            },
                            if cols.len() == mesh.positions.len() {
                                Some(&cols)
                            } else {
                                None
                            },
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
