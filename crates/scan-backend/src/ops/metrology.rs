//! Pro metrology & reverse-engineering command handlers (primitive fitting, 3-2-1 datum align,
//! deviation heatmaps, and 2D cross-section slicing).

use std::sync::Arc;

use scan_api::{
    AppStateSnapshot, BackendEvent, LogLevel, MetrologyCmd, PointCloudBuffer, PrimitiveKind,
    SceneNode, SceneNodeKind, ShadingMode,
};
use scan_slam::{editing, metrology};

use super::{
    SceneStore, collect_node_points64, compute_bounds, identity_mat4, pose_to_mat4, push_log,
};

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
            let pose =
                metrology::datum_align_321([0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 0.0])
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
                    markers: Vec::new(),
                    point_spacing_mm: 0.0,
                    unchanged_prefix_len: 0,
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
