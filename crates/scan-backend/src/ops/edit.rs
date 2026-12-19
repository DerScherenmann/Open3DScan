//! Point cloud selection, marker deletion, floor removal (RANSAC & 3-point plane),
//! statistical outlier filtering, and isolated component cleanup.

use std::sync::Arc;

use scan_api::{AppStateSnapshot, BackendEvent, EditCmd, LogLevel};
use scan_slam::editing;

use super::{SceneStore, filter_cloud_by_indices, push_log, update_node_cloud_stats};

pub(super) fn handle_point_edit_cmd(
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
            deselect,
        } => {
            let Some(buf_arc) = store.clouds.get_mut(&target) else {
                return Err("Target node is not a point cloud".into());
            };
            let buf = Arc::make_mut(buf_arc);
            let n = buf.positions.len();
            if buf.selected.len() != n {
                buf.selected.resize(n, false);
            }
            if deselect {
                for idx in indices {
                    if let Some(slot) = buf.selected.get_mut(idx as usize) {
                        *slot = false;
                    }
                }
            } else {
                if !additive {
                    buf.selected.fill(false);
                }
                for idx in indices {
                    if let Some(slot) = buf.selected.get_mut(idx as usize) {
                        *slot = true;
                    }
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
                push_log(
                    state,
                    events,
                    LogLevel::Warn,
                    "No dominant floor plane found",
                );
            }
        }
        EditCmd::RemoveFloorPlane {
            target,
            plane_normal,
            plane_d,
            distance_mm,
            remove_below,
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
            let n64 = [
                plane_normal[0] as f64,
                plane_normal[1] as f64,
                plane_normal[2] as f64,
            ];
            let keep = editing::remove_plane(
                &pts64,
                n64,
                plane_d as f64,
                distance_mm.max(0.1) as f64,
                remove_below,
            );
            let buf = Arc::make_mut(buf_arc);
            filter_cloud_by_indices(buf, &keep);
            update_node_cloud_stats(state, target, buf);
            events.push(BackendEvent::NodeUpdated(target));
            let mode = if remove_below {
                "plane & below"
            } else {
                "plane band"
            };
            push_log(
                state,
                events,
                LogLevel::Info,
                format!(
                    "3-point floor cut ({mode}, {distance_mm:.2} mm): removed {} pts ({} remaining)",
                    before.saturating_sub(buf.positions.len()),
                    buf.positions.len()
                ),
            );
        }
        EditCmd::DeleteMarkers { target, indices } => {
            let Some(buf_arc) = store.clouds.get_mut(&target) else {
                return Err("Target node is not a point cloud".into());
            };
            if indices.is_empty() {
                return Ok(());
            }
            let buf = Arc::make_mut(buf_arc);
            let before = buf.markers.len();
            let mut idx_set = indices;
            idx_set.sort_unstable();
            idx_set.dedup();
            for &idx in idx_set.iter().rev() {
                if idx < buf.markers.len() {
                    buf.markers.remove(idx);
                }
            }
            let removed = before.saturating_sub(buf.markers.len());
            if removed > 0 {
                buf.revision += 1;
                if state.active_node == Some(target) {
                    state.markers = buf.markers.clone();
                    state.device.detected_markers = state.markers.len();
                }
                events.push(BackendEvent::NodeUpdated(target));
                push_log(
                    state,
                    events,
                    LogLevel::Info,
                    format!(
                        "Removed {removed} marker(s) ({} remaining)",
                        buf.markers.len()
                    ),
                );
            }
        }
        EditCmd::PreviewCleanup {
            target,
            std_ratio,
            min_island_ratio,
            min_quality,
        } => {
            let Some(buf_arc) = store.clouds.get_mut(&target) else {
                return Err("Target node is not a point cloud".into());
            };
            let n = buf_arc.positions.len();
            let mut to_remove = vec![false; n];
            if std_ratio.is_some() || min_island_ratio.is_some() {
                let pts64: Vec<[f64; 3]> = buf_arc
                    .positions
                    .iter()
                    .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
                    .collect();
                if let Some(sr) = std_ratio {
                    let keep =
                        editing::remove_statistical_outliers(&pts64, 16, sr.clamp(0.2, 10.0) as f64);
                    let mut kept = vec![false; n];
                    for idx in keep {
                        if let Some(slot) = kept.get_mut(idx) {
                            *slot = true;
                        }
                    }
                    for (r, &k) in to_remove.iter_mut().zip(&kept) {
                        if !k {
                            *r = true;
                        }
                    }
                }
                if let Some(mr) = min_island_ratio {
                    let keep =
                        editing::remove_isolated_components(&pts64, 4.0, mr.clamp(0.01, 0.9) as f64);
                    let mut kept = vec![false; n];
                    for idx in keep {
                        if let Some(slot) = kept.get_mut(idx) {
                            *slot = true;
                        }
                    }
                    for (r, &k) in to_remove.iter_mut().zip(&kept) {
                        if !k {
                            *r = true;
                        }
                    }
                }
            }
            if let Some(mq) = min_quality
                && let Some(qual) = buf_arc.quality.as_ref()
                && qual.len() == n
            {
                let threshold = mq.clamp(0.0, 1.0);
                for (r, &q) in to_remove.iter_mut().zip(qual) {
                    if q < threshold {
                        *r = true;
                    }
                }
            }
            let buf = Arc::make_mut(buf_arc);
            buf.selected = to_remove;
            buf.revision += 1;
            events.push(BackendEvent::NodeUpdated(target));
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
            let keep =
                editing::remove_statistical_outliers(&pts64, 16, std_ratio.clamp(0.2, 10.0) as f64);
            let buf = Arc::make_mut(buf_arc);
            filter_cloud_by_indices(buf, &keep);
            update_node_cloud_stats(state, target, buf);
            events.push(BackendEvent::NodeUpdated(target));
            push_log(
                state,
                events,
                LogLevel::Info,
                format!(
                    "Removed {} statistical outliers ({} remaining)",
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
            let keep =
                editing::remove_isolated_components(&pts64, 4.0, min_ratio.clamp(0.01, 0.9) as f64);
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
        EditCmd::RemoveLowQualityPoints {
            target,
            min_quality,
        } => {
            let Some(buf_arc) = store.clouds.get_mut(&target) else {
                return Err("Target node is not a point cloud".into());
            };
            let Some(qual) = buf_arc.quality.as_ref() else {
                return Err("Target cloud has no scan quality data".into());
            };
            if qual.len() != buf_arc.positions.len() {
                return Err("Target cloud has mismatched scan quality data".into());
            }
            let threshold = min_quality.clamp(0.0, 1.0);
            let before = buf_arc.positions.len();
            let keep: Vec<usize> = qual
                .iter()
                .enumerate()
                .filter_map(|(i, &q)| (q >= threshold).then_some(i))
                .collect();
            let removed = before.saturating_sub(keep.len());
            if removed == 0 {
                push_log(
                    state,
                    events,
                    LogLevel::Info,
                    format!(
                        "No points below {:.0}% quality ({before} remaining)",
                        threshold * 100.0
                    ),
                );
            } else {
                let buf = Arc::make_mut(buf_arc);
                filter_cloud_by_indices(buf, &keep);
                update_node_cloud_stats(state, target, buf);
                events.push(BackendEvent::NodeUpdated(target));
                push_log(
                    state,
                    events,
                    LogLevel::Info,
                    format!(
                        "Removed {removed} low-quality points (< {:.0}%, {} remaining)",
                        threshold * 100.0,
                        buf.positions.len()
                    ),
                );
            }
        }
        EditCmd::AlignToCoordSystem { .. }
        | EditCmd::AlignScans { .. }
        | EditCmd::AlignPairByPoints { .. }
        | EditCmd::MergeScans { .. } => unreachable!("routed to align module"),
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use scan_api::{PointCloudBuffer, SceneNode, SceneNodeId, SceneNodeKind};

    #[test]
    fn remove_low_quality_points_filters_cloud_and_preserves_quality() {
        let mut store = SceneStore::default();
        let mut state = AppStateSnapshot::default();
        let mut events = Vec::new();
        let id = SceneNodeId(1);
        state.scene.push(SceneNode {
            id,
            name: "Scan 1".into(),
            kind: SceneNodeKind::PointCloud,
            visible: true,
            locked: false,
            vertex_count: 3,
            triangle_count: 0,
            bounds_mm: [[0.0; 3], [2.0, 0.0, 0.0]],
            transform: [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        });
        state.active_node = Some(id);
        store.clouds.insert(
            id,
            Arc::new(PointCloudBuffer {
                positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
                normals: vec![[0.0, 0.0, 1.0]; 3],
                colors_rgba: vec![[255, 255, 255, 255]; 3],
                quality: Some(vec![0.09, 0.35, 0.85]),
                ..Default::default()
            }),
        );

        handle_point_edit_cmd(
            &mut store,
            &mut state,
            &mut events,
            EditCmd::RemoveLowQualityPoints {
                target: id,
                min_quality: 0.20,
            },
        )
        .expect("remove low quality points");

        let buf = store.clouds.get(&id).unwrap();
        assert_eq!(buf.positions.len(), 2);
        assert_eq!(buf.positions[0], [1.0, 0.0, 0.0]);
        assert_eq!(buf.positions[1], [2.0, 0.0, 0.0]);
        assert_eq!(buf.quality.as_deref(), Some(&[0.35, 0.85][..]));
        assert_eq!(state.scene[0].vertex_count, 2);
    }
}
