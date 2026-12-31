//! Point cloud selection, marker deletion, floor removal (RANSAC & 3-point plane),
//! statistical outlier filtering, and isolated component cleanup.

use std::sync::Arc;

use scan_api::{AppStateSnapshot, BackendEvent, EditCmd, LogLevel};
use scan_slam::editing;

use super::{SceneStore, push_log, update_node_cloud_stats};

fn commit_filter<'a>(
    store: &'a mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    target: scan_api::SceneNodeId,
    keep: &[usize],
    retain_selection: bool,
) -> &'a scan_api::PointCloudBuffer {
    let before = &store.clouds[&target];
    let mut result = super::cloud_subset(before, keep);
    if !retain_selection {
        result.selected = Vec::new();
    }
    if keep.len() != before.positions.len()
        && let Some(sources) = store.merged_sources.get_mut(&target)
    {
        *sources = Arc::new(super::sources::subset_bindings(
            sources,
            &before.positions,
            keep,
            &result.positions,
        ));
    }
    update_node_cloud_stats(state, target, &result);
    store.clouds.insert(target, Arc::new(result));
    events.push(BackendEvent::NodeUpdated(target));
    &store.clouds[&target]
}

fn floor_up(state: &AppStateSnapshot, target: scan_api::SceneNodeId) -> [f64; 3] {
    state.scene.iter().find(|node| node.id == target)
        .map_or([0., 0., 1.], |node| node.floor_up_local().map(f64::from))
}

pub(super) fn handle_point_edit_cmd(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    cmd: EditCmd,
) -> Result<(), String> {
    match cmd {
        EditCmd::OnSelection {
            target, command, ..
        } => {
            let buf = store
                .clouds
                .get(&target)
                .ok_or("Target node is not a point cloud")?;
            let selected: Vec<usize> = (0..buf.positions.len())
                .filter(|&i| buf.selected.get(i).copied().unwrap_or(false))
                .collect();
            if selected.is_empty() {
                return Err("No points selected".into());
            }
            // Geometry kernels see only the ROI; quality needs no geometry copy.
            let pts = || {
                selected
                    .iter()
                    .map(|&i| buf.positions[i].map(f64::from))
                    .collect::<Vec<_>>()
            };
            let select_only = matches!(*command, EditCmd::PreviewCleanup { .. });
            let local_keep = match *command {
                EditCmd::RemoveOutliers { std_ratio, .. }
                | EditCmd::PreviewCleanup {
                    std_ratio: Some(std_ratio), min_island_ratio: None, min_quality: None, ..
                } => {
                    // Keep support aligned with the ROI, not with the parent indices.
                    let quality = match &buf.quality {
                        Some(q) if q.len() != buf.positions.len() => {
                            return Err("Target cloud has mismatched scan quality data".into());
                        }
                        Some(q) => Some(selected.iter().map(|&i| q[i]).collect::<Vec<_>>()),
                        None => None,
                    };
                    editing::supported_inliers(
                        &pts(),
                        16,
                        std_ratio.clamp(0.2, 10.0) as f64,
                        quality.as_deref(),
                    )?
                }
                EditCmd::RemoveIsolatedComponents { min_ratio, .. }
                | EditCmd::PreviewCleanup {
                    std_ratio: None, min_island_ratio: Some(min_ratio), min_quality: None, ..
                } => {
                    editing::remove_isolated_components(
                        &pts(),
                        4.0,
                        min_ratio.clamp(0.01, 0.9) as f64,
                    )
                }
                EditCmd::AutoRemoveFloor { distance_mm, .. } => {
                    let Some((_, keep)) =
                        editing::remove_floor_plane(&pts(), distance_mm.max(0.2) as f64, 120, floor_up(state, target))
                    else {
                        return Ok(());
                    };
                    keep
                }
                EditCmd::RemoveFloorPlane {
                    plane_normal,
                    plane_d,
                    distance_mm,
                    remove_below,
                    ..
                } => editing::remove_plane(
                    &pts(),
                    plane_normal.map(f64::from),
                    plane_d as f64,
                    distance_mm.max(0.1) as f64,
                    remove_below,
                ),
                EditCmd::RemoveLowQualityPoints { min_quality, .. }
                | EditCmd::PreviewCleanup {
                    std_ratio: None, min_island_ratio: None, min_quality: Some(min_quality), ..
                } => {
                    let quality = buf
                        .quality
                        .as_ref()
                        .filter(|q| q.len() == buf.positions.len())
                        .ok_or("Target cloud has no valid scan quality data")?;
                    if !min_quality.is_finite()
                        || selected.iter().any(|&i| !(0.0..=1.0).contains(&quality[i]))
                    {
                        return Err("Invalid geometric quality or threshold".into());
                    }
                    selected
                        .iter()
                        .enumerate()
                        .filter_map(|(local, &i)| {
                            (quality[i] >= min_quality.clamp(0.0, 1.0)).then_some(local)
                        })
                        .collect()
                }
                _ => return Err("Unsupported selection filter".into()),
            };
            if select_only {
                // Narrow the existing selection to matches. Never touch geometry,
                // source bindings or undo history for a mask-only command.
                if !local_keep.is_empty() {
                    let buf = Arc::make_mut(store.clouds.get_mut(&target).unwrap());
                    for local in local_keep {
                        buf.selected[selected[local]] = false;
                    }
                    buf.revision += 1;
                    events.push(BackendEvent::NodeUpdated(target));
                }
                return Ok(());
            }
            if local_keep.len() == selected.len() {
                return Ok(());
            }
            let mut retain = vec![false; selected.len()];
            for i in local_keep {
                retain[i] = true;
            }
            let mut local = 0;
            let keep: Vec<usize> = (0..buf.positions.len())
                .filter(|&i| {
                    if local < selected.len() && selected[local] == i {
                        let keep = retain[local];
                        local += 1;
                        keep
                    } else {
                        true
                    }
                })
                .collect();
            let history = if matches!(*command, EditCmd::AutoRemoveFloor { .. } | EditCmd::RemoveFloorPlane { .. }) {
                let mut removed = vec![false; buf.positions.len()];
                for (&index, retained) in selected.iter().zip(retain) {
                    removed[index] = !retained;
                }
                super::cuts::prepare_mask(store, state, target, &removed)
            } else {
                None
            };
            commit_filter(store, state, events, target, &keep, true);
            if let Some(history) = history {
                super::cuts::bind(store, state, history);
            }
        }
        EditCmd::SelectBody { target, epoch, revision, seed, gap_mm, additive, deselect } => {
            let buf = store.clouds.get(&target).ok_or("Missing cloud")?;
            if state.project_epoch != epoch || state.active_node != Some(target)
                || buf.revision != revision
                || !state.scene.iter().any(|n| n.id == target && n.visible && !n.locked)
            {
                return Err("Punktwolke geändert / Point cloud changed".into());
            }
            let indices = editing::connected_body(&buf.positions, seed, gap_mm)
                .ok_or("Ungültiger Startpunkt oder Abstand / Invalid seed or gap")?;
            return handle_point_edit_cmd(store, state, events, EditCmd::SelectPoints {
                target, indices, additive, deselect,
            });
        }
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
            let keep: Vec<usize> = (0..buf_arc.positions.len())
                .filter(|&i| !buf_arc.selected.get(i).copied().unwrap_or(false))
                .collect();
            let buf = commit_filter(store, state, events, id, &keep, false);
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
            if let Some((plane, keep)) =
                editing::remove_floor_plane(&pts64, distance_mm.max(0.2) as f64, 120, floor_up(state, target))
            {
                if keep.len() == buf_arc.positions.len() && !buf_arc.selected.iter().any(|&s| s) {
                    return Ok(());
                }
                // Freeze the fitted plane, not the RANSAC search. Only record a
                // reduced-precision plane if it preserves every boundary decision.
                let plane_normal = [plane[0] as f32, plane[1] as f32, plane[2] as f32];
                let plane_d = plane[3] as f32;
                let tolerance = distance_mm.max(0.2);
                let history = super::cuts::prepare(store, state, &EditCmd::RemoveFloorPlane {
                    target, plane_normal, plane_d, distance_mm: tolerance, remove_below: false,
                }).filter(|_| editing::remove_plane(&pts64, plane_normal.map(f64::from),
                    plane_d.into(), tolerance.into(), false) == keep);
                commit_filter(store, state, events, target, &keep, false);
                if let Some(h) = history {
                    super::cuts::bind(store, state, h);
                }
                let buf = &store.clouds[&target];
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
            if keep.len() == buf_arc.positions.len() && !buf_arc.selected.iter().any(|&s| s) {
                return Ok(());
            }
            let buf = commit_filter(store, state, events, target, &keep, false);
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
            if min_quality.is_some_and(|t| {
                !t.is_finite()
                    || buf_arc
                        .quality
                        .as_ref()
                        .is_none_or(|q| q.len() != n || q.iter().any(|v| !(0.0..=1.0).contains(v)))
            }) {
                return Err("Missing or invalid geometric quality".into());
            }
            let mut to_remove = vec![false; n];
            if std_ratio.is_some() || min_island_ratio.is_some() {
                let pts64: Vec<[f64; 3]> = buf_arc
                    .positions
                    .iter()
                    .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
                    .collect();
                if let Some(sr) = std_ratio {
                    let keep = editing::supported_inliers(
                        &pts64,
                        16,
                        sr.clamp(0.2, 10.0) as f64,
                        buf_arc.quality.as_deref(),
                    )?;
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
                    let keep = editing::remove_isolated_components(
                        &pts64,
                        4.0,
                        mr.clamp(0.01, 0.9) as f64,
                    );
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
            let keep = editing::supported_inliers(
                &pts64,
                16,
                std_ratio.clamp(0.2, 10.0) as f64,
                buf_arc.quality.as_deref(),
            )?;
            if keep.len() == buf_arc.positions.len() && !buf_arc.selected.iter().any(|&s| s) {
                return Ok(());
            }
            let buf = commit_filter(store, state, events, target, &keep, false);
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
            if keep.len() == buf_arc.positions.len() && !buf_arc.selected.iter().any(|&s| s) {
                return Ok(());
            }
            let buf = commit_filter(store, state, events, target, &keep, false);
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
            if !min_quality.is_finite() || qual.iter().any(|v| !(0.0..=1.0).contains(v)) {
                return Err("Invalid geometric quality or threshold".into());
            }
            let threshold = min_quality.clamp(0.0, 1.0);
            let before = buf_arc.positions.len();
            let keep: Vec<usize> = qual
                .iter()
                .enumerate()
                .filter_map(|(i, &q)| (q >= threshold).then_some(i))
                .collect();
            let removed = before.saturating_sub(keep.len());
            if removed == 0 && !buf_arc.selected.iter().any(|&s| s) {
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
                let buf = commit_filter(store, state, events, target, &keep, false);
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
        EditCmd::ReviseCut { epoch, history, index, step } => {
            return super::cuts::revise(store, state, events, epoch, history, index, step);
        }
        EditCmd::AlignToCoordSystem { .. }
        | EditCmd::AlignScans { .. }
        | EditCmd::AlignPairByPoints { .. }
        | EditCmd::RebuildMerge { .. }
        | EditCmd::MergeCloudInputs { .. }
        | EditCmd::MergeScans { .. } => unreachable!("routed to align module"),
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use scan_api::{PointCloudBuffer, SceneNode, SceneNodeId, SceneNodeKind};

    #[test]
    fn roi_quality_preserves_unselected_and_noop_identity() {
        let id = SceneNodeId(1);
        let mut store = SceneStore::default();
        let mut state = AppStateSnapshot::default();
        let mut events = Vec::new();
        let original = Arc::new(PointCloudBuffer {
            positions: vec![[0.; 3], [1.; 3], [2.; 3]],
            normals: vec![[0., 0., 1.]; 3],
            colors_rgba: vec![[1, 2, 3, 4], [5, 6, 7, 8], [9, 10, 11, 12]],
            quality: Some(vec![0.1, 0.1, 0.9]),
            selected: vec![false, true, true],
            revision: 7,
            ..Default::default()
        });
        store.clouds.insert(id, original.clone());
        let command = |threshold| EditCmd::OnSelection {
            target: id,
            epoch: 0,
            revision: 7,
            command: Box::new(EditCmd::RemoveLowQualityPoints {
                target: id,
                min_quality: threshold,
            }),
        };
        assert!(handle_point_edit_cmd(&mut store, &mut state, &mut events, command(f32::NAN)).is_err());
        handle_point_edit_cmd(&mut store, &mut state, &mut events, command(0.0)).unwrap();
        assert!(Arc::ptr_eq(&original, &store.clouds[&id]));
        assert!(events.is_empty());
        handle_point_edit_cmd(&mut store, &mut state, &mut events, command(0.5)).unwrap();
        let result = &store.clouds[&id];
        assert_eq!(result.positions, vec![[0.; 3], [2.; 3]]);
        assert_eq!(result.colors_rgba, vec![[1, 2, 3, 4], [9, 10, 11, 12]]);
        assert_eq!(result.quality, Some(vec![0.1, 0.9]));
        assert_eq!(result.selected, vec![false, true]);
        assert_eq!(result.revision, 8);
        assert_eq!(original.positions.len(), 3);
    }

    #[test]
    fn roi_geometry_filters_match_subset_kernels_and_preserve_exterior_bits() {
        let id = SceneNodeId(1);
        let points: Vec<[f64; 3]> = (0..100)
            .map(|i| [(i % 10) as f64, (i / 10) as f64, 0.])
            .chain([[300., 200., 100.]])
            .collect();
        let commands = [
            EditCmd::RemoveOutliers {
                target: id,
                std_ratio: 1.0,
            },
            EditCmd::RemoveIsolatedComponents {
                target: id,
                min_ratio: 0.1,
            },
            EditCmd::AutoRemoveFloor {
                target: id,
                distance_mm: 0.2,
            },
            EditCmd::RemoveFloorPlane {
                target: id,
                plane_normal: [0., 0., 1.],
                plane_d: 0.,
                distance_mm: 0.2,
                remove_below: false,
            },
        ];
        for command in commands {
            let expected = match command {
                EditCmd::RemoveOutliers { .. } => {
                    editing::remove_statistical_outliers(&points, 16, 1.)
                }
                EditCmd::RemoveIsolatedComponents { .. } => {
                    editing::remove_isolated_components(&points, 4., 0.1f32 as f64)
                }
                EditCmd::AutoRemoveFloor { .. } => {
                    editing::remove_dominant_plane(&points, 0.2f32 as f64, 120)
                        .unwrap()
                        .1
                }
                _ => editing::remove_plane(&points, [0., 0., 1.], 0., 0.2f32 as f64, false),
            };
            assert!(expected.len() < points.len());
            let exterior = [-0.0, f32::from_bits(0x7fc00123), 0.];
            let mut positions = vec![exterior];
            positions.extend(points.iter().map(|p| p.map(|x| x as f32)));
            let n = positions.len();
            let mut selected = vec![true; n];
            selected[0] = false;
            let original = Arc::new(PointCloudBuffer {
                positions,
                selected,
                colors_rgba: vec![[11, 22, 33, 44]; n],
                normals: vec![[0., 0., 1.]; n],
                quality: Some(vec![0.31; n]),
                deviation_mm: Some(vec![-0.0; n]),
                revision: 3,
                ..Default::default()
            });
            let mut store = SceneStore::default();
            store.clouds.insert(id, original.clone());
            let mut state = AppStateSnapshot::default();
            let mut events = Vec::new();
            if matches!(command, EditCmd::RemoveOutliers { .. } | EditCmd::RemoveIsolatedComponents { .. }) {
                let outliers = matches!(command, EditCmd::RemoveOutliers { .. });
                let preview = EditCmd::PreviewCleanup {
                    target: id,
                    std_ratio: outliers.then_some(1.),
                    min_island_ratio: (!outliers).then_some(0.1),
                    min_quality: None,
                };
                handle_point_edit_cmd(&mut store, &mut state, &mut events, EditCmd::OnSelection {
                    target: id, epoch: 0, revision: 3, command: Box::new(preview),
                }).unwrap();
                let matches = &store.clouds[&id];
                assert_eq!(matches.positions.len(), n);
                assert!(!matches.selected[0]);
                for i in 0..points.len() {
                    assert_eq!(matches.selected[i + 1], !expected.contains(&i));
                }
                store.clouds.insert(id, original.clone());
                events.clear();
            }
            handle_point_edit_cmd(
                &mut store,
                &mut state,
                &mut events,
                EditCmd::OnSelection {
                    target: id,
                    epoch: 0,
                    revision: 3,
                    command: Box::new(command),
                },
            )
            .unwrap();
            let result = &store.clouds[&id];
            assert_eq!(
                result.positions[0].map(f32::to_bits),
                exterior.map(f32::to_bits)
            );
            assert_eq!(result.colors_rgba[0], original.colors_rgba[0]);
            assert_eq!(
                result.deviation_mm.as_ref().unwrap()[0].to_bits(),
                (-0.0f32).to_bits()
            );
            assert!(!result.selected[0]);
            assert_eq!(result.positions.len(), expected.len() + 1);
            for (p, i) in result.positions[1..].iter().zip(expected) {
                assert_eq!(*p, original.positions[i + 1]);
            }
        }
    }

    #[test]
    fn roi_small_selection_noops_do_not_publish_or_clone() {
        let id = SceneNodeId(1);
        for command in [
            EditCmd::RemoveOutliers {
                target: id,
                std_ratio: 1.0,
            },
            EditCmd::RemoveIsolatedComponents {
                target: id,
                min_ratio: 0.1,
            },
            EditCmd::AutoRemoveFloor {
                target: id,
                distance_mm: 0.2,
            },
            EditCmd::RemoveFloorPlane {
                target: id,
                plane_normal: [0., 0., 1.],
                plane_d: -100.,
                distance_mm: 0.2,
                remove_below: false,
            },
        ] {
            let original = Arc::new(PointCloudBuffer {
                positions: vec![[0.; 3], [1.; 3]],
                selected: vec![true, false],
                revision: 5,
                ..Default::default()
            });
            let mut store = SceneStore::default();
            store.clouds.insert(id, original.clone());
            let mut state = AppStateSnapshot::default();
            let mut events = Vec::new();
            handle_point_edit_cmd(
                &mut store,
                &mut state,
                &mut events,
                EditCmd::OnSelection {
                    target: id,
                    epoch: 0,
                    revision: 5,
                    command: Box::new(command),
                },
            )
            .unwrap();
            assert!(Arc::ptr_eq(&original, &store.clouds[&id]));
            assert!(events.is_empty());
        }
    }

    #[test]
    fn roi_global_apply_clears_stale_preview_in_same_job() {
        let id = SceneNodeId(1);
        let mut store = SceneStore::default();
        store.clouds.insert(
            id,
            Arc::new(PointCloudBuffer {
                positions: vec![[0.; 3]; 3],
                quality: Some(vec![0.9; 3]),
                selected: vec![true, false, false],
                revision: 1,
                ..Default::default()
            }),
        );
        let mut state = AppStateSnapshot::default();
        let mut events = Vec::new();
        handle_point_edit_cmd(
            &mut store,
            &mut state,
            &mut events,
            EditCmd::RemoveLowQualityPoints {
                target: id,
                min_quality: 0.1,
            },
        )
        .unwrap();
        assert!(!store.clouds[&id].selected.iter().any(|&s| s));
        assert_eq!(store.clouds[&id].positions.len(), 3);
    }

    #[test]
    fn roi_outliers_protect_supported_observations_in_preview_and_apply() {
        let target = SceneNodeId(2);
        let mut positions = vec![[-100., 0., 0.]];
        positions.extend((0..100).map(|i| [(i % 10) as f32, (i / 10) as f32, 0.]));
        positions.extend([[100., 0., 0.], [200., 0., 0.]]);
        let mut q = vec![0.1; positions.len()];
        q[102] = 0.95;
        let mut selected = vec![true; positions.len()];
        selected[0] = false;
        let input = Arc::new(PointCloudBuffer {
            positions, quality: Some(q), selected, revision: 1, ..Default::default()
        });
        for preview in [true, false] {
            let mut store = SceneStore::default();
            store.clouds.insert(target, input.clone());
            let command = if preview {
                EditCmd::PreviewCleanup { target, std_ratio: Some(2.), min_quality: None, min_island_ratio: None }
            } else {
                EditCmd::RemoveOutliers { target, std_ratio: 2. }
            };
            handle_point_edit_cmd(&mut store, &mut AppStateSnapshot::default(), &mut vec![],
                EditCmd::OnSelection { target, epoch: 0, revision: 1, command: Box::new(command) }).unwrap();
            let out = &store.clouds[&target];
            if preview {
                assert!(!out.selected[0] && out.selected[101] && !out.selected[102]);
            } else {
                assert_eq!(out.positions[0], input.positions[0]);
                assert!(!out.positions.contains(&input.positions[101]));
                assert!(out.positions.contains(&input.positions[102]));
            }
        }
    }

    #[test]
    fn preview_apply_use_same_support_and_invalid_threshold_is_atomic() {
        let mut store = SceneStore::default();
        let mut state = AppStateSnapshot::default();
        let mut events = vec![];
        let target = SceneNodeId(2);
        let mut p: Vec<_> = (0..100)
            .map(|i| [(i % 10) as f32, (i / 10) as f32, 0.])
            .collect();
        p.extend([[100., 0., 0.], [200., 0., 0.]]);
        let mut q = vec![0.1; 102];
        q[101] = 0.95;
        store.clouds.insert(
            target,
            Arc::new(PointCloudBuffer {
                positions: p.clone(),
                quality: Some(q),
                ..Default::default()
            }),
        );
        let preview = |min_quality| EditCmd::PreviewCleanup {
            target,
            std_ratio: Some(2.),
            min_quality,
            min_island_ratio: None,
        };
        handle_point_edit_cmd(&mut store, &mut state, &mut events, preview(None)).unwrap();
        let mask = store.clouds[&target].selected.clone();
        assert!(mask[100] && !mask[101]);
        handle_point_edit_cmd(
            &mut store,
            &mut state,
            &mut events,
            EditCmd::RemoveOutliers {
                target,
                std_ratio: 2.,
            },
        )
        .unwrap();
        assert_eq!(
            store.clouds[&target].positions,
            p.into_iter()
                .zip(mask)
                .filter_map(|(p, m)| (!m).then_some(p))
                .collect::<Vec<_>>()
        );
        let before = store.clouds[&target].clone();
        assert!(
            handle_point_edit_cmd(&mut store, &mut state, &mut events, preview(Some(f32::NAN)))
                .is_err()
        );
        assert!(
            handle_point_edit_cmd(
                &mut store,
                &mut state,
                &mut events,
                EditCmd::RemoveLowQualityPoints {
                    target,
                    min_quality: f32::NAN
                }
            )
            .is_err()
        );
        assert!(Arc::ptr_eq(&before, &store.clouds[&target]));
    }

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
