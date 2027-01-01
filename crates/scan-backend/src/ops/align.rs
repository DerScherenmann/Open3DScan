//! Coordinate System Alignment, Multi-Scan Registration (Auto ICP / Markers / Pair-by-Points),
//! and Unified Multi-Scan Merging.

use std::sync::Arc;

use scan_api::{
    AlignMethod, AppStateSnapshot, BackendEvent, CoordAlignAction, DetectedMarker, EditCmd,
    LogLevel, PointCloudBuffer, SceneNode, SceneNodeId, SceneNodeKind,
};
use scan_slam::{IcpConfig, Pose3, metrology, multiscan, tracker};

use super::{
    SceneStore, apply_pose_to_node, collect_node_points64, compute_bounds, compute_bounds64,
    identity_mat4, push_log,
};

pub(super) fn coordinate_pose(pts64: &[[f64;3]], action:CoordAlignAction) -> Result<(Pose3,&'static str),String> {
    if pts64.is_empty() {
        return Err("Target node is empty".into());
    }
    let (mn, mx) = compute_bounds64(pts64);
    let center = [
        0.5 * (mn[0] + mx[0]),
        0.5 * (mn[1] + mx[1]),
        0.5 * (mn[2] + mx[2]),
    ];
    let (pose, label) = match action {
        CoordAlignAction::AutoPcaXy { place_on_xy, center_xy } => (
            metrology::auto_align_to_xy(pts64, place_on_xy, center_xy)
                .ok_or("PCA coordinate alignment failed (need >= 3 points)")?,
            "Auto-aligned to X-Y plane (PCA)",
        ),
        CoordAlignAction::PlaneToXy { points, flip_up, center_xy } => {
            let [a, b, c] = points.map(|p| p.map(f64::from));
            let pose = metrology::align_plane_to_xy(pts64, a, b, c, flip_up, center_xy)
                .ok_or("Pick 3 distinct, non-collinear points")?;
            (pose, "Aligned 3-point plane onto X-Y plane")
        }
        CoordAlignAction::PlaceOnXyPlane => (
            Pose3 { r: Pose3::identity().r, t: [0.0, 0.0, -mn[2]] },
            "Placed object flush on X-Y plane (min Z = 0)",
        ),
        CoordAlignAction::CenterOnZAxis => (
            Pose3 { r: Pose3::identity().r, t: [-center[0], -center[1], 0.0] },
            "Centered object on Z axis (X = 0, Y = 0)",
        ),
        CoordAlignAction::AutoPca {
            place_on_xz,
            center_xz,
        } => {
            let p = metrology::auto_align_to_coord_system(pts64, place_on_xz, center_xz)
                .ok_or_else(|| {
                "PCA coordinate alignment failed (need >= 3 points)".to_string()
            })?;
            (p, "Auto-aligned to coordinate system (PCA)")
        }
        CoordAlignAction::PlaneToXz {
            points,
            flip_up,
            center_xz,
        } => {
            let p0 = [
                points[0][0] as f64,
                points[0][1] as f64,
                points[0][2] as f64,
            ];
            let p1 = [
                points[1][0] as f64,
                points[1][1] as f64,
                points[1][2] as f64,
            ];
            let p2 = [
                points[2][0] as f64,
                points[2][1] as f64,
                points[2][2] as f64,
            ];
            let p = metrology::align_plane_to_xz(pts64, p0, p1, p2, flip_up, center_xz)
                .ok_or_else(|| {
                    "Picked points are collinear — pick 3 spread points".to_string()
                })?;
            (p, "Aligned 3-point plane onto X-Z plane")
        }
        CoordAlignAction::PlaceOnXzPlane => (
            Pose3 {
                r: Pose3::identity().r,
                t: [0.0, -mn[1], 0.0],
            },
            "Placed object flush on X-Z plane (min Y = 0)",
        ),
        CoordAlignAction::CenterOnYAxis => (
            Pose3 {
                r: Pose3::identity().r,
                t: [-center[0], 0.0, -center[2]],
            },
            "Centered object on Y axis (X = 0, Z = 0)",
        ),
        CoordAlignAction::CenterOrigin => (
            Pose3 {
                r: Pose3::identity().r,
                t: [-center[0], -center[1], -center[2]],
            },
            "Centered object at world origin (0, 0, 0)",
        ),
        CoordAlignAction::Transform {
            rot_deg,
            translate_mm,
        } => {
            let p = metrology::pose_from_euler_deg_and_translation(
                [rot_deg[0] as f64, rot_deg[1] as f64, rot_deg[2] as f64],
                [
                    translate_mm[0] as f64,
                    translate_mm[1] as f64,
                    translate_mm[2] as f64,
                ],
                center,
            );
            (p, "Applied coordinate system transform")
        }
    };
    if !pose.t.iter().chain(pose.r.iter().flatten()).all(|v|v.is_finite()) {
        return Err("Invalid coordinate transform".into());
    }
    Ok((pose,label))
}

pub(super) fn handle_align_cmd(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    cmd: EditCmd,
) -> Result<(), String> {
    let (cmd, replace) = match cmd {
        EditCmd::RebuildMerge { project_epoch, recipe, sources, voxel_mm, variant } => {
            super::merge_history::check(store, state, project_epoch, &recipe, &sources, voxel_mm, variant)?;
            (EditCmd::MergeScans { sources: recipe.sources, voxel_mm }, (!variant).then_some(recipe.target))
        }
        other => (other, None),
    };
    match cmd {
        EditCmd::AlignToCoordSystem { target, action } => {
            let pts64 = collect_node_points64(store, target)
                .ok_or_else(|| "Target node has no geometry".to_string())?;
            let (pose,label) = coordinate_pose(&pts64, action)?;
            apply_pose_to_node(store, state, events, target, &pose)?;
            push_log(state, events, LogLevel::Info, label);
        }
        EditCmd::AlignScans { sources, method } => {
            if sources.len() < 2 {
                return Err("Select at least 2 point clouds to align".into());
            }
            if method == AlignMethod::ManualThreePoint {
                return Err("Use Split-Screen Pair Align to pick matching points/markers".into());
            }
            let ref_id = sources[0];
            let (ref_pts, ref_nrms, ref_markers) = extract_cloud_for_align(store, ref_id)?;
            let ref_sub = subsample_pts_nrms(&ref_pts, &ref_nrms, 6000);
            // A failed command creates no undo entry. Solve every pose against
            // the unchanged reference before publishing any scene changes.
            let mut planned = Vec::with_capacity(sources.len() - 1);
            let mut seen = std::collections::HashSet::from([ref_id]);
            let mut total_rms = 0.0f64;
            let mut reports = Vec::new();

            for &mov_id in &sources[1..] {
                if !seen.insert(mov_id) {
                    return Err("Select each scan only once for alignment".into());
                }
                store.require_editable_result(mov_id)?;
                let (mov_pts, _mov_nrms, mov_markers) = extract_cloud_for_align(store, mov_id)?;
                let mov_sub = subsample_pts(&mov_pts, 4000);
                let icp_cfg = match method {
                    AlignMethod::GlobalBundleRefine => IcpConfig {
                        max_iterations: 40,
                        max_correspondence_dist_mm: 8.0,
                        convergence_eps: 1e-5,
                    },
                    _ => IcpConfig {
                        max_iterations: 25,
                        max_correspondence_dist_mm: 15.0,
                        convergence_eps: 1e-4,
                    },
                };

                let res = match method {
                    AlignMethod::MarkerBased => {
                        if mov_markers.len() < 3 || ref_markers.len() < 3 {
                            return Err(
                                "Auto marker align needs >= 3 markers per scan — use Split-Screen Pair Align"
                                    .into(),
                            );
                        }
                        let m_res = multiscan::auto_align_by_markers(
                            &mov_markers,
                            &ref_markers,
                            1.5,
                            2.5,
                        )
                        .ok_or_else(|| {
                            "No matching 3-marker constellation found — use Split-Screen Pair Align"
                                .to_string()
                        })?;
                        if let Some(icp) = tracker::icp_point_to_plane(
                            &mov_sub,
                            &ref_sub.0,
                            &ref_sub.1,
                            m_res.pose,
                            IcpConfig {
                                max_iterations: 15,
                                max_correspondence_dist_mm: 5.0,
                                convergence_eps: 1e-4,
                            },
                        ) {
                            multiscan::MultiScanAlignResult {
                                pose: icp.pose,
                                inliers: icp.inliers,
                                rms_mm: icp.rms_error_mm,
                            }
                        } else {
                            m_res
                        }
                    }
                    AlignMethod::AutoFeature | AlignMethod::GlobalBundleRefine => {
                        let sm = (mov_markers.len() >= 3).then_some(mov_markers.as_slice());
                        let dm = (ref_markers.len() >= 3).then_some(ref_markers.as_slice());
                        multiscan::auto_align_scans(
                            &mov_sub,
                            &ref_sub.0,
                            &ref_sub.1,
                            sm,
                            dm,
                            icp_cfg,
                        )
                        .ok_or_else(|| {
                            "Auto ICP could not converge — align roughly with Split-Screen Pair Align first"
                                .to_string()
                        })?
                    }
                    AlignMethod::ManualThreePoint => unreachable!(),
                };

                if matches!(method, AlignMethod::AutoFeature | AlignMethod::GlobalBundleRefine) {
                    let (forward, reverse) = overlap_samples(&mov_sub, &ref_sub.0, &res.pose);
                    if !res.rms_mm.is_finite() || forward < 0.15 || reverse < 0.15 {
                        return Err(format!(
                            "Scan #{} ↔ #{}: Überlappung / overlap {:.1}% / {:.1}% (< 15% or invalid RMS). Keine Änderung. Punktpaare wählen / use Split-Screen Pair Align.",
                            mov_id.0, ref_id.0, forward * 100., reverse * 100.
                        ));
                    }
                    reports.push(format!(
                        "ICP #{} → #{} / reverse (< 5 mm): {:.1}% / {:.1}%, RMS {:.3} mm",
                        mov_id.0, ref_id.0, forward * 100., reverse * 100., res.rms_mm
                    ));
                }
                let fit = super::cuts::registration::checked_fit(ref_id, method, res.pose)?;
                planned.push((mov_id, fit));
                total_rms += res.rms_mm;
            }
            // All targets are distinct, present and editable. Applying a pose
            // changes neither node membership nor archive ownership.
            let aligned_count = planned.len();
            for (mov_id, fit) in planned {
                super::cuts::registration::apply(store, state, events, mov_id, fit)?;
                if let Some(n) = state.scene.iter_mut().find(|n| n.id == mov_id) {
                    n.visible = true;
                }
            }
            if let Some(n) = state.scene.iter_mut().find(|n| n.id == ref_id) {
                n.visible = true;
            }
            for report in reports {
                push_log(state, events, LogLevel::Info, report);
            }
            let avg_rms = total_rms / aligned_count.max(1) as f64;
            push_log(
                state,
                events,
                LogLevel::Info,
                format!(
                    "Aligned {aligned_count} scan(s) to reference using {method:?} (avg RMS {avg_rms:.3} mm)"
                ),
            );
        }
        EditCmd::AlignPairByPoints {
            reference,
            moving,
            pairs,
            refine_icp,
        } => {
            if reference == moving {
                return Err("Reference and moving scans must be different".into());
            }
            if pairs.len() < 3 {
                return Err("Pick at least 3 corresponding marker/point pairs".into());
            }
            // Split-screen picks carry only CAD coordinates, not marker IDs.
            for id in [reference, moving] {
                if let Some(cloud) = store.clouds.get(&id) && store.has_marker_roles(id) {
                    let (_, roles) = store.marker_roles(id, &cloud.markers);
                    let blocked: std::collections::HashSet<_> = cloud.markers.iter().zip(roles)
                        .filter(|(_, role)| *role != scan_api::MarkerRole::Object)
                        .map(|(m, _)| super::sources::point_key(m.position_mm)).collect();
                    if pairs.iter().any(|&(r,m)| blocked.contains(&super::sources::point_key(if id == reference {r} else {m}))) {
                        return Err("Only object markers can be used for alignment".into());
                    }
                }
            }
            let ref_pts_pair: Vec<[f64; 3]> = pairs
                .iter()
                .map(|(r, _)| [r[0] as f64, r[1] as f64, r[2] as f64])
                .collect();
            let mov_pts_pair: Vec<[f64; 3]> = pairs
                .iter()
                .map(|(_, m)| [m[0] as f64, m[1] as f64, m[2] as f64])
                .collect();

            let mut pose = tracker::align_correspondences(&mov_pts_pair, &ref_pts_pair)
                .ok_or_else(|| {
                    "Picked points are degenerate/collinear — spread points across the scan"
                        .to_string()
                })?;

            let pair_rms = (mov_pts_pair
                .iter()
                .zip(ref_pts_pair.iter())
                .map(|(m, r)| {
                    let tp = pose.transform_point(*m);
                    let dx = tp[0] - r[0];
                    let dy = tp[1] - r[1];
                    let dz = tp[2] - r[2];
                    dx * dx + dy * dy + dz * dz
                })
                .sum::<f64>()
                / pairs.len() as f64)
                .sqrt();

            let mut final_rms = pair_rms;
            let mut icp_note = "";
            if refine_icp {
                let (ref_pts, ref_nrms, _) = extract_cloud_for_align(store, reference)?;
                let (mov_pts, _, _) = extract_cloud_for_align(store, moving)?;
                let ref_sub = subsample_pts_nrms(&ref_pts, &ref_nrms, 6000);
                let mov_sub = subsample_pts(&mov_pts, 4000);
                if let Some(icp) = tracker::icp_point_to_plane(
                    &mov_sub,
                    &ref_sub.0,
                    &ref_sub.1,
                    pose,
                    IcpConfig {
                        max_iterations: 20,
                        max_correspondence_dist_mm: 8.0,
                        convergence_eps: 1e-4,
                    },
                ) {
                    pose = icp.pose;
                    final_rms = icp.rms_error_mm;
                    icp_note = " + ICP";
                }
            }

            let fit = super::cuts::registration::checked_fit(reference, AlignMethod::ManualThreePoint, pose)?;
            super::cuts::registration::apply(store, state, events, moving, fit)?;
            for id in [reference, moving] {
                if let Some(n) = state.scene.iter_mut().find(|n| n.id == id) {
                    n.visible = true;
                }
            }
            push_log(
                state,
                events,
                LogLevel::Info,
                format!(
                    "Aligned scan #{} to #{} using {} pairs{icp_note} (RMS {final_rms:.3} mm)",
                    moving.0,
                    reference.0,
                    pairs.len()
                ),
            );
        }
        EditCmd::MergeScans { sources, voxel_mm } => {
            let mut sources = sources;
            sources.sort_unstable_by_key(|id| id.0);
            sources.dedup();
            if !voxel_mm.is_finite() || voxel_mm <= 0.0 {
                return Err("Merge voxel size must be positive and finite".into());
            }
            if sources.len() < 2 {
                return Err("Select at least 2 scans to merge".into());
            }
            type MergeCloud = (Vec<[f64; 3]>, Vec<[f64; 3]>, Vec<[u8; 3]>);
            let mut scan_data: Vec<MergeCloud> = Vec::with_capacity(sources.len());
            let mut merged_markers: Vec<DetectedMarker> = Vec::new();
            use scan_api::MarkerRole::{Reference, Local, Object};
            let mut merged_roles = Vec::new();
            let mut tagged = false;
            let mut min_spacing = f32::INFINITY;
            let mut retained = Vec::new();
            // Node IDs and volume pointers can differ across branches and reloads.
            // A retained measurement may contribute in only one coordinate frame.
            let mut poses = std::collections::HashMap::new();

            for &id in &sources {
                let Some(cloud) = store.clouds.get(&id) else {
                    return Err(format!("Node #{} is not a point cloud", id.0));
                };
                if cloud.positions.is_empty() {
                    continue;
                }
                if cloud.point_spacing_mm > 0.0 {
                    min_spacing = min_spacing.min(cloud.point_spacing_mm);
                }
                let pts: Vec<[f64; 3]> = cloud
                    .positions
                    .iter()
                    .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
                    .collect();
                let nrms: Vec<[f64; 3]> = if cloud.normals.len() == cloud.positions.len() {
                    cloud
                        .normals
                        .iter()
                        .map(|n| [n[0] as f64, n[1] as f64, n[2] as f64])
                        .collect()
                } else {
                    multiscan::estimate_normals(&pts, (voxel_mm * 3.0).max(2.0) as f64)
                };
                let cols: Vec<[u8; 3]> = if cloud.colors_rgba.len() == cloud.positions.len() {
                    cloud
                        .colors_rgba
                        .iter()
                        .map(|c| [c[0], c[1], c[2]])
                        .collect()
                } else {
                    vec![[200, 214, 232]; pts.len()]
                };
                let mut entries = store.sources_for(id);
                if entries.is_empty() {
                    // Imported clouds have no scan-time history. Keep a labelled
                    // reconstruction alongside genuine sources, never replace them.
                    let mut volume = scan_slam::TsdfVolume::new(0.5);
                    volume
                        .integrate_points_world(&pts, &nrms, Some(&cols), None, 2.5)
                        .map_err(|error| format!("imported-cloud TSDF fusion rejected: {error}"))?;
                    entries.push(super::sources::TsdfSource {
                        origin: id,
                        volume: Arc::new(std::sync::Mutex::new(volume)),
                        pose: Pose3::identity(),
                        support: cloud.positions.clone(),
                        owners: cloud.positions.clone(),
                        original: false,
                        smoothing: None,
                    });
                }
                for entry in &entries {
                    // Smoothed fields keep distinct volume IDs, but inherit the measurement frame.
                    let measurement = entry.smoothing.map_or(entry.origin, |s| s.parent_origin);
                    let (pose, first) = poses.entry(measurement).or_insert((entry.pose, id));
                    if *pose != entry.pose {
                        return Err(format!(
                            "Messung #{} hat unterschiedliche Posen in den Wolken #{} und #{}. \
                             Bitte nur eine Variante auswählen oder die Ausrichtung angleichen.",
                            measurement.0, first.0, id.0
                        ));
                    }
                }
                retained.extend(entries);
                tagged |= store.has_marker_roles(id);
                let (_, roles) = store.marker_roles(id, &cloud.markers);
                for (m, role) in cloud.markers.iter().zip(roles) {
                    let dup = merged_markers.iter().position(|existing| {
                        let dx = existing.position_mm[0] - m.position_mm[0];
                        let dy = existing.position_mm[1] - m.position_mm[1];
                        let dz = existing.position_mm[2] - m.position_mm[2];
                        dx * dx + dy * dy + dz * dz < 9.0
                    });
                    if let Some(i) = dup {
                        // A coincident object pick cannot promote a fixture.
                        merged_roles[i] = match (merged_roles[i], role) {
                            (Reference, _) | (_, Reference) => Reference,
                            (Local, _) | (_, Local) => Local,
                            _ => Object,
                        };
                    } else {
                        merged_markers.push(*m);
                        merged_roles.push(role);
                    }
                }
                scan_data.push((pts, nrms, cols));
            }
            if scan_data.len() < 2 {
                return Err("Need at least 2 non-empty point clouds to merge".into());
            }
            let refs: Vec<multiscan::AlignedScanRef<'_>> = scan_data
                .iter()
                .map(|(p, n, c)| multiscan::AlignedScanRef {
                    points: p,
                    normals: n,
                    colors: Some(c),
                    pose: Pose3::identity(),
                })
                .collect();

            let scores: Option<Vec<_>> = sources
                .iter()
                .map(|id| &store.clouds[id])
                .filter(|c| !c.positions.is_empty())
                .map(|c| c.quality.as_deref())
                .collect();
            let multiscan::MergedDisplay {
                points: out_pts,
                normals: out_nrms,
                colors: out_cols,
                quality,
                cells,
            } = multiscan::merge_supported(&refs, voxel_mm.max(0.05) as f64, scores.as_deref())?;
            let cell = voxel_mm.max(0.05);
            let owners: std::collections::HashMap<_, _> = cells
                .into_iter()
                .zip(out_pts.iter().map(|p| p.map(|v| v as f32)))
                .collect();
            for entry in &mut retained {
                for owner in &mut entry.owners {
                    *owner = *owners
                        .get(&super::sources::voxel_key(*owner, cell))
                        .ok_or("Cannot map retained source support to merged point")?;
                }
            }
            let positions: Vec<[f32; 3]> = out_pts
                .into_iter()
                .map(|p| [p[0] as f32, p[1] as f32, p[2] as f32])
                .collect();
            let normals: Vec<[f32; 3]> = out_nrms
                .into_iter()
                .map(|n| [n[0] as f32, n[1] as f32, n[2] as f32])
                .collect();
            let colors_rgba: Vec<[u8; 4]> = out_cols
                .into_iter()
                .map(|c| [c[0], c[1], c[2], 255])
                .collect();
            let bounds = compute_bounds(&positions);
            let vcount = positions.len();
            let spacing = if min_spacing.is_finite() {
                min_spacing.max(voxel_mm)
            } else {
                voxel_mm
            };

            // Flatten aliases of the same original history at the same pose.
            // Union support, but never give duplicate observations extra weight.
            let mut unique: Vec<super::sources::TsdfSource> = Vec::new();
            for entry in retained {
                if let Some(previous) = unique.iter_mut().find(|s| {
                    s.origin == entry.origin && s.pose == entry.pose && s.original == entry.original
                }) {
                    // Spatial branches share lineage but not necessarily the same
                    // voxels. Union the actual samples before uniting their masks.
                    if !Arc::ptr_eq(&previous.volume, &entry.volume) {
                        let joined = {
                            let left = previous.volume.lock().map_err(|_| "Source unavailable")?;
                            let right = entry.volume.lock().map_err(|_| "Source unavailable")?;
                            left.union_subsets(&right)?
                        };
                        previous.volume = Arc::new(std::sync::Mutex::new(joined));
                    }
                    let mut keys: std::collections::HashSet<_> = previous
                        .support
                        .iter()
                        .copied()
                        .map(super::sources::point_key)
                        .collect();
                    for (p, owner) in entry.support.into_iter().zip(entry.owners) {
                        if keys.insert(super::sources::point_key(p)) {
                            previous.support.push(p);
                            previous.owners.push(owner);
                        }
                    }
                } else {
                    unique.push(entry);
                }
            }
            let merged_id = replace.unwrap_or(SceneNodeId(store.next_id));
            let revision = replace.map_or(1, |id| store.clouds[&id].revision + 1);
            if tagged {
                let mode = if merged_roles.contains(&Reference) { scan_api::MarkerMode::Hybrid } else { scan_api::MarkerMode::Local };
                store.record_marker_roles(merged_id, mode, &merged_markers, &merged_roles)?;
            } else if replace.is_some() {
                store.forget_marker_roles(merged_id);
            }
            if replace.is_none() { store.alloc_id(); }
            store.merged_sources.insert(merged_id, Arc::new(unique));
            store.clouds.insert(
                merged_id,
                Arc::new(PointCloudBuffer {
                    positions,
                    normals,
                    colors_rgba,
                    deviation_mm: None,
                    quality,
                    selected: Vec::new(),
                    markers: merged_markers,
                    point_spacing_mm: spacing,
                    unchanged_prefix_len: 0,
                    revision,
                }),
            );
            if replace.is_some() {
                let node = state.scene.iter_mut().find(|n| n.id == merged_id).unwrap();
                node.vertex_count = vcount;
                node.bounds_mm = bounds;
                node.transform = identity_mat4();
            } else {
                for &src_id in &sources {
                    if let Some(n) = state.scene.iter_mut().find(|n| n.id == src_id) {
                        n.visible = false;
                    }
                }
                state.scene.push(SceneNode {
                    id: merged_id,
                    name: format!("Merged_{} ({} scans)", merged_id.0, sources.len()),
                    kind: SceneNodeKind::PointCloud,
                    visible: true,
                    locked: false,
                    vertex_count: vcount,
                    triangle_count: 0,
                    bounds_mm: bounds,
                    transform: identity_mat4(),
                });
            }
            state.merges.retain(|r| r.target != merged_id);
            state.merges.push(scan_api::MergeRecipe {
                target: merged_id, revision, sources: sources.clone(), voxel_mm: cell,
                edited: false, stale: false,
            });
            state.merges.sort_by_key(|r| r.target.0);
            if replace.is_some() {
                state.rebuild_preview = None;
                for r in &mut state.parametric {
                    if r.enabled && r.source == merged_id && r.fusion.is_none() {
                        r.pending_merge = Some(revision);
                    }
                }
            }
            state.active_node = Some(merged_id);
            state.markers = store.clouds[&merged_id].markers.clone();
            state.device.detected_markers = state.markers.len();
            store.sync_marker_roles(state);
            store.retain_original(state, merged_id, false);
            state.device.total_points = state
                .scene
                .iter()
                .filter(|n| n.kind == SceneNodeKind::PointCloud)
                .map(|n| n.vertex_count)
                .sum();
            events.push(if replace.is_some() {
                BackendEvent::NodeUpdated(merged_id)
            } else {
                BackendEvent::NodeCreated(merged_id)
            });
            push_log(
                state,
                events,
                LogLevel::Info,
                format!(
                    "Merged {} scans into {} ({vcount} pts, {:.2} mm voxel)",
                    sources.len(),
                    merged_id.0,
                    voxel_mm
                ),
            );
        }
        _ => unreachable!("routed to edit module"),
    }
    Ok(())
}

#[allow(clippy::type_complexity)]
fn extract_cloud_for_align(
    store: &SceneStore,
    id: SceneNodeId,
) -> Result<(Vec<[f64; 3]>, Vec<[f64; 3]>, Vec<[f64; 3]>), String> {
    let Some(cloud) = store.clouds.get(&id) else {
        return Err(format!("Node #{} is not a point cloud", id.0));
    };
    if cloud.positions.is_empty() {
        return Err(format!("Point cloud #{} is empty", id.0));
    }
    let pts: Vec<[f64; 3]> = cloud
        .positions
        .iter()
        .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
        .collect();
    let nrms: Vec<[f64; 3]> = if cloud.normals.len() == cloud.positions.len() {
        cloud
            .normals
            .iter()
            .map(|n| [n[0] as f64, n[1] as f64, n[2] as f64])
            .collect()
    } else {
        multiscan::estimate_normals(&pts, 4.0)
    };
    let (_, roles) = store.marker_roles(id, &cloud.markers);
    let markers: Vec<[f64; 3]> = cloud.markers.iter().zip(roles)
        .filter(|(_, role)| *role == scan_api::MarkerRole::Object)
        .map(|(m, _)| m.position_mm.map(f64::from))
        .collect();
    Ok((pts, nrms, markers))
}

/// Conservative proximity screen on the actual ICP samples, not an accuracy
/// estimate. A small point-to-plane residual alone misses tangential offsets.
fn overlap_samples(moving: &[[f64; 3]], fixed: &[[f64; 3]], pose: &Pose3) -> (f64, f64) {
    fn fraction(from: &[[f64; 3]], to: &[[f64; 3]]) -> f64 {
        const RADIUS_MM: f64 = 5.0;
        let grid = tracker::SpatialPointGrid::build(to, RADIUS_MM);
        let hits = from.iter().filter(|&&p| {
            grid.nearest_within(to, p, RADIUS_MM * RADIUS_MM).is_some()
        }).count();
        hits as f64 / from.len().max(1) as f64
    }
    let placed: Vec<_> = moving.iter().map(|&p| pose.transform_point(p)).collect();
    if placed.iter().chain(fixed).flatten().any(|x| !x.is_finite() || x.abs() > 1e9) {
        return (0., 0.);
    }
    (fraction(&placed, fixed), fraction(fixed, &placed))
}

fn subsample_pts(pts: &[[f64; 3]], max_count: usize) -> Vec<[f64; 3]> {
    if pts.len() <= max_count {
        return pts.to_vec();
    }
    let step = (pts.len() / max_count).max(1);
    pts.iter().step_by(step).copied().collect()
}

fn subsample_pts_nrms(
    pts: &[[f64; 3]],
    nrms: &[[f64; 3]],
    max_count: usize,
) -> (Vec<[f64; 3]>, Vec<[f64; 3]>) {
    if pts.len() <= max_count {
        return (pts.to_vec(), nrms.to_vec());
    }
    let step = (pts.len() / max_count).max(1);
    let p = pts.iter().step_by(step).copied().collect();
    let n = nrms.iter().step_by(step).copied().collect();
    (p, n)
}
