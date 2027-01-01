//! Replay plane cuts and exact exclusion masks on a single-placement baseline.
use super::*;
use scan_api::CoordAlignAction as Action;
mod orientation;
pub(super) mod registration;
use scan_api::{CloudFilterKind as Filter, CutHistory, FloorCut, ScanSessionState};

const MAGIC: &[u8] = b"RAPTCU01";
const MASKED: &[u8] = b"RAPTCU02";
const FILTERED: &[u8] = b"RAPTCU03";
const MAX_MASK_POINTS: usize = 8_000_000;
type Record = (u64, Vec<([f32; 3], f32, f32, bool, bool)>);

pub(super) fn append(
    records: &mut Vec<Arc<[u8]>>,
    state: &AppStateSnapshot,
    store: &SceneStore,
) -> Result<(), String> {
    for h in &state.cuts {
        if !store
            .clouds
            .get(&h.target)
            .is_some_and(|c| c.revision == h.revision)
        {
            continue;
        }
        let data: Record = (
            h.target.0,
            h.steps
                .iter()
                .map(|s| {
                    (
                        s.plane_normal,
                        s.plane_d,
                        s.distance_mm,
                        s.remove_below,
                        s.enabled,
                    )
                })
                .collect(),
        );
        let filtered = h
            .steps
            .iter()
            .any(|s| s.filter.is_some() || s.orientation.is_some());
        let masked = filtered || h.steps.iter().any(|s| s.original_ids.is_some());
        let mut bytes = if filtered {
            FILTERED
        } else if masked {
            MASKED
        } else {
            MAGIC
        }
        .to_vec();
        serde_json::to_writer(&mut bytes, &data).map_err(|e| e.to_string())?;
        if masked {
            bytes.push(b'\n');
            for step in &h.steps {
                if filtered {
                    let (tag, value) = match step.filter {
                        None if step.registration.as_ref().is_some_and(|f| f.needs_review) => {
                            (6, 0.)
                        }
                        None if step.registration.is_some() => (5, 0.),
                        None if step.orientation.is_some() => (4, 0.),
                        None => (0, 0.),
                        Some((Filter::Outliers, v)) => (1, v),
                        Some((Filter::Islands, v)) => (2, v),
                        Some((Filter::Quality, v)) => (3, v),
                    };
                    bytes.push(if step.filter.is_some() && step.original_ids.is_some() {
                        tag | 0x80
                    } else {
                        tag
                    });
                    bytes.extend(value.to_le_bytes());
                    if let Some(action) = step.orientation {
                        orientation::encode(action, &mut bytes);
                        if let Some(fit) = &step.registration {
                            registration::encode(fit, &mut bytes);
                        }
                    }
                }
                let ids = step.original_ids.as_deref().unwrap_or_default();
                bytes.extend((ids.len() as u32).to_le_bytes());
                for i in ids {
                    bytes.extend(i.to_le_bytes());
                }
            }
        }
        records.push(bytes.into());
    }
    Ok(())
}

pub(super) fn take(records: &mut Vec<Arc<[u8]>>) -> Result<Vec<CutHistory>, String> {
    let mut result = Vec::new();
    let mut seen = std::collections::HashSet::new();
    for record in records.iter() {
        let filtered = record.starts_with(FILTERED);
        let (data, masks) =
            if let Some(data) = record.strip_prefix(if filtered { FILTERED } else { MASKED }) {
                let split = data
                    .iter()
                    .take(65537)
                    .position(|&b| b == b'\n')
                    .ok_or("Missing cut header")?;
                (&data[..split], Some(&data[split + 1..]))
            } else if let Some(data) = record.strip_prefix(MAGIC) {
                (data, None)
            } else {
                continue;
            };
        if data.len() > 65536 {
            return Err("Oversized cut history".into());
        }
        let (id, rows): Record = serde_json::from_slice(data).map_err(|e| e.to_string())?;
        let mut steps: Vec<_> = rows
            .into_iter()
            .map(
                |(plane_normal, plane_d, distance_mm, remove_below, enabled)| FloorCut {
                    registration: None,
                    filter: None,
                    orientation: None,
                    original_ids: None,
                    plane_normal,
                    plane_d,
                    distance_mm,
                    remove_below,
                    enabled,
                },
            )
            .collect();
        if !seen.insert(id) || steps.is_empty() || steps.len() > 256 || !steps.iter().all(valid) {
            return Err("Invalid cut history".into());
        }
        if let Some(mut bytes) = masks {
            let mut remaining = MAX_MASK_POINTS;
            for step in &mut steps {
                let mut scoped = false;
                if filtered {
                    let (field, tail) = bytes.split_at_checked(5).ok_or("Missing filter")?;
                    bytes = tail;
                    let value = f32::from_le_bytes(field[1..].try_into().unwrap());
                    scoped = field[0] & 0x80 != 0;
                    step.filter = match field[0] & 0x7f {
                        0 if value == 0. => None,
                        1 => Some((Filter::Outliers, value)),
                        2 => Some((Filter::Islands, value)),
                        3 => Some((Filter::Quality, value)),
                        4..=6 if !scoped && value == 0. => {
                            step.orientation = Some(orientation::decode(&mut bytes)?);
                            if field[0] >= 5 {
                                let mut fit = registration::decode(&mut bytes)?;
                                fit.needs_review = field[0] == 6;
                                if fit.reference.0 == id {
                                    return Err("Self registration".into());
                                }
                                step.registration = Some(Arc::new(fit));
                            }
                            None
                        }
                        _ => return Err("Unknown filter".into()),
                    };
                    if !valid(step) {
                        return Err("Invalid filter threshold".into());
                    }
                }
                let (size, tail) = bytes.split_at_checked(4).ok_or("Missing mask size")?;
                let n = u32::from_le_bytes(size.try_into().unwrap()) as usize;
                remaining = remaining.checked_sub(n).ok_or("Oversized masks")?;
                let (ids, tail) = tail.split_at_checked(n * 4).ok_or("Truncated mask")?;
                bytes = tail;
                if (step.orientation.is_some() && n > 0)
                    || scoped != (step.filter.is_some() && n > 0)
                {
                    return Err("Invalid local filter scope".into());
                }
                if n > 0 {
                    let ids: Vec<_> = ids
                        .chunks_exact(4)
                        .map(|v| u32::from_le_bytes(v.try_into().unwrap()))
                        .collect();
                    if ids.windows(2).any(|p| p[0] >= p[1]) {
                        return Err("Unordered mask".into());
                    }
                    step.original_ids = Some(ids.into());
                }
            }
            if !bytes.is_empty() {
                return Err("Trailing mask bytes".into());
            }
        }
        result.push(CutHistory {
            target: SceneNodeId(id),
            steps,
            revision: 0,
        });
    }
    records.retain(|r| !r.starts_with(MAGIC) && !r.starts_with(MASKED) && !r.starts_with(FILTERED));
    Ok(result)
}

pub(super) fn restore(
    store: &SceneStore,
    state: &mut AppStateSnapshot,
    histories: Vec<CutHistory>,
) {
    state.cuts.clear();
    for h in histories {
        if baseline(store, &h).is_some() {
            bind(store, state, h);
        }
    }
}

fn valid(c: &FloorCut) -> bool {
    c.distance_mm.is_finite()
        && c.registration.as_ref().is_none_or(|f| {
            registration::valid_fit(f) && matches!(c.orientation, Some(Action::Transform { .. }))
        })
        && c.orientation
            .is_none_or(|a| orientation::valid(a) && c.filter.is_none() && c.original_ids.is_none())
        && c.filter.is_none_or(|(kind, v)| kind.range().contains(&v))
        && c.distance_mm >= 0.1
        && c.plane_d.is_finite()
        && c.plane_normal.iter().all(|v| v.is_finite())
        && c.plane_normal.iter().any(|v| v.abs() > 1e-6)
}

fn apply_filter(
    base: &PointCloudBuffer,
    positions: &[[f32; 3]],
    mut keep: Vec<usize>,
    kind: Filter,
    value: f32,
) -> Result<Vec<usize>, String> {
    let quality = base.aligned_quality();
    if kind == Filter::Quality {
        let q = quality.ok_or("Missing original quality")?;
        if keep.iter().any(|&i| !(0.0..=1.0).contains(&q[i])) {
            return Err("Invalid original quality".into());
        }
        keep.retain(|&i| q[i] >= value);
        return Ok(keep);
    }
    let pts: Vec<_> = keep.iter().map(|&i| positions[i].map(f64::from)).collect();
    let local = if kind == Filter::Outliers {
        let q = quality.map(|q| keep.iter().map(|&i| q[i]).collect::<Vec<_>>());
        scan_slam::editing::supported_inliers(&pts, 16, value.into(), q.as_deref())?
    } else {
        scan_slam::editing::remove_isolated_components(&pts, 4., value.into())
    };
    Ok(local.into_iter().map(|i| keep[i]).collect())
}

// Both lists are sorted original point indices. Never match by coordinates.
fn contains_next(ids: &[u32], cursor: &mut usize, i: usize) -> bool {
    while *cursor < ids.len() && (ids[*cursor] as usize) < i {
        *cursor += 1;
    }
    ids.get(*cursor).is_some_and(|&v| v as usize == i)
}

struct Replay<'a> {
    positions: std::borrow::Cow<'a, [[f32; 3]]>,
    keep: Vec<usize>,
    pose: Pose3,
}
fn replay<'a>(base: &'a PointCloudBuffer, steps: &[FloorCut]) -> Result<Replay<'a>, String> {
    let mut positions = std::borrow::Cow::Borrowed(base.positions.as_slice());
    let mut pose = Pose3::identity();
    let mut keep: Vec<_> = (0..base.positions.len()).collect();
    for c in steps.iter().filter(|c| c.enabled) {
        if let Some(action) = c.orientation {
            let points: Vec<_> = keep.iter().map(|&i| positions[i].map(f64::from)).collect();
            let delta = if let Some(fit) = &c.registration {
                let frozen = Pose3 {
                    r: fit.rotation,
                    t: fit.translation_mm,
                };
                if action
                    == (Action::Transform {
                        rot_deg: [0.; 3],
                        translate_mm: [0.; 3],
                    })
                {
                    frozen
                } else {
                    let placed: Vec<_> =
                        points.iter().map(|&p| frozen.transform_point(p)).collect();
                    super::align::coordinate_pose(&placed, action)?
                        .0
                        .compose(&frozen)
                }
            } else {
                super::align::coordinate_pose(&points, action)?.0
            };
            pose = delta.compose(&pose);
            let out = positions.to_mut();
            for (&i, p) in keep.iter().zip(points) {
                out[i] = delta.transform_point(p).map(|v| v as f32);
                if !out[i].iter().all(|v| v.is_finite()) {
                    return Err("Invalid transformed position".into());
                }
            }
            continue;
        }
        if let Some((kind, value)) = c.filter {
            if let Some(ids) = &c.original_ids {
                let mut cursor = 0;
                let domain = keep
                    .iter()
                    .copied()
                    .filter(|&i| contains_next(ids, &mut cursor, i))
                    .collect();
                let passed = apply_filter(base, &positions, domain, kind, value)?;
                let mut survivors = passed.into_iter().peekable();
                cursor = 0;
                keep.retain(|&i| {
                    !contains_next(ids, &mut cursor, i) || survivors.next_if_eq(&i).is_some()
                });
            } else {
                keep = apply_filter(base, &positions, keep, kind, value)?;
            }
            continue;
        }
        if let Some(ids) = &c.original_ids {
            let mut cursor = 0;
            keep.retain(|&i| !contains_next(ids, &mut cursor, i));
            continue;
        }
        let points: Vec<_> = keep.iter().map(|&i| positions[i].map(f64::from)).collect();
        let local = scan_slam::editing::remove_plane(
            &points,
            c.plane_normal.map(f64::from),
            c.plane_d.into(),
            c.distance_mm.into(),
            c.remove_below,
        );
        keep = local.into_iter().map(|i| keep[i]).collect();
    }
    Ok(Replay {
        positions,
        keep,
        pose,
    })
}

fn baseline<'a>(
    store: &'a SceneStore,
    h: &CutHistory,
) -> Option<(&'a PointCloudBuffer, Vec<usize>, Pose3)> {
    let original = store.originals.get(&h.target)?;
    let base = &original.cloud;
    let current = store.clouds.get(&h.target)?;
    // Project loading stores even a single retained field as a source list.
    // Only direct bindings can be replayed by original index.
    if let Some(fields) = store.merged_sources.get(&h.target) {
        let ([source], [before]) = (fields.as_slice(), original.sources.as_slice()) else {
            return None;
        };
        if source.origin != before.origin
            || !Arc::ptr_eq(&source.volume, &before.volume)
            || before.owners != base.positions
            || before.support.len() != base.positions.len()
            || source.owners != current.positions
        {
            return None;
        }
    }
    if h.steps
        .iter()
        .filter_map(|s| s.original_ids.as_ref())
        .any(|ids| {
            ids.last()
                .is_none_or(|&i| i as usize >= base.positions.len())
        })
    {
        return None;
    }
    if current.deviation_mm.is_some() || base.deviation_mm.is_some() {
        return None;
    }
    let Replay {
        keep,
        positions,
        pose,
    } = replay(base, &h.steps).ok()?;
    if keep.len() != current.positions.len()
        || !keep
            .iter()
            .zip(&current.positions)
            .all(|(&i, p)| positions[i] == *p)
    {
        return None;
    }
    Some((base, keep, pose))
}

fn selection_ids(h: &CutHistory, selected: &[bool], keep: Vec<usize>) -> Option<Arc<[u32]>> {
    if selected.len() != keep.len() {
        return None;
    }
    let total: usize = h
        .steps
        .iter()
        .filter_map(|s| s.original_ids.as_ref())
        .map(|ids| ids.len())
        .sum();
    let n = selected.iter().filter(|&&b| b).count();
    if n == 0 || n + total > MAX_MASK_POINTS {
        return None;
    }

    let ids = keep
        .into_iter()
        .zip(selected)
        .filter_map(|(i, &sel)| sel.then_some(i))
        .map(u32::try_from)
        .collect::<Result<Vec<_>, _>>()
        .ok()?;
    Some(ids.into())
}

/// Reuse the original-index mask format for scoped floor cuts. Replaying a
/// global plane instead would also delete points outside the picked region.
pub(super) fn prepare_mask(
    store: &SceneStore,
    state: &AppStateSnapshot,
    target: SceneNodeId,
    removed: &[bool],
) -> Option<CutHistory> {
    let mut h = state
        .cuts
        .iter()
        .find(|h| h.target == target)
        .cloned()
        .unwrap_or(CutHistory {
            target,
            ..Default::default()
        });
    if h.steps.len() >= 256 {
        return None;
    }
    let (_, keep, _) = baseline(store, &h)?;
    let ids = selection_ids(&h, removed, keep)?;
    h.steps.push(FloorCut {
        registration: None,
        filter: None,
        original_ids: Some(ids),
        orientation: None,
        plane_normal: [0., 0., 1.],
        plane_d: 0.,
        distance_mm: 0.1,
        remove_below: false,
        enabled: true,
    });
    Some(h)
}

pub(super) fn prepare(
    store: &SceneStore,
    state: &AppStateSnapshot,
    cmd: &EditCmd,
) -> Option<CutHistory> {
    if let EditCmd::AlignToCoordSystem { target, action } = *cmd {
        let mut h = state
            .cuts
            .iter()
            .find(|h| h.target == target)
            .cloned()
            .unwrap_or(CutHistory {
                target,
                ..Default::default()
            });
        if h.steps.len() >= 256 || !orientation::valid(action) {
            return None;
        }
        baseline(store, &h)?;
        h.steps.push(FloorCut {
            registration: None,
            orientation: Some(action),
            filter: None,
            original_ids: None,
            plane_normal: [0., 0., 1.],
            plane_d: 0.,
            distance_mm: 0.1,
            remove_below: false,
            enabled: true,
        });
        return Some(h);
    }
    let (inner, scoped) = match cmd {
        EditCmd::OnSelection { command, .. } => (command.as_ref(), true),
        _ => (cmd, false),
    };
    let filter = match *inner {
        EditCmd::RemoveOutliers { target, std_ratio } => {
            Some((target, Filter::Outliers, std_ratio))
        }
        EditCmd::RemoveIsolatedComponents { target, min_ratio } => {
            Some((target, Filter::Islands, min_ratio))
        }
        EditCmd::RemoveLowQualityPoints {
            target,
            min_quality,
        } => Some((target, Filter::Quality, min_quality)),
        _ => None,
    };
    if let Some((target, kind, value)) = filter {
        let mut h = state
            .cuts
            .iter()
            .find(|h| h.target == target)
            .cloned()
            .unwrap_or(CutHistory {
                target,
                ..Default::default()
            });
        if h.steps.len() >= 256 || !value.is_finite() {
            return None;
        }
        let (base, keep, _) = baseline(store, &h)?;
        if kind != Filter::Islands {
            match (
                base.aligned_quality(),
                store.clouds.get(&target)?.aligned_quality(),
            ) {
                (Some(q), Some(current)) if keep.iter().zip(current).all(|(&i, &v)| q[i] == v) => {}
                (None, None) if kind == Filter::Outliers => {}
                _ => return None,
            }
        }
        let range = kind.range();
        h.steps.push(FloorCut {
            registration: None,
            filter: Some((kind, value.clamp(*range.start(), *range.end()))),
            orientation: None,
            original_ids: if scoped {
                Some(selection_ids(&h, &store.clouds.get(&target)?.selected, keep)?)
            } else {
                None
            },
            plane_normal: [0., 0., 1.],
            plane_d: 0.,
            distance_mm: 0.1,
            remove_below: false,
            enabled: true,
        });
        return Some(h);
    }
    if matches!(cmd, EditCmd::DeleteSelectedPoints) {
        let target = state.active_node?;
        return prepare_mask(store, state, target, &store.clouds.get(&target)?.selected);
    }
    let &EditCmd::RemoveFloorPlane {
        target,
        plane_normal,
        plane_d,
        distance_mm,
        remove_below,
    } = cmd
    else {
        return None;
    };
    let mut h = state
        .cuts
        .iter()
        .find(|h| h.target == target)
        .cloned()
        .unwrap_or(CutHistory {
            target,
            ..Default::default()
        });
    let step = FloorCut {
        registration: None,
        filter: None,
        orientation: None,
        original_ids: None,
        plane_normal,
        plane_d,
        distance_mm: distance_mm.max(0.1),
        remove_below,
        enabled: true,
    };
    if h.steps.len() >= 256 || !valid(&step) {
        return None;
    }
    baseline(store, &h)?;
    h.steps.push(step);
    Some(h)
}

pub(super) fn bind(store: &SceneStore, state: &mut AppStateSnapshot, mut h: CutHistory) {
    h.revision = store.clouds[&h.target].revision;
    state.cuts.retain(|old| old.target != h.target);
    state.cuts.push(h);
}

pub(super) fn revise(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    epoch: u64,
    mut h: CutHistory,
    index: usize,
    step: FloorCut,
) -> Result<(), String> {
    let id = h.target;
    if epoch != state.project_epoch
        || !state.cuts.contains(&h)
        || state.active_job.is_some()
        || state.recording_raw
        || matches!(
            state.device.session_state,
            ScanSessionState::Scanning | ScanSessionState::Paused
        )
        || !state
            .scene
            .iter()
            .any(|n| n.id == id && !n.locked && n.kind == SceneNodeKind::PointCloud)
        || !store
            .clouds
            .get(&id)
            .is_some_and(|c| c.revision == h.revision)
        || !valid(&step)
        || !h.steps.get(index).is_some_and(|old| {
            old.plane_normal == step.plane_normal
                && old.plane_d == step.plane_d
                && old.original_ids == step.original_ids
                && (old.registration == step.registration
                    || old.registration.as_deref().is_some_and(|fit| {
                        fit.needs_review
                            && step.registration.as_deref()
                                == Some(&scan_api::RegistrationFit {
                                    needs_review: false,
                                    ..fit.clone()
                                })
                    }))
                && orientation::compatible(old.orientation, step.orientation)
                && old.filter.map(|f| f.0) == step.filter.map(|f| f.0)
                && ((old.orientation.is_none()
                    && old.original_ids.is_none()
                    && old.filter.is_none())
                    || (old.distance_mm == step.distance_mm
                        && old.remove_below == step.remove_below))
        })
    {
        return Err("Schnitt nicht verfügbar oder geändert".into());
    }
    store.require_editable_result(id)?;
    if h.steps[index].registration != step.registration
        && h.steps[index].orientation == step.orientation
        && h.steps[index].enabled == step.enabled
    {
        // Acknowledging a warning must not rebuild geometry, clear selections or invalidate meshes.
        h.steps[index] = step;
        bind(store, state, h);
        events.push(BackendEvent::NodeUpdated(id));
        return Ok(());
    }
    let (base, _, old_pose) =
        baseline(store, &h).ok_or("Ausgangsdaten geändert. Schnitt nicht anwendbar.")?;
    if h.steps[index] == step {
        return Ok(());
    }
    h.steps[index] = step;
    for later in &mut h.steps[index + 1..] {
        if let Some(fit) = &mut later.registration {
            Arc::make_mut(fit).needs_review = true;
        }
    }
    let Replay {
        keep,
        positions,
        pose,
    } = replay(base, &h.steps)?;
    if keep.is_empty() {
        return Err("Schnitt würde alle Punkte entfernen".into());
    }
    let mut result = cloud_subset(base, &keep);
    result.markers = store.clouds[&id].markers.clone();
    result.selected.clear();
    result.revision = h.revision.checked_add(1).ok_or("Revision overflow")?;
    if pose != Pose3::identity() || matches!(positions, std::borrow::Cow::Owned(_)) {
        for (p, &i) in result.positions.iter_mut().zip(&keep) {
            *p = positions[i];
        }
        for n in &mut result.normals {
            *n = pose.transform_normal(n.map(f64::from)).map(|v| v as f32);
        }
    }
    if store.merged_sources.contains_key(&id) {
        let mut fields = sources::subset_bindings(
            &store.originals[&id].sources,
            &base.positions,
            &keep,
            &result.positions,
        );
        fields[0].pose = pose.compose(&fields[0].pose);
        store.merged_sources.insert(id, Arc::new(fields));
    }
    if pose != old_pose {
        let delta = pose.compose(&old_pose.inverse());
        transform_markers(&mut result.markers, &delta);
        if state.active_node == Some(id) {
            state.markers = result.markers.clone();
        }
        if store.volumes.contains_key(&id) {
            let previous = store.volume_poses.entry(id).or_default();
            *previous = delta.compose(previous);
        }
        store.transform_marker_roles(id, &delta);
    }
    update_node_cloud_stats(state, id, &result);
    store.clouds.insert(id, Arc::new(result));
    bind(store, state, h);
    events.push(BackendEvent::NodeUpdated(id));
    Ok(())
}
