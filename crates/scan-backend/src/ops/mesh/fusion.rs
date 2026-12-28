//! Derive a separate fusion revision. Never integrate the displayed cloud again.
use super::super::sources::{self, TsdfSource, point_key};
use super::*;
use scan_api::{FusionAction, FusionRecipe, PointCloudBuffer, SceneNodeId, SmoothingPreview};
use scan_slam::tsdf::smoothing::FieldFilter;
use std::collections::HashMap;
use std::sync::{
    Mutex,
    atomic::{AtomicU64, Ordering},
};

// Keep preview GPU revisions separate from ordinary clouds, replay fusion and timeline previews.
static NEXT_PREVIEW: AtomicU64 = AtomicU64::new(1 << 61);

pub(in crate::ops) struct Draft {
    input: Arc<PointCloudBuffer>,
    fingerprint: [u8; 32],
    fields: Vec<TsdfSource>,
}

pub(super) fn handle(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    source: SceneNodeId,
    recipe: FusionRecipe,
    action: FusionAction,
) -> Result<(), String> {
    if action == FusionAction::Discard {
        if state
            .smoothing_preview
            .as_ref()
            .is_some_and(|p| p.source == source)
        {
            store.clear_smoothing_preview(state);
        }
        return Ok(());
    }
    let mut node = state
        .scene
        .iter()
        .find(|n| {
            n.id == source
                && store.input_allowed(state, source)
                && !n.locked
                && n.kind == SceneNodeKind::PointCloud
        })
        .ok_or("Sichtbare, entsperrte Scanwolke auswählen")?
        .clone();
    let input = store
        .clouds
        .get(&source)
        .ok_or("Messpunkte fehlen")?
        .clone();
    if input.positions.is_empty() || input.selected.contains(&true) {
        return Err("Vollständige Scanwolke ohne Punktauswahl erforderlich".into());
    }
    let fields = store.sources_for(source);
    if fields.is_empty() || fields.iter().any(|s| !s.original) {
        return Err("Nur für Scans mit gespeichertem Original-Fusionsvolumen, nicht für Importe oder abgeleitete Kopien".into());
    }
    let fingerprint = digest(&sources::freeze_sources(&fields).map_err(|e| e.to_string())?);
    if let FusionAction::Apply(revision) = action {
        let stale = "Quelle oder Einstellungen geändert – Vorschau neu berechnen";
        let preview = state
            .smoothing_preview
            .as_ref()
            .filter(|p| {
                p.source == source
                    && p.source_revision == input.revision
                    && p.recipe == recipe
                    && p.project_epoch == state.project_epoch
                    && p.cloud.revision == revision
            })
            .ok_or(stale)?;
        let draft = store.smoothing_draft.as_ref().ok_or(stale)?;
        if draft.fingerprint != fingerprint || !Arc::ptr_eq(&input, &draft.input) {
            return Err(stale.into());
        }
        let next = store
            .next_id
            .checked_add(draft.fields.len() as u64)
            .ok_or("Keine freie Objekt-ID")?;
        let mut cloud = (*preview.cloud).clone();
        cloud.colors_rgba.clone_from(&input.colors_rgba);
        cloud.revision = 1;
        let before = store.capture_snapshot(state, "Fusionskopie");
        store.inherit_marker_roles(source, SceneNodeId(next - 1), &cloud.markers, false, None)?;
        let mut result = store.smoothing_draft.take().unwrap().fields;
        // Merge deduplicates by origin, pose and provenance. A filtered field is
        // a new source, even when two variants came from the same merged scans.
        // Use the last (highest) reserved ID for the visible node so reload
        // also advances the ID allocator past all component IDs.
        for field in &mut result {
            field.smoothing = Some(sources::Smoothing {
                source,
                revision: input.revision,
                parent_origin: field.origin,
                input_sha256: fingerprint,
                recipe,
            });
            field.origin = store.alloc_id();
        }
        let id = result.last().unwrap().origin;
        node.visible = true;
        node.id = id;
        node.name = format!("{} · Fusion {} (geglättet)", node.name, id.0);
        node.bounds_mm = compute_bounds(&cloud.positions);
        store.clouds.insert(id, Arc::new(cloud));
        store.merged_sources.insert(id, Arc::new(result));
        state
            .scene
            .iter_mut()
            .find(|n| n.id == source)
            .unwrap()
            .visible = false;
        state.scene.push(node);
        store.retain_original(state, id, false);
        state.active_node = Some(id);
        state.selected_archived_variant = None;
        state.selected_archive_detail = None;
        state.shading_mode = ShadingMode::Solid;
        store.push_undo(before, state);
        events.extend([
            BackendEvent::NodeUpdated(source),
            BackendEvent::NodeCreated(id),
        ]);
        return Ok(());
    }
    store.clear_smoothing_preview(state);
    let (preview, fields) = filter(&input, fields, source, state.project_epoch, recipe)?;
    store.smoothing_draft = Some(Draft {
        input,
        fingerprint,
        fields,
    });
    state.smoothing_preview = Some(preview);
    Ok(())
}

#[derive(Default)]
struct Motion {
    sum: [f64; 3],
    count: usize,
    position: Option<[f32; 3]>,
    supported: bool,
}

fn filter(
    input: &PointCloudBuffer,
    mut fields: Vec<TsdfSource>,
    source: SceneNodeId,
    project_epoch: u64,
    recipe: FusionRecipe,
) -> Result<(SmoothingPreview, Vec<TsdfSource>), String> {
    let FusionRecipe {
        flat,
        round,
        edge,
        detail,
        anchor,
        limit_mm,
    } = recipe;
    let params = FieldFilter {
        flat,
        round,
        edge,
        detail,
        anchor,
        limit_mm,
    };
    // Several original measurements may belong to one voxel-averaged display point.
    let mut motion = HashMap::<_, Motion>::with_capacity(input.positions.len());
    let mut changed_voxels = 0;
    fields.retain(|field| !field.support.is_empty());
    for field in &mut fields {
        let v = field.volume.lock().map_err(|_| "Fusionsvolumen gesperrt")?;
        let mask = v.build_edit_mask(&field.support, (v.voxel_size_mm * 1.6).max(0.4));
        let mut out = v.clone();
        changed_voxels += out.smooth_measured(&mask, params)?;
        for (&p, &owner) in field.support.iter().zip(&field.owners) {
            let m = motion.entry(point_key(owner)).or_default();
            if let Some(shift) = v.cell_shift(&out, &mask, p) {
                let delta = scan_slam::math::mat3_mul_vec(&field.pose.r, shift.map(f64::from));
                for (sum, d) in m.sum.iter_mut().zip(delta) {
                    *sum += d;
                }
                m.supported = true;
            }
            m.count += 1;
        }
        drop(v);
        field.original = false;
        field.volume = Arc::new(Mutex::new(out));
    }
    let mut cloud = input.clone();
    cloud.revision = NEXT_PREVIEW.fetch_add(1, Ordering::Relaxed);
    cloud.unchanged_prefix_len = 0;
    cloud.deviation_mm = None;
    cloud.colors_rgba.clear();
    let (mut peak_mm, mut squared, mut supported) = (0f32, 0f64, 0usize);
    let mut distances = Vec::with_capacity(cloud.positions.len());
    for p in &mut cloud.positions {
        let Some(m) = motion.get_mut(&point_key(*p)) else {
            distances.push(None);
            continue;
        };
        m.position = Some(*p);
        if !m.supported {
            distances.push(None);
            continue;
        }
        let q = std::array::from_fn(|i| (f64::from(p[i]) + m.sum[i] / m.count as f64) as f32);
        let d = (0..3).map(|i| (q[i] - p[i]).powi(2)).sum::<f32>().sqrt();
        if !d.is_finite() || d > limit_mm {
            return Err("Verschiebungsgrenze überschritten".into());
        }
        *p = q;
        m.position = Some(q);
        peak_mm = peak_mm.max(d);
        squared += f64::from(d).powi(2);
        supported += 1;
        distances.push(Some(d));
    }
    if peak_mm == 0. {
        return Err(format!(
            "Keine messbare Änderung: Glättung oder lokale Messabdeckung zu gering ({changed_voxels} Voxel geändert, {supported} Punkte gestützt)"
        ));
    }
    for field in &mut fields {
        for owner in &mut field.owners {
            *owner = motion[&point_key(*owner)]
                .position
                .ok_or("Fusion passt nicht mehr zur Scanwolke")?;
        }
    }
    cloud
        .colors_rgba
        .extend(distances.into_iter().map(|d| match d {
            None => [128, 128, 128, 255],
            Some(d) => {
                let t = d / peak_mm;
                [
                    (32. + 223. * t) as u8,
                    (105. + 135. * (1. - (2. * t - 1.).abs())) as u8,
                    (245. - 210. * t) as u8,
                    255,
                ]
            }
        }));
    Ok((
        SmoothingPreview {
            source,
            project_epoch,
            source_revision: input.revision,
            recipe,
            cloud: Arc::new(cloud),
            changed_voxels,
            supported,
            peak_mm,
            rms_mm: (squared / supported as f64).sqrt() as f32,
        },
        fields,
    ))
}
