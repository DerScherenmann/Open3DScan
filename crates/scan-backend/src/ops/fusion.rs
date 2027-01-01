//! Offline journal replay. The full surviving dual-cell coordinates, not
//! the decimated render buffer, are the extraction allow-list.
use super::*;
use scan_api::{FusionPreview, FusionRequest as Request};
use scan_slam::{
    ExtractOptions, MeshTopology, TsdfMesh, TsdfVolume,
    math::{cross, dot, norm, sub},
};
use sources::{TsdfSource, point_key};
use std::{
    collections::HashSet,
    sync::{
        Mutex,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
};
mod graph;
mod region;
mod rejection;
mod ultra;

#[test]
fn sparse_replay_leaves_room_for_mesh_without_fixed_thirds() {
    let gib = 1usize << 30;
    assert!(check_replay_chunks(14 * gib, 36 * gib, false).is_ok());
    assert!(check_replay_chunks(19 * gib, 36 * gib, false).is_err());
    assert!(check_replay_chunks(14 * gib, 36 * gib, true).is_err());
}

fn check_replay_chunks(bytes: usize, budget: usize, local: bool) -> Result<(), String> {
    // Local fields leave replay before extraction, so retain their full reserve.
    // Whole fields get a separate cell-based mesh check after dropping scratch.
    let limit = budget / if local { 3 } else { 2 };
    if bytes > limit {
        return Err(format!("Fusion: Volumen benötigt bereits {} MiB, Grenze {} MiB bei {} MiB Arbeitsbudget. Gröberes Raster oder kleineren Ausschnitt wählen.",
            bytes.div_ceil(1 << 20), limit >> 20, budget >> 20));
    }
    Ok(())
}

fn version(r: Request) -> &'static str {
    match r.v2 {
        Some(v) if v.ultra => " V2 Ultra",
        Some(_) => " V2",
        None => "",
    }
}
pub(super) use graph::solve;
use region::ReplayRegion;

pub(super) struct Pending {
    input: Arc<PointCloudBuffer>,
    log: Option<crate::timeline::Shared>,
    source: TsdfSource,
    history: Vec<u8>,
    stop: Arc<AtomicBool>,
}
fn check(stop: &AtomicBool) -> Result<(), String> {
    crate::worker::job_checkpoint()?;
    if stop.load(Ordering::Acquire) {
        Err("Vorschau abgebrochen".into())
    } else {
        Ok(())
    }
}
pub(super) fn owners(points: &[[f32; 3]], normals: &[[f32; 3]], r: f32, v: f32) -> Vec<usize> {
    let mut bins = HashMap::<_, Vec<usize>>::new();
    let mut result = vec![];
    for (i, &p) in points.iter().enumerate() {
        if r == 0. {
            result.push(i);
            continue;
        }
        let bucket = bins.entry(sources::voxel_key(p, r)).or_default();
        let n = normals[i].map(f64::from);
        let found = bucket.iter().copied().find(|&j| {
            let m = normals[j].map(f64::from);
            let d = sub(points[j].map(f64::from), p.map(f64::from));
            dot(n, m) > 0.985 && dot(n, d).abs().max(dot(m, d).abs()) < 0.08 * f64::from(v)
        });
        result.push(found.unwrap_or_else(|| {
            bucket.push(i);
            i
        }));
    }
    result
}
fn validate(s: &SceneStore, a: &AppStateSnapshot, r: Request) -> Result<usize, String> {
    if a.project_epoch != r.epoch
        || !s.input_allowed(a, r.source)
        || a.recording_raw
        || a.active_job.is_some()
        || s.clouds
            .get(&r.source)
            .is_some_and(|c| c.selected.contains(&true))
        || matches!(
            a.device.session_state,
            scan_api::ScanSessionState::Scanning | scan_api::ScanSessionState::Paused
        )
        || s.clouds.get(&r.source).map(|c| c.revision) != Some(r.revision)
    {
        return Err("Projekt, Auswahl oder Revision geändert oder Aufnahme aktiv".into());
    }
    if r.v2.is_some_and(|v| v.ultra) && (r.cursor == 0 || !s.timelines.contains_key(&r.source)) {
        return Err("Ultra benötigt eine originale Laser+ Messzeitleiste; kein Import oder zusammengeführtes Modell".into());
    }
    if let Some(log) = s.timelines.get(&r.source) {
        if r.cursor == 0 || log.lock().map_err(|_| "Zeitleiste gesperrt")?.cursor != r.cursor {
            return Err("Messstand geändert".into());
        }
    } else if r.cursor != 0
        || !s.oriented_import(r.source)
        || r.optimize
        || r.balance
        || r.robust
        || r.local_normals
        || r.v2.is_some()
        || r.support != 1
    {
        return Err("Messzeitleiste fehlt".into());
    }
    a.scene
        .iter()
        .position(|n| {
            n.id == r.source
                && n.kind == SceneNodeKind::PointCloud
                && !n.locked
                && !a
                    .archived_variants
                    .iter()
                    .any(|v| v.result_node == r.source)
                && n.transform == identity_mat4()
        })
        .ok_or("Sichtbaren unveränderten Scan auswählen".into())
}
impl SceneStore {
    pub(crate) fn oriented_import(&self, id: SceneNodeId) -> bool {
        !self.timelines.contains_key(&id)
            && !self.volumes.contains_key(&id)
            && !self.merged_sources.contains_key(&id)
            && recipe(self, id).is_none()
            && self
                .clouds
                .get(&id)
                .is_some_and(|c| c.positions.len() >= 3 && c.positions.len() == c.normals.len())
    }
}
pub(super) fn cancel(s: &mut SceneStore, a: &mut AppStateSnapshot) {
    s.pending_fusion = None;
    a.fusion_preview = None;
}
fn options(min_obs_frames: u16, filter: bool, topology: MeshTopology, fractional: bool) -> ExtractOptions<'static> {
    ExtractOptions {
        // Ultra counts measured frames, not an additional confidence cutoff.
        min_weight: if fractional { f32::MIN_POSITIVE } else { 1. },
        min_obs_frames,
        min_component_faces: if filter { 12 } else { 0 },
        topology,
        ..Default::default()
    }
}
pub(super) fn preview(
    s: &mut SceneStore,
    a: &mut AppStateSnapshot,
    r: Request,
    stop: Arc<AtomicBool>,
) -> Result<(), String> {
    cancel(s, a);
    replay(s, a, r, stop, None).map(|_| ())
}

/// Private replay only: no preview, cloud, or archive publication.
pub(super) fn detail_field(
    s: &mut SceneStore,
    a: &mut AppStateSnapshot,
    mut r: Request,
    feature_mm: f32,
    points: &[[f32; 3]],
) -> Result<TsdfVolume, String> {
    let pitch = feature_mm / 3.;
    if !(0.06..=6.).contains(&feature_mm)
        || pitch >= r.voxel
        || r.optimize
        || r.cursor < 2
        || points.is_empty()
    {
        return Err(
            "Feineres Raster und mindestens zwei unveränderte Messframes erforderlich".into(),
        );
    }
    let base = r.voxel;
    r.voxel = pitch;
    r.band = 2. * pitch;
    r.raster = 0.;
    r.filter = false;
    r.support = r.support.max(2);
    let region = ReplayRegion::new(points, base, r);
    replay(s, a, r, Default::default(), Some(region))?.ok_or_else(|| "Lokales Feld fehlt".into())
}

pub(super) fn scan_surface(
    t: &crate::timeline::Timeline,
    base: &TsdfSource,
) -> Result<Vec<[f32; 3]>, String> {
    let (w, n, faces) = t.thresholds();
    let v = base.volume.lock().map_err(|_| "TSDF gesperrt")?;
    if v.voxel_size_mm != t.voxel {
        return Err("Falsches Quellraster".into());
    }
    let mut m = v.extract_mesh_filtered(w, n, faces);
    if m.vertices.is_empty() && t.noise == scan_api::NoiseFilter::Classic {
        m = v.extract_mesh(1.);
    }
    Ok(m.vertices)
}

fn replay(
    s: &mut SceneStore,
    a: &mut AppStateSnapshot,
    r: Request,
    stop: Arc<AtomicBool>,
    detail: Option<ReplayRegion>,
) -> Result<Option<TsdfVolume>, String> {
    validate(s, a, r)?;
    check(&stop)?;
    let v = scan_api::normalize_voxel_mm(r.voxel);
    let supported = r.v2.is_some_and(|v| v.supported);
    let band = r.band / r.voxel;
    if !r.voxel.is_finite()
        || v.clamped
        || !(0.5..=8.).contains(&band)
        || r.support == 0
        || r.v2.is_some_and(|v| !v.valid_for(r.voxel))
        || !(r.raster == 0. || (r.voxel..=50.).contains(&r.raster))
    {
        return Err("Raster, Band (0,5–8 Zellen), Stützung oder Ausgaberaster ungültig".into());
    }
    let log = s.timelines.get(&r.source).cloned();
    let timeline = log
        .as_ref()
        .map(|l| {
            l.lock()
                .map(|t| t.clone())
                .map_err(|_| "Zeitleiste gesperrt")
        })
        .transpose()?;
    let path = timeline
        .as_ref()
        .map(|t| t.path(r.cursor))
        .transpose()?
        .unwrap_or_default();
    let ultra_length = if r.v2.is_some_and(|v| v.ultra) {
        if timeline.as_ref().is_none_or(|t| t.binding == [0; 32]) {
            return Err("Ultra: Scanner- und Kalibrierungsbindung fehlt".into());
        }
        Some(ultra::extent(&path, &stop)?)
    } else {
        None
    };
    let input = s.clouds[&r.source].clone();
    let src = s.shared_sources(r.source);
    let pose = match (timeline.as_ref(), src.as_slice()) {
        (Some(_), [base]) if base.original && base.origin == r.source => base.pose,
        (None, []) => Pose3::identity(),
        _ => return Err("Keine eindeutige TSDF-Quelle".into()),
    };
    let (poses, rms, pairs) = if r.optimize {
        if !(2..=64).contains(&path.len()) || path.iter().any(|(_, f)| f.laser.is_none()) {
            return Err("2–64 Frames mit Laser+ Posen erforderlich".into());
        }
        let sample: Vec<Vec<_>> = path
            .iter()
            .map(|(_, f)| {
                f.points
                    .iter()
                    .step_by(f.points.len().div_ceil(512).max(1))
                    .copied()
                    .collect()
            })
            .collect();
        solve(&sample, &stop)?
    } else {
        (vec![Pose3::identity(); path.len()], None, 0)
    };
    let geometry = crate::live::history::geometry(&input);
    let local = detail.is_some();
    if local
        && (pose != Pose3::identity()
            || timeline.as_ref().is_none_or(|t| t.geometry != geometry)
            || path.len() < 2)
    {
        return Err(
            "Lokale Fusion benötigt den unveränderten Messzweig ohne Zuschnitt oder Transformation"
                .into(),
        );
    }
    let edits = if let (Some(t), [base]) = (&timeline, src.as_slice())
        && (geometry != t.geometry || pose != Pose3::identity())
    {
        let original = scan_surface(t, base)?;
        check(&stop)?;
        Some((original, base, t.voxel))
    } else {
        None
    };
    // Marker-only changes and rigid transforms need all observations: the exact
    // transfer below deliberately keeps the full replay if no owner was deleted.
    let region = detail.or_else(|| {
        edits.as_ref().and_then(|(original, base, pitch)| {
            (base.support.len() < original.len())
                .then(|| ReplayRegion::new(&base.support, *pitch, r))
        })
    });
    let mut volume = TsdfVolume::new(v.effective_mm);
    let mut frames = vec![];
    let ultra = ultra_length
        .map(|length| ultra::plan(a, r, length, &path, &poses, region.as_ref(), local, &stop))
        .transpose()?;
    let budget = ultra.as_ref().map_or_else(|| {
        scan_api::memory::MemoryReading::read()
            .map(|m| (m.budget(None, 20) as usize).saturating_mul(1 << 20))
            .unwrap_or(1 << 30)
    }, |plan| plan.budget);
    let mut weighting = scan_slam::FusionWeighting::UNIFORM;
    if r.robust {
        weighting.mode = scan_slam::WeightingMode::Huber {
            delta_mm: r.voxel * 0.5,
        };
    }
    if let Some(t) = &timeline {
        volume.set_metric_noise(!supported && ultra.is_none() && t.noise == scan_api::NoiseFilter::Adaptive);
    } else {
        // A single oriented surface is not a recorded sequence of observations.
        let points: Vec<_> = input.positions.iter().map(|p| p.map(f64::from)).collect();
        let normals: Vec<_> = input.normals.iter().map(|n| n.map(f64::from)).collect();
        let rgb: Vec<_> = input
            .colors_rgba
            .iter()
            .map(|c| [c[0], c[1], c[2]])
            .collect();
        volume
            .integrate_oriented_cloud(&points, &normals, (!rgb.is_empty()).then_some(&rgb), band)
            .map_err(|e| e.to_string())?;
        check_replay_chunks(volume.chunk_bytes(), budget, local)?;
    }
    // Fit only on the active journal branch, in precisely the coordinate system
    // and conservative replay region used below. No index survives extraction.
    let mask = rejection::classify(r.v2, &path, &poses, region.as_ref(), budget / 5, &stop)?;
    let field = if r.local_normals || r.v2.is_some() {
        if path.len() < 2 {
            return Err("Lokale Normalen benötigen mindestens zwei Frames".into());
        }
        let mut field = scan_slam::replay_normals::ReplayNormals::new(budget / 5);
        for (frame, (&(id, f), delta)) in path.iter().zip(&poses).enumerate() {
            check(&stop)?;
            if f.points.len() != f.rays.len() {
                return Err("Unvollständige Messdaten für Fusion".into());
            }
            for (i, (&point, &ray)) in f.points.iter().zip(&f.rays).enumerate() {
                if i % 4096 == 0 {
                    check(&stop)?;
                }
                let p = delta.transform_point(point);
                if !mask.rejected(frame, i) && region.as_ref().is_none_or(|mask| mask.contains(p)) {
                    field.push(p, delta.transform_normal(ray), id)?;
                }
            }
        }
        field.build(&mut || stop.load(Ordering::Acquire) || crate::worker::job_checkpoint().is_err())?;
        Some(field)
    } else {
        None
    };
    let mut margins = Vec::new();
    let mut normals = Vec::new();
    let mut pts = Vec::new();
    let mut rays = Vec::new();
    let mut colors = Vec::new();
    for (frame, (&(id, f), delta)) in path.iter().zip(&poses).enumerate() {
        check(&stop)?;
        if let Some(plan) = &ultra {
            plan.monitor(volume.chunk_bytes())?;
        }
        // Preserve V1 replay. V2 uses its explicit whole-journal filters, never
        // the acquisition-time eviction schedule of the live preview.
        if r.v2.is_none()
            && f.prune
            && let Some(t) = &timeline
        {
            volume.prune_noise_voxels(t.thresholds().0, 180);
        }
        let original = f.laser.as_ref().map(|x| x.pose);
        let mut used = original;
        if let Some(p) = &mut used {
            let col = |k: usize| [p[k], p[k + 1], p[k + 2]];
            let (x, y, z) = (col(0), col(3), col(6));
            if r.optimize
                && ((dot(cross(x, y), z) - 1.).abs() > 1e-5
                    || [x, y, z].iter().any(|&u| (norm(u) - 1.).abs() > 1e-5))
            {
                return Err("Ungültige Kamerapose".into());
            }
            for k in [0, 3, 6, 9] {
                let u = [p[k], p[k + 1], p[k + 2]];
                p[k..k + 3].copy_from_slice(&if k == 9 {
                    delta.transform_point(u)
                } else {
                    delta.transform_normal(u)
                });
            }
        }
        frames.push((id, f.timestamp, original, used));
        if f.rays.len() != f.points.len()
            || f.colors.as_ref().is_some_and(|c| c.len() != f.points.len())
        {
            return Err("Unvollständige Messdaten für Fusion".into());
        }
        pts.clear();
        rays.clear();
        normals.clear();
        margins.clear();
        colors.clear();
        for (i, &point) in f.points.iter().enumerate() {
            let p = delta.transform_point(point);
            if mask.rejected(frame, i) || region.as_ref().is_some_and(|mask| !mask.contains(p)) {
                continue;
            }
            pts.push(p);
            let ray = delta.transform_normal(f.rays[i]);
            rays.push(ray);
            if let Some(field) = &field {
                if pts.len() % 256 == 0 {
                    check(&stop)?;
                }
                let (normal, margin) = field.estimate_supported(p, ray);
                normals.push(normal);
                if supported {
                    margins.push(margin);
                }
            }
            if (region.is_some() || r.v2.is_some())
                && let Some(src) = &f.colors
            {
                colors.push(src[i]);
            }
        }
        // Even a fully excluded frame must advance the pruning clock.
        let mut report = scan_slam::tsdf::SplatReport::default();
        let rgb = f.colors.as_deref().map(|rgb| {
            if region.is_some() || r.v2.is_some() { &colors[..] } else { rgb }
        });
        let stats = r.balance.then_some(&mut report);
        if let Some(v2) = r.v2.filter(|v| v.supported) {
            volume.integrate_frame_v2_supported(
                &pts, &normals, rgb, &rays, band, v2.radius_mm, &weighting, stats, &margins,
            )
        } else if let Some(v2) = r.v2 {
            volume.integrate_frame_v2(
                &pts, &normals, rgb, &rays, band, v2.radius_mm, &weighting, stats,
            )
        } else {
            volume.integrate_frame_reported(
                &pts, if field.is_some() { &normals } else { &rays },
                rgb, Some(&rays), None, band, &weighting, stats,
            )
        }.map_err(|e| e.to_string())?;
        check_replay_chunks(volume.chunk_bytes(), budget, local)?;
    }
    check(&stop)?;
    drop((field, margins, normals, region, pts, rays, colors));
    if let Some(plan) = &ultra {
        plan.monitor(volume.chunk_bytes())?;
    }
    if local {
        return Ok(Some(volume));
    }
    let opts = options(r.support, r.filter, MeshTopology::Triangles, ultra.is_some() || supported);
    if let Some(plan) = &ultra {
        plan.check_mesh(&volume, &opts, &stop)?;
    } else {
        // The TSDF is moved, not copied. Charge it once, plus headroom for
        // indexing. Newly available RAM already excludes resident chunks.
        let chunks = volume.chunk_bytes();
        let remaining = budget.saturating_sub(chunks + chunks / 8);
        let free = scan_api::memory::MemoryReading::read()
            .map(|m| (m.budget(None, 20) as usize).saturating_mul(1 << 20))
            .unwrap_or(remaining);
        let scratch = remaining.min(free);
        // Same per-cell allowance as Ultra for extraction, welding and output.
        let max_cells = scratch / 1024;
        if volume.voxel_count() > max_cells {
            let cells = volume.mesh_cell_count(&opts, || check(&stop).is_err());
            check(&stop)?;
            let cells = cells.ok_or("Fusion abgebrochen")?;
            if cells > max_cells {
                return Err(format!("Fusion: Mesh benötigt geschätzt {} MiB, verfügbar {} MiB. Gröberes Raster oder kleineren Ausschnitt wählen.",
                    cells.div_ceil(1024), scratch >> 20));
            }
        }
    }
    let mut m = volume.extract_mesh_opts(&opts);
    sources::weld_coincident(&mut m);
    let full = m.vertices.len();
    if full == 0 || m.stats.len() != full || m.normals.len() != full || m.quality.len() != full {
        return Err("Keine gestützte Oberfläche".into());
    }
    let mut cloud = PointCloudBuffer {
        positions: m.vertices,
        markers: input.markers.clone(),
        normals: m.normals,
        quality: Some(m.quality),
        colors_rgba: m
            .colors
            .into_iter()
            .map(|[r, g, b]| [r, g, b, 255])
            .collect(),
        point_spacing_mm: r.voxel,
        ..Default::default()
    };
    let kept = if let Some((original, base, pitch)) = edits {
        crate::live::history::transfer_edits(&mut cloud, original, &base.support, pitch)?
    } else {
        None
    };
    check(&stop)?;
    let full = cloud.positions.len();
    let mut evidence = [0.; 4];
    for i in 0..full {
        let q = &m.stats[kept.as_ref().map_or(i, |indices| indices[i])];
        for (sum, x) in
            evidence
                .iter_mut()
                .zip([q.weight, q.obs_frames, q.residual_ema, q.view_diversity])
        {
            *sum += x / full as f32;
        }
    }
    drop(kept);
    let support = cloud.positions.clone();
    let map = owners(&support, &cloud.normals, r.raster, r.voxel);
    if pose != Pose3::identity() {
        for p in &mut cloud.positions {
            *p = pose.transform_point(p.map(f64::from)).map(|x| x as f32);
        }
        for n in &mut cloud.normals {
            *n = pose.transform_normal(n.map(f64::from)).map(|x| x as f32);
        }
    }
    let owners = map.iter().map(|&i| cloud.positions[i]).collect();
    if r.raster > 0. {
        let keep: Vec<_> = (0..full).filter(|&i| map[i] == i).collect();
        filter_cloud_by_indices(&mut cloud, &keep);
    }
    static REV: AtomicU64 = AtomicU64::new(1 << 62);
    cloud.revision = REV.fetch_add(1, Ordering::Relaxed);
    let quality = cloud
        .quality
        .as_ref()
        .ok_or("Qualität fehlt")?
        .iter()
        .sum::<f32>()
        / cloud.positions.len() as f32;
    if let Some(plan) = &ultra {
        plan.monitor(volume.chunk_bytes())?;
    }
    let history = serde_json::to_vec(&serde_json::json!({
        "ultra_plan":ultra.map(|p| p.history),
        "source":r.source.0, "revision":r.revision, "geometry":geometry,
        "binding":timeline.as_ref().map(|t| t.binding), "cursor":r.cursor, "frames":frames,
        "grid":r.voxel, "band":r.band, "output":r.raster, "optimize":r.optimize,
        "local_normals":r.local_normals,
        "v2":r.v2.map(|v|serde_json::json!({"radius_mm":v.radius_mm,
            "ultra":v.ultra,"supported":v.supported,"isolated":v.isolated,"outliers":v.outliers,
            "isolated_removed":mask.isolated,"outliers_removed":mask.outliers})),
        "robust":r.robust, "balance":r.balance, "rms":rms, "pairs":pairs, "evidence":evidence
    }))
    .map_err(|e| e.to_string())?;
    check(&stop)?;
    let bytes = volume.chunk_bytes();
    let source = TsdfSource {
        origin: r.source,
        volume: Arc::new(Mutex::new(volume)),
        pose,
        support,
        owners,
        // An oriented import has no measured frame history. Its derived field is
        // still extractable, but must not be archived as an original scan.
        original: timeline.is_some(),
        smoothing: None,
    };
    s.pending_fusion = Some(Pending {
        input,
        log,
        source,
        history,
        stop,
    });
    a.fusion_preview = Some(Arc::new(FusionPreview {
        request: r,
        isolated_removed: mask.isolated,
        outliers_removed: mask.outliers,
        cloud: Arc::new(cloud),
        full,
        frames: path.len(),
        bytes,
        rms,
        pairs,
        quality,
        evidence,
    }));
    Ok(None)
}

const MAGIC: &[u8; 8] = b"FUSION01";
pub(super) fn owner(b: &[u8]) -> Option<SceneNodeId> {
    Some(SceneNodeId(u64::from_le_bytes(
        b.strip_prefix(MAGIC)?.get(..8)?.try_into().ok()?,
    )))
}
pub(super) fn recipe(s: &SceneStore, id: SceneNodeId) -> Option<&[u8]> {
    s.branch_recipes
        .iter()
        .find(|b| owner(b) == Some(id))
        .map(AsRef::as_ref)
}
pub(super) fn from_import(record: &[u8]) -> bool {
    // FUSION01: magic, owner, support, filter, field origin, then history JSON.
    record
        .get(27..)
        .and_then(|bytes| serde_json::from_slice::<serde_json::Value>(bytes).ok())
        .is_some_and(|h| {
            h["cursor"].as_u64() == Some(0) && h.get("binding").is_some_and(|v| v.is_null())
        })
}
pub(super) fn support(b: &[u8]) -> Result<u16, String> {
    let x = b.get(16..18).ok_or("Fusion unvollständig")?;
    Ok(u16::from_le_bytes([x[0], x[1]]))
}

fn check_capacity(s: &SceneStore, len: usize) -> Result<(), String> {
    if s.next_id >= u64::MAX - 1
        || s.branch_recipes.len() >= 4096
        || len + s.branch_recipes.iter().map(|v| v.len() + 4).sum::<usize>() + 16
            > scan_io::project::MAX_CYLINDER_BYTES
    {
        return Err("Kein Platz für Fusionshistorie".into());
    }
    Ok(())
}

// Branches share the immutable field, but deleting the parent must not remove
// the child's extraction policy. Only rebind the owner, not the field origin.
pub(super) fn branch(s: &SceneStore, parent: SceneNodeId) -> Result<Option<Arc<[u8]>>, String> {
    let Some(record) = recipe(s, parent) else {
        return Ok(None);
    };
    check_capacity(s, record.len())?;
    let mut copy = record.to_vec();
    copy[8..16].copy_from_slice(&s.next_id.to_le_bytes());
    Ok(Some(copy.into()))
}

pub(super) fn apply(
    s: &mut SceneStore,
    a: &mut AppStateSnapshot,
    e: &mut Vec<BackendEvent>,
    r: Request,
    model_revision: Option<u64>,
) -> Result<(), String> {
    let index = validate(s, a, r)?;
    let p = s.pending_fusion.as_ref().ok_or("Vorschau fehlt")?;
    check(&p.stop)?;
    let preview = a
        .fusion_preview
        .as_ref()
        .filter(|x| {
            x.request == r
                && model_revision.is_none_or(|rev| rev == x.cloud.revision)
                && Arc::ptr_eq(&p.input, &s.clouds[&r.source])
                && match (&p.log, s.timelines.get(&r.source)) {
                    (Some(old), Some(current)) => Arc::ptr_eq(old, current),
                    (None, None) => true,
                    _ => false,
                }
        })
        .ok_or("Vorschau veraltet")?;
    let cloud = preview.cloud.clone();
    let mut record = MAGIC.to_vec();
    record.extend(s.next_id.to_le_bytes());
    record.extend(r.support.to_le_bytes());
    record.push(r.filter as u8);
    record.extend(s.next_id.to_le_bytes()); // immutable TSDF origin
    record.extend(&p.history);
    check_capacity(s, record.len())?;
    // Nothing is published until the full (not display-thinned) surface exists.
    let model = if model_revision.is_some() {
        Some(raw_model(&p.source, &record)?)
    } else {
        None
    };
    check(&p.stop)?;
    let before = s.capture_snapshot(
        a,
        if model.is_some() {
            "Fusion Model"
        } else {
            "Fusion Cloud"
        },
    );
    crate::worker::job_checkpoint()?;
    s.inherit_marker_roles(
        r.source,
        SceneNodeId(s.next_id),
        &cloud.markers,
        false,
        Some(record.len()),
    )?;
    let mut node = a.scene[index].clone();
    node.visible = model.is_none();
    let id = s.alloc_id();
    let mut source = s.pending_fusion.take().unwrap().source;
    source.origin = id;
    node.id = id;
    node.name = format!("Fusion{} #{} · {:.3} mm · {}", version(r), id.0, r.voxel, node.name);
    a.scene[index].visible = false;
    a.scene.push(node);
    a.active_node = Some(id);
    a.markers = cloud.markers.clone();
    a.device.detected_markers = a.markers.len();
    a.fusion_preview = None;
    s.clouds.insert(id, cloud.clone());
    s.merged_sources.insert(id, Arc::new(vec![source]));
    s.branch_recipes.push(record.into());
    update_node_cloud_stats(a, id, &cloud);
    s.retain_original(a, id, false);
    e.push(BackendEvent::NodeUpdated(r.source));
    e.push(BackendEvent::NodeCreated(id));
    if let Some(mesh) = model {
        publish_model(s, a, e, id, r, mesh);
    }
    s.push_undo(before, a);
    Ok(())
}

pub(super) fn raw_model(src: &TsdfSource, record: &[u8]) -> Result<Arc<MeshBuffer>, String> {
    let (m, _) = surface(src, record, MeshTopology::Triangles)?;
    if m.indices.is_empty() {
        return Err(
            "Keine zusammenhängenden Dreiecke. Raster oder Mindestbeobachtungen anpassen.".into(),
        );
    }
    let mesh = MeshBuffer {
        uvs: compute_planar_uvs(&m.vertices),
        positions: m.vertices,
        normals: m.normals,
        colors_rgba: m
            .colors
            .into_iter()
            .map(|[r, g, b]| [r, g, b, 255])
            .collect(),
        indices: m.indices,
        revision: 1,
        ..Default::default()
    };
    Ok(Arc::new(mesh))
}

pub(super) fn publish_model(
    s: &mut SceneStore,
    a: &mut AppStateSnapshot,
    e: &mut Vec<BackendEvent>,
    id: SceneNodeId,
    r: Request,
    mesh: Arc<MeshBuffer>,
) {
    let mid = s.alloc_id();
    a.scene.push(SceneNode {
        id: mid,
        name: format!("Fusionsmodell{} #{} · {:.3} mm", version(r), mid.0, r.voxel),
        kind: SceneNodeKind::Mesh,
        visible: true,
        locked: false,
        vertex_count: mesh.positions.len(),
        triangle_count: mesh.indices.len(),
        bounds_mm: compute_bounds(&mesh.positions),
        transform: identity_mat4(),
    });
    s.meshes.insert(mid, mesh);
    a.active_node = Some(mid);
    a.markers.clear();
    a.device.detected_markers = 0;
    e.push(BackendEvent::NodeCreated(mid));
    a.parametric.push(scan_api::ParametricMesh {
        pending_merge: None,
        paint: Default::default(),
        direct: true,
        import_mm: None,
        target: mid,
        version: 1,
        source: id,
        goals: scan_api::MeshGoals::METROLOGY,
        method: scan_api::ReconstructionMethod::SurfaceNets,
        topology: scan_api::MeshOutputTopology::Triangles,
        max_perimeter_mm: 0.,
        solid: false,
        main_only: false,
        fusion: Some(r),
        enabled: true,
    });
}

pub(super) fn extract(
    src: &[TsdfSource],
    b: &[u8],
    topology: MeshTopology,
) -> Result<(TsdfMesh, f32), String> {
    let [s] = src else {
        return Err("Fusionsrevision fehlt".into());
    };
    if b.get(19..27) != Some(s.origin.0.to_le_bytes().as_slice())
        || (!s.original && (s.smoothing.is_some() || !from_import(b)))
    {
        return Err("Falsche Fusionsrevision".into());
    }
    surface(s, b, topology)
}

fn surface(s: &TsdfSource, b: &[u8], topology: MeshTopology) -> Result<(TsdfMesh, f32), String> {
    let v = s.volume.lock().map_err(|_| "TSDF gesperrt")?;
    let fractional = b.get(27..)
        .and_then(|bytes| serde_json::from_slice::<serde_json::Value>(bytes).ok())
        .is_some_and(|h| h["v2"]["ultra"] == true || h["v2"]["supported"] == true);
    let mut m = v.extract_mesh_opts(&options(support(b)?, b.get(18) == Some(&1), topology, fractional));
    let kept: HashSet<_> = s.support.iter().copied().map(point_key).collect();
    let valid = |&i: &u32| kept.contains(&point_key(m.vertices[i as usize]));
    m.indices.retain(|f| f.iter().all(valid));
    m.quads.retain(|f| f.iter().all(valid));
    sources::weld_coincident(&mut m);
    for x in &mut m.vertices {
        *x = s.pose.transform_point(x.map(f64::from)).map(|x| x as f32);
    }
    for n in &mut m.normals {
        *n = s.pose.transform_normal(n.map(f64::from)).map(|x| x as f32);
    }
    Ok((m, v.voxel_size_mm))
}
