//! Pro metrology & reverse-engineering command handlers (primitive fitting, datum management,
//! deviation heatmaps, and 2D cross-section slicing).

use std::sync::Arc;

use scan_api::{
    AppStateSnapshot, AxisConstraint, BackendEvent, CylinderMeasurementReport, DatumId,
    DatumPlane, DatumProvenance, LogLevel, MetrologyCmd, PointCloudBuffer, PrimitiveKind,
    SceneNode, SceneNodeKind, ShadingMode,
};
use scan_geom::gauss_fit::{self, CylinderMeasurement, MeasureOptions};
use scan_slam::{editing, metrology};

use super::{
    SceneStore, collect_node_points64, compute_bounds, identity_mat4, push_log,
};

/// Match the viewport's column-major model transform. Standalone buffers
/// (offline jobs without a scene node) already have world coordinates.
fn world_vertices(
    store: &SceneStore,
    state: &AppStateSnapshot,
    id: scan_api::SceneNodeId,
) -> Result<Vec<[f32; 3]>, String> {
    let positions = store.clouds.get(&id).map(|c| &c.positions)
        .or_else(|| store.meshes.get(&id).map(|m| &m.positions))
        .filter(|p| !p.is_empty())
        .ok_or("Expected a non-empty cloud or mesh")?;
    let m = state.scene.iter().find(|n| n.id == id)
        .map_or_else(identity_mat4, |n| n.transform);
    positions.iter().map(|p| {
        let world: [f32; 3] = std::array::from_fn(|i| {
            m[0][i] * p[0] + m[1][i] * p[1] + m[2][i] * p[2] + m[3][i]
        });
        world.iter().all(|x| x.is_finite()).then_some(world)
            .ok_or_else(|| "Non-finite world coordinates".into())
    }).collect()
}

/// Node geometry in f64 with normals and the buffer revision (cloud or mesh).
/// The measurement fit runs on this unedited snapshot, never on a smoothed
/// or decimated preview.
type Geometry64 = (Vec<[f64; 3]>, Vec<[f64; 3]>, u64);

fn collect_node_geometry64(store: &SceneStore, id: scan_api::SceneNodeId) -> Option<Geometry64> {
    if let Some(c) = store.clouds.get(&id) {
        return Some((
            c.positions
                .iter()
                .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
                .collect(),
            c.normals
                .iter()
                .map(|n| [n[0] as f64, n[1] as f64, n[2] as f64])
                .collect(),
            c.revision,
        ));
    }
    if let Some(m) = store.meshes.get(&id) {
        return Some((
            m.positions
                .iter()
                .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
                .collect(),
            m.normals
                .iter()
                .map(|n| [n[0] as f64, n[1] as f64, n[2] as f64])
                .collect(),
            m.revision,
        ));
    }
    None
}

pub(super) mod archive;
mod constraints;
mod support;
pub(super) fn refresh(store: &SceneStore, state: &mut AppStateSnapshot) {
    constraints::refresh(store, state);
}
fn validate_name(name: &str) -> Result<(), String> {
    if name.trim().is_empty() || name.len() > 4096 || name.chars().any(char::is_control) {
        return Err("Ungültiger Ebenenname".into());
    }
    Ok(())
}

/// Patch size for `AddDatumFromSeed`: the nearest points to the seed form
/// the plane fit region (matrix row 16 → row 1). Deterministic; ties break
/// by index.
const DATUM_PATCH_POINTS: usize = 1500;

/// Mark measurements depending (directly or transitively) on `datum` as
/// needing recomputation. Direct: perpendicular to the changed datum.
/// Transitive: parallel to X where X is stale — the chain
/// B → Achse von A → Ebene invalidates B when A goes stale (fixpoint).
/// Returns how many measurements were newly marked.
fn mark_datum_dependents_stale(state: &mut AppStateSnapshot, datum: DatumId) -> usize {
    let mut marked = 0;
    for r in state.cylinder_measurements.iter_mut() {
        if r.axis_constraint == Some(AxisConstraint::PerpendicularToDatum(datum))
            && !r.needs_recompute
        {
            r.needs_recompute = true;
            marked += 1;
        }
    }
    loop {
        let stale: Vec<bool> = state
            .cylinder_measurements
            .iter()
            .map(|r| r.needs_recompute)
            .collect();
        let mut changed = false;
        for r in state.cylinder_measurements.iter_mut() {
            if r.needs_recompute {
                continue;
            }
            if let Some(AxisConstraint::ParallelToMeasurement { report_index: j }) =
                r.axis_constraint
                && j < stale.len()
                && stale[j]
            {
                r.needs_recompute = true;
                marked += 1;
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
    marked
}

fn geometry_hash(store: &SceneStore, id: scan_api::SceneNodeId) -> Result<[u8; 32], String> {
    let (p, n) = store
        .clouds
        .get(&id)
        .map(|c| (&c.positions, &c.normals))
        .or_else(|| store.meshes.get(&id).map(|m| (&m.positions, &m.normals)))
        .ok_or("Messquelle fehlt")?;
    Ok(archive::geometry_hash(p, n))
}

/// Publish a finished cylinder measurement: signed residual map (editable
/// results only; archived variants keep their immutable deviation), report
/// entry for the UI, and the log line with all figures.
fn record_cylinder_measurement(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    (target, revision): (scan_api::SceneNodeId, u64),
    m: &CylinderMeasurement,
    (opts, pair): (&MeasureOptions, Option<(AxisConstraint, scan_api::FreeCylinderFit)>),
    heatmap: bool,
) -> Result<(), String> {
    let geometry_sha256 = geometry_hash(store, target)?;
    // Archived variants keep their historical deviation untouched; the
    // measurement itself (report + log) is still recorded.
    if heatmap && !super::precision::protected(state, target) && store.require_editable_result(target).is_ok() {
        // Only the legacy heatmap needs a dense buffer. Do not copy the full
        // scan into f64 again or allocate a membership mask for overlays.
        let pts = store.clouds.get(&target).map(|c| &c.positions)
            .or_else(|| store.meshes.get(&target).map(|mesh| &mesh.positions))
            .ok_or("Messquelle fehlt")?;
        let mut devs = vec![0.0; pts.len()];
        for &i in &m.region {
            let i = i as usize;
            let p = pts.get(i).ok_or("Messpunkt fehlt")?;
            devs[i] = gauss_fit::cylinder_residual(p.map(f64::from), &m.cylinder) as f32;
        }
        if let Some(c_arc) = store.clouds.get_mut(&target) {
            let c = Arc::make_mut(c_arc);
            c.deviation_mm = Some(devs);
            c.revision += 1;
        } else if let Some(m_arc) = store.meshes.get_mut(&target) {
            let mm = Arc::make_mut(m_arc);
            mm.deviation_mm = Some(devs);
            mm.revision += 1;
        }
        state.shading_mode = ShadingMode::DeviationHeatmap;
        events.push(BackendEvent::NodeUpdated(target));
    }

    let report = CylinderMeasurementReport {
        node: target,
        geometry_sha256,
        region: Arc::from(m.region.as_slice()),
        used: Arc::from(m.used.as_slice()),
        sigma_factor: opts.sigma_factor as f32,
        window_inset_mm: opts.window_inset_mm.map(|w| w.map(|v| v as f32)),
        support_mm: m.support_mm,
        source_revision: revision,
        center_mm: m.center_mm,
        axis: m.cylinder.axis,
        radius_mm: m.cylinder.radius_mm,
        length_mm: m.length_mm,
        sigma_mm: m.sigma_mm,
        residual_min_mm: m.stats.min_mm,
        residual_max_mm: m.stats.max_mm,
        span_mm: m.stats.span_mm,
        coverage_deg: m.coverage_deg,
        used_points: m.used.len(),
        excluded_points: m.excluded.len(),
        region_points: m.region.len(),
        held_radius_mm: m.held_radius_mm,
        free_radius_mm: m.free_radius_mm,
        window_applied: m.window_applied,
        refine_converged: m.refine_converged,
        axis_uncertainty_deg: m.uncertainty.axis_deg,
        radius_uncertainty_mm: m.uncertainty.radius_mm,
        fit_condition: m.uncertainty.condition,
        poorly_determined: m.uncertainty.poorly_determined,
        axis_constraint: pair.map(|v| v.0),
        free_fit: pair.map(|v| v.1),
        needs_recompute: false,
    };
    let held_note = match (report.held_radius_mm, report.free_radius_mm) {
        (Some(h), Some(free)) => {
            format!(
                " (held Ø{:.4}, free Ø{:.4}, ΔØ {:+.4} mm)",
                2.0 * h,
                2.0 * free,
                2.0 * (h - free)
            )
        }
        _ => String::new(),
    };
    push_log(
        state,
        events,
        LogLevel::Info,
        format!(
            "Fitted Cylinder: Ø{:.3} mm over {:.1} mm, σ={:.4} mm, span {:.3} mm [{:+.3}..{:+.3}], \
             {:.0}° arc, {}/{} pts used, axis 1σ {:.3}°, radius 1σ {:.4} mm{}{}",
            2.0 * report.radius_mm,
            report.support_mm,
            report.sigma_mm,
            report.span_mm,
            report.residual_min_mm,
            report.residual_max_mm,
            report.coverage_deg,
            report.used_points,
            report.region_points,
            report.axis_uncertainty_deg,
            report.radius_uncertainty_mm,
            if report.window_applied {
                ", windowed"
            } else {
                ""
            },
            held_note,
        ),
    );
    if !report.refine_converged {
        push_log(
            state,
            events,
            LogLevel::Warn,
            "Cylinder fit did not fully converge — treat figures with care".to_string(),
        );
    }
    if report.poorly_determined {
        push_log(
            state,
            events,
            LogLevel::Warn,
            format!(
                "Cylinder fit poorly determined (axis 1σ {:.3}°, radius 1σ {:.4} mm, cond {:.1e}) — \
                 support too short or too one-sided for sharper figures",
                report.axis_uncertainty_deg, report.radius_uncertainty_mm, report.fit_condition
            ),
        );
    }
    state.cylinder_measurements.push(report);
    // Report indices are stable within the project epoch. Never evict saved objects.
    Ok(())
}

/// Options from the command payload (f32 API boundary → f64 core).
fn measure_options(
    sigma_factor: f32,
    held_radius_mm: Option<f32>,
    window_inset_mm: Option<[f32; 2]>,
) -> MeasureOptions {
    MeasureOptions {
        sigma_factor: f64::from(sigma_factor),
        held_radius_mm: held_radius_mm.map(f64::from),
        window_inset_mm: window_inset_mm.map(|w| [f64::from(w[0]), f64::from(w[1])]),
        ..Default::default()
    }
}

pub fn handle_metrology_cmd(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    cmd: MetrologyCmd,
) -> Result<(), String> {
    let mut surface = None;
    let (cmd, binding) = match cmd {
        MetrologyCmd::FitSurface {target,project_epoch,revision,seeds,automatic,plane,constraint,sigma_factor,held_radius_mm,window_inset_mm} => {
            if state.project_epoch != project_epoch || seeds.is_empty() || seeds.len()>32 || automatic>16
                || seeds.iter().flatten().any(|v| !v.is_finite()) || !(0.0..=6.).contains(&sigma_factor)
                || held_radius_mm.is_some_and(|r| !r.is_finite() || r<=0.)
                || window_inset_mm.is_some_and(|w| w.iter().any(|v| !v.is_finite() || *v<0.)) {
                return Err("Ungültiger Messauftrag oder Projekt gewechselt".into());
            }
            let seed_mm=seeds[0];
            surface=Some((seeds,automatic,revision));
            if plane {
                let name=format!("Ebene {}",state.datum_high_water.saturating_add(1));
                (MetrologyCmd::AddDatumFromSeed {target,seed_mm,name},None)
            } else {
                (MetrologyCmd::FitCylinderFromPoint {target,seed_mm,sigma_factor,held_radius_mm,window_inset_mm},constraint)
            }
        }
        MetrologyCmd::FitConstrainedCylinderFromPoint { target, project_epoch, seed_mm, sigma_factor, held_radius_mm, window_inset_mm, constraint } => {
            if project_epoch != state.project_epoch { return Err("Projekt gewechselt".into()); }
            (MetrologyCmd::FitCylinderFromPoint { target, seed_mm, sigma_factor, held_radius_mm, window_inset_mm }, Some(constraint))
        }
        cmd => (cmd, None),
    };
    let precision_pick = matches!(cmd, MetrologyCmd::PickPrecision { .. });
    let cmd = if let MetrologyCmd::PickPrecision { target, project_epoch, seed_mm } = cmd {
        if project_epoch != state.project_epoch || !store.clouds.contains_key(&target)
            || matches!(state.device.session_state, scan_api::ScanSessionState::Scanning | scan_api::ScanSessionState::Paused) {
            return Err("Präzision: Quellwolke nicht mehr verfügbar".into());
        }
        state.precision_preview = None;
        MetrologyCmd::FitCylinderFromPoint { target, seed_mm, sigma_factor: 0., held_radius_mm: None, window_inset_mm: None }
    } else { cmd };
    match cmd {
        MetrologyCmd::PickPrecision { .. } | MetrologyCmd::FitConstrainedCylinderFromPoint { .. } | MetrologyCmd::FitSurface { .. } => unreachable!(),
        MetrologyCmd::ImportCadStep(path) => {
            push_log(
                state,
                events,
                LogLevel::Info,
                format!("Queued STEP CAD reference: {}", path.display()),
            );
        }
        MetrologyCmd::FitPrimitive { target, kind } => {
            // The cylinder uses the full AP 1b measurement kernel on the
            // whole node selection — the same service the click path uses.
            if kind == PrimitiveKind::Cylinder {
                let (pts, normals, revision) = collect_node_geometry64(store, target)
                    .ok_or_else(|| "Target node has no geometry".to_string())?;
                let indices: Vec<u32> = (0..pts.len() as u32).collect();
                let opts = measure_options(0.0, None, None);
                match gauss_fit::measure_cylinder_on_indices(&pts, &normals, &indices, &opts) {
                    Ok(m) => {
                        record_cylinder_measurement(
                            store, state, events, (target, revision), &m, (&opts, None), false,
                        )?;
                    }
                    Err(e) => {
                        push_log(
                            state,
                            events,
                            LogLevel::Warn,
                            format!("Cylinder fit refused: {}", e.reason()),
                        );
                    }
                }
                return Ok(());
            }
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
                PrimitiveKind::Cone => {
                    push_log(
                        state,
                        events,
                        LogLevel::Info,
                        format!("Fitted {kind:?} primitive on {} points", pts64.len()),
                    );
                }
                PrimitiveKind::Cylinder => unreachable!("handled above"),
            }
        }
        MetrologyCmd::RefitCylinder {
            report_index,
            project_epoch,
            sigma_factor,
            held_radius_mm,
            window_inset_mm,
        } => {
            if project_epoch != state.project_epoch {
                return Err("Projekt gewechselt".into());
            }
            let report = state
                .cylinder_measurements
                .get(report_index)
                .ok_or("Messung fehlt")?;
            let target = report.node;
            if geometry_hash(store, target)? != report.geometry_sha256 {
                return Err("Messquelle geändert – Region neu auswählen".into());
            }
            let (pts, normals, revision) =
                collect_node_geometry64(store, target).ok_or("Messquelle fehlt")?;
            if report
                .region
                .iter()
                .any(|&i| i as usize >= pts.len().min(normals.len()))
            {
                return Err("Ungültige Quellzuordnung".into());
            }
            let link = report.axis_constraint;
            let opts = measure_options(sigma_factor, held_radius_mm.filter(|_| link.is_none()), window_inset_mm);
            let mut m = gauss_fit::measure_cylinder_on_indices(&pts, &normals, &report.region, &opts)
                .map_err(|e| e.reason().to_string())?;
            refresh(store, state);
            let pair = constraints::constrain(state, target, &pts, &mut m, link, held_radius_mm)?;
            record_cylinder_measurement(store, state, events, (target, revision), &m, (&opts, pair), false)?;
        }
        MetrologyCmd::FitCylinderFromPoint {
            target,
            seed_mm,
            sigma_factor,
            held_radius_mm,
            window_inset_mm,
        } => {
            let (pts, normals, revision) = collect_node_geometry64(store, target)
                .ok_or_else(|| "Target node has no geometry".to_string())?;
            let seed = pts
                .iter()
                .enumerate()
                .min_by(|(_, a), (_, b)| {
                    let da = (a[0] as f32 - seed_mm[0]).powi(2)
                        + (a[1] as f32 - seed_mm[1]).powi(2)
                        + (a[2] as f32 - seed_mm[2]).powi(2);
                    let db = (b[0] as f32 - seed_mm[0]).powi(2)
                        + (b[1] as f32 - seed_mm[1]).powi(2)
                        + (b[2] as f32 - seed_mm[2]).powi(2);
                    da.total_cmp(&db)
                })
                .map(|(i, _)| i as u32)
                .ok_or_else(|| "Target node has no points".to_string())?;
            if seed_mm.iter().any(|v| !v.is_finite()) || pts.len() != normals.len() { return Err("Ungültiger Startpunkt oder fehlende Normalen".into()); }
            let opts = measure_options(sigma_factor, held_radius_mm.filter(|_| binding.is_none()), window_inset_mm);
            let fit = if let Some((seeds,automatic,rev))=&surface {
                if *rev!=revision { return Err("Messquelle geändert".into()); }
                if seeds.len()==1 && *automatic==0 {
                    gauss_fit::measure_cylinder_from_seed(&pts,&normals,seed,&opts)
                } else {
                    let indices=support::select(&pts,&normals,seeds,*automatic,false)?;
                    gauss_fit::measure_cylinder_on_indices(&pts,&normals,&indices,&opts)
                }
            } else { gauss_fit::measure_cylinder_from_seed(&pts, &normals, seed, &opts) };
            match fit {
                Ok(mut m) => {
                    if binding.is_some() { refresh(store, state); }
                    let pair = constraints::constrain(state, target, &pts, &mut m, binding, held_radius_mm)?;
                    record_cylinder_measurement(store, state, events, (target, revision), &m, (&opts, pair), !precision_pick && surface.is_none())?;
                }
                Err(e) if surface.is_some() => return Err(e.reason()),
                Err(e) => {
                    push_log(
                        state,
                        events,
                        LogLevel::Warn,
                        format!("Cylinder fit refused: {}", e.reason()),
                    );
                }
            }
        }
        MetrologyCmd::AddDatumFromSeed {
            target,
            seed_mm,
            name,
        } => {
            let (pts, _normals, revision) = collect_node_geometry64(store, target)
                .ok_or_else(|| "Target node has no geometry".to_string())?;
            // Deterministic patch: the DATUM_PATCH_POINTS nearest points to
            // the seed, ties broken by index (matrix row 16 → row 1 plane fit
            // on the unedited source revision).
            let d2 = |p: &[f64; 3]| {
                (p[0] - f64::from(seed_mm[0])).powi(2)
                    + (p[1] - f64::from(seed_mm[1])).powi(2)
                    + (p[2] - f64::from(seed_mm[2])).powi(2)
            };
            let mut order=if let Some((seeds,automatic,rev))=surface {
                if rev!=revision { return Err("Messquelle geändert".into()); }
                support::select(&pts,&_normals,&seeds,automatic,true)?
            } else {
                let mut order: Vec<u32> = (0..pts.len() as u32).collect();
                order.sort_by(|&a, &b| d2(&pts[a as usize]).total_cmp(&d2(&pts[b as usize])));
                order.truncate(DATUM_PATCH_POINTS);
                order
            };
            let (plane, _stats) =
                gauss_fit::fit_plane(&pts, &order).map_err(|e| e.reason().to_string())?;
            validate_name(&name)?;
            if state.datums.iter().any(|d| d.name.trim() == name.trim()) { return Err("Ebenenname bereits vergeben".into()); }
            if seed_mm.iter().any(|v| !v.is_finite()) || plane.normal.iter().chain(&plane.point).any(|x| !x.is_finite()) { return Err("Ungültige Ebene".into()); }
            let geometry_sha256 = geometry_hash(store, target)?;
            let id = DatumId(state.datum_high_water.checked_add(1).ok_or("Keine freie Ebenen-ID")?);
            state.datum_high_water = id.0;
            order.sort_unstable();
            state.datums.push(DatumPlane {
                geometry_sha256, needs_recompute: false, used: Arc::from(order.as_slice()), rms_mm: _stats.rms_mm,
                id,
                name: name.clone(),
                node: target,
                source_revision: revision,
                point: plane.point,
                normal: plane.normal,
                geometry_revision: 1,
                provenance: DatumProvenance::FittedFromSeed { seed_mm },
            });
            push_log(
                state,
                events,
                LogLevel::Info,
                format!(
                    "Datum '{name}': Ebene aus {} Punkten (Revision {revision}) gefittet",
                    order.len()
                ),
            );
        }
        MetrologyCmd::RenameDatum { datum, name } => {
            validate_name(&name)?;
            if state.datums.iter().any(|d| d.id != datum && d.name.trim() == name.trim()) { return Err("Ebenenname bereits vergeben".into()); }
            let d = state
                .datums
                .iter_mut()
                .find(|d| d.id == datum)
                .ok_or_else(|| format!("Datum {datum:?} nicht gefunden"))?;
            // Display-only: no revision bump, no staleness marking.
            d.name = name;
        }
        MetrologyCmd::MoveDatum {
            datum,
            point,
            normal,
        } => {
            let len = (normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]).sqrt();
            if !len.is_finite() || len <= 0.0 {
                return Err("Leernormale als Constraint".into());
            }
            let unit = [normal[0] / len, normal[1] / len, normal[2] / len];
            let d = state
                .datums
                .iter_mut()
                .find(|d| d.id == datum)
                .ok_or_else(|| format!("Datum {datum:?} nicht gefunden"))?;
            if point.iter().any(|v| !v.is_finite()) { return Err("Ungültiger Ebenenpunkt".into()); }
            if d.point == point && d.normal == unit { return Ok(()); }
            d.geometry_revision = d.geometry_revision.checked_add(1).ok_or("Revision erschöpft")?;
            d.point = point;
            d.normal = unit;
            d.provenance = DatumProvenance::Manual;
            d.used = Default::default();
            d.rms_mm = 0.;
            let marked = mark_datum_dependents_stale(state, datum);
            if marked > 0 {
                push_log(
                    state,
                    events,
                    LogLevel::Warn,
                    format!("{marked} Messung(en) zur Neuberechnung markiert"),
                );
            }
        }
        MetrologyCmd::DeleteDatum { datum, force } => {
            let dependents = state
                .cylinder_measurements
                .iter()
                .filter(|r| r.axis_constraint == Some(AxisConstraint::PerpendicularToDatum(datum)))
                .count();
            if dependents > 0 && !force {
                return Err(format!(
                    "Datum wird von {dependents} Messung(en) benutzt — Löschen mit force bestätigen"
                ));
            }
            state.datums.retain(|d| d.id != datum);
            // Dependents stay and are marked (constraint source gone);
            // parallel references to now-stale measurements propagate too.
            mark_datum_dependents_stale(state, datum);
        }
        MetrologyCmd::DatumAlign321 { target } => {
            if super::precision::protected(state, target) { return Err(super::precision::LOCKED.into()); }
            store.require_editable_result(target)?;
            return Err("3-2-1 unavailable: measured datum inputs are required".into());
        }
        MetrologyCmd::ComputeDeviationMap { scan, reference } => {
            if super::precision::protected(state, scan) { return Err(super::precision::LOCKED.into()); }
            store.require_editable_result(scan)?;
            if scan == reference {
                return Err("Choose a different heatmap reference".into());
            }
            let points = world_vertices(store, state, scan)?;
            let vertices = world_vertices(store, state, reference)?;
            // Only use the KD-tree distance magnitude: normals may be missing
            // or inconsistently oriented, and vertices do not define a surface.
            let mut devs = scan_geom::deviation_to_cloud(&points, &[], &vertices);
            let mut sum_sq = 0.0;
            for d in &mut devs {
                *d = d.abs();
                if !d.is_finite() {
                    return Err("Non-finite heatmap distance".into());
                }
                sum_sq += f64::from(*d).powi(2);
            }
            let rms = (sum_sq / devs.len() as f64).sqrt();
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
                    "Heatmap #{} to nearest vertex of #{}: unsigned RMS={rms:.3} mm",
                    scan.0, reference.0,
                ),
            );
        }
        MetrologyCmd::SliceCrossSection {
            target,
            plane_normal,
            offset_mm,
        } => {
            use scan_slam::math::{cross, dot, norm, normalize, scale, sub};
            let normal = plane_normal.map(f64::from);
            let length = norm(normal);
            if !length.is_finite() || length == 0.0 || !offset_mm.is_finite() {
                return Err("Invalid section plane".into());
            }
            let n = normal.map(|v| v / length);
            // Keep the remaining world axes in order for YZ, XZ and XY sections.
            // Oblique cuts retain the scan-slam slice basis.
            let x = [1., 0., 0.];
            let y = [0., 1., 0.];
            let z = [0., 0., 1.];
            let (u, v) = match n {
                [_, 0., 0.] => (y, z),
                [0., _, 0.] => (x, z),
                [0., 0., _] => (x, y),
                _ => {
                    let up = if n[2].abs() < 0.9 { z } else { x };
                    let u = normalize(cross(up, n));
                    (u, normalize(cross(n, u)))
                }
            };
            let mut slice_2d = Vec::new();
            let mut positions = Vec::new();
            for point in world_vertices(store, state, target)? {
                let p = point.map(f64::from);
                let distance = dot(p, n) - f64::from(offset_mm);
                if distance.abs() <= 2.0 {
                    slice_2d.push([dot(p, u), dot(p, v)]);
                    positions.push(sub(p, scale(n, distance)).map(|v| v as f32));
                }
            }
            let slice_id = store.alloc_id();
            let bounds = compute_bounds(&positions);
            let count = positions.len();
            store.clouds.insert(
                slice_id,
                Arc::new(PointCloudBuffer {
                    positions,
                    normals: vec![n.map(|v| v as f32); count],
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

#[test]
fn section_axes_project_onto_the_requested_plane() {
    for (normal, offset, position, uv) in [
        ([0., 0., 1.], 6., [3., 5., 6.], [3., 5.]),
        ([0., 1., 0.], 4., [3., 4., 7.], [3., 7.]),
        ([1., 0., 0.], 2., [2., 5., 7.], [5., 7.]),
        ([0.6, 0.8, 0.], 5., [2.52, 4.36, 7.], [0.6, 7.]),
    ] {
        let mut store = SceneStore::new();
        let mut state = AppStateSnapshot::default();
        let target = store.alloc_id();
        store.clouds.insert(
            target,
            Arc::new(PointCloudBuffer {
                positions: vec![[3., 5., 7.], [20.; 3]],
                ..Default::default()
            }),
        );
        handle_metrology_cmd(
            &mut store,
            &mut state,
            &mut Vec::new(),
            MetrologyCmd::SliceCrossSection {
                target,
                plane_normal: normal.map(|v| v * 2.),
                offset_mm: offset,
            },
        )
        .unwrap();
        let id = state.active_node.unwrap();
        let cloud = &store.clouds[&id];
        assert_eq!(cloud.positions.len(), 1);
        for (actual, expected) in cloud.positions[0].into_iter().zip(position) {
            assert!((actual - expected).abs() < 1e-5);
        }
        assert_eq!(cloud.normals, [normal]);
        let points = cloud.positions.clone();
        let path = std::env::temp_dir().join(format!("section-{}-{}.raptor-proj", std::process::id(), scan_driver::monotonic_us()));
        for cmd in [scan_api::ProjectCmd::SaveProject(path.clone()), scan_api::ProjectCmd::OpenProject(path.clone())] {
            super::handle_project_cmd(&mut store, &mut state, &mut Vec::new(), cmd).unwrap();
        }
        std::fs::remove_file(path).unwrap();
        assert_eq!(store.clouds[&id].positions, points);
        assert_eq!(store.clouds[&id].normals, [normal]);
        for (actual, expected) in store.cross_sections[&id][0].into_iter().zip(uv) {
            assert!((actual - expected).abs() < 1e-5);
        }
    }
}
