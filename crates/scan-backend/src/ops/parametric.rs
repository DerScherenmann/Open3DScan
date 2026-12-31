//! Re-run the normal offline commands on a private copy-on-write scene. Only a
//! complete result may enter the project, including its archive and undo step.
use super::*;
use crate::worker::job_checkpoint;
use scan_api::{FusionRequest, MeshCmd, ParametricMesh, RebuildAction, RebuildPreview};
mod adaptive;
mod paint;
mod project_detail;
use scan_api::detail_status as code;

#[test]
fn mixed_pitch_foldover_is_rejected() {
    let mut mesh = MeshBuffer {
        positions: vec![[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]],
        indices: vec![[0, 1, 2]],
        ..Default::default()
    };
    let before = mesh.positions.clone();
    let status = publish_detail(
        &mut mesh,
        &[0, 1],
        &mut [Some([0.7, 0., 0.]), Some([0.3, 0., 0.])],
        true,
        vec![1, 1, 0],
    );
    assert_eq!(status, [7, 7, 0]);
    assert_eq!(mesh.positions, before);
}

fn accepted(flags: &[u8], owners: &[Option<usize>], index: usize) -> usize {
    flags
        .iter()
        .zip(owners)
        .filter(|&(&flag, &owner)| flag == 1 && owner == Some(index))
        .count()
}

fn refine(
    work: &mut SceneStore,
    view: &mut AppStateSnapshot,
    request: FusionRequest,
    mesh: &mut MeshBuffer,
    plan: &scan_api::PaintPlan,
    owners: &[Option<usize>],
) -> Result<Vec<u8>, String> {
    // Share a single sparse field across all winning layers with the same pitch.
    let mut groups = std::collections::BTreeMap::<u32, Vec<usize>>::new();
    for (i, &owner) in owners.iter().enumerate() {
        if let Some(mm) = owner.and_then(|j| plan.regions[j].detail_mm) {
            groups.entry(mm.to_bits()).or_default().push(i);
        }
    }
    if groups.is_empty() {
        return Ok(vec![]);
    }
    let mixed = groups.len() > 1;
    let mut status = vec![code::OUTSIDE; mesh.positions.len()];
    let mut ids = Vec::new();
    let mut targets = Vec::new();
    work.bound_input = Some(request.source);
    for (bits, selection) in groups {
        let support: Vec<_> = selection.iter().map(|&i| mesh.positions[i]).collect();
        let field = fusion::detail_field(work, view, request, f32::from_bits(bits), &support)?;
        let projected = project_detail::diagnose(
            mesh,
            &selection,
            &field,
            request.support.max(2),
            &mut status,
        );
        if projected.len() != selection.len() {
            return Err("Unvollständige Detailprojektion".into());
        }
        ids.extend(selection);
        targets.extend(projected);
    }
    Ok(publish_detail(mesh, &ids, &mut targets, mixed, status))
}

fn publish_detail(
    mesh: &mut MeshBuffer,
    ids: &[usize],
    targets: &mut [Option<[f32; 3]>],
    mixed: bool,
    mut status: Vec<u8>,
) -> Vec<u8> {
    // One face can span multiple individually safe projections.
    if mixed {
        project_detail::protect_faces(mesh, ids, targets);
    }
    for (&i, &target) in ids.iter().zip(targets.iter()) {
        if let Some(p) = target {
            mesh.positions[i] = p;
        } else if status[i] == code::SUPPORTED {
            status[i] = code::FOLD;
        }
    }
    status
}

pub(super) fn upstream(
    s: &SceneStore,
    a: &AppStateSnapshot,
    id: SceneNodeId,
) -> Option<FusionRequest> {
    let b = fusion::recipe(s, id)?;
    let h: serde_json::Value = serde_json::from_slice(b.get(27..)?).ok()?;
    let source = SceneNodeId(h["source"].as_u64()?);
    let input = s.clouds.get(&source)?;
    // Never replay over a cut, smoothed or moved intermediate cloud. Such a
    // branch can still be remeshed from its current working surface.
    if source == id
        || s.originals.get(&id)?.cloud.positions != s.clouds.get(&id)?.positions
        || s.merged_sources
            .get(&id)?
            .iter()
            .any(|x| x.smoothing.is_some())
        || h["geometry"] != serde_json::json!(crate::live::history::geometry(input))
        || a.scene.iter().find(|n| n.id == source)?.transform
            != a.scene.iter().find(|n| n.id == id)?.transform
    {
        return None;
    }
    Some(FusionRequest {
        source,
        epoch: a.project_epoch,
        revision: input.revision,
        cursor: h["cursor"].as_u64()?.try_into().ok()?,
        voxel: h["grid"].as_f64()? as f32,
        band: h["band"].as_f64()? as f32,
        raster: h["output"].as_f64()? as f32,
        support: fusion::support(b).ok()?,
        filter: *b.get(18)? == 1,
        optimize: h["optimize"].as_bool()?,
        robust: h["robust"].as_bool()?,
        balance: h["balance"].as_bool()?,
        v2: match h.get("v2") {
            None | Some(serde_json::Value::Null) => None,
            Some(v) => Some(scan_api::FusionV2 {
                ultra: v.get("ultra").map_or(Some(false), serde_json::Value::as_bool)?,
                supported: v.get("supported").map_or(Some(false), serde_json::Value::as_bool)?,
                radius_mm: v["radius_mm"].as_f64()? as f32,
                isolated: v["isolated"].as_bool()?,
                outliers: v["outliers"].as_bool()?,
            }),
        },
        local_normals: h
            .get("local_normals")
            .map_or(Some(false), serde_json::Value::as_bool)?,
    })
}

fn edges(mesh: &MeshBuffer) -> (usize, usize) {
    let mut keys = Vec::new();
    let mut face = |f: &[u32]| {
        for (&i, &j) in f.iter().zip(f.iter().cycle().skip(1)) {
            keys.push((i.min(j), i.max(j)));
        }
    };
    for tri in &mesh.indices {
        face(tri);
    }
    for quad in mesh.quad_indices.iter().flatten() {
        face(quad);
    }
    keys.sort_unstable();
    let mut counts = (0, 0);
    for group in keys.chunk_by(|a, b| a == b) {
        match group.len() {
            1 => counts.0 += 1,
            2 => (),
            _ => counts.1 += 1,
        }
    }
    counts
}

pub(super) fn rebuild(
    s: &mut SceneStore,
    a: &mut AppStateSnapshot,
    e: &mut Vec<BackendEvent>,
    old: ParametricMesh,
    draft: ParametricMesh,
    action: RebuildAction,
) -> Result<(), String> {
    job_checkpoint()?;
    if action == RebuildAction::Discard {
        if a.rebuild_preview
            .as_ref()
            .is_some_and(|p| p.draft.target == old.target)
        {
            a.rebuild_preview = None;
        }
        return Ok(());
    }
    let binding = |r: FusionRequest| (r.source, r.epoch, r.cursor, r.revision);
    if !a.parametric.contains(&old)
        || !draft.paint.valid()
        || !old.enabled
        || !draft.enabled
        || draft.target != old.target
        || draft.source != old.source
        || draft.pending_merge != old.pending_merge
        || draft.version != old.version
        || draft.direct != old.direct
        || draft.import_mm != old.import_mm
        || old.fusion.map(binding) != draft.fusion.map(binding)
    {
        return Err("Rezept oder Quelle geändert. Dialog neu öffnen.".into());
    }
    if a.recording_raw
        || a.active_job.is_some()
        || a.fusion_preview.is_some()
        || a.smoothing_preview.is_some()
        || a.precision_preview.is_some()
    {
        return Err("Aufnahme, Berechnung oder andere Vorschau zuerst beenden".into());
    }
    let index = a
        .scene
        .iter()
        .position(|n| {
            n.id == old.target
                && !n.locked
                && n.kind == SceneNodeKind::Mesh
                && n.transform == identity_mat4()
        })
        .ok_or("Netz fehlt, gesperrt oder transformiert")?;
    let previous = s.meshes.get(&old.target).ok_or("Netzdaten fehlen")?;
    if !a
        .scene
        .iter()
        .any(|n| n.id == old.source && !n.locked && n.kind == SceneNodeKind::PointCloud)
        || s.clouds
            .get(&old.source)
            .is_none_or(|c| c.selected.contains(&true))
    {
        return Err("Quelle fehlt, gesperrt oder teilweise ausgewählt".into());
    }
    let merged = a.merges.iter().find(|m| m.target == old.source);
    if merged.is_some_and(|m| m.stale) {
        return Err("Zuerst Zusammenführung aktualisieren.".into());
    }
    if let Some(rev) = old.pending_merge {
        if draft.paint != Default::default()
            || (action == RebuildAction::Apply && old.paint != Default::default())
        {
            return Err("Regionen bleiben am Original. Nur Variante ohne Regionen möglich.".into());
        }
        if merged.is_none_or(|m| m.revision != rev)
            || s.clouds[&old.source].revision != rev
            || old.fusion.is_some()
        {
            return Err("Zusammenführung geändert. Dialog neu öffnen.".into());
        }
        if action != RebuildAction::Preview
            && (!matches!(action, RebuildAction::Apply | RebuildAction::Variant)
                || !a.rebuild_preview.as_ref().is_some_and(|p| p.draft == draft))
        {
            return Err("Zuerst eine aktuelle Vorschau berechnen.".into());
        }
    }
    if fusion::recipe(s, old.source).is_some()
        && draft.method != scan_api::ReconstructionMethod::SurfaceNets
    {
        return Err("Diese Fusion benötigt Surface Nets".into());
    }
    let adaptive_copy = action == RebuildAction::AdaptiveCopy;
    if adaptive_copy
        && (!old.direct
            || old.fusion != draft.fusion
            || a.active_node != Some(old.target)
            || !a.scene[index].visible
            || !a
                .rebuild_preview
                .as_ref()
                .is_some_and(|p| p.draft == draft && !p.detail_status.is_empty()))
    {
        return Err(
            "Für die adaptive Kopie zuerst die Messdetails am Fusionsmodell prüfen.".into(),
        );
    }
    job_checkpoint()?;
    let mut work = SceneStore::new();
    let mut view = a.clone();
    let mut events = vec![];
    work.restore_snapshot(
        s.capture_snapshot(a, "Arbeitskopie"),
        &mut view,
        &mut events,
    );
    work.next_id = s.next_id;
    work.iteration_seq = s.iteration_seq;
    work.mesh_resolution =
        old.import_mm
            .map_or(s.mesh_resolution, |voxel_mm| ResolutionMode::Fixed {
                voxel_mm,
            });
    events.clear();
    let source = if old.fusion != draft.fusion {
        let r = draft.fusion.ok_or("Fusion fehlt")?;
        if upstream(s, a, old.source) != old.fusion {
            return Err("Fusion nicht mehr reproduzierbar".into());
        }
        work.bound_input = Some(r.source);
        job_checkpoint()?;
        fusion::preview(&mut work, &mut view, r, Default::default())?;
        job_checkpoint()?;
        fusion::apply(&mut work, &mut view, &mut events, r, None)?;
        let id = view.active_node.ok_or("Fusion fehlt")?;
        for n in &mut view.scene {
            if n.id == id {
                n.visible = false;
            }
            if n.id == r.source {
                n.visible = a.scene.iter().any(|x| x.id == r.source && x.visible);
            }
        }
        id
    } else {
        old.source
    };
    // Reserve the existing ID only in this isolated store: rich iteration
    // archives bind the result ID at creation, not after publication.
    let next = work.next_id;
    let replace = action != RebuildAction::Variant && !adaptive_copy;
    if replace {
        work.next_id = old.target.0;
        work.meshes.remove(&old.target);
        work.iterations.remove(&old.target);
        view.scene.remove(index);
        view.parametric.retain(|p| p.target != old.target);
        view.archived_variants
            .retain(|v| v.result_node != old.target);
    }
    work.bound_input = Some(source);
    let mut same_mesh = old.clone();
    same_mesh.fusion = draft.fusion;
    same_mesh.paint.clone_from(&draft.paint);
    if old.direct && draft == same_mesh {
        let r = draft.fusion.ok_or("Fusion fehlt")?;
        let record = fusion::recipe(&work, source).ok_or("Fusionshistorie fehlt")?;
        let src = work
            .merged_sources
            .get(&source)
            .and_then(|v| v.first())
            .ok_or("Fusionsfeld fehlt")?;
        job_checkpoint()?;
        let mesh = fusion::raw_model(src, record)?;
        work.next_id.checked_add(1).ok_or("ID-Limit")?;
        fusion::publish_model(&mut work, &mut view, &mut events, source, r, mesh);
    } else {
        handle_mesh_cmd(
            &mut work,
            &mut view,
            &mut events,
            MeshCmd::PartMesh {
                source,
                goals: draft.goals,
                method: draft.method,
                topology: draft.topology,
                max_perimeter_mm: draft.max_perimeter_mm,
                solid: draft.solid,
                main_only: draft.main_only,
            },
        )?;
    }
    job_checkpoint()?;
    let id = view.active_node.ok_or("Kein Ergebnis")?;
    let mut buffer = work.meshes.remove(&id).ok_or("Netz fehlt")?;
    let mesh = &mut buffer;
    if mesh.indices.is_empty() && mesh.quad_indices.as_ref().is_none_or(Vec::is_empty) {
        return Err("Leeres Ergebnis".into());
    }
    let mut paint_plan = draft.paint.clone();
    if paint_plan.has_exact()
        && (old.fusion != draft.fusion
            || draft != same_mesh
            || !paint_plan.transfer_exact(previous, mesh))
    {
        return Err("Netzbasis geändert. Flächenauswahl vor dem Neuaufbau entfernen.".into());
    }
    let detail = paint_plan.regions.iter().any(|r| r.detail_mm.is_some());
    let mut detail_status = Vec::new();
    let mut detail_scores = Vec::new();
    let detail_probe = if let RebuildAction::ProbeDetail(index) = action {
        if paint_plan
            .regions
            .get(index)
            .and_then(|r| r.detail_mm)
            .is_none()
        {
            return Err("Keine Messdetailregion gewählt".into());
        }
        Some(index)
    } else {
        None
    };
    if detail
        && (draft != same_mesh
            || draft.fusion != old.fusion
            || draft.fusion.is_none()
            || upstream(s, a, old.source) != old.fusion
            || mesh.indices != previous.indices
            || mesh.quad_indices != previous.quad_indices
            || mesh.positions.len() != previous.positions.len())
    {
        return Err("Messdetails erfordern eine unveränderte Netzbasis und Messhistorie".into());
    }
    let mut split_owners = Vec::new();
    let displacement = if draft.paint.regions.is_empty() {
        Arc::default()
    } else {
        job_checkpoint()?;
        let distances = paint::apply(Arc::make_mut(mesh), &paint_plan, |mesh, owners| {
            if adaptive_copy {
                split_owners.extend_from_slice(owners);
            }
            if detail {
                let request = draft.fusion.ok_or("Fusion fehlt")?;
                if let Some(index) = detail_probe {
                    let current = paint_plan.regions[index].detail_mm.unwrap();
                    let selected = owners.iter().filter(|&&id| id == Some(index)).count();
                    if selected == 0 {
                        return Err("Region leer oder vollständig überdeckt".into());
                    }
                    let base = mesh.positions.clone();
                    let mut trial = paint_plan.clone();
                    let mut sizes = [1.2, 1.8, 2.4]
                        .map(|factor| (request.voxel * factor * 1000.).round() / 1000.);
                    sizes.sort_by(f32::total_cmp);
                    job_checkpoint()?;
                    for size in sizes {
                        if !(0.06..=6.).contains(&size)
                            || size / 3. >= request.voxel
                            || (size - current).abs() < 0.0005
                            || detail_scores.iter().any(|&(mm, _, _)| mm == size)
                        {
                            continue;
                        }
                        trial.regions[index].detail_mm = Some(size);
                        let flags = refine(&mut work, &mut view, request, mesh, &trial, owners)?;
                        detail_scores.push((size, accepted(&flags, owners, index), selected));
                        mesh.positions.clone_from(&base);
                    }
                    detail_status =
                        refine(&mut work, &mut view, request, mesh, &paint_plan, owners)?;
                    detail_scores.push((
                        current,
                        accepted(&detail_status, owners, index),
                        selected,
                    ));
                    detail_scores.sort_by(|a, b| a.0.total_cmp(&b.0));
                } else {
                    detail_status =
                        refine(&mut work, &mut view, request, mesh, &paint_plan, owners)?;
                }
            }
            Ok(())
        })?;
        if paint_plan.has_exact() {
            paint_plan.clone_from(&draft.paint);
        }
        if !paint_plan.transfer_exact(previous, mesh) {
            return Err("Flächenauswahl nicht mehr eindeutig".into());
        }
        if adaptive_copy {
            // Reject mixed evidence at region edges: a displaced center above
            // three unverified corners would turn a flat offset into a spike.
            if detail_status.len() != split_owners.len() {
                return Err("Messstützung fehlt".into());
            }
            for (owner, &status) in split_owners.iter_mut().zip(&detail_status) {
                if status != code::SUPPORTED {
                    *owner = None;
                }
            }
            job_checkpoint()?;
            let before = edges(mesh);
            adaptive::build(
                &mut work,
                &mut view,
                draft.fusion.ok_or("Fusion fehlt")?,
                Arc::make_mut(mesh),
                &paint_plan,
                &split_owners,
            )?;
            if before != edges(mesh) {
                return Err("Netzrand verändert. Kopie verworfen.".into());
            }
            view.scene[index].visible = false;
        }
        let node = view
            .scene
            .iter_mut()
            .find(|n| n.id == id)
            .ok_or("Netz fehlt")?;
        if adaptive_copy {
            node.name = format!(
                "Detail #{} · Mesh #{} · v{}",
                id.0, old.target.0, old.version
            );
            node.vertex_count = mesh.positions.len();
            node.triangle_count = mesh.indices.len();
        }
        node.bounds_mm = compute_bounds(&mesh.positions);
        if draft.paint.iterations > 0 || detail {
            view.mesh_report = None;
            view.mesh_report_node = None;
            view.shading_mode = scan_api::ShadingMode::Solid;
        }
        distances
    };
    view.parametric
        .iter_mut()
        .find(|r| r.target == id)
        .ok_or("Rezept fehlt")?
        .paint
        .clone_from(&paint_plan);
    if action == RebuildAction::Preview || detail_probe.is_some() {
        job_checkpoint()?;
        let (open_edges, overfull_edges) = edges(mesh);
        job_checkpoint()?;
        let (old_open_edges, old_overfull_edges) = edges(previous);
        job_checkpoint()?;
        a.rebuild_preview = Some(RebuildPreview {
            detail_probe,
            detail_scores,
            detail_status: detail_status.into(),
            displacement,
            draft,
            vertices: mesh.positions.len(),
            triangles: mesh.indices.len() + 2 * mesh.quad_indices.as_ref().map_or(0, Vec::len),
            open_edges,
            overfull_edges,
            old_open_edges,
            old_overfull_edges,
        });
        return Ok(());
    }
    if replace {
        work.next_id = next;
        Arc::make_mut(mesh).revision = previous.revision.checked_add(1).ok_or("Revisionslimit")?;
        let mut node = view
            .scene
            .pop()
            .filter(|n| n.id == old.target)
            .ok_or("Falsches Ziel")?;
        let name = &a.scene[index].name;
        if !name.starts_with(&format!("Mesh_Ziel_{:02} (", id.0))
            && !name.starts_with(&format!("Solid #{} · ", id.0))
            && !name.starts_with(&format!("Fusionsmodell #{} · ", id.0))
        {
            node.name = name.clone();
        }
        node.visible = a.scene[index].visible;
        view.scene.insert(index, node);
        let p = view
            .parametric
            .iter_mut()
            .find(|p| p.target == id)
            .ok_or("Rezept fehlt")?;
        p.version = p
            .version
            .max(old.version.checked_add(1).ok_or("Versionslimit")?);
    }
    job_checkpoint()?;
    if adaptive_copy {
        // Static result: never attach a recipe that would silently remove the new vertices.
        view.parametric.retain(|p| p.target != id);
    }
    work.meshes.insert(id, buffer);
    let before = s.capture_snapshot(a, "Netz neu berechnen");
    let after = work.capture_snapshot(&view, "Ergebnis");
    job_checkpoint()?;
    if adaptive_copy {
        e.push(BackendEvent::NodeUpdated(old.target));
    }
    s.next_id = work.next_id;
    s.iteration_seq = work.iteration_seq;
    for n in &view.scene {
        if !a.scene.iter().any(|x| x.id == n.id) {
            e.push(BackendEvent::NodeCreated(n.id));
        }
    }
    s.restore_snapshot(after, a, e);
    s.push_undo(before, a);
    Ok(())
}
