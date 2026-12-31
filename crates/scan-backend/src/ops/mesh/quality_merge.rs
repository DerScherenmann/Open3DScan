//! Explicit static comparison mesh. No inferred fill, repair or smoothing.
use super::*;
use scan_api::SceneNodeId;

struct Dab {
    stroke: usize,
    erase: bool,
    radius: f32,
    point: [f32; 3],
    normal: [f32; 3],
}
struct SeamIndex {
    bounds: [[f32; 3]; 2],
    width: f32,
    pitch: f32,
    limit: f32,
    cells: std::collections::HashMap<[i32; 3], Vec<Dab>>,
}
impl SeamIndex {
    fn new(rule: &scan_api::SeamRule, pitch: f32) -> Self {
        let width = rule
            .strokes
            .iter()
            .map(|s| s.radius_mm)
            .fold(pitch, f32::max);
        let mut this = Self {
            bounds: [[f32::INFINITY; 3], [f32::NEG_INFINITY; 3]],
            width,
            pitch,
            limit: rule.tolerance_mm,
            cells: Default::default(),
        };
        for (stroke, s) in rule.strokes.iter().enumerate() {
            for &(point, normal) in &s.samples {
                for (i, x) in point.iter().enumerate() {
                    this.bounds[0][i] = this.bounds[0][i].min(x - s.radius_mm);
                    this.bounds[1][i] = this.bounds[1][i].max(x + s.radius_mm);
                }
                let key = point.map(|x| (x / width).floor() as i32);
                this.cells.entry(key).or_default().push(Dab {
                    stroke,
                    erase: s.erase,
                    radius: s.radius_mm,
                    point,
                    normal,
                });
            }
        }
        this
    }
    fn lookup(&self, p: [f32; 3]) -> Option<([f32; 3], f32)> {
        if (0..3).any(|i| p[i] < self.bounds[0][i] || p[i] > self.bounds[1][i]) {
            return None;
        }
        let [a, b, c] = p.map(|x| (x / self.width).floor() as i32);
        let mut best: Option<(&Dab, f32)> = None;
        for z in -1..=1 {
            for y in -1..=1 {
                for x in -1..=1 {
                    let key = [
                        a.saturating_add(x),
                        b.saturating_add(y),
                        c.saturating_add(z),
                    ];
                    let Some(dabs) = self.cells.get(&key) else {
                        continue;
                    };
                    for d in dabs.iter().rev() {
                        if best.is_some_and(|(prev, _)| prev.stroke > d.stroke) {
                            break;
                        }
                        let delta: [f32; 3] = std::array::from_fn(|i| p[i] - d.point[i]);
                        let dist = delta.iter().map(|v| v * v).sum::<f32>();
                        let depth = delta
                            .iter()
                            .zip(d.normal)
                            .map(|(x, n)| x * n)
                            .sum::<f32>()
                            .abs();
                        if dist <= d.radius * d.radius
                            && depth <= self.pitch
                            && !best.is_some_and(|(prev, r)| prev.stroke == d.stroke && r <= dist)
                        {
                            best = Some((d, dist));
                        }
                    }
                }
            }
        }
        let (dab, _) = best?;
        (!dab.erase).then_some((dab.normal, self.limit))
    }
}

pub(super) fn run(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    source: SceneNodeId,
    tolerance: f32,
    seam: Option<Arc<scan_api::SeamRule>>,
) -> Result<(), String> {
    if store.bound_input != Some(source)
        || seam.as_ref().is_some_and(|s| !s.valid())
        || !(0.02..=2.).contains(&tolerance)
        || state.recording_raw
        || state.active_job.is_some()
        || state.smoothing_preview.is_some()
        || state.fusion_preview.is_some()
        || state.timeline_preview.is_some()
        || state.precision_preview.is_some()
        || state.rebuild_preview.is_some()
    {
        return Err("Quelle oder Konfliktgrenze prüfen, andere Vorschau beenden".into());
    }
    let index = state
        .scene
        .iter()
        .position(|n| n.id == source && !n.locked && n.kind == SceneNodeKind::PointCloud)
        .ok_or("Quelle gesperrt oder entfernt")?;
    let fields = store.shared_sources(source);
    let active = super::super::sources::independent_fields(&fields);
    if active < 2 {
        return Err("Mindestens zwei vollständige, unabhängige Scan-Felder erforderlich".into());
    }
    let mut fine = f32::INFINITY;
    let mut coarse = 0.0_f32;
    for field in fields.iter() {
        let pitch = field
            .volume
            .lock()
            .map_err(|_| "Scan-Feld nicht verfügbar")?
            .voxel_size_mm;
        fine = fine.min(pitch);
        coarse = coarse.max(pitch);
    }
    if fine <= 0.0 || !coarse.is_finite() || coarse > 4.0 * fine {
        return Err("Rasterabstände zu unterschiedlich (max. 4:1). Fusionen angleichen.".into());
    }
    store.next_id.checked_add(1).ok_or("ID-Limit")?;
    if seam.is_some()
        && !state.overlap_maps.iter().any(|m| {
            state.active_node == Some(m.node)
                && m.source == source
                && m.epoch == state.project_epoch
                && m.replayable
                && store
                    .clouds
                    .get(&source)
                    .is_some_and(|c| c.revision == m.source_revision)
                && store
                    .meshes
                    .get(&m.node)
                    .is_some_and(|mesh| m.matches(m.node, mesh))
                && state
                    .scene
                    .iter()
                    .any(|n| n.id == m.node && n.visible && !n.locked)
        })
    {
        return Err("Aktive Qualitätskarte und Eingabe prüfen".into());
    }
    let index_rule = seam.as_deref().map(|s| SeamIndex::new(s, fine));
    let lookup = |p| index_rule.as_ref()?.lookup(p);
    let (surface, voxel, report) = super::super::sources::extract_with_policy(
        &fields,
        &scan_api::MeshGoals::BALANCED,
        scan_slam::MeshTopology::Triangles,
        Some(scan_api::ReconstructionMethod::SurfaceNets),
        Some(tolerance),
        if seam.is_some() { Some(&lookup) } else { None },
    );
    if seam.is_some() && report.local == 0 {
        return Err(
            "Keine gestützte Überlappung unter dem Pinsel. Bereich oder Durchmesser prüfen.".into(),
        );
    }
    if surface.indices.is_empty() || report.agreed + report.chosen == 0 {
        return Err("Keine verwertbare Überlappung. Ausrichtung und Konfliktgrenze prüfen.".into());
    }
    let mesh = MeshBuffer {
        uvs: compute_planar_uvs(&surface.vertices),
        positions: surface.vertices,
        normals: surface.normals,
        indices: surface.indices,
        colors_rgba: surface
            .colors
            .into_iter()
            .map(|[r, g, b]| [r, g, b, 255])
            .collect(),
        revision: 1,
        ..Default::default()
    };
    let before = store.capture_snapshot(state, "Qualitätsnetz als Kopie");
    let id = store.alloc_id();
    let name = format!("Q #{} · #{} · Δ {:.3} mm", id.0, source.0, tolerance);
    let node = SceneNode {
        id,
        name,
        kind: SceneNodeKind::Mesh,
        visible: true,
        locked: false,
        vertex_count: mesh.positions.len(),
        triangle_count: mesh.indices.len(),
        bounds_mm: compute_bounds(&mesh.positions),
        transform: identity_mat4(),
    };
    let mesh = Arc::new(mesh);
    let source_revision = store.clouds[&source].revision;
    if let Some(old) = state
        .overlap_maps
        .iter()
        .find(|m| Some(m.node) == state.active_node)
        && old.source == source
        && old.source_revision == source_revision
        && old.epoch == state.project_epoch
        && state.active_node == Some(old.node)
        && store
            .meshes
            .get(&old.node)
            .is_some_and(|m| old.matches(old.node, m))
        && let Some(n) = state
            .scene
            .iter_mut()
            .find(|n| n.id == old.node && n.visible && !n.locked)
    {
        n.visible = false;
        events.push(BackendEvent::NodeUpdated(old.node));
    }
    state.overlap_maps.push(scan_api::OverlapMap {
        seam,
        replayable: true,
        source_revision,
        node: id,
        source,
        epoch: state.project_epoch,
        mesh: Arc::downgrade(&mesh),
        revision: mesh.revision,
        tolerance_mm: tolerance,
        counts: [report.agreed, report.chosen, report.unclear],
        classes: mesh
            .positions
            .iter()
            .map(|&p| report.nearby(p, voxel))
            .collect(),
    });
    store.meshes.insert(id, mesh);
    state.scene[index].visible = false;
    state.scene.push(node);
    state.active_node = Some(id);
    state.mesh_report = None;
    state.mesh_report_node = None;
    state.selected_archived_variant = None;
    state.selected_archive_detail = None;
    state.shading_mode = ShadingMode::ScanQuality;
    store.push_undo(before, state);
    events.extend([
        BackendEvent::NodeUpdated(source),
        BackendEvent::NodeCreated(id),
    ]);
    push_log(
        state,
        events,
        LogLevel::Info,
        format!(
            "Quality mesh #{} · {active} fields · grid {voxel:.3} mm · Δ {tolerance:.3} mm · overlapping voxels: {} blended / {} dominant / {} unresolved (excluded) · {} local",
            id.0, report.agreed, report.chosen, report.unclear, report.local
        ),
    );
    Ok(())
}

#[test]
fn seam_order_depth_and_erase_are_local() {
    let normal = [0., 0., 1.];
    let stroke = |x, erase, radius_mm| scan_api::PaintStroke {
        erase,
        radius_mm,
        samples: vec![([x, 0., 0.], normal)],
    };
    let mut rule = scan_api::SeamRule {
        tolerance_mm: 0.1,
        strokes: vec![stroke(-0.2, false, 4.), stroke(0.1, true, 1.)],
    };
    assert!(rule.valid());
    let index = SeamIndex::new(&rule, 0.25);
    assert!(index.lookup([0.; 3]).is_none());
    assert_eq!(index.lookup([-2., 0., 0.1]), Some((normal, 0.1)));
    assert!(index.lookup([-2., 0., 0.26]).is_none());
    assert!(index.lookup([-5., 0., 0.]).is_none());
    rule.strokes.push(stroke(-0.1, false, 0.3));
    assert_eq!(
        SeamIndex::new(&rule, 0.25).lookup([0.; 3]),
        Some((normal, 0.1))
    );
    rule.strokes[0].samples[0].1 = [0.; 3];
    assert!(!rule.valid());
}
