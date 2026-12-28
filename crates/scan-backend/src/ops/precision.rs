//! Replay an edit from immutable source indices. Only mesh candidates are moved.
use super::{SceneStore, metrology::archive};
use scan_api::*;
use scan_geom::gauss_fit::{self, Cylinder, MeasureOptions};
use std::collections::{HashMap, HashSet};

pub(super) const LOCKED: &str = "Geometrie geschützt. Unter Vernetzen → Präzisionsmodus weiterbearbeiten oder Zuordnung lösen.";

pub(super) fn protected(state: &AppStateSnapshot, id: SceneNodeId) -> bool {
    if state.feature_maps.iter().any(|m| m.source == id) || state.feature_meshes.iter().any(|m| m.result == id) { return true; }
    state.precision_history.iter().any(|h| h.result == Some(id) || state.cylinder_measurements
        .get(h.recipe.report).is_some_and(|m| m.node == id))
}

fn validate(r: PrecisionRecipe) -> Result<(), String> {
    if !(0.2..=2.0).contains(&r.import_mm) || !(0.0..=1.0).contains(&r.strength) || !(0.001..=0.5).contains(&r.limit_mm)
        || !(0.0..=6.0).contains(&r.sigma) || r.inset.iter().any(|v| !v.is_finite() || *v < 0.)
        || (0..MeshGoals::AXIS_COUNT).any(|i| !(0.0..=1.0).contains(&r.goals.get(i))) {
        return Err("Ungültiges Präzisionsrezept".into());
    }
    Ok(())
}

pub(super) struct Wall {
    pub source: SceneNodeId,
    pub preview: PrecisionPreview,
    model: Cylinder,
    used: HashSet<u32>,
}

fn project(p: [f32; 3], c: Cylinder, r: PrecisionRecipe) -> ([f32; 3], f32) {
    let q: [f64; 3] = std::array::from_fn(|i| f64::from(p[i]) - c.point[i]);
    let t: f64 = (0..3).map(|i| q[i] * c.axis[i]).sum();
    let radial: [f64; 3] = std::array::from_fn(|i| q[i] - t * c.axis[i]);
    let len = radial.iter().map(|x| x*x).sum::<f64>().sqrt();
    let e = (len - c.radius_mm) as f32;
    let delta = (e * r.strength).clamp(-r.limit_mm, r.limit_mm);
    (std::array::from_fn(|i| p[i] - delta * (radial[i] / len.max(1e-12)) as f32), e)
}

pub(super) fn fit(store: &SceneStore, state: &AppStateSnapshot, r: PrecisionRecipe) -> Result<Wall, String> {
    validate(r)?;
    let report = state.cylinder_measurements.get(r.report).ok_or("Wandauswahl fehlt")?;
    let cloud = store.clouds.get(&report.node).ok_or("Quellwolke fehlt")?;
    if report.needs_recompute || archive::geometry_hash(&cloud.positions, &cloud.normals) != report.geometry_sha256
        || report.region.iter().any(|&i| i as usize >= cloud.positions.len().min(cloud.normals.len())) {
        return Err("Messquelle geändert – Wand erneut auswählen".into());
    }
    let select = |v: &[[f32; 3]]| report.region.iter().map(|&i| v[i as usize].map(f64::from)).collect::<Vec<_>>();
    let pts = select(&cloud.positions);
    let normals = select(&cloud.normals);
    let indices: Vec<_> = (0..pts.len() as u32).collect();
    let opts = MeasureOptions { sigma_factor: r.sigma.into(),
        window_inset_mm: (r.inset != [0.; 2]).then(|| r.inset.map(f64::from)), ..Default::default() };
    let fit = gauss_fit::precision_cylinder(&pts, &normals, &indices, &opts).map_err(|e| e.reason().to_string())?;
    if !fit.support.refine_converged || fit.support.uncertainty.poorly_determined {
        return Err("Unsichere Achse – mehr Wand auswählen oder Fenster vergrößern".into());
    }
    let used: HashSet<_> = fit.support.used.iter().map(|&i| report.region[i as usize]).collect();
    let samples = report.region.iter().step_by(report.region.len().div_ceil(5000).max(1)).map(|&i| {
        let p = cloud.positions[i as usize];
        let (after, e) = project(p, fit.cylinder, r);
        if used.contains(&i) { (p, after, Some(e)) } else { (p, p, None) }
    }).collect();
    let preview = PrecisionPreview { recipe: r, revision: cloud.revision, diameter: 2.*fit.cylinder.radius_mm,
        rms_mm: fit.rms_mm, robust: fit.robust, wall_axis: fit.axis_support.is_some(), used: used.len(), samples };
    Ok(Wall { source: report.node, preview, model: fit.cylinder, used })
}

impl Wall {
    pub(super) fn apply(&self, reference: &scan_geom::RepairMesh, mesh: &mut scan_geom::RepairMesh, cloud: &PointCloudBuffer, voxel: f32, budget: f32) -> Result<(), String> {
        let r = self.preview.recipe;
        let reach = 1.5 * voxel;
        let key = |p: [f32; 3]| p.map(|x| (x / reach).floor() as i64);
        let mut cells = HashMap::<_, Vec<usize>>::new();
        // Include non-selected points: a nearer excluded surface vetoes projection.
        for (i, &p) in cloud.positions.iter().enumerate() {
            cells.entry(key(p)).or_default().push(i);
        }
        let original = mesh.clone();
        let normals = scan_geom::recompute_normals_mixed(&mesh.positions, &mesh.tri_faces, &mesh.quad_faces);
        let mut matched = 0;
        for (p, n) in mesh.positions.iter_mut().zip(normals) {
            let (after, e) = project(*p, self.model, r);
            if e.abs() > reach { continue; }
            let [x,y,z] = key(*p);
            let mut best = reach*reach;
            let mut nearest = None;
            for i in x-1..=x+1 { for j in y-1..=y+1 { for k in z-1..=z+1 {
                if let Some(ids) = cells.get(&[i,j,k]) {
                    for &id in ids {
                        let d = (0..3).map(|a| (p[a]-cloud.positions[id][a]).powi(2)).sum::<f32>();
                        if d < best { best = d; nearest = Some(id); }
                    }
                }
            }}}
            if let Some(id) = nearest && self.used.contains(&(id as u32)) {
                let a = cloud.normals[id];
                let agreement = (0..3).map(|i| n[i]*a[i]).sum::<f32>();
                if agreement.abs() >= 0.85 {
                    *p = after;
                    matched += 1;
                }
            }
        }
        if matched == 0 { return Err("Keine zugehörige Zylinderwand im Netz – Auflösung prüfen".into()); }
        scan_geom::safety::validate_stage(reference, &original, mesh, budget, false).map(|_| ())
    }
}

// Versioned envelope within the existing checksummed cylinder payload. Older
// projects without precision edits keep their original byte format.
const MAGIC: &[u8] = b"PRCEDIT1";
pub(super) fn encode(state: &AppStateSnapshot) -> Result<Vec<u8>, String> {
    let reports = archive::encode_graph(state)?;
    if state.precision_history.is_empty() { return Ok(reports); }
    let mut out = MAGIC.to_vec();
    out.extend((state.precision_history.len() as u32).to_le_bytes());
    for h in &state.precision_history {
        let r = h.recipe;
        validate(r)?;
        out.extend((r.report as u64).to_le_bytes());
        out.extend(h.result.map_or(u64::MAX, |id| id.0).to_le_bytes());
        out.push(u8::from(r.topology == MeshOutputTopology::Quads));
        out.push(u8::from(r.method == ReconstructionMethod::DualContouring));
        for x in [r.sigma, r.inset[0], r.inset[1], r.strength, r.limit_mm, r.import_mm].into_iter()
            .chain((0..MeshGoals::AXIS_COUNT).map(|i| r.goals.get(i))) { out.extend(x.to_le_bytes()); }
    }
    if out.len() + reports.len() > scan_io::project::MAX_CYLINDER_BYTES { return Err("Präzisionsarchiv zu groß".into()); }
    out.extend(reports);
    Ok(out)
}

type History = (u64, Vec<scan_api::DatumPlane>, Vec<CylinderMeasurementReport>, Vec<PrecisionRevision>);
pub(super) fn decode(data: &[u8]) -> Result<History, String> {
    let mut history = vec![];
    let mut rest = data;
    if let Some(payload) = data.strip_prefix(MAGIC) {
        rest = payload;
        fn take<const N: usize>(b: &mut &[u8]) -> Result<[u8; N], String> {
            let (v, tail) = b.split_first_chunk().ok_or("Präzisionsarchiv unvollständig")?;
            *b = tail;
            Ok(*v)
        }
        for _ in 0..u32::from_le_bytes(take(&mut rest)?) {
            let report = usize::try_from(u64::from_le_bytes(take(&mut rest)?)).map_err(|_| "Messindex ungültig")?;
            let result = u64::from_le_bytes(take(&mut rest)?);
            let [topology, method] = take(&mut rest)?;
            if topology > 1 || method > 1 { return Err("Unbekanntes Netzverfahren".into()); }
            let mut value = || take(&mut rest).map(f32::from_le_bytes);
            let mut recipe = PrecisionRecipe { report, sigma: value()?, inset: [value()?, value()?], strength: value()?, limit_mm: value()?, import_mm: value()?,
                topology: if topology == 1 { MeshOutputTopology::Quads } else { MeshOutputTopology::Triangles },
                method: if method == 1 { ReconstructionMethod::DualContouring } else { ReconstructionMethod::SurfaceNets },
                ..Default::default() };
            for i in 0..MeshGoals::AXIS_COUNT {
                let v = value()?;
                if !(0.0..=1.0).contains(&v) { return Err("Ungültiges Netzziel".into()); }
                recipe.goals.set(i, v);
            }
            validate(recipe)?;
            history.push(PrecisionRevision { recipe, result: (result != u64::MAX).then_some(SceneNodeId(result)) });
        }
    }
    let (high, datums, reports) = archive::decode_graph(rest)?;
    if history.iter().any(|h| h.recipe.report >= reports.len()) { return Err("Wandreferenz fehlt".into()); }
    Ok((high, datums, reports, history))
}
