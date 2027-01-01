//! Conservative batch filling: use the same validated contours as manual picking.
use scan_geom::hole_patch::{boundary_rims, compatible, preview};

/// A clear projected rim need not have an empty interior in 3D.
pub(super) fn collides(
    positions: &[[f32; 3]], tris: &[[u32; 3]], quads: &[[u32; 4]], patch: &[[u32; 3]],
) -> bool {
    conflicts(positions, tris, quads, patch).contains(&true)
}

fn conflicts(
    positions: &[[f32; 3]], tris: &[[u32; 3]], quads: &[[u32; 4]], patch: &[[u32; 3]],
) -> Vec<bool> {
    let mut faces = Vec::with_capacity(tris.len() + 2 * quads.len() + patch.len());
    faces.extend_from_slice(tris);
    for &[a,b,c,d] in quads { faces.extend([[a,b,c], [a,c,d]]); }
    let first = faces.len();
    faces.extend_from_slice(patch);
    scan_geom::solid::patch_conflicts(positions, &faces, first)
}

pub(super) fn fill(
    positions: &mut Vec<[f32; 3]>,
    tris: &mut Vec<[u32; 3]>,
    quads: &[[u32; 4]],
    limit: f32,
    curved: bool,
) -> usize {
    checked_fill(positions, tris, quads, limit, curved).unwrap_or_default()
}

/// Distinguish no matching openings from real candidates rejected by the
/// geometry checks, so the archived effective recipe does not claim success.
pub(super) fn checked_fill(
    positions: &mut Vec<[f32; 3]>,
    tris: &mut Vec<[u32; 3]>,
    quads: &[[u32; 4]],
    limit: f32,
    curved: bool,
) -> Result<usize, &'static str> {
    let checkpoint = || crate::worker::job_checkpoint().map_err(|_| "cancelled");
    checkpoint()?;
    let rims = boundary_rims(positions, tris, quads);
    checkpoint()?;
    if !rims.iter().any(|r| r.perimeter_mm <= f64::from(limit)) {
        return Ok(0);
    }
    let normals = scan_geom::recompute_normals_mixed(positions, tris, quads);
    // Only faces incident to a rim can conflict with its new diagonals.
    checkpoint()?;
    let mut owner = vec![usize::MAX; positions.len()];
    for (i, rim) in rims.iter().enumerate() {
        for &v in &rim.vertices { owner[v as usize] = i; }
    }
    let mut adjacent = vec![(Vec::new(), Vec::new()); rims.len()];
    for &t in tris.iter() {
        for v in t { if let Some(a) = adjacent.get_mut(owner[v as usize]) { a.0.push(t); } }
    }
    for &q in quads {
        for v in q { if let Some(a) = adjacent.get_mut(owner[v as usize]) { a.1.push(q); } }
    }
    let (vertices, faces) = (positions.len(), tris.len());
    // Discard any appended fan vertices and triangles on cancellation.
    let rollback_if_cancelled = |positions: &mut Vec<[f32; 3]>, tris: &mut Vec<[u32; 3]>| {
        checkpoint().inspect_err(|_| {
            positions.truncate(vertices);
            tris.truncate(faces);
        })
    };
    let mut patches = Vec::new();
    for (rim, (local_tris, local_quads)) in rims.iter().zip(adjacent) {
        rollback_if_cancelled(positions, tris)?;
        if rim.perimeter_mm > f64::from(limit) { continue; }
        let Ok(patch) = preview(positions, &normals, rim, if curved { 1. } else { 0. })
            .or_else(|e| if curved { preview(positions, &normals, rim, 0.) } else { Err(e) })
            else { continue };
        if !compatible(rim, &patch, &local_tris, &local_quads) { continue; }
        // Exterior contours have opposite winding. A tube end has transverse normals.
        // Reject both, as well as folded or degenerate patches.
        let point = |v: u32| positions.get(v as usize).copied().or(patch.center).unwrap();
        let aligned = patch.triangles.iter().all(|&[a,b,c]| {
            let p = point(a);
            let delta = |v| -> [f32; 3] { let q = point(v); std::array::from_fn(|k| q[k]-p[k]) };
            let [x,y,z] = delta(b);
            let [u,v,w] = delta(c);
            let n = [y*w-z*v, z*u-x*w, x*v-y*u];
            let len = n.iter().map(|x| x*x).sum::<f32>().sqrt();
            len.is_finite() && len > 1e-10 && [a,b,c].iter().all(|&i| {
                normals.get(i as usize).is_none_or(|m| (0..3).map(|k| n[k]*m[k]).sum::<f32>() > 0.5*len)
            })
        });
        if !aligned { continue; }
        let center_id = patch.center.map(|center| {
            positions.push(center);
            (positions.len() - 1) as u32
        });
        let start = tris.len() - faces;
        tris.extend(patch.triangles);
        patches.push((start..tris.len() - faces, center_id));
    }
    rollback_if_cancelled(positions, tris)?;
    if patches.is_empty() { return Err("exterior, incompatible or ambiguous rims"); }
    let bad = conflicts(positions, &tris[..faces], quads, &tris[faces..]);
    rollback_if_cancelled(positions, tris)?;
    if !bad.contains(&true) { return Ok(patches.len()); }
    // Drop whole colliding patches, then reindex any surviving fan centers.
    let pending = tris.split_off(faces);
    let centers = positions.split_off(vertices);
    let mut filled = 0;
    for (range, center) in patches {
        if bad[range.clone()].contains(&true) { continue; }
        let new_id = positions.len() as u32;
        if let Some(i) = center { positions.push(centers[i as usize - vertices]); }
        tris.extend(pending[range].iter().map(|t| t.map(|i| if Some(i) == center { new_id } else { i })));
        filled += 1;
    }
    (filled > 0).then_some(filled).ok_or("intersecting hole patches")
}
