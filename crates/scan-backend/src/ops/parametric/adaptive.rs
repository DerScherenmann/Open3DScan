//! One interior point per eligible triangle. Its original edges stay intact,
//! so even a partial selection cannot create a T-junction at the border.
use super::{AppStateSnapshot, FusionRequest, MeshBuffer, SceneStore, fusion, project_detail};
use scan_slam::{
    TsdfVolume,
    math::{cross, dot, norm, normalize, sub},
};

pub(super) fn build(
    work: &mut SceneStore,
    view: &mut AppStateSnapshot,
    request: FusionRequest,
    mesh: &mut MeshBuffer,
    plan: &scan_api::PaintPlan,
    owners: &[Option<usize>],
) -> Result<(), String> {
    let n = mesh.positions.len();
    if mesh.quad_indices.as_ref().is_some_and(|q| !q.is_empty())
        || [mesh.colors_rgba.len(), mesh.uvs.len()]
            .iter()
            .any(|&len| len != 0 && len != n)
        || owners.len() != n
    {
        return Err("Nur vollständige Dreiecksnetze unterstützt".into());
    }
    let mut groups = std::collections::BTreeMap::<u32, Vec<usize>>::new();
    for (i, &tri) in mesh.indices.iter().enumerate() {
        let [a, b, c] = tri.map(|j| owners.get(j as usize).copied().flatten());
        if a == b
            && b == c
            && let Some(mm) = a.and_then(|k| plan.regions[k].detail_mm)
        {
            groups.entry(mm.to_bits()).or_default().push(i);
        }
    }
    work.bound_input = Some(request.source);
    for (bits, faces) in groups {
        let points: Vec<_> = faces
            .iter()
            .flat_map(|&f| mesh.indices[f].map(|i| mesh.positions[i as usize]))
            .collect();
        let field = fusion::detail_field(work, view, request, f32::from_bits(bits), &points)?;
        split(mesh, &faces, &field, request.support.max(2))?;
    }
    if mesh.positions.len() == n {
        return Err("Keine sicher gestützte Verfeinerung. Netz unverändert.".into());
    }
    mesh.normals = scan_geom::recompute_normals_mixed(&mesh.positions, &mesh.indices, &[]);
    mesh.deviation_mm = None;
    Ok(())
}

fn split(
    mesh: &mut MeshBuffer,
    faces: &[usize],
    field: &TsdfVolume,
    support: u16,
) -> Result<(), String> {
    let cell = f64::from(field.voxel_size_mm);
    let mut seeds = MeshBuffer::default();
    let mut candidates = Vec::new();
    for &f in faces {
        let [a, b, c] = mesh.indices[f].map(|i| mesh.positions[i as usize].map(f64::from));
        let area = cross(sub(b, a), sub(c, a));
        let longest = norm(sub(a, b)).max(norm(sub(b, c))).max(norm(sub(c, a)));
        let height = norm(area) / longest;
        if !height.is_finite() || height < 0.5 * cell || longest < cell || height < 0.25 * longest {
            continue;
        }
        let mut normal = normalize(area);
        let tri = mesh.indices[f];
        let ns = tri.map(|i| mesh.normals[i as usize].map(f64::from));
        if dot(normal, ns[0]) < 0. {
            normal = normal.map(|v| -v);
        }
        if !ns.iter().all(|&n| dot(normal, n) > 0.7) {
            continue;
        }
        seeds
            .positions
            .push(std::array::from_fn(|k| ((a[k] + b[k] + c[k]) / 3.) as f32));
        seeds.normals.push(normal.map(|v| v as f32));
        candidates.push((f, height));
    }
    let ids: Vec<_> = (0..candidates.len()).collect();
    let hits = project_detail::diagnose(&seeds, &ids, field, support, &mut vec![0; ids.len()]);
    for ((slot, (f, height)), target) in candidates.into_iter().enumerate().zip(hits) {
        let Some(p) = target else { continue };
        let shift = norm(sub(p.map(f64::from), seeds.positions[slot].map(f64::from)));
        // Do not tessellate flat patches or make tall spikes on narrow faces.
        if !(0.03 * cell..=0.2 * height).contains(&shift) {
            continue;
        }
        let [a, b, c] = mesh.indices[f];
        let idx = [a as usize, b as usize, c as usize];
        let j = u32::try_from(mesh.positions.len()).map_err(|_| "Vertexlimit")?;
        if !mesh.colors_rgba.is_empty() {
            mesh.colors_rgba.push(std::array::from_fn(|k| {
                (idx.iter()
                    .map(|&i| u16::from(mesh.colors_rgba[i][k]))
                    .sum::<u16>()
                    / 3) as u8
            }));
        }
        if !mesh.uvs.is_empty() {
            mesh.uvs.push(std::array::from_fn(|k| {
                idx.iter().map(|&i| mesh.uvs[i][k]).sum::<f32>() / 3.
            }));
        }
        mesh.positions.push(p);
        mesh.indices[f] = [a, b, j];
        mesh.indices.extend([[b, c, j], [c, a, j]]);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use scan_slam::TsdfVolume;
    #[test]
    fn only_supported_relief_splits_without_boundary_changes() {
        let mut mesh = MeshBuffer {
            positions: vec![[-1., -1., 0.], [1., -1., 0.], [0., 2., 0.]],
            normals: vec![[0., 0., 1.]; 3],
            indices: vec![[0, 1, 2]],
            colors_rgba: vec![[40, 60, 80, 255]; 3],
            uvs: vec![[0., 0.]; 3],
            ..Default::default()
        };
        let mut field = TsdfVolume::new(1.);
        let mut samples = vec![];
        for x in -3..3 {
            for y in -3..3 {
                for z in -3..3 {
                    samples.push([
                        x as f32,
                        y as f32,
                        z as f32,
                        ((z as f32 + 0.5 - 0.1) / field.trunc_dist_mm).clamp(-1., 1.),
                    ]);
                }
            }
        }
        field.integrate_samples(&samples);
        split(&mut mesh, &[0], &field, 2).unwrap();
        assert_eq!(mesh.positions.len(), 3);
        field.integrate_samples(&samples);
        split(&mut mesh, &[0], &field, 2).unwrap();
        assert_eq!(mesh.positions.len(), 4);
        assert_eq!(mesh.indices.len(), 3);
        assert_eq!(super::super::edges(&mesh), (3, 0));
        assert_eq!(mesh.colors_rgba.len(), 4);
        assert_eq!(mesh.uvs.len(), 4);
        assert!((mesh.positions[3][2] - 0.1).abs() < 0.0001);
    }
}
