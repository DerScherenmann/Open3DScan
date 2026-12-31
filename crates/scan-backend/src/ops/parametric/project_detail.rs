use scan_api::{MeshBuffer, detail_status as code};
use scan_slam::{
    TsdfVolume,
    math::{add, cross, dot, norm, normalize, scale, sub},
};
use std::collections::HashMap;

type Point = [f64; 3];
const REACH_CELLS: f64 = 1.5;

struct Probe {
    slot: usize,
    p: Point,
    n: Point,
    hit: Option<f64>,
    rejection: Option<u8>,
}

impl Probe {
    // Surface Nets interpolates edge crossings; the triangle itself need not
    // lie on the zero set. Refine only a supported, unique seed. Never use
    // the field sampler (which tolerates missing corners) to discover hits.
    fn target(&self, field: &TsdfVolume) -> Option<[f32; 3]> {
        if self.rejection.is_some() {
            return None;
        }
        let mut t = self.hit?;
        let cell = f64::from(field.voxel_size_mm);
        let point = |s| add(self.p, scale(self.n, s));
        let sample = |s| field.sample_world_signed_mm(point(s)).map(f64::from);
        let (mut lo, mut hi) = (t - 0.25 * cell, t + 0.25 * cell);
        let (mut a, mut b) = (sample(lo)?, sample(hi)?);
        if !(a < 0. && b > 0. && b - a >= 0.15 * cell) {
            return None;
        }
        for _ in 0..5 {
            let d = sample(t)?;
            if d.abs() < 1e-5 * cell {
                return (t.abs() <= REACH_CELLS * cell).then(|| point(t).map(|v| v as f32));
            }
            if !(a < d && d < b) {
                return None;
            }
            if d < 0. {
                (lo, a) = (t, d);
            } else {
                (hi, b) = (t, d);
            }
            t = lo - a * (hi - lo) / (b - a);
        }
        None
    }

    fn consider(
        &mut self,
        points: [Point; 3],
        normals: [Point; 3],
        failure: Option<u8>,
        cell: f64,
    ) {
        if self.rejection.is_some() {
            return;
        }
        let Some(t) = intersect(self.p, self.n, points) else {
            return;
        };
        if t.abs() > REACH_CELLS * cell {
            return;
        }
        // Never skip an incompatible crossing to reach a different sheet.
        // Allow only coincident hits on shared edges and vertices.
        if failure.is_some() {
            self.rejection = failure;
        } else if normals.iter().any(|&v| dot(self.n, v) < 0.5) {
            self.rejection = Some(code::NORMAL);
        } else if self.hit.is_some_and(|prev| (prev - t).abs() > 1e-5 * cell) {
            self.rejection = Some(code::MULTIPLE);
        } else {
            self.hit = Some(t);
        }
    }
}

// Signed line/triangle intersection. Include shared edges: adjacent triangles
// reporting the same crossing must not create cracks at cell boundaries.
fn intersect(p: Point, n: Point, [a, b, c]: [Point; 3]) -> Option<f64> {
    let (ab, ac) = (sub(b, a), sub(c, a));
    let h = cross(n, ac);
    let det = dot(ab, h);
    if det.abs() < 1e-14 {
        return None;
    }
    let s = sub(p, a);
    let u = dot(s, h) / det;
    let q = cross(s, ab);
    let v = dot(n, q) / det;
    (u >= -1e-7 && v >= -1e-7 && u + v <= 1. + 1e-7).then(|| dot(ac, q) / det)
}

/// Project along the original normals into a local, measurement-only replay.
/// Output follows `selected`; unsupported or unsafe moves leave the base intact.
pub(super) fn diagnose(
    mesh: &MeshBuffer,
    selected: &[usize],
    field: &TsdfVolume,
    min_frames: u16,
    flags: &mut [u8],
) -> Vec<Option<[f32; 3]>> {
    let mut targets = vec![None; selected.len()];
    let cell = f64::from(field.voxel_size_mm);
    let reach = REACH_CELLS * cell;
    let bucket = |x: f64| (x / (2. * reach)).floor() as i32;
    // Index only the requested vertices, not another copy of the fine mesh.
    let mut bins = HashMap::<_, Vec<_>>::new();
    for (slot, &i) in selected.iter().enumerate() {
        if let Some(flag) = flags.get_mut(i) {
            *flag = code::INVALID;
        }
        let (Some(p), Some(n)) = (mesh.positions.get(i), mesh.normals.get(i)) else {
            continue;
        };
        let p = p.map(f64::from);
        let n = normalize(n.map(f64::from));
        if p.iter().all(|x| x.is_finite()) && norm(n) > 0. {
            bins.entry(p.map(bucket)).or_default().push(Probe {
                slot,
                p,
                n,
                hit: None,
                rejection: None,
            });
        }
    }
    if bins.is_empty() {
        return targets;
    }
    // Disable the preview's one-frame exception on a chunk-sharing copy.
    let support = min_frames.max(2);
    let fine = if field.metric_noise_enabled() {
        let mut strict = field.clone();
        strict.set_metric_noise(false);
        strict.extract_mesh_filtered(1., support, 0)
    } else {
        field.extract_mesh_filtered(1., support, 0)
    };
    for &tri in &fine.indices {
        let tri = tri.map(|i| i as usize);
        let points = tri.map(|i| fine.vertices[i].map(f64::from));
        let normals = tri.map(|i| fine.normals[i].map(f64::from));
        // Compare residuals in mm, not as fractions of the truncation band.
        let failure = if !tri
            .iter()
            .all(|&i| fine.stats[i].obs_frames >= f32::from(support))
        {
            Some(code::FRAMES)
        } else if !tri
            .iter()
            .all(|&i| fine.stats[i].residual_ema * field.trunc_dist_mm <= 0.3 * field.voxel_size_mm)
        {
            Some(code::UNRELIABLE)
        } else {
            None
        };
        let [a, b, c] = points;
        let [xs, ys, zs] = [0, 1, 2].map(|k| {
            bucket(a[k].min(b[k]).min(c[k]) - reach)..=bucket(a[k].max(b[k]).max(c[k]) + reach)
        });
        for x in xs {
            for y in ys.clone() {
                for z in zs.clone() {
                    let Some(candidates) = bins.get_mut(&[x, y, z]) else {
                        continue;
                    };
                    for probe in candidates {
                        probe.consider(points, normals, failure, cell);
                    }
                }
            }
        }
    }
    drop(fine);
    for probe in bins.into_values().flatten() {
        let target = probe.target(field);
        flags[selected[probe.slot]] = if target.is_some() {
            code::SUPPORTED
        } else {
            probe.rejection.unwrap_or(if probe.hit.is_some() {
                code::UNSTABLE
            } else {
                code::NO_HIT
            })
        };
        targets[probe.slot] = target;
    }
    protect_faces(mesh, selected, &mut targets);
    for (&id, target) in selected.iter().zip(&targets) {
        if target.is_none() && flags.get(id) == Some(&code::SUPPORTED) {
            flags[id] = code::FOLD;
        }
    }
    targets
}

#[cfg(test)]
fn project(
    mesh: &MeshBuffer,
    selected: &[usize],
    field: &TsdfVolume,
    min_frames: u16,
) -> Vec<Option<[f32; 3]>> {
    diagnose(
        mesh,
        selected,
        field,
        min_frames,
        &mut vec![0; mesh.positions.len()],
    )
}

// Test every subset: a neighbour can be held back by another incident face
// or by the region boundary. Signed area along the original normal is affine
// in each vertex separately, so this also protects fractional blends.
pub(super) fn protect_faces(
    mesh: &MeshBuffer,
    selected: &[usize],
    targets: &mut [Option<[f32; 3]>],
) {
    let mut moves: HashMap<_, _> = selected
        .iter()
        .copied()
        .zip(targets.iter())
        .filter_map(|(i, p)| Some((i, (p.as_ref()?.map(f64::from), false))))
        .collect();
    if moves.is_empty() {
        return;
    }
    let area = |[a, b, c]: [Point; 3]| cross(sub(b, a), sub(c, a));
    let mut check = |face: [u32; 3]| {
        let ids = face.map(|i| i as usize);
        let proposed = ids.map(|i| moves.get(&i).map(|m| m.0));
        if proposed.iter().all(Option::is_none) {
            return;
        }
        let safe = if ids.iter().all(|&i| i < mesh.positions.len()) {
            let old = ids.map(|i| mesh.positions[i].map(f64::from));
            let normal = area(old);
            let floor = 0.05 * dot(normal, normal);
            let mask = (0..3)
                .filter(|&k| proposed[k].is_some())
                .fold(0, |m, k| m | (1 << k));
            (1..=mask).filter(|bits| bits & !mask == 0).all(|bits| {
                let next = [0, 1, 2].map(|k| {
                    if bits & (1 << k) != 0 {
                        proposed[k].unwrap()
                    } else {
                        old[k]
                    }
                });
                dot(area(next), normal) > floor
            })
        } else {
            false
        };
        if !safe {
            for id in ids {
                if let Some(m) = moves.get_mut(&id) {
                    m.1 = true;
                }
            }
        }
    };
    for &face in &mesh.indices {
        check(face);
    }
    for &[a, b, c, d] in mesh.quad_indices.iter().flatten() {
        // Both diagonal choices, including exporters that split differently.
        for face in [[a, b, c], [a, c, d], [a, b, d], [b, c, d]] {
            check(face);
        }
    }
    for (i, p) in selected.iter().zip(targets) {
        if moves.get(i).is_some_and(|m| m.1) {
            *p = None;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(field: &mut TsdfVolume, sdf: impl Fn(f32) -> f32) {
        let mut samples = Vec::new();
        for z in -3..3 {
            for x in -4..4 {
                for y in -4..4 {
                    let d = sdf(z as f32 + 0.5) / field.trunc_dist_mm;
                    samples.push([x as f32, y as f32, z as f32, d.clamp(-1., 1.)]);
                }
            }
        }
        field.integrate_samples(&samples);
    }

    fn patch() -> MeshBuffer {
        MeshBuffer {
            positions: vec![[0., 0., 1.], [1., 0., 0.], [0., 1., -1.]],
            normals: vec![[0., 0., 2.]; 3],
            indices: vec![[0, 1, 2]],
            ..Default::default()
        }
    }

    #[test]
    fn rejection_codes_distinguish_missing_opposite_and_invalid() {
        let mut field = TsdfVolume::new(1.);
        let mut mesh = patch();
        mesh.normals[2] = [0.; 3];
        let mut flags = vec![0; 3];
        let _ = diagnose(&mesh, &[0, 1, 2], &field, 2, &mut flags);
        assert_eq!(flags, [2, 2, 8]);
        for _ in 0..2 {
            frame(&mut field, |z| -z);
        }
        let _ = diagnose(&mesh, &[1], &field, 2, &mut flags);
        assert_eq!(flags[1], 4);
    }

    #[test]
    fn projects_both_ways_in_selection_order_only_with_distinct_frames() {
        let mut field = TsdfVolume::new(1.);
        let mesh = patch();
        frame(&mut field, |z| z - 0.25);
        assert_eq!(project(&mesh, &[2, 0], &field, 0), [None, None]);
        frame(&mut field, |z| z - 0.25);
        assert_eq!(project(&mesh, &[2, 0], &field, 3), [None, None]);
        assert_eq!(
            project(&mesh, &[2, 0], &field, 2),
            [Some([0., 1., 0.25]), Some([0., 0., 0.25])]
        );
    }

    #[test]
    fn rejects_opposite_and_multiple_sheets() {
        let mesh = patch();
        for sdf in [|z: f32| -z, |z: f32| z.abs() - 0.8] {
            let mut field = TsdfVolume::new(1.);
            for _ in 0..2 {
                frame(&mut field, sdf);
            }
            assert_eq!(project(&mesh, &[1], &field, 2), [None]);
        }
    }

    #[test]
    fn conflicting_frames_do_not_create_a_surface_halfway_between_them() {
        let mut field = TsdfVolume::new(1.);
        frame(&mut field, |z| z - 1.);
        frame(&mut field, |z| z + 1.);
        assert_eq!(project(&patch(), &[1], &field, 2), [None]);
        let mut flags = [0; 3];
        diagnose(&patch(), &[1], &field, 2, &mut flags);
        assert_eq!(flags[1], code::UNRELIABLE);
    }

    #[test]
    fn rejects_distant_and_missing_measurements_or_bad_normals() {
        let mut field = TsdfVolume::new(1.);
        for _ in 0..2 {
            frame(&mut field, |z| z);
        }
        let mut mesh = patch();
        mesh.positions[0][2] = 1.51;
        mesh.positions[1][0] = 10.;
        mesh.normals[2] = [0.; 3];
        assert_eq!(project(&mesh, &[0, 1, 2, 99], &field, 2), [None; 4]);
    }

    #[test]
    fn prevents_local_foldovers_on_triangles_and_quads() {
        let mut field = TsdfVolume::new(1.);
        for _ in 0..2 {
            frame(&mut field, |z| z);
        }
        let mut mesh = MeshBuffer {
            positions: vec![[0., 0., 1.], [0.5, 0., 1.], [0.5, 1., 1.], [0., 1., 1.]],
            normals: vec![[-1., 0., 1.]; 4],
            indices: vec![[0, 1, 2]],
            ..Default::default()
        };
        assert_eq!(project(&mesh, &[0], &field, 2), [None]);
        mesh.indices.clear();
        mesh.quad_indices = Some(vec![[0, 1, 2, 3]]);
        assert_eq!(project(&mesh, &[0], &field, 2), [None]);
        assert_eq!(project(&mesh, &[1], &field, 2), [Some([1.5, 0., 0.])]);
    }

    #[test]
    fn requires_two_world_frames_even_when_metric_noise_is_enabled() {
        let mut field = TsdfVolume::new(0.1);
        let points: Vec<_> = (-8..=8)
            .flat_map(|x| (-8..=8).map(move |y| [x as f64 * 0.1, y as f64 * 0.1, 0.025]))
            .collect();
        let normals = vec![[0., 0., 1.]; points.len()];
        let mut mesh = patch();
        mesh.positions = vec![[0., 0., 0.], [0.2, 0., 0.], [0., 0.2, 0.]];
        field.set_metric_noise(true);
        for count in 1..=2 {
            field
                .integrate_points_world(&points, &normals, None, None, 2.)
                .unwrap();
            let projected = project(&mesh, &[0], &field, 1);
            if count == 1 {
                assert_eq!(projected, [None]);
            } else {
                assert!((projected[0].unwrap()[2] - 0.025).abs() < 1e-6);
            }
        }
        assert!(field.metric_noise_enabled());
    }

    #[test]
    fn surface_nets_is_only_a_seed_at_a_crease() {
        let mut field = TsdfVolume::new(1.);
        let mut samples = vec![];
        for x in -4..4 {
            for y in -4..4 {
                for z in -3..3 {
                    let height = 0.25 * (x as f32 + 0.5).abs();
                    samples.push([
                        x as f32,
                        y as f32,
                        z as f32,
                        ((z as f32 + 0.5 - height) / 2.).clamp(-1., 1.),
                    ]);
                }
            }
        }
        for _ in 0..2 {
            field.integrate_samples(&samples);
        }
        let mut mesh = patch();
        mesh.positions[0] = [0.5, 0., 0.];
        let hit = project(&mesh, &[0], &field, 2)[0].unwrap();
        assert!(
            field
                .sample_world_signed_mm(hit.map(f64::from))
                .unwrap()
                .abs()
                < 1e-5
        );
    }
}
