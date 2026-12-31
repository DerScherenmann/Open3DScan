//! Offline, synthetic groove transfer test for the production V2 integrator.
use scan_slam::tsdf::{FusionWeighting, TsdfMesh, TsdfVolume};
use std::time::Instant;

const DEPTH: f64 = 0.12;
const TOL: f64 = 0.02;

#[derive(Default)]
struct Score {
    total: usize,
    hit: usize,
    within: usize,
    floor: usize,
    floor_ok: usize,
    squared: f64,
}

fn measure(mesh: &TsdfMesh, width: f64, shift: f64) -> Score {
    // First surface from above, never the closest to the desired answer.
    let mut s = Score::default();
    for i in -50..50 {
        let u = (i as f64 + 0.5) * 0.02;
        let floor = u.abs() < width / 2.;
        let x = u + shift;
        for j in -5..5 {
            let y = (j as f64 + 0.5) * 0.11;
            s.total += 1;
            s.floor += usize::from(floor);
            let mut z = f64::NEG_INFINITY;
            for tri in &mesh.indices {
                let [a, b, c] = tri.map(|k| mesh.vertices[k as usize].map(f64::from));
                if x < a[0].min(b[0]).min(c[0]) || x > a[0].max(b[0]).max(c[0]) {
                    continue;
                }
                let det = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
                if det.abs() < 1e-14 {
                    continue;
                }
                let p = ((x - a[0]) * (c[1] - a[1]) - (y - a[1]) * (c[0] - a[0])) / det;
                let q = ((y - a[1]) * (b[0] - a[0]) - (x - a[0]) * (b[1] - a[1])) / det;
                if p.min(q).min(1. - p - q) >= -1e-9 {
                    z = z.max(a[2] + p * (b[2] - a[2]) + q * (c[2] - a[2]));
                }
            }
            if z.is_finite() {
                let error = z + if floor { DEPTH } else { 0. };
                s.hit += 1;
                s.squared += error * error;
                if error.abs() <= TOL {
                    s.within += 1;
                    s.floor_ok += usize::from(floor);
                }
            }
        }
    }
    s
}

fn benchmark(width: f64, spacing: f64, phase: f64, pitch: f32, radius: f32) -> Score {
    let shift = phase * f64::from(pitch);
    // Same physical samples for every candidate. Only the grid origin moves.
    let mut points = Vec::new();
    let n = (1.3 / spacing).ceil() as i32;
    for i in -n..n {
        let x = (i as f64 + 0.5) * spacing;
        for j in -n..n {
            let y = (j as f64 + 0.5) * spacing;
            points.push([x + shift, y, if x.abs() < width / 2. { -DEPTH } else { 0. }]);
        }
    }
    let normals = vec![[0., 0., 1.]; points.len()];
    let start = Instant::now();
    let mut volume = TsdfVolume::new(pitch);
    volume
        .integrate_frame_v2(
            &points,
            &normals,
            None,
            &normals,
            0.12 / pitch,
            radius,
            &FusionWeighting::UNIFORM,
            None,
        )
        .unwrap();
    let mesh = volume.extract_mesh(1.);
    let ms = start.elapsed().as_secs_f64() * 1000.;
    let s = measure(&mesh, width, shift);
    let rms = if s.hit == 0 {
        String::from("NA")
    } else {
        format!("{:.6}", (s.squared / s.hit as f64).sqrt())
    };
    println!(
        "{width},{spacing},{phase},{pitch},{radius},{},{},{},{},{},{},{},{},{rms},{ms:.3}",
        points.len(),
        volume.voxel_count(),
        mesh.indices.len(),
        s.total,
        s.hit,
        s.within,
        s.floor,
        s.floor_ok
    );
    s
}

fn main() {
    println!(
        "width_mm,spacing_mm,phase,pitch_mm,radius_mm,points,voxels,triangles,queries,hits,within_20um,floor,floor_ok,rms_hit_mm,fusion_mesh_ms"
    );
    for width in [0.16, 0.32] {
        for spacing in [0.04, 0.12] {
            for phase in [0., 0.25, 0.5, 0.75] {
                for pitch in [0.1, 0.05, 0.02] {
                    for radius in [0.06, 0.08, 0.12] {
                        benchmark(width, spacing, phase, pitch, radius);
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fine_grid_preserves_supported_groove_across_phases() {
        for phase in [0., 0.25, 0.5, 0.75] {
            // 0.06 mm leaves gaps at half-cell offset; retain it in the sweep.
            let s = benchmark(0.32, 0.04, phase, 0.05, 0.08);
            assert_eq!(s.hit, s.total);
            assert!(s.floor_ok * 2 >= s.floor);
        }
    }

    #[test]
    fn flat_bridge_must_fail_groove_even_with_full_coverage() {
        let mesh = TsdfMesh {
            vertices: vec![[-2., -2., 0.], [2., -2., 0.], [2., 2., 0.], [-2., 2., 0.]],
            indices: vec![[0, 1, 2], [0, 2, 3]],
            ..Default::default()
        };
        let s = measure(&mesh, 0.2, 0.);
        assert!(s.floor > 0);
        assert_eq!(s.hit, s.total);
        assert_eq!(s.within, s.total - s.floor);
        assert_eq!(s.floor_ok, 0);
        let empty = measure(&TsdfMesh::default(), 0.2, 0.);
        assert_eq!(empty.total, s.total);
        assert_eq!(empty.within, 0);
    }
}
