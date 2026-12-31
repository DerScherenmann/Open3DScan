//! Research-only fixed-pose TSDF resolution sweep.
//!
//! This deliberately consumes the recorded production `FrameDerived` optical points only
//! when a finite archived pose is present.  It is **not** a substitute for the Raw replay
//! cache: its manifest says so, and it never assigns identity to an absent pose.  It exists
//! to make the fixed-pose, same-selection comparison reproducible while Raw cache generation
//! is run separately.

use scan_io::derived::{DerivedReader, DerivedRecord};
use scan_slam::{FusionWeighting, TsdfVolume, WeightingMode};
use std::{
    fs::File,
    io::{BufReader, Write},
    path::Path,
};

#[derive(Clone, Copy)]
struct Plane {
    c: [f64; 3],
    n: [f64; 3],
    u: [f64; 3],
    v: [f64; 3],
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}
fn unit(a: [f64; 3]) -> [f64; 3] {
    let d = norm(a);
    [a[0] / d, a[1] / d, a[2] / d]
}

fn finite_pose(p: &[f32; 12]) -> bool {
    p.iter().all(|x| x.is_finite())
}
fn world(pose: &[f32; 12], p: [f32; 3]) -> [f64; 3] {
    let r = |i: usize, j: usize| f64::from(pose[j * 3 + i]);
    [
        r(0, 0) * p[0] as f64 + r(0, 1) * p[1] as f64 + r(0, 2) * p[2] as f64 + pose[9] as f64,
        r(1, 0) * p[0] as f64 + r(1, 1) * p[1] as f64 + r(1, 2) * p[2] as f64 + pose[10] as f64,
        r(2, 0) * p[0] as f64 + r(2, 1) * p[1] as f64 + r(2, 2) * p[2] as f64 + pose[11] as f64,
    ]
}

// Deterministic two-pass plane estimate: first PCA normal is delegated to production's
// normal estimator only after the fixed selection; the plane is an explicit 3-point
// robust-ish anchor from evenly spaced samples to avoid dependency on private helpers.
fn plane_from_samples(points: &[[f64; 3]]) -> Result<Plane, String> {
    if points.len() < 3 {
        return Err("fewer than three finite fixed-pose samples".into());
    }
    let c = points
        .iter()
        .fold([0.; 3], |mut s, p| {
            for k in 0..3 {
                s[k] += p[k]
            }
            s
        })
        .map(|x| x / points.len() as f64);
    let mut a = [0.; 3];
    let mut b = [0.; 3];
    for p in points {
        let d = sub(*p, c);
        if norm(d) > norm(a) {
            a = d;
        }
    }
    for p in points {
        let d = sub(*p, c);
        let q = cross(a, d);
        if norm(q) > norm(cross(a, b)) {
            b = d;
        }
    }
    let n = unit(cross(a, b));
    let u = unit(a);
    let v = unit(cross(n, u));
    Ok(Plane { c, n, u, v })
}

fn quantile(mut a: Vec<f64>, q: f64) -> f64 {
    a.sort_by(|x, y| x.total_cmp(y));
    a[((a.len() - 1) as f64 * q).round() as usize]
}

// `TsdfMesh::indices` stores one `[u32; 3]` per triangle.  Keep this tiny helper
// explicit because the original research CSV accidentally divided this count by 3.
fn triangle_count(indices: &[[u32; 3]]) -> usize {
    indices.len()
}

fn run(input: &Path, out: &Path) -> Result<(), String> {
    std::fs::create_dir_all(out).map_err(|e| e.to_string())?;
    let mut reader = DerivedReader::open(BufReader::new(
        File::open(input).map_err(|e| e.to_string())?,
    ))
    .map_err(|e| e.to_string())?;
    let mut all = Vec::new();
    let mut frames = 0usize;
    let mut skipped = 0usize;
    while let Some(DerivedRecord::Frame(f)) = reader.next_record().map_err(|e| e.to_string())? {
        if !finite_pose(&f.pose) {
            skipped += 1;
            continue;
        }
        frames += 1;
        // Fixed decimation bounds the research ROI cache deterministically without
        // selecting on height. The raw point coordinates are actual production triangulation.
        for p in f.points.iter().step_by(16) {
            if p.iter().all(|x| x.is_finite()) {
                all.push(world(&f.pose, *p));
            }
        }
    }
    let plane = plane_from_samples(&all)?;
    let us: Vec<_> = all.iter().map(|p| dot(sub(*p, plane.c), plane.u)).collect();
    let vs: Vec<_> = all.iter().map(|p| dot(sub(*p, plane.c), plane.v)).collect();
    let uc = (quantile(us.clone(), 0.45) + quantile(us, 0.55)) / 2.0;
    let vc = (quantile(vs.clone(), 0.45) + quantile(vs, 0.55)) / 2.0;
    // Invariant 200 x 200 mm central sheet candidate, +/-2 mm slab. Its exact position is
    // stored below. Marker masking cannot be reconstructed from Derived and is declared.
    let pts: Vec<_> = all
        .into_iter()
        .filter(|p| {
            let d = sub(*p, plane.c);
            (dot(d, plane.u) - uc).abs() <= 100.
                && (dot(d, plane.v) - vc).abs() <= 100.
                && dot(d, plane.n).abs() <= 2.
        })
        .collect();
    if pts.len() < 100 {
        return Err(format!("ROI has only {} points", pts.len()));
    }
    let normals = scan_slam::multiscan::estimate_normals(&pts, 1.0);
    let mut cache = File::create(out.join("capture1-fixed-pose-derived-roi.xyzf64"))
        .map_err(|e| e.to_string())?;
    for p in &pts {
        for x in p {
            cache
                .write_all(&x.to_le_bytes())
                .map_err(|e| e.to_string())?;
        }
    }
    let resolutions = [0.05_f32, 0.1, 0.2, 0.3, 0.5];
    let mut cases = String::from(
        "case,resolution_mm,truncation_voxels,points,voxels,vertices,triangles,finite_vertices\n",
    );
    for res in resolutions {
        let mut vol = TsdfVolume::new(res);
        vol.integrate_points_world(&pts, &normals, None, None, 2.5)
            .map_err(|error| error.to_string())?;
        let mesh = vol.extract_mesh(1.0);
        let finite = mesh
            .vertices
            .iter()
            .filter(|p| p.iter().all(|x| x.is_finite()))
            .count();
        cases.push_str(&format!(
            "uniform,{res},2.5,{},{},{},{},{}\n",
            pts.len(),
            vol.voxel_count(),
            mesh.vertices.len(),
            triangle_count(&mesh.indices),
            finite
        ));
    }
    // These are empirical residual weights, deliberately not inverse-variance fusion:
    // the archived data has no calibrated sigma.  All use the identical selected points.
    for (name, trunc, mode) in [
        (
            "huber_relative",
            2.5,
            WeightingMode::Huber { delta_mm: 0.20 },
        ),
        ("tukey_relative", 2.5, WeightingMode::Tukey { c_mm: 0.50 }),
        ("uniform_trunc_4", 4.0, WeightingMode::Uniform),
    ] {
        let mut vol = TsdfVolume::new(0.2);
        let weighting = FusionWeighting {
            mode,
            sigma_ref_mm: 1.0,
            sigma_floor_mm2: 0.0,
        };
        vol.integrate_points_world_weighted(&pts, &normals, None, None, None, trunc, &weighting)
            .map_err(|error| error.to_string())?;
        let mesh = vol.extract_mesh(1.0);
        let finite = mesh
            .vertices
            .iter()
            .filter(|p| p.iter().all(|x| x.is_finite()))
            .count();
        cases.push_str(&format!(
            "{name},0.2,{trunc},{},{},{},{},{}\n",
            pts.len(),
            vol.voxel_count(),
            mesh.vertices.len(),
            triangle_count(&mesh.indices),
            finite
        ));
    }
    std::fs::write(out.join("resolution-cases.csv"), cases).map_err(|e| e.to_string())?;
    std::fs::write(out.join("selection-manifest.json"),format!(
        "{{\n  \"input_kind\": \"FrameDerived fixed-pose benchmark; not Raw replay cache\",\n  \"frames_with_finite_recorded_pose\": {frames},\n  \"frames_without_pose_skipped\": {skipped},\n  \"decimation\": 16,\n  \"roi\": {{\"half_width_mm\":100,\"slab_half_thickness_mm\":2,\"u_center_mm\":{uc:.9},\"v_center_mm\":{vc:.9}}},\n  \"plane\": {{\"center\":[{},{},{}],\"normal\":[{},{},{}]}},\n  \"selected_points\": {},\n  \"normals\": \"estimated by production scan_slam::multiscan::estimate_normals(radius=1mm), not measured normals\"\n}}\n",plane.c[0],plane.c[1],plane.c[2],plane.n[0],plane.n[1],plane.n[2],pts.len())).map_err(|e|e.to_string())?;
    Ok(())
}
fn main() {
    let a: Vec<_> = std::env::args().skip(1).collect();
    if a.len() != 2 {
        eprintln!("usage: fixed_pose_resolution INPUT.raptor-derv OUTPUT_DIR");
        std::process::exit(2)
    }
    if let Err(e) = run(Path::new(&a[0]), Path::new(&a[1])) {
        eprintln!("{e}");
        std::process::exit(1)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn column_major_pose_is_not_row_major() {
        let mut p = [0.; 12];
        p[0] = 1.;
        p[4] = 1.;
        p[8] = 1.;
        p[9] = 3.;
        p[10] = -2.;
        p[11] = 5.;
        assert_eq!(world(&p, [1., 2., 3.]), [4., 0., 8.]);
    }
    #[test]
    fn rejects_nonfinite_pose() {
        let mut p = [0.; 12];
        p[3] = f32::NAN;
        assert!(!finite_pose(&p));
    }
    #[test]
    fn indices_are_triangles_not_flat_index_scalars() {
        // RED before the correction: the historical `len() / 3` reported one.
        let faces = [[0, 1, 2], [2, 3, 0], [4, 5, 6]];
        assert_eq!(triangle_count(&faces), 3);
    }
}
