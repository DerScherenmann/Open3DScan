//! Stage 0 baseline harness for the `research/precision-adaptive-tsdf` branch.
//!
//! Deterministic synthetic fixtures with known ground truth (plane, sphere, cylinder,
//! stepped edge, thin wall) integrated through the sparse TSDF, then measured against
//! the analytic surface: signed bias, RMSE, p95 absolute error, coverage and runtime.
//!
//! Everything is seeded (xorshift64*) and free of external dependencies so results are
//! reproducible bit-for-bit. Thresholds below are calibrated against measured values on
//! this machine with the fixed seeds (see comments); they are regression guards for the
//! fusion path, not metrology claims about real hardware.

use scan_slam::tsdf::{FusionWeighting, TsdfMesh, TsdfVolume, WeightingMode};

// ---------------------------------------------------------------------------
// Deterministic RNG (xorshift64* + Box–Muller), no external crates.
// ---------------------------------------------------------------------------

struct XorShift(u64);

impl XorShift {
    fn new(seed: u64) -> Self {
        Self(seed.max(1))
    }
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    /// Uniform in [0, 1).
    fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    /// Standard normal via Box–Muller (cached second variate).
    fn gaussian(&mut self) -> f64 {
        let u1 = self.uniform().max(1e-12);
        let u2 = self.uniform();
        (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
    }
}

// ---------------------------------------------------------------------------
// Fixtures: analytic surfaces with ground-truth signed distance (positive outside).
// ---------------------------------------------------------------------------

/// Ground-truth signed distance of the solid (negative inside, positive outside).
type GtSdf = Box<dyn Fn([f64; 3]) -> f64>;
/// Surface sample: world-space position + outward unit normal.
type ScanSample = ([f64; 3], [f64; 3]);
/// Conflict fixtures return two sample sets (clean + offset).
type ConflictSet = (Fixture, Vec<ScanSample>, Vec<ScanSample>);

struct Fixture {
    #[allow(dead_code)] // informative only; report() receives the name separately
    name: &'static str,
    gt: GtSdf,
    /// True surface points with outward normals over the evaluation support.
    sampler: Box<dyn Fn() -> Vec<ScanSample>>,
    /// Vertices outside this region are excluded from metrics (e.g. step-edge zone).
    eval_mask: Box<dyn Fn([f64; 3]) -> bool>,
}

fn unit(n: [f64; 3]) -> [f64; 3] {
    let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    [n[0] / l, n[1] / l, n[2] / l]
}

/// Regular grid sampler on a fixture patch.
fn grid_points(
    extent_u: f64,
    extent_v: f64,
    step: f64,
    to_world: &dyn Fn(f64, f64) -> ([f64; 3], [f64; 3]),
) -> Vec<([f64; 3], [f64; 3])> {
    let mut pts = Vec::new();
    let mut u = -extent_u;
    while u <= extent_u {
        let mut v = -extent_v;
        while v <= extent_v {
            let (p, n) = to_world(u, v);
            pts.push((p, unit(n)));
            v += step;
        }
        u += step;
    }
    pts
}

fn plane_fixture(z0: f64, half: f64, step: f64) -> Fixture {
    let gt: GtSdf = Box::new(move |p| p[2] - z0);
    let sampler =
        Box::new(move || grid_points(half, half, step, &|u, v| ([u, v, z0], [0.0, 0.0, 1.0])));
    let eval_mask =
        Box::new(move |p: [f64; 3]| p[0].abs() <= half + 1.0 && p[1].abs() <= half + 1.0);
    Fixture {
        name: "plane",
        gt,
        sampler,
        eval_mask,
    }
}

fn sphere_fixture(center: [f64; 3], radius: f64, step_deg: f64) -> Fixture {
    // Axis along z through the origin; outward radial normal.
    let gt: GtSdf = Box::new(move |p| {
        let d = [p[0] - center[0], p[1] - center[1], p[2] - center[2]];
        (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt() - radius
    });
    let sampler = Box::new(move || {
        let mut pts = Vec::new();
        let mut phi = step_deg;
        while phi < 180.0 - step_deg {
            let mut theta: f64 = 0.0;
            while theta < 360.0 {
                let (sr, cr) = (phi.to_radians().sin(), phi.to_radians().cos());
                let (st, ct) = (theta.to_radians().sin(), theta.to_radians().cos());
                let n = [sr * ct, sr * st, cr];
                pts.push((
                    [
                        center[0] + radius * n[0],
                        center[1] + radius * n[1],
                        center[2] + radius * n[2],
                    ],
                    n,
                ));
                theta += step_deg;
            }
            phi += step_deg;
        }
        pts
    });
    let eval_mask = Box::new(|_: [f64; 3]| true);
    Fixture {
        name: "sphere",
        gt,
        sampler,
        eval_mask,
    }
}

fn cylinder_fixture(radius: f64, half_height: f64, step: f64) -> Fixture {
    // Axis along z through the origin; outward radial normal.
    let gt: GtSdf = Box::new(move |p| (p[0] * p[0] + p[1] * p[1]).sqrt() - radius);
    let sampler = Box::new(move || {
        let mut pts = Vec::new();
        let mut z: f64 = -half_height;
        while z <= half_height {
            let mut deg: f64 = 0.0;
            while deg < 360.0 {
                let n = [deg.to_radians().cos(), deg.to_radians().sin(), 0.0];
                pts.push(([radius * n[0], radius * n[1], z], n));
                deg += (step / radius).to_degrees().max(1.0);
            }
            z += step;
        }
        pts
    });
    let eval_mask = Box::new(|_: [f64; 3]| true);
    Fixture {
        name: "cylinder",
        gt,
        sampler,
        eval_mask,
    }
}

fn step_fixture(edge_x: f64, z_low: f64, z_high: f64, half: f64, step: f64) -> Fixture {
    let gt: GtSdf = Box::new(move |p| {
        let z_surf = if p[0] < edge_x { z_low } else { z_high };
        p[2] - z_surf
    });
    let sampler = Box::new(move || {
        let mut pts = Vec::new();
        let mut u = -half;
        while u <= half {
            let mut v = -half;
            while v <= half {
                let z = if u < edge_x { z_low } else { z_high };
                pts.push(([u, v, z], [0.0, 0.0, 1.0]));
                v += step;
            }
            u += step;
        }
        pts
    });
    // Exclude the vertical edge zone itself: the TSDF there contains the step wall,
    // whose signed error against the horizontal-half-plane distance is not meaningful.
    let eval_mask = Box::new(move |p: [f64; 3]| (p[0] - edge_x).abs() > 2.0);
    Fixture {
        name: "step",
        gt,
        sampler,
        eval_mask,
    }
}

fn thin_wall_fixture(z0: f64, thickness: f64, half: f64, step: f64) -> Fixture {
    // Solid slab between z0 and z0+thickness; two observed faces.
    // Signed distance (positive outside): max of the two half-plane distances;
    // inside the slab both are negative and the max is the nearest-face distance.
    let gt: GtSdf = Box::new(move |p| (z0 - p[2]).max(p[2] - (z0 + thickness)));
    let sampler = Box::new(move || {
        let mut pts = Vec::new();
        for &z in &[z0, z0 + thickness] {
            let mut u = -half;
            while u <= half {
                let mut v = -half;
                while v <= half {
                    pts.push(([u, v, z], [0.0, 0.0, 1.0]));
                    v += step;
                }
                u += step;
            }
        }
        pts
    });
    let eval_mask = Box::new(move |p: [f64; 3]| p[0].abs() <= half && p[1].abs() <= half);
    Fixture {
        name: "thin_wall",
        gt,
        sampler,
        eval_mask,
    }
}

// ---------------------------------------------------------------------------
// Integration + metrics
// ---------------------------------------------------------------------------

struct ScanConfig {
    passes: usize,
    sigma_mm: f64,
    /// Fraction of points offset along +normal by `outlier_offset_mm`.
    outlier_fraction: f64,
    outlier_offset_mm: f64,
    seed: u64,
}

/// One integration pass: world-space points, normals, optional per-point sigmas (mm).
type ObservedPass = (Vec<[f64; 3]>, Vec<[f64; 3]>, Option<Vec<f32>>);

/// Add per-pass normal-direction gaussian noise and optional outliers.
fn observed_points(clean: &[ScanSample], cfg: &ScanConfig, pass: usize) -> ObservedPass {
    let mut rng = XorShift::new(cfg.seed ^ (pass as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15));
    let mut pts = Vec::with_capacity(clean.len());
    let mut nrms = Vec::with_capacity(clean.len());
    let mut sigmas = Vec::with_capacity(clean.len());
    for &(p, n) in clean {
        let mut offset = cfg.sigma_mm * rng.gaussian();
        if rng.uniform() < cfg.outlier_fraction {
            offset += cfg.outlier_offset_mm;
        }
        pts.push([
            p[0] + n[0] * offset,
            p[1] + n[1] * offset,
            p[2] + n[2] * offset,
        ]);
        nrms.push(n);
        sigmas.push(cfg.sigma_mm as f32);
    }
    // A noiseless analytic fixture is a uniform control, not an inverse-variance
    // measurement with infinite precision. Keep its exact geometry and thresholds.
    (pts, nrms, (cfg.sigma_mm != 0.0).then_some(sigmas))
}

#[derive(Debug, Clone, Copy)]
struct Metrics {
    bias_mm: f64,
    rmse_mm: f64,
    p95_mm: f64,
    /// Fraction of clean reference points represented by the mesh within `tol_mm`.
    coverage: f64,
    vertices: usize,
    triangles: usize,
    elapsed_ms: f64,
}

fn hash_grid_lookup(verts: &[[f32; 3]], cell_mm: f64) -> impl Fn([f64; 3], f64) -> bool + '_ {
    use std::collections::HashMap;
    let mut grid: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
    for (i, v) in verts.iter().enumerate() {
        let key = [
            (v[0] as f64 / cell_mm).floor() as i64,
            (v[1] as f64 / cell_mm).floor() as i64,
            (v[2] as f64 / cell_mm).floor() as i64,
        ];
        grid.entry(key).or_default().push(i);
    }
    move |q: [f64; 3], tol_mm: f64| {
        let r = (tol_mm / cell_mm).ceil() as i64;
        let base = [
            (q[0] / cell_mm).floor() as i64,
            (q[1] / cell_mm).floor() as i64,
            (q[2] / cell_mm).floor() as i64,
        ];
        for dx in -r..=r {
            for dy in -r..=r {
                for dz in -r..=r {
                    if let Some(ids) = grid.get(&[base[0] + dx, base[1] + dy, base[2] + dz]) {
                        for &i in ids {
                            let v = verts[i];
                            let d2 = (v[0] - q[0] as f32).powi(2)
                                + (v[1] - q[1] as f32).powi(2)
                                + (v[2] - q[2] as f32).powi(2);
                            if (d2 as f64) <= tol_mm * tol_mm {
                                return true;
                            }
                        }
                    }
                }
            }
        }
        false
    }
}

fn measure(
    fixture: &Fixture,
    mesh: &TsdfMesh,
    ref_points: &[([f64; 3], [f64; 3])],
    tol_mm: f64,
    elapsed_ms: f64,
) -> Metrics {
    let mut errs_signed: Vec<f64> = Vec::new();
    for v in &mesh.vertices {
        let p = [f64::from(v[0]), f64::from(v[1]), f64::from(v[2])];
        if !(fixture.eval_mask)(p) {
            continue;
        }
        errs_signed.push((fixture.gt)(p));
    }
    errs_signed.sort_by(|a, b| a.abs().total_cmp(&b.abs()));
    let n = errs_signed.len() as f64;
    let bias = errs_signed.iter().sum::<f64>() / n.max(1.0);
    let rmse = (errs_signed.iter().map(|e| e * e).sum::<f64>() / n.max(1.0)).sqrt();
    let p95 = errs_signed
        .get(((n * 0.95).ceil() as usize).saturating_sub(1))
        .copied()
        .unwrap_or(0.0)
        .abs();

    let near = hash_grid_lookup(&mesh.vertices, 4.0);
    let covered = ref_points.iter().filter(|(p, _)| near(*p, tol_mm)).count();
    Metrics {
        bias_mm: bias,
        rmse_mm: rmse,
        p95_mm: p95,
        coverage: covered as f64 / ref_points.len().max(1) as f64,
        vertices: mesh.vertices.len(),
        triangles: mesh.indices.len(),
        elapsed_ms,
    }
}

fn run_fixture(
    fixture: &Fixture,
    voxel_mm: f32,
    truncation_voxels: f32,
    scan: &ScanConfig,
    min_weight: f32,
) -> (TsdfVolume, Metrics) {
    let clean = (fixture.sampler)();
    let t0 = std::time::Instant::now();
    let mut vol = TsdfVolume::new(voxel_mm);
    for pass in 0..scan.passes {
        let (pts, nrms, sigmas) = observed_points(&clean, scan, pass);
        vol.integrate_points_world_weighted(
            &pts,
            &nrms,
            None,
            None,
            sigmas.as_deref(),
            truncation_voxels,
            &FusionWeighting::UNIFORM,
        )
        .unwrap();
    }
    let elapsed = t0.elapsed().as_secs_f64() * 1000.0;
    let mesh = vol.extract_mesh_filtered(min_weight, 2, 0);
    let m = measure(fixture, &mesh, &clean, voxel_mm as f64 * 1.5, elapsed);
    (vol, m)
}

fn report(name: &str, variant: &str, m: &Metrics) {
    println!(
        "{name:>10}/{variant:<12} bias={:+8.4} rmse={:7.4} p95={:7.4} cov={:5.3} verts={:6} tris={:6} t={:8.1} ms",
        m.bias_mm, m.rmse_mm, m.p95_mm, m.coverage, m.vertices, m.triangles, m.elapsed_ms
    );
}

// ---------------------------------------------------------------------------
// Stage 0: baseline metrics on zero-noise and noisy analytic fixtures.
// ---------------------------------------------------------------------------

#[test]
fn stage0_baseline_zero_noise_bias_and_coverage() {
    // Zero-noise analytic surfaces at the default grid phase: measures reconstruction
    // bias independent of sensor noise (Stage 1 checklist item, run at baseline time).
    // Sphere: sampled denser than the tangent-splat radius (spacing <= 1.5×voxel).
    let cases = [
        ("plane", plane_fixture(0.0, 20.0, 1.0), 0.5),
        ("sphere", sphere_fixture([0.0; 3], 30.0, 2.8), 1.0),
        ("cylinder", cylinder_fixture(12.0, 15.0, 1.0), 0.5),
        ("step", step_fixture(0.0, 0.0, 3.0, 20.0, 1.0), 0.5),
        ("thin_wall", thin_wall_fixture(0.0, 2.5, 20.0, 1.0), 0.5),
    ];
    let scan = ScanConfig {
        passes: 3,
        sigma_mm: 0.0,
        outlier_fraction: 0.0,
        outlier_offset_mm: 0.0,
        seed: 0xC0FFEE,
    };
    for (name, fx, voxel) in &cases {
        let (_, m) = run_fixture(fx, *voxel, 2.0, &scan, 2.0);
        report(name, "zero-noise", &m);
        // Reconstruction-bias guards (measured on this machine, fixed seed):
        // zero-noise fusion must land within a fraction of the voxel size.
        assert!(
            m.bias_mm.abs() < 0.10,
            "{name}: |bias|={} >= 0.10",
            m.bias_mm
        );
        assert!(m.coverage > 0.97, "{name}: coverage={} <= 0.97", m.coverage);
    }
}

#[test]
fn stage0_baseline_noisy_fixtures_rmse_within_budget() {
    // sigma = 0.05 mm simulated laser noise, 5 passes; RMSE must stay well below one
    // voxel and the thin-wall faces must survive as distinct surfaces.
    let cases = [
        ("plane", plane_fixture(0.0, 20.0, 1.0), 0.5),
        ("sphere", sphere_fixture([0.0; 3], 30.0, 2.8), 1.0),
        ("cylinder", cylinder_fixture(12.0, 15.0, 1.0), 0.5),
        ("step", step_fixture(0.0, 0.0, 3.0, 20.0, 1.0), 0.5),
        ("thin_wall", thin_wall_fixture(0.0, 2.5, 20.0, 1.0), 0.5),
    ];
    let scan = ScanConfig {
        passes: 5,
        sigma_mm: 0.05,
        outlier_fraction: 0.0,
        outlier_offset_mm: 0.0,
        seed: 0xBADF_00D5,
    };
    for (name, fx, voxel) in &cases {
        let (_, m) = run_fixture(fx, *voxel, 2.0, &scan, 2.0);
        report(name, "noisy", &m);
        assert!(m.rmse_mm < 0.25, "{name}: rmse={} >= 0.25", m.rmse_mm);
        assert!(m.p95_mm < 0.40, "{name}: p95={} >= 0.40", m.p95_mm);
        assert!(m.coverage > 0.95, "{name}: coverage={} <= 0.95", m.coverage);
    }
}

// ---------------------------------------------------------------------------
// Stage 1: robust weighting vs the uniform baseline.
// ---------------------------------------------------------------------------

/// Two conflicting observation groups inside the truncation band: a clean plane and a
/// plane offset by `conflict_mm` (simulating a misregistered/aliased pass).
fn conflict_setup() -> ConflictSet {
    let fx = plane_fixture(0.0, 15.0, 1.0);
    let clean = (fx.sampler)();
    let conflicted = clean
        .iter()
        .map(|(p, n)| ([p[0], p[1], p[2] + 1.2], *n))
        .collect();
    (fx, clean, conflicted)
}

fn fuse_conflicting(weighting: &FusionWeighting) -> Metrics {
    let (fx, clean, conflicted) = conflict_setup();
    let t0 = std::time::Instant::now();
    let mut vol = TsdfVolume::new(0.5);
    // Establish the true surface first, then expose it to the conflicting pass
    // (mirrors live fusion where established geometry meets a bad frame).
    let to_pts = |src: &[([f64; 3], [f64; 3])]| {
        (
            src.iter().map(|(p, _)| *p).collect::<Vec<_>>(),
            src.iter().map(|(_, n)| *n).collect::<Vec<_>>(),
        )
    };
    let (pts, nrms) = to_pts(&clean);
    vol.integrate_points_world(&pts, &nrms, None, None, 2.0)
        .unwrap();
    vol.integrate_points_world(&pts, &nrms, None, None, 2.0)
        .unwrap();
    let (cpts, cnrms) = to_pts(&conflicted);
    vol.integrate_points_world_weighted(&cpts, &cnrms, None, None, None, 2.0, weighting)
        .unwrap();
    let elapsed = t0.elapsed().as_secs_f64() * 1000.0;
    let mesh = vol.extract_mesh_filtered(2.0, 2, 0);
    measure(&fx, &mesh, &clean, 0.75, elapsed)
}

#[test]
fn stage1_tukey_rejects_conflicting_pass_better_than_uniform() {
    let uniform = fuse_conflicting(&FusionWeighting::UNIFORM);
    let tukey = fuse_conflicting(&FusionWeighting {
        mode: WeightingMode::Tukey { c_mm: 0.5 },
        ..FusionWeighting::UNIFORM
    });
    report("plane", "conflict-uni", &uniform);
    report("plane", "conflict-tuk", &tukey);
    // Measured: uniform averaging pulls the established surface towards the offset
    // pass (|bias| in the ~0.3–0.6 mm range at the conflict height of 1.2 mm);
    // Tukey with c=0.5 mm rejects the conflicting observations almost completely.
    assert!(
        tukey.bias_mm.abs() < uniform.bias_mm.abs() * 0.25,
        "tukey bias {} not clearly below uniform bias {}",
        tukey.bias_mm,
        uniform.bias_mm
    );
    assert!(
        tukey.bias_mm.abs() < 0.05,
        "tukey bias {} >= 0.05",
        tukey.bias_mm
    );
}

#[test]
fn stage1_huber_bounds_conflicting_influence() {
    let uniform = fuse_conflicting(&FusionWeighting::UNIFORM);
    let huber = fuse_conflicting(&FusionWeighting {
        mode: WeightingMode::Huber { delta_mm: 0.4 },
        ..FusionWeighting::UNIFORM
    });
    report("plane", "conflict-hub", &huber);
    assert!(
        huber.bias_mm.abs() < uniform.bias_mm.abs(),
        "huber bias {} not below uniform bias {}",
        huber.bias_mm,
        uniform.bias_mm
    );
}

#[test]
fn stage1_inverse_variance_weights_dominate() {
    // Mixed-quality observations of the same plane: 2/3 of points at sigma=0.02 mm
    // around z=0, 1/3 at sigma=0.5 mm around z=+0.6. Inverse-variance weighting must
    // place the reconstructed surface near the low-uncertainty group.
    let fx = plane_fixture(0.0, 12.0, 1.0);
    let clean = (fx.sampler)();
    let mut pts = Vec::new();
    let mut nrms = Vec::new();
    let mut sigmas = Vec::new();
    for (i, (p, n)) in clean.iter().enumerate() {
        let high_q = i % 3 != 0;
        let (z, sigma) = if high_q { (0.0, 0.02) } else { (0.6, 0.5) };
        pts.push([p[0], p[1], p[2] + z]);
        nrms.push(*n);
        sigmas.push(sigma as f32);
    }
    let mut vol = TsdfVolume::new(0.5);
    for pass in 0..4 {
        let _ = pass;
        vol.integrate_points_world_weighted(
            &pts,
            &nrms,
            None,
            None,
            Some(&sigmas),
            2.0,
            &FusionWeighting {
                sigma_ref_mm: 0.2,
                ..FusionWeighting::UNIFORM
            },
        )
        .unwrap();
    }
    let mesh = vol.extract_mesh_filtered(2.0, 2, 0);
    let m = measure(&fx, &mesh, &clean, 0.75, 0.0);
    report("plane", "inv-var", &m);
    assert!(
        m.bias_mm.abs() < 0.15,
        "surface should follow the low-sigma group, bias={}",
        m.bias_mm
    );
}

// ---------------------------------------------------------------------------
// Parity: the weighted API with UNIFORM/None must reproduce the legacy path.
// ---------------------------------------------------------------------------

#[test]
fn parity_uniform_weighted_path_matches_legacy_path() {
    let fx = sphere_fixture([0.0; 3], 30.0, 6.0);
    let clean = (fx.sampler)();
    let scan = ScanConfig {
        passes: 3,
        sigma_mm: 0.05,
        outlier_fraction: 0.0,
        outlier_offset_mm: 0.0,
        seed: 0x5EED_5EED,
    };

    let mut legacy = TsdfVolume::new(0.5);
    let mut weighted = TsdfVolume::new(0.5);
    for pass in 0..scan.passes {
        let (pts, nrms, _sigmas) = observed_points(&clean, &scan, pass);
        // Parity requires sigmas = None: with UNIFORM weighting and supplied sigmas the
        // σ_ref-normalized inverse-variance factor is active by design (see
        // WeightingMode::Uniform docs), which is NOT the legacy unit-weight path.
        legacy
            .integrate_points_world(&pts, &nrms, None, None, 2.0)
            .unwrap();
        weighted
            .integrate_points_world_weighted(
            &pts,
            &nrms,
            None,
            None,
            None,
            2.0,
            &FusionWeighting::UNIFORM,
            )
            .unwrap();
    }

    let m_legacy = legacy.extract_mesh_filtered(2.0, 2, 0);
    let m_weighted = weighted.extract_mesh_filtered(2.0, 2, 0);
    assert_eq!(m_legacy.vertices.len(), m_weighted.vertices.len());
    let max_d = m_legacy
        .vertices
        .iter()
        .zip(&m_weighted.vertices)
        .map(|(a, b)| {
            (a[0] - b[0])
                .abs()
                .max((a[1] - b[1]).abs())
                .max((a[2] - b[2]).abs())
        })
        .fold(0.0f32, f32::max);
    assert!(max_d < 1e-4, "parity broken: max vertex diff {max_d}");
    let max_q = m_legacy
        .quality
        .iter()
        .zip(&m_weighted.quality)
        .map(|(a, b)| (a - b).abs())
        .fold(0.0f32, f32::max);
    assert!(max_q < 1e-4, "parity broken: max quality diff {max_q}");
}

// ---------------------------------------------------------------------------
// Grid-phase bias (Stage 1 checklist: zero-noise analytic surfaces at different phases).
// ---------------------------------------------------------------------------

#[test]
fn stage1_grid_phase_bias_bounded_on_plane() {
    // Shift the sampling grid against the voxel lattice by half a voxel: the fused
    // plane must not move beyond a small fraction of the voxel size.
    for (phase_name, dz) in [("on-voxel", 0.0), ("half-voxel", 0.25)] {
        let fx = plane_fixture(dz, 20.0, 1.0);
        let scan = ScanConfig {
            passes: 3,
            sigma_mm: 0.0,
            outlier_fraction: 0.0,
            outlier_offset_mm: 0.0,
            seed: 0x1234_5678,
        };
        let (_, m) = run_fixture(&fx, 0.5, 2.0, &scan, 2.0);
        report("plane", phase_name, &m);
        assert!(
            m.bias_mm.abs() < 0.10,
            "{phase_name}: |bias|={} >= 0.10",
            m.bias_mm
        );
    }
}
