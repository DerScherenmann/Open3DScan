//! Synthetic comparison of the production Live TSDF kernels; see docs/p3-geometry.md.
type V = [f64; 3];
type Tri = [V; 3];
fn sub(a: V, b: V) -> V {
    std::array::from_fn(|i| a[i] - b[i])
}
fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross([a, b, c]: V, [x, y, z]: V) -> V {
    [b * z - c * y, c * x - a * z, a * y - b * x]
}
// Möller–Trumbore on a line, not a half-ray.
fn hit(mesh: &[Tri], p: V, ray: V) -> Option<f64> {
    let mut best = f64::INFINITY;
    for &[a, b, c] in mesh {
        let e = sub(b, a);
        let f = sub(c, a);
        let h = cross(ray, f);
        let d = dot(e, h);
        if d.abs() < 1e-12 {
            continue;
        }
        let s = sub(p, a);
        let u = dot(s, h) / d;
        if !(-1e-9..=1.000000001).contains(&u) {
            continue;
        }
        let q = cross(s, e);
        let v = dot(ray, q) / d;
        if v >= -1e-9 && u + v <= 1.000000001 {
            let t = dot(f, q) / d;
            if t.abs() < best.abs() {
                best = t;
            }
        }
    }
    best.is_finite().then_some(best)
}
#[test]
fn coverage_uses_interiors_signed_offsets_and_misses() {
    let m = [[[0., 0., 0.], [2., 0., 0.], [0., 2., 0.]]];
    assert_eq!(hit(&m, [0.5, 0.5, 0.125], [0., 0., 1.]), Some(-0.125));
    assert_eq!(hit(&m, [1.5, 1.5, 0.], [0., 0., 1.]), None);
}
const CASES: &[&str] = &[
    "plane",
    "plane_grid",
    "noise_low",
    "noise_high",
    "edge",
    "corner",
    "step_0.1",
    "step_0.2",
    "step_0.5",
    "inside_0.25",
    "inside_0.5",
    "inside_1",
    "inside_2",
    "inside_3",
    "outside_0.25",
    "outside_0.5",
    "outside_1",
    "outside_2",
    "outside_3",
    "groove",
    "bore",
    "wall",
    "gap",
    "isolated",
    "cluster",
    "pose",
    "laser",
    "sparse",
    "dense",
    "mixed_quality",
    "late",
];
#[derive(Clone, Copy)]
enum Patch {
    Rect {
        lo: V,
        hi: V,
        axis: usize,
        sign: f64,
        hole: f64,
    },
    Cylinder {
        r: f64,
        sign: f64,
        z: [f64; 2],
    },
}
fn axis(i: usize, s: f64) -> V {
    let mut n = [0.; 3];
    n[i] = s;
    n
}
fn size(case: &str) -> f64 {
    case.split_once('_')
        .and_then(|(_, v)| v.parse().ok())
        .unwrap_or(0.)
}
fn patches(case: &str) -> Vec<Patch> {
    let top = |a, b, z| Patch::Rect {
        lo: [a, -3., z],
        hi: [b, 3., z],
        axis: 2,
        sign: 1.,
        hole: 0.,
    };
    let side = |x, a, b, sign| Patch::Rect {
        lo: [x, -3., a],
        hi: [x, 3., b],
        axis: 0,
        sign,
        hole: 0.,
    };
    let d = size(case);
    match case {
        "edge" => vec![top(-3., 0., 0.), side(0., -3., 0., 1.)],
        "corner" => (0..3)
            .map(|i| {
                let mut lo = [-3.; 3];
                lo[i] = 0.;
                Patch::Rect {
                    lo,
                    hi: [0.; 3],
                    axis: i,
                    sign: 1.,
                    hole: 0.,
                }
            })
            .collect(),
        "bore" => vec![
            Patch::Cylinder {
                r: 0.75,
                sign: -1.,
                z: [-2., 0.],
            },
            Patch::Rect {
                lo: [-3., -3., 0.],
                hi: [3., 3., 0.],
                axis: 2,
                sign: 1.,
                hole: 0.75,
            },
        ],
        "groove" | "late" => vec![
            top(-3., -0.5, 0.),
            top(0.5, 3., 0.),
            top(-0.5, 0.5, -0.6),
            side(-0.5, -0.6, 0., 1.),
            side(0.5, -0.6, 0., -1.),
        ],
        "wall" => vec![side(-0.3, -3., 3., -1.), side(0.3, -3., 3., 1.)],
        "gap" => vec![side(-0.2, -3., 3., 1.), side(0.2, -3., 3., -1.)],
        _ if case.starts_with("step_") => {
            vec![top(-3., 0., 0.), top(0., 3., d), side(0., 0., d, -1.)]
        }
        _ if d > 0. => vec![Patch::Cylinder {
            r: d,
            sign: if case.starts_with("inside") { -1. } else { 1. },
            z: [-2., 2.],
        }],
        _ => vec![top(-3., 3., 0.)],
    }
}
impl Patch {
    fn distance(self, p: V) -> f64 {
        let rho = p[0].hypot(p[1]);
        match self {
            Self::Rect { lo, hi, hole, .. } => {
                let q = sub(p, std::array::from_fn(|i| p[i].clamp(lo[i], hi[i])));
                (dot(q, q) + (hole - rho).max(0.).powi(2)).sqrt()
            }
            Self::Cylinder { r, z, .. } => (rho - r).hypot(p[2] - p[2].clamp(z[0], z[1])),
        }
    }
    fn sample(self, pitch: f64, phase: [f64; 2], mut emit: impl FnMut(V, V)) {
        use std::f64::consts::TAU;
        let [w, h] = match self {
            Self::Rect { lo, hi, axis, .. } => {
                [(axis + 1) % 3, (axis + 2) % 3].map(|i| hi[i] - lo[i])
            }
            Self::Cylinder { r, z, .. } => [TAU * r, z[1] - z[0]],
        };
        let [nx, ny] = [w, h].map(|l| (l / pitch).ceil() as usize);
        for i in 0..nx {
            for j in 0..ny {
                let u = (i as f64 + phase[0]) / nx as f64;
                let v = (j as f64 + phase[1]) / ny as f64;
                match self {
                    Self::Rect {
                        lo,
                        axis: k,
                        sign,
                        hole,
                        ..
                    } => {
                        let mut p = lo;
                        p[(k + 1) % 3] += u * w;
                        p[(k + 2) % 3] += v * h;
                        if p[0].hypot(p[1]) >= hole {
                            emit(p, axis(k, sign));
                        }
                    }
                    Self::Cylinder { r, z, sign } => {
                        let (s, c) = (TAU * u).sin_cos();
                        emit([r * c, r * s, z[0] + v * h], [sign * c, sign * s, 0.]);
                    }
                }
            }
        }
    }
}
#[cfg(test)]
fn deviation(case: &str, p: V) -> f64 {
    patches(case)
        .iter()
        .map(|f| f.distance(p))
        .fold(f64::INFINITY, f64::min)
}
#[test]
fn finite_ground_truth_includes_risers_but_not_hole_caps() {
    assert_eq!(deviation("step_0.5", [0., 0., 0.25]), 0.);
    assert_eq!(deviation("bore", [0., 0., 0.]), 0.75);
    assert_eq!(deviation("wall", [0., 0., 0.]), 0.3);
    assert_eq!(deviation("corner", [1., 0., 0.]), 1.);
    assert_eq!(deviation("plane", [4., 0., 0.]), 1.);
}
fn dimension(case: &str) -> (&'static str, f64) {
    match case {
        "wall" => ("thickness", 0.6),
        "gap" => ("gap", 0.4),
        "bore" => ("diameter", 1.5),
        "groove" | "late" => ("depth", 0.6),
        "edge" | "corner" => ("bisector_loss", 0.),
        _ if case.starts_with("step_") => ("height", size(case)),
        _ if size(case) > 0. => ("radius", size(case)),
        _ => ("flatness_z", 0.),
    }
}
fn feature(case: &str, mesh: &[Tri]) -> Option<f64> {
    feature_with_hit(case, mesh, hit)
}
fn feature_with_hit(
    case: &str,
    mesh: &[Tri],
    hit: impl Fn(&[Tri], V, V) -> Option<f64>,
) -> Option<f64> {
    let (name, d) = dimension(case);
    if name == "flatness_z" {
        let mut z = mesh.iter().flatten().map(|p| p[2]);
        let first = z.next()?;
        let (min, max) = z.fold((first, first), |(a, b), c| (a.min(c), b.max(c)));
        return Some(max - min);
    }
    if case == "corner" {
        return hit(mesh, [0.; 3], [1. / 3_f64.sqrt(); 3]).map(f64::abs);
    }
    let mut values = Vec::new();
    for i in 0..64 {
        let t = (i as f64 + 0.5) / 64.;
        let y = 4. * t - 2.;
        let zhit = |x, z| hit(mesh, [x, y, z], axis(2, 1.)).map(|h| z + h);
        let span = |a: V, b: V, n: V| {
            hit(mesh, a, n)
                .zip(hit(mesh, b, n))
                .map(|(l, r)| d + r - l)
                .filter(|x| *x > 1e-6)
        };
        let val = match name {
            "bisector_loss" => {
                let s = std::f64::consts::FRAC_1_SQRT_2;
                hit(mesh, [0., y, 0.], [s, 0., s]).map(f64::abs)
            }
            "height" => zhit(-1.5, 0.).zip(zhit(1.5, d)).map(|(l, r)| r - l),
            "depth" => zhit(-1.5, 0.).zip(zhit(0., -d)).map(|(l, r)| l - r),
            "thickness" | "gap" => span([-d / 2., y, 0.], [d / 2., y, 0.], axis(0, 1.)),
            _ => {
                let (s, c) = (std::f64::consts::TAU * t).sin_cos();
                let n = [c, s, 0.];
                if name == "diameter" {
                    span([-0.75 * c, -0.75 * s, -1.], [0.75 * c, 0.75 * s, -1.], n)
                } else {
                    hit(mesh, n.map(|x| x * d), n)
                        .map(|e| e + d)
                        .filter(|r| *r > 0.)
                }
            }
        };
        values.extend(val);
    }
    if values.len() < 52 {
        return None;
    }
    values.sort_unstable_by(f64::total_cmp);
    Some(values[values.len() / 2])
}
#[test]
fn corner_measures_the_space_diagonal_once() {
    let mesh = [[[-0.3, 0., 0.], [0., -0.3, 0.], [0., 0., -0.3]]];
    let calls = std::cell::Cell::new(0);
    let loss = feature_with_hit("corner", &mesh, |mesh, p, n| {
        calls.set(calls.get() + 1);
        hit(mesh, p, n)
    });
    assert_eq!(calls.get(), 1);
    assert!((loss.unwrap() - 0.3 / 3_f64.sqrt()).abs() < 1e-9);
    assert_eq!(feature("corner", &[]), None);
}
#[test]
fn collapsed_wall_is_not_a_valid_thickness() {
    let mut mesh = Vec::new();
    for x in [-0.32, 0.32] {
        mesh.push([[x, -6., -6.], [x, 6., -6.], [x, 0., 8.]]);
    }
    assert!((feature("wall", &mesh).unwrap() - 0.64).abs() < 1e-8);
    assert!(feature("wall", &mesh[..1]).is_none());
}
fn offset(case: &str) -> f64 {
    if case == "plane_grid" { 0. } else { 0.073 }
}
const FRAMES: usize = 12;
fn frame(case: &str, i: usize) -> (Vec<V>, Vec<V>) {
    let pitch = match case {
        "sparse" => 0.48,
        "dense" => 0.08,
        _ => 0.16,
    };
    let mut seed = 0x5eed_u64 + i as u64;
    let mut uniform = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
        (seed >> 32) as f64 / 4294967296.
    };
    let phase = [uniform(), uniform()];
    let mut points = Vec::new();
    let mut rays = Vec::new();
    for (j, patch) in patches(case).into_iter().enumerate() {
        if case == "late" && i < 6 && j >= 2 {
            continue;
        }
        patch.sample(pitch, phase, |mut p, n| {
            let noise = uniform() * 2. - 1.;
            p[2] += match case {
                "noise_low" => 0.03 * noise,
                "noise_high" => 0.18 * noise,
                "mixed_quality" => noise * if p[0] < 0. { 0.03 } else { 0.18 },
                "isolated" if i == 3 && points.len() == 750 => 1.,
                "cluster" if (3..6).contains(&i) && p[0].hypot(p[1]) < 0.7 => 1.,
                "pose" if i >= 6 => 0.25,
                "laser" if (p[1] + 3.).floor() as i32 % 2 == 0 => 0.2,
                _ => 0.,
            };
            p[2] += offset(case);
            points.push(p);
            rays.push(n);
        });
    }
    (points, rays)
}
#[test]
fn inputs_are_repeatable_and_late_detail_is_occluded() {
    for &case in CASES {
        let f = frame(case, 1);
        assert!(!f.0.is_empty());
        assert_eq!(f, frame(case, 1));
        assert_eq!(f.0.len(), f.1.len());
    }
    assert!(frame("late", 0).0.iter().all(|p| p[0].abs() >= 0.5));
    assert!(
        frame("late", FRAMES - 1)
            .0
            .iter()
            .any(|p| p[2] == -0.6 + offset("late"))
    );
    assert!(frame("dense", 0).0.len() > frame("sparse", 0).0.len());
}

#[test]
fn all_kernels_reconstruct_a_plane() {
    for mode in ["A", "B", "C"] {
        let row = benchmark("plane", mode);
        assert!(row.starts_with(&format!("plane,{mode},")));
        let fields: Vec<_> = row.split(',').collect();
        assert!(fields[3].parse::<usize>().unwrap() > 0);
        assert!(fields[4].parse::<f64>().unwrap() < 0.5);
        assert!(fields[9].parse::<f64>().unwrap() > 0.6);
    }
}
use scan_compute::compute::TsdfConfig;
use scan_slam::{
    TsdfVolume,
    tsdf::live_adaptive::{LiveAdaptiveConfig, LiveAdaptiveTsdf, LiveDirection, LiveObservation},
};
use std::{
    hash::{DefaultHasher, Hash, Hasher},
    time::Instant,
};

// The fixed API returns (), not a counter. Recount uniform support only;
// no TSDF state or weight estimation, and outside all timed regions.
fn fixed_support(p: V, n: V, spacing: f32, band: f32) -> usize {
    let h = f64::from(spacing);
    let inv = 1. / h;
    let trunc = f64::from(spacing * band);
    let k = (trunc * inv).ceil() as i32;
    let center = p.map(|x| (x * inv).floor());
    let mut count = 0;
    let delta = |i: usize, j: i32| (center[i] + f64::from(j) + 0.5) * h - p[i];
    for z in -k..=k {
        let dz = delta(2, z);
        for y in -k..=k {
            let dy = delta(1, y);
            let yz = dy * dy + dz * dz;
            for x in -k..=k {
                let dx = delta(0, x);
                let d = dot([dx, dy, dz], n);
                if d.abs() <= trunc && dx * dx + yz - d * d <= (1.25 * h).powi(2) {
                    count += 1;
                }
            }
        }
    }
    count
}
fn kib(key: &str) -> String {
    std::fs::read_to_string("/proc/self/status")
        .ok()
        .and_then(|s| {
            s.lines()
                .find_map(|l| l.strip_prefix(key))?
                .split_whitespace()
                .next()
                .map(str::to_owned)
        })
        .unwrap_or_else(|| "NA".into())
}
fn percentile(sorted: &[f64], q: f64) -> f64 {
    sorted[(sorted.len() as f64 * q).ceil() as usize - 1]
}
fn mean(xs: &[f64]) -> f64 {
    xs.iter().sum::<f64>() / xs.len() as f64
}
// Queue model only: one worker plus two waiting slots, drop newest.
fn queue(times: &[f64]) -> (usize, String) {
    let mut end = std::collections::VecDeque::new();
    let mut drops = 0;
    let mut history = String::new();
    for (i, &ms) in times.iter().enumerate() {
        let now = i as f64 * 1000. / 60.;
        while end.front().is_some_and(|&e| e <= now) {
            end.pop_front();
        }
        if end.len() == 3 {
            drops += 1;
        } else {
            end.push_back(end.back().copied().unwrap_or(now) + ms);
        }
        history.push_str(&(end.len() - 1).to_string());
    }
    (drops, history)
}
const HEADER: &str = "case,mode,input_hash,triangles,mean_mm,max_mm,rms_mm,p95_mm,p99_mm,coverage_015,min_patch_coverage_015,feature,nominal_mm,measured_mm,abs_error_mm,frames,points,retained,redundant,updates,replay_updates,vox_020,leaves_025,vox_or_leaves_050,samples,capped_frames,baseline_kib,fusion_rss_kib,fusion_hwm_kib,mesh_hwm_kib,mean_ms,p95_ms,p99_ms,mesh_ms,shift_rejections,actual_drops,sim60_drops,sim60_queue,frame_ms,local_pass,eligible_vs_A";
fn benchmark(case: &str, mode: &str) -> String {
    let spacing = if mode == "A" { 0.2 } else { 0.5 };
    let cfg = TsdfConfig::default();
    let (weight, min_frames, component) = cfg.surface_filter();
    let baseline = kib("VmRSS:");
    let mut fixed = (mode != "C").then(|| TsdfVolume::new(spacing));
    let mut adaptive = (mode == "C").then(|| {
        LiveAdaptiveTsdf::new(LiveAdaptiveConfig {
            coarse_mm: spacing,
            ..Default::default()
        })
        .unwrap()
    });
    let mut hash = DefaultHasher::new();
    let mut times = Vec::new();
    let mut shifts = 0usize;
    let (mut points, mut retained, mut redundant, mut updates, mut replay, mut capped) =
        (0, 0, 0, 0, 0, 0);
    for i in 0..FRAMES {
        let (ps, rays) = frame(case, i);
        points += ps.len();
        ps.len().hash(&mut hash);
        for (&p, &n) in ps.iter().zip(&rays) {
            (p.map(f64::to_bits), n.map(f64::to_bits)).hash(&mut hash);
        }
        let start = Instant::now();
        if let Some(vol) = &mut fixed {
            vol.integrate_points_world(&ps, &rays, None, Some(&rays), cfg.truncation_voxels)
                .unwrap();
            retained += ps.len();
        } else {
            let report = adaptive
                .as_mut()
                .unwrap()
                .integrate_frame(
                    i as u64 + 1,
                    ps.iter()
                        .zip(&rays)
                        .map(|(&position_mm, &n)| LiveObservation {
                            position_mm,
                            direction: LiveDirection::TowardSensor(n),
                            sigma_mm: None,
                        }),
                )
                .unwrap();
            shifts += usize::from(report.suspect_shift_mm.is_some());
            retained += report.retained_points;
            redundant += report.redundant_points;
            updates += report.sample_updates;
            replay += report.replayed_updates;
            capped += usize::from(report.capacity_limited);
        }
        times.push(start.elapsed().as_secs_f64() * 1000.);
    }
    let rss = kib("VmRSS:");
    let peak = kib("VmHWM:");
    let counts = adaptive
        .as_ref()
        .map(LiveAdaptiveTsdf::counts)
        .unwrap_or_default();
    let vox = fixed.as_ref().map_or(0, TsdfVolume::voxel_count);
    let fine = if mode == "A" { vox } else { 0 };
    let coarse = if mode == "B" {
        vox
    } else {
        counts.coarse_leaves
    };
    let start = Instant::now();
    let mesh = if let Some(vol) = fixed.as_ref() {
        let m = vol.extract_mesh_filtered(weight, min_frames, component);
        if m.vertices.is_empty() && weight > 1. {
            vol.extract_mesh(1.)
        } else {
            m
        }
    } else {
        let mut m = adaptive.as_ref().unwrap().extract(u32::from(min_frames));
        m.remove_small_components(component.max(1));
        m.colors.resize(m.vertices.len(), [180; 3]);
        m
    };
    let mesh_ms = start.elapsed().as_secs_f64() * 1000.;
    let hwm = kib("VmHWM:");
    if fixed.is_some() {
        for i in 0..FRAMES {
            let (ps, rays) = frame(case, i);
            updates += ps
                .into_iter()
                .zip(rays)
                .map(|(p, n)| fixed_support(p, n, spacing, cfg.truncation_voxels))
                .sum::<usize>();
        }
    }
    let triangles: Vec<Tri> = mesh
        .indices
        .iter()
        .map(|t| {
            t.map(|i| {
                sub(
                    mesh.vertices[i as usize].map(f64::from),
                    axis(2, offset(case)),
                )
            })
        })
        .collect();
    let gt = patches(case);
    let mut errors = Vec::new();
    for t in &triangles {
        let center = std::array::from_fn(|i| (t[0][i] + t[1][i] + t[2][i]) / 3.);
        for p in t.iter().chain([&center]) {
            assert!(p.iter().all(|v| v.is_finite()));
            errors.push(
                gt.iter()
                    .map(|f| f.distance(*p))
                    .fold(f64::INFINITY, f64::min),
            );
        }
    }
    errors.sort_unstable_by(f64::total_cmp);
    let mut samples = 0;
    let mut covered = 0;
    let mut worst = 1_f64;
    for patch in gt {
        let mut total = 0;
        let mut good = 0;
        patch.sample(0.2, [0.5; 2], |p, n| {
            total += 1;
            good += usize::from(hit(&triangles, p, n).is_some_and(|d| d.abs() <= 0.15));
        });
        worst = worst.min(good as f64 / total as f64);
        samples += total;
        covered += good;
    }
    let coverage = covered as f64 / samples as f64;
    let (name, d) = dimension(case);
    let measure = feature(case, &triangles);
    let err = measure.map(|v| (v - d).abs());
    let pass = !errors.is_empty()
        && percentile(&errors, 0.95) <= 0.15
        && *errors.last().unwrap() <= 0.4
        && coverage >= 0.95
        && worst >= 0.8
        && capped == 0
        && err.is_some_and(|e| e <= if d > 0. { 0.1_f64.min(d / 4.) } else { 0.1 });
    let stats = if errors.is_empty() {
        "NA,NA,NA,NA,NA".into()
    } else {
        let rms = (errors.iter().map(|e| e * e).sum::<f64>() / errors.len() as f64).sqrt();
        format!(
            "{:.7},{:.7},{rms:.7},{:.7},{:.7}",
            mean(&errors),
            errors.last().unwrap(),
            percentile(&errors, 0.95),
            percentile(&errors, 0.99)
        )
    };
    let (drops, history) = queue(&times);
    let trace = times
        .iter()
        .map(|v| format!("{v:.6}"))
        .collect::<Vec<_>>()
        .join(";");
    times.sort_unstable_by(f64::total_cmp);
    let opt = |v: Option<f64>| v.map_or_else(|| "NA".into(), |x| format!("{x:.7}"));
    format!(
        "{case},{mode},{:016x},{},{stats},{coverage:.7},{worst:.7},{name},{d},{},{},{FRAMES},{points},{retained},{redundant},{updates},{replay},{fine},{},{coarse},{},{capped},{baseline},{rss},{peak},{hwm},{:.6},{:.6},{:.6},{mesh_ms:.6},{shifts},0,{drops},{history},{trace},{pass}",
        hash.finish(),
        triangles.len(),
        opt(measure),
        opt(err),
        counts.fine_leaves,
        vox + counts.samples,
        mean(&times),
        percentile(&times, 0.95),
        percentile(&times, 0.99)
    )
}
fn main() {
    if let [case, mode] = &std::env::args().skip(1).collect::<Vec<_>>()[..] {
        assert!(CASES.contains(&case.as_str()) && ["A", "B", "C"].contains(&mode.as_str()));
        println!("{}", benchmark(case, mode));
        return;
    }
    println!("{HEADER}");
    for &case in CASES {
        let mut fingerprint = None;
        let mut reference = false;
        for mode in ["A", "B", "C"] {
            let out = std::process::Command::new(std::env::current_exe().unwrap())
                .args([case, mode])
                .output()
                .unwrap();
            assert!(
                out.status.success(),
                "{}",
                String::from_utf8_lossy(&out.stderr)
            );
            let text = String::from_utf8(out.stdout).unwrap();
            let row = text.trim();
            let hash = row.split(',').nth(2).unwrap();
            assert_eq!(fingerprint.get_or_insert_with(|| hash.to_owned()), hash);
            let pass = row.ends_with(",true");
            if mode == "A" {
                reference = pass;
            }
            println!("{row},{}", reference && pass);
        }
    }
}
#[test]
fn support_matches_single_point_allocations() {
    for spacing in [0.2, 0.5] {
        for n in [[0., 0., 1.], [0.6, 0.8, 0.]] {
            let mut vol = TsdfVolume::new(spacing);
            let p = [0.1, -0.4, 0.08];
            vol.integrate_points_world(&[p], &[n], None, Some(&[n]), 2.)
                .unwrap();
            assert_eq!(fixed_support(p, n, spacing, 2.), vol.voxel_count());
        }
    }
}
#[test]
fn simulated_queue_drops_newest() {
    assert_eq!(queue(&[100.; 4]), (1, "0122".into()));
}
