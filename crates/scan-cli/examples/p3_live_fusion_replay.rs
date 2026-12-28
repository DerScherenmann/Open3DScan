//! Hardware-free, common-input replay of the two Live TSDF kernels.

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn noise_mode_requires_a_known_name() {
        let args = ["file", "fixed", "0.1", "--noise", "adaptive"].map(String::from);
        assert_eq!(
            parse_noise(&args).unwrap(),
            (&args[..3], scan_api::NoiseFilter::Adaptive)
        );
        assert!(parse_noise(&["--noise".into(), "invalid".into()]).is_err());
    }

    #[test]
    fn manual_window_uses_one_based_inclusive_record_ids() {
        let args = |a: &str, b: &str| ["file", "manual", "0.5", "--detail", a, b].map(String::from);
        assert_eq!(
            detail_window(&args("800", "849")).unwrap().1,
            Some(800..=849)
        );
        assert!(detail_window(&args("0", "1")).is_err());
        assert!(detail_window(&args("5", "4")).is_err());
    }

    #[test]
    fn simulated_backlog_is_wait_before_fusion_and_drains_during_gaps() {
        let times = [8, 8, 1, 5, 1].map(Duration::from_millis);
        let arrivals = [0, 3000, 6000, 30000, 31000];
        assert_eq!(simulated_backlog_ms(&arrivals, &times), Some(10.));
        assert_eq!(simulated_backlog_ms(&[2, 1], &times[..2]), None);
        assert_eq!(simulated_backlog_ms(&[0, 0], &times[..2]), None);
    }

    #[test]
    fn kernel_percentiles_use_nearest_rank() {
        let mut times: Vec<_> = (1..=100).rev().map(Duration::from_millis).collect();
        assert_eq!(kernel_percentiles_ms(&mut times), (95., 99.));
        assert_eq!(kernel_percentiles_ms(&mut times[..1]), (1., 1.));
    }

    #[test]
    fn refinement_tracks_transient_fine_leaves_by_replay_id() {
        let mut stats = Refinement::default();
        stats.record(3, 0);
        assert_eq!(stats.first_fine_frame_id, None);
        stats.record(7, 16);
        stats.record(9, 8);
        stats.record(10, 0);
        assert_eq!(stats.first_fine_frame_id, Some(7));
        assert_eq!(stats.max_fine_leaves, 16);
        assert_eq!(stats.frames_with_fine_leaves, 2);
    }

    #[test]
    fn replay_uses_column_major_pose_and_camera_facing_ray() {
        let pose = [0., 1., 0., -1., 0., 0., 0., 0., 1., 11., 12., 13.];
        let (p, ray) = replay_sample(pose, [3., 4., 0.]).unwrap();
        assert_eq!(p, [7., 15., 13.]);
        assert_eq!(ray, [0.8, -0.6, 0.]);
    }

    #[test]
    fn mesh_coverage_measures_triangle_interior_not_vertex_spacing() {
        let tri = [[0., 0., 0.], [2., 0., 0.], [0., 2., 0.]];
        assert!((triangle_d2([0.6, 0.6, 0.2], tri) - 0.04).abs() < 1e-12);
        assert!((triangle_d2([-0.5, 0.5, 0.], tri) - 0.25).abs() < 1e-12);
    }
}

type V = [f64; 3];

fn sub(a: V, b: V) -> V {
    std::array::from_fn(|i| a[i] - b[i])
}

fn dot(a: V, b: V) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}

fn cross(a: V, b: V) -> V {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn replay_sample(pose: [f64; 12], p: [f32; 3]) -> Option<(V, V)> {
    let [x, y, z] = p.map(f64::from);
    let offset: V = std::array::from_fn(|i| pose[i] * x + pose[i + 3] * y + pose[i + 6] * z);
    let point: V = std::array::from_fn(|i| offset[i] + pose[i + 9]);
    let len = dot(offset, offset).sqrt();
    (len.is_finite() && len > 0. && point.iter().all(|v| v.is_finite()))
        .then(|| (point, offset.map(|v| -v / len)))
}

fn triangle_d2(p: V, [a, b, c]: [V; 3]) -> f64 {
    let ab = sub(b, a);
    let ac = sub(c, a);
    let n = cross(ab, ac);
    let n2 = dot(n, n);
    let ap = sub(p, a);
    if n2 > 0. {
        let v = dot(cross(ap, ac), n);
        let w = dot(cross(ab, ap), n);
        if v >= 0. && w >= 0. && v + w <= n2 {
            return dot(ap, n).powi(2) / n2;
        }
    }
    [(a, b), (b, c), (c, a)]
        .into_iter()
        .map(|(x, y)| {
            let e = sub(y, x);
            let d = sub(p, x);
            let ee = dot(e, e);
            let t = if ee > 0. {
                (dot(d, e) / ee).clamp(0., 1.)
            } else {
                0.
            };
            let r = sub(d, e.map(|v| t * v));
            dot(r, r)
        })
        .fold(f64::INFINITY, f64::min)
}

// Reuse the production-API cache parser; it verifies record CRC and trailing bytes.
#[allow(dead_code)]
#[path = "raw_stage_cache.rs"]
mod raw_cache;

use scan_compute::compute::TsdfConfig;
use scan_slam::{
    TsdfMesh, TsdfVolume,
    tsdf::live_adaptive::{LiveAdaptiveConfig, LiveAdaptiveTsdf, LiveDirection, LiveObservation},
};
use std::{
    collections::{HashMap, hash_map::DefaultHasher},
    fs::{self, File},
    hash::{Hash, Hasher},
    io::BufReader,
    path::Path,
    time::{Duration, Instant},
};

#[derive(Default)]
struct Refinement {
    max_fine_leaves: usize,
    frames_with_fine_leaves: usize,
    first_fine_frame_id: Option<u64>,
}

impl Refinement {
    // Same one-based cache record ID as integrate_frame, including gaps.
    fn record(&mut self, frame_id: u64, fine_leaves: usize) {
        if fine_leaves > 0 {
            self.max_fine_leaves = self.max_fine_leaves.max(fine_leaves);
            self.frames_with_fine_leaves += 1;
            self.first_fine_frame_id.get_or_insert(frame_id);
        }
    }
}

// Simulate one FIFO fusion worker, no drops or other stages. Backlog is the
// wait at arrival, excluding that frame's own kernel time. Not a live queue.
fn simulated_backlog_ms(arrivals_us: &[i64], times: &[Duration]) -> Option<f64> {
    debug_assert_eq!(arrivals_us.len(), times.len());
    if arrivals_us.first() == arrivals_us.last() {
        return None; // No usable timestamp span.
    }
    let mut wait = Duration::ZERO;
    let mut peak = Duration::ZERO;
    for (pair, &previous_kernel) in arrivals_us.windows(2).zip(times) {
        if pair[1] < pair[0] {
            return None;
        }
        let gap = Duration::from_micros(pair[1].abs_diff(pair[0]));
        wait = (wait + previous_kernel).saturating_sub(gap);
        peak = peak.max(wait);
    }
    Some(peak.as_secs_f64() * 1000.)
}

// Nearest rank over the nonempty set of selected frames.
fn kernel_percentiles_ms(times: &mut [Duration]) -> (f64, f64) {
    times.sort_unstable();
    let ms = |p: usize| times[(times.len() * p).div_ceil(100) - 1].as_secs_f64() * 1000.;
    (ms(95), ms(99))
}

struct Geometry {
    area_mm2: f64,
    within_025: usize,
    within_050: usize,
    p50: Option<f64>,
    p95: Option<f64>,
}

// Only separations <= 0.50 mm are measured; farther samples are right-censored.
// A triangle is placed in every 1 mm bucket touched by its padded bounding box.
// Nearest-point candidates therefore include every triangle within the cutoff.
fn geometry(mesh: &TsdfMesh, probes: &[V]) -> Result<Geometry, String> {
    const CUTOFF: f64 = 0.5;
    let mut bins: HashMap<[i32; 3], Vec<usize>> = HashMap::new();
    let mut area_mm2 = 0.;
    let triangle = |t: [u32; 3]| t.map(|i| mesh.vertices[i as usize].map(f64::from));
    for (i, &t) in mesh.indices.iter().enumerate() {
        if t.iter().any(|&v| v as usize >= mesh.vertices.len()) {
            return Err("triangle index outside mesh".into());
        }
        let [a, b, c] = triangle(t);
        if [a, b, c].into_iter().flatten().any(|v| !v.is_finite()) {
            return Err("non-finite mesh vertex".into());
        }
        let n = cross(sub(b, a), sub(c, a));
        area_mm2 += dot(n, n).sqrt() * 0.5;
        let lo =
            std::array::from_fn::<_, 3, _>(|j| (a[j].min(b[j]).min(c[j]) - CUTOFF).floor() as i32);
        let hi =
            std::array::from_fn::<_, 3, _>(|j| (a[j].max(b[j]).max(c[j]) + CUTOFF).floor() as i32);
        for x in lo[0]..=hi[0] {
            for y in lo[1]..=hi[1] {
                for z in lo[2]..=hi[2] {
                    bins.entry([x, y, z]).or_default().push(i);
                }
            }
        }
    }
    let mut nearest = Vec::with_capacity(probes.len());
    for &p in probes {
        let d2 = bins
            .get(&p.map(|v| v.floor() as i32))
            .into_iter()
            .flatten()
            .map(|&i| triangle_d2(p, triangle(mesh.indices[i])))
            .fold(f64::INFINITY, f64::min);
        nearest.push(if d2 <= CUTOFF * CUTOFF {
            d2.sqrt()
        } else {
            f64::INFINITY
        });
    }
    nearest.sort_unstable_by(f64::total_cmp);
    let percentile = |p: f64| {
        nearest
            .get((p * nearest.len() as f64).ceil() as usize - 1)
            .copied()
            .filter(|v| v.is_finite())
    };
    Ok(Geometry {
        area_mm2,
        within_025: nearest.partition_point(|d| *d <= 0.25),
        within_050: nearest.partition_point(|d| *d <= 0.50),
        p50: if nearest.is_empty() {
            None
        } else {
            percentile(0.50)
        },
        p95: if nearest.is_empty() {
            None
        } else {
            percentile(0.95)
        },
    })
}

fn proc_kib(key: &str) -> Option<usize> {
    fs::read_to_string("/proc/self/status")
        .ok()?
        .lines()
        .find_map(|line| line.strip_prefix(key))?
        .split_whitespace()
        .next()?
        .parse()
        .ok()
}

type DetailWindow = Option<std::ops::RangeInclusive<u64>>;
fn detail_window(args: &[String]) -> Result<(&[String], DetailWindow), String> {
    let manual = args.get(1).is_some_and(|s| s == "manual");
    match args.split_last_chunk::<3>() {
        Some((base, [flag, a, b])) if flag == "--detail" && manual => {
            let start = a.parse::<u64>().map_err(|_| "invalid first record")?;
            let end = b.parse::<u64>().map_err(|_| "invalid last record")?;
            if start == 0 || start > end {
                return Err("expected 1 <= first <= last".into());
            }
            Ok((base, Some(start..=end)))
        }
        _ if manual => Err("manual requires --detail FIRST LAST".into()),
        _ => Ok((args, None)),
    }
}

fn parse_noise(args: &[String]) -> Result<(&[String], scan_api::NoiseFilter), String> {
    use scan_api::NoiseFilter::*;
    match args.split_last_chunk::<2>() {
        Some((base, [flag, name])) if flag == "--noise" => Ok((
            base,
            match name.as_str() {
                "off" => Off,
                "classic" => Classic,
                "adaptive" => Adaptive,
                "strict" => Strict,
                _ => return Err("invalid --noise mode".into()),
            },
        )),
        _ => Ok((args, Classic)),
    }
}

fn run(args: &[String]) -> Result<(), String> {
    let explicit = args.iter().any(|a| a == "--noise");
    let (args, noise) = parse_noise(args)?;
    let metric = noise == scan_api::NoiseFilter::Adaptive;
    let (args, detail) = detail_window(args)?;
    let detail_json = detail
        .as_ref()
        .map_or_else(|| "null".into(), |w| format!("[{},{}]", w.start(), w.end()));
    // Optional replay-only workspace override. Never changes the live defaults.
    let (args, workspace) = match args.split_last_chunk::<3>() {
        Some((base, [flag, roots, samples])) if flag == "--adaptive-workspace" => {
            if base.get(1).map(String::as_str) != Some("adaptive") {
                return Err("--adaptive-workspace requires adaptive mode".into());
            }
            (
                base,
                Some((
                    roots.parse::<usize>().map_err(|_| "invalid root budget")?,
                    samples
                        .parse::<usize>()
                        .map_err(|_| "invalid sample budget")?,
                )),
            )
        }
        _ => (args, None),
    };
    if args.len() != 3 && args.len() != 9 {
        return Err("usage: p3_live_fusion_replay CACHE.rptcache fixed|adaptive|manual VOXEL_OR_COARSE_MM [XMIN YMIN ZMIN XMAX YMAX ZMAX] [--adaptive-workspace MAX_ROOTS MAX_SAMPLES | --detail FIRST LAST] [--noise off|classic|adaptive|strict]".into());
    }
    let spacing: f32 = args[2].parse().map_err(|_| "invalid spacing")?;
    if !spacing.is_finite() || !(0.04..=2.0).contains(&spacing) {
        return Err("spacing outside 0.04..=2.0 mm".into());
    }
    let crop: Option<[V; 2]> = if args.len() == 9 {
        let mut b: [V; 2] = [[0.; 3]; 2];
        for (x, arg) in b.iter_mut().flatten().zip(&args[3..]) {
            *x = arg.parse().map_err(|_| "invalid crop")?;
        }
        if b.iter().flatten().any(|x| !x.is_finite()) || (0..3).any(|i| b[0][i] >= b[1][i]) {
            return Err("invalid crop bounds".into());
        }
        Some(b)
    } else {
        None
    };
    let mut fixed = None;
    let mut adaptive = None;
    let defaults = LiveAdaptiveConfig::default();
    let (max_roots, max_samples) = workspace.unwrap_or((defaults.max_roots, defaults.max_samples));
    let adaptive_cfg = LiveAdaptiveConfig {
        coarse_mm: spacing,
        max_roots,
        max_samples,
        ..defaults
    };
    match args[1].as_str() {
        "fixed" => fixed = Some(TsdfVolume::new(spacing)),
        "manual" | "adaptive" => adaptive = Some(LiveAdaptiveTsdf::new(adaptive_cfg)?),
        _ => return Err("expected fixed, manual or adaptive".into()),
    }
    let cfg = TsdfConfig::default();
    let (min_weight, min_frames, min_component) = noise.thresholds();
    if let Some(v) = fixed.as_mut() {
        v.set_metric_noise(metric);
    }
    if let Some(v) = adaptive.as_mut() {
        v.set_metric_noise(metric);
    }
    let mut evicted = 0;
    let mut cache = raw_cache::CacheReader::open(BufReader::new(
        File::open(Path::new(&args[0])).map_err(|e| e.to_string())?,
    ))?;
    let baseline_rss = proc_kib("VmRSS:");
    let replay_start = Instant::now();
    let (mut records, mut raw_frames, mut raw_points, mut frames, mut points) =
        (0u64, 0usize, 0usize, 0usize, 0usize);
    let (mut retained, mut redundant, mut capped, mut updates, mut replays) =
        (0usize, 0usize, 0usize, 0usize, 0usize);
    let mut sensor_times = None::<(i64, i64)>;
    let mut refinement = Refinement::default();
    let mut arrivals_us = Vec::new();
    let mut kernel_times = Vec::new();
    let mut input_hash = DefaultHasher::new();
    let mut probes = Vec::new();
    while let Some(frame) = cache.next()? {
        records += 1;
        if frame.status != raw_cache::Status::Accepted {
            continue;
        }
        raw_frames += 1;
        raw_points += frame.points.len();
        let pose = frame.pose_col_major.ok_or("missing accepted pose")?;
        if frame.segment != 0
            || !pose.iter().all(|v| v.is_finite())
            || frame.ir1_seq.is_none()
            || frame.ir2_seq.is_none()
        {
            return Err("invalid accepted frame pose, Raw association or segment; this example accepts single-segment captures".into());
        }
        let mut ps = Vec::new();
        let mut rays = Vec::new();
        for p in frame.points {
            let (world, ray) = replay_sample(pose, p).ok_or("invalid point or zero viewing ray")?;
            if crop.is_some_and(|[lo, hi]| (0..3).any(|i| world[i] < lo[i] || world[i] >= hi[i])) {
                continue;
            }
            ps.push(world);
            rays.push(ray);
        }
        if ps.is_empty() {
            continue;
        }
        frames += 1;
        (
            records,
            frame.ir1_seq,
            frame.ir2_seq,
            frame.timestamp_us,
            ps.len(),
        )
            .hash(&mut input_hash);
        // Every eighth selected point (global ordinal) for both cases; this is only
        // for the geometry probe. Fusion receives every selected point unmodified.
        for (&p, &ray) in ps.iter().zip(&rays) {
            (p.map(f64::to_bits), ray.map(f64::to_bits)).hash(&mut input_hash);
            if points.is_multiple_of(8) {
                probes.push(p);
            }
            points += 1;
        }
        let t = frame.timestamp_us;
        arrivals_us.push(t);
        sensor_times = Some(sensor_times.map_or((t, t), |(lo, hi)| (lo.min(t), hi.max(t))));
        let start = Instant::now();
        if let Some(vol) = &mut fixed {
            // Historical runs without --noise did not simulate periodic eviction.
            if explicit
                && noise == scan_api::NoiseFilter::Classic
                && frames > 1
                && (frames - 1).is_multiple_of(120)
            {
                evicted += vol.prune_noise_voxels(2., 180);
            }
            // Live laser mode uses the toward-sensor vector both as fixed SDF
            // projection direction and as view metadata. No measured normal/σ.
            vol.integrate_points_world(&ps, &rays, None, Some(&rays), cfg.truncation_voxels)
                .map_err(|e| e.to_string())?;
            kernel_times.push(start.elapsed());
        } else if let Some(vol) = &mut adaptive {
            let report = vol.integrate_controlled(
                records,
                ps.into_iter()
                    .zip(rays)
                    .map(|(position_mm, ray)| LiveObservation {
                        position_mm,
                        direction: LiveDirection::TowardSensor(ray),
                        sigma_mm: None,
                    }),
                detail.is_none(),
                detail.as_ref().is_some_and(|w| w.contains(&records)),
            )?;
            kernel_times.push(start.elapsed());
            refinement.record(records, vol.counts().fine_leaves);
            retained += report.retained_points;
            redundant += report.redundant_points;
            capped += usize::from(report.capacity_limited);
            updates += report.sample_updates;
            replays += report.replayed_updates;
        }
    }
    let replay = replay_start.elapsed();
    if points == 0 {
        return Err("no points selected".into());
    }
    let fusion_rss = proc_kib("VmRSS:");
    let fusion_peak = proc_kib("VmHWM:");
    let fusion: Duration = kernel_times.iter().sum();
    let backlog = simulated_backlog_ms(&arrivals_us, &kernel_times);
    let (p95, p99) = kernel_percentiles_ms(&mut kernel_times);
    let fixed_voxels = fixed.as_ref().map(TsdfVolume::voxel_count);
    let counts = adaptive.as_ref().map(LiveAdaptiveTsdf::counts);
    let mesh_start = Instant::now();
    let mesh = if let Some(vol) = fixed {
        let mut mesh = vol.extract_mesh_filtered(min_weight, min_frames, min_component);
        if metric {
            mesh.filter_metric_islands();
        }
        if mesh.vertices.is_empty() && noise == scan_api::NoiseFilter::Classic {
            mesh = vol.extract_mesh(1.0);
        }
        let elapsed = mesh_start.elapsed();
        drop(vol);
        (mesh, elapsed)
    } else {
        let vol = adaptive.ok_or("no backend")?;
        let mut mesh = vol.extract(u32::from(min_frames));
        if metric {
            mesh.filter_metric_islands();
        } else {
            mesh.remove_small_components(min_component.max(1));
        }
        mesh.colors.resize(mesh.vertices.len(), [180, 180, 180]);
        let elapsed = mesh_start.elapsed();
        drop(vol);
        (mesh, elapsed)
    };
    let (mesh, mesh_time) = mesh;
    let mesh_peak = proc_kib("VmHWM:");
    let g = geometry(&mesh, &probes)?;
    let opt_usize = |v: Option<usize>| v.map_or_else(|| "null".into(), |v| v.to_string());
    let opt_float = |v: Option<f64>| v.map_or_else(|| "null".into(), |v| format!("{v:.9}"));
    let mm = counts.map(|_| f64::from(spacing) * 0.5);
    println!("{{\"source\":\"Raw replay stage cache (CPU Raw decode, triangulation and registration)\",\"mode\":\"{}\",\"noise\":\"{noise:?}\",\"evicted\":{evicted},\"detail_records\":{detail_json},\"spacing_mm\":{spacing},\"fine_mm\":{},\"crop_mm\":{},\"input_fingerprint\":\"{:016x}\",\"records_verified\":{records},\"raw_accepted_frames\":{raw_frames},\"raw_accepted_points\":{raw_points},\"selected_frames\":{frames},\"selected_points\":{points},\"selected_timestamp_span_us\":{},\"baseline_rss_kib\":{},\"fusion_rss_kib\":{},\"fusion_peak_rss_kib\":{},\"mesh_peak_rss_kib\":{},\"kernel_s\":{:.9},\"kernel_p95_ms\":{p95:.6},\"kernel_p99_ms\":{p99:.6},\"timestamp_simulated_max_kernel_backlog_ms\":{},\"kernel_frames_per_s\":{:.3},\"cache_read_selection_and_fusion_s\":{:.9},\"mesh_s\":{:.9},\"fixed_voxels\":{},\"adaptive\":{},\"vertices\":{},\"triangles\":{},\"mesh_area_mm2\":{:.9},\"probe_points\":{},\"probes_within_0_25mm\":{},\"probes_within_0_50mm\":{},\"probe_p50_mm\":{},\"probe_p95_mm\":{}}}",
        args[1], opt_float(mm), crop.map_or_else(|| "null".into(), |b| format!("{b:?}")), input_hash.finish(),
        sensor_times.map_or(0, |(lo, hi)| hi.saturating_sub(lo)),
        opt_usize(baseline_rss), opt_usize(fusion_rss), opt_usize(fusion_peak), opt_usize(mesh_peak),
        fusion.as_secs_f64(), opt_float(backlog), frames as f64 / fusion.as_secs_f64(), replay.as_secs_f64(), mesh_time.as_secs_f64(),
        opt_usize(fixed_voxels), counts.map_or_else(|| "null".into(), |c| format!("{{\"max_roots\":{max_roots},\"max_samples\":{max_samples},\"roots\":{},\"coarse_leaves\":{},\"fine_leaves\":{},\"max_fine_leaves\":{},\"frames_with_fine_leaves\":{},\"first_fine_frame_id\":{},\"samples\":{},\"cached_points\":{},\"retained_points\":{retained},\"redundant_points\":{redundant},\"capacity_limited_frames\":{capped},\"sample_updates\":{updates},\"replayed_updates\":{replays}}}", c.roots,c.coarse_leaves,c.fine_leaves, refinement.max_fine_leaves, refinement.frames_with_fine_leaves, refinement.first_fine_frame_id.map_or_else(|| "null".into(), |id| id.to_string()), c.samples,c.cached_points)),
        mesh.vertices.len(), mesh.indices.len(), g.area_mm2, probes.len(), g.within_025, g.within_050, opt_float(g.p50), opt_float(g.p95));
    Ok(())
}

fn main() {
    if let Err(e) = run(&std::env::args().skip(1).collect::<Vec<_>>()) {
        eprintln!("p3-live-fusion-replay: {e}");
        std::process::exit(1);
    }
}
