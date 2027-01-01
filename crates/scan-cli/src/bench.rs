//! Cross-device hardware & compute benchmark suite (`bench-v1` JSON schema).
//!
//! Tier 1 (`bench compute`): deterministic synthetic workloads requiring no scanner hardware.
//! `bench compare`: side-by-side comparison of two `bench-v1` JSON reports.

use std::fs;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use scan_compute::compute::{
    CpuMarkerDetector, CpuStripeExtractor, MarkerConfig, MarkerDetector, StripeConfig,
    StripeExtractor, StripeOrientation, VulkanMarkerDetector, VulkanStripeExtractor,
};
use scan_compute::gpu::{DeviceChoice, DeviceInfo};
use scan_geom::SmoothStrength;
use scan_slam::{Pose3, TsdfVolume};
use serde_json::{Value, json};

pub const SCHEMA_VERSION: &str = "bench-v1";
const WORKLOAD_ID: &str = "compute-v1";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BackendSelection {
    Auto,
    Vulkan,
    Cpu,
    All,
}

#[derive(Debug, Clone)]
struct StageStats {
    name: String,
    backend: String,
    device: String,
    unit: String,
    iters: usize,
    p50_ms: f64,
    p95_ms: f64,
    p99_ms: f64,
    min_ms: f64,
    mean_ms: f64,
    throughput_per_sec: f64,
    items_per_iter: u64,
}

impl StageStats {
    fn to_json(&self) -> Value {
        json!({
            "name": self.name,
            "backend": self.backend,
            "device": self.device,
            "unit": self.unit,
            "iters": self.iters,
            "p50_ms": round3(self.p50_ms),
            "p95_ms": round3(self.p95_ms),
            "p99_ms": round3(self.p99_ms),
            "min_ms": round3(self.min_ms),
            "mean_ms": round3(self.mean_ms),
            "throughput_per_sec": round2(self.throughput_per_sec),
            "items_per_iter": self.items_per_iter,
        })
    }
}

fn round2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn percentile(sorted: &[f64], p: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let idx = ((sorted.len() - 1) as f64 * p).round() as usize;
    sorted[idx.min(sorted.len() - 1)]
}

#[allow(clippy::too_many_arguments)]
fn time_stage(
    name: &str,
    backend: &str,
    device: &str,
    unit: &str,
    items_per_iter: u64,
    warmup: usize,
    iters: usize,
    mut f: impl FnMut() -> Result<(), String>,
) -> Result<StageStats, String> {
    for _ in 0..warmup {
        f()?;
    }
    let mut samples = Vec::with_capacity(iters.max(1));
    for _ in 0..iters.max(1) {
        let start = Instant::now();
        f()?;
        samples.push(start.elapsed().as_secs_f64() * 1000.0);
    }
    samples.sort_by(f64::total_cmp);
    let mean_ms = samples.iter().sum::<f64>() / samples.len() as f64;
    let p50_ms = percentile(&samples, 0.50);
    let p95_ms = percentile(&samples, 0.95);
    let p99_ms = percentile(&samples, 0.99);
    let min_ms = samples[0];
    let throughput_per_sec = if p50_ms > 0.0 {
        (items_per_iter as f64) * 1000.0 / p50_ms
    } else {
        0.0
    };
    Ok(StageStats {
        name: name.to_owned(),
        backend: backend.to_owned(),
        device: device.to_owned(),
        unit: unit.to_owned(),
        iters: samples.len(),
        p50_ms,
        p95_ms,
        p99_ms,
        min_ms,
        mean_ms,
        throughput_per_sec,
        items_per_iter,
    })
}

fn read_cpu_model() -> String {
    fs::read_to_string("/proc/cpuinfo")
        .ok()
        .and_then(|s| {
            s.lines()
                .find_map(|l| l.strip_prefix("model name")?.split_once(':').map(|(_, v)| v.trim().to_owned()))
        })
        .unwrap_or_else(|| "unknown".to_owned())
}

fn read_ram_mib() -> u64 {
    fs::read_to_string("/proc/meminfo")
        .ok()
        .and_then(|s| {
            s.lines().find_map(|l| {
                l.strip_prefix("MemTotal:")?
                    .split_whitespace()
                    .next()?
                    .parse::<u64>()
                    .ok()
            })
        })
        .map_or(0, |kib| kib / 1024)
}

fn read_peak_rss_mib() -> f64 {
    fs::read_to_string("/proc/self/status")
        .ok()
        .and_then(|s| {
            s.lines().find_map(|l| {
                l.strip_prefix("VmHWM:")?
                    .split_whitespace()
                    .next()?
                    .parse::<u64>()
                    .ok()
            })
        })
        .map_or(0.0, |kib| round2(kib as f64 / 1024.0))
}

fn read_os_name() -> String {
    fs::read_to_string("/etc/os-release")
        .ok()
        .and_then(|s| {
            s.lines().find_map(|l| {
                let v = l.strip_prefix("PRETTY_NAME=")?;
                Some(v.trim_matches('"').to_owned())
            })
        })
        .unwrap_or_else(|| std::env::consts::OS.to_owned())
}

fn read_kernel_release() -> String {
    fs::read_to_string("/proc/sys/kernel/osrelease")
        .ok()
        .map(|s| s.trim().to_owned())
        .unwrap_or_else(|| "unknown".to_owned())
}

fn is_mobile_host() -> bool {
    fs::read_to_string("/sys/class/dmi/id/chassis_type")
        .is_ok_and(|s| matches!(s.trim(), "8" | "9" | "10" | "14" | "30" | "31" | "32"))
        || std::path::Path::new("/sys/class/power_supply/BAT0").exists()
}

fn collect_host_info(gpus: &[DeviceInfo]) -> Value {
    let threads = std::thread::available_parallelism().map_or(0, usize::from);
    let gpu_list: Vec<Value> = gpus
        .iter()
        .enumerate()
        .map(|(idx, g)| {
            let (vendor, device) = match g.choice {
                DeviceChoice::Adapter { vendor, device } => {
                    (format!("0x{vendor:04x}"), format!("0x{device:04x}"))
                }
                _ => ("0x0000".into(), "0x0000".into()),
            };
            json!({
                "index": idx,
                "name": g.name,
                "driver": g.driver,
                "vendor_id": vendor,
                "device_id": device,
            })
        })
        .collect();
    json!({
        "arch": std::env::consts::ARCH,
        "os": read_os_name(),
        "kernel": read_kernel_release(),
        "cpu": read_cpu_model(),
        "threads": threads,
        "ram_mib": read_ram_mib(),
        "mobile": is_mobile_host(),
        "vulkan_gpus": gpu_list,
    })
}

/// Deterministic 7-line blue-laser stereo pair (1920x1200 x 2).
fn make_synthetic_stripe_pair() -> [Vec<u8>; 2] {
    let mut pair = [vec![5u8; 1920 * 1200], vec![5u8; 1920 * 1200]];
    for (eye, image) in pair.iter_mut().enumerate() {
        for (y, row) in image.as_chunks_mut::<1920>().0.iter_mut().enumerate() {
            for i in 0..7 {
                let x = 160 + i * 245 + y / 16 - eye * 54;
                row[x - 2..=x + 2].copy_from_slice(&[50, 130, 220, 130, 50]);
            }
        }
    }
    pair
}

/// Deterministic 16-marker retro-reflective stereo pair (1920x1200 x 2).
fn make_synthetic_marker_pair() -> [Vec<u8>; 2] {
    let mut pair = [vec![12u8; 1920 * 1200], vec![12u8; 1920 * 1200]];
    let r2_outer = 144i32; // radius 12 px
    let r2_inner = 36i32; // bright core radius 6 px
    for (eye, image) in pair.iter_mut().enumerate() {
        let shift = (eye as i32) * 48;
        for gy in 0..4 {
            for gx in 0..4 {
                let cx = 280 + gx * 420 - shift + (gy % 2) * 35;
                let cy = 180 + gy * 280 + (gx % 2) * 25;
                for dy in -12..=12 {
                    let y = (cy + dy) as usize;
                    let row = &mut image[y * 1920..(y + 1) * 1920];
                    for dx in -12..=12 {
                        let d2 = dx * dx + dy * dy;
                        if d2 <= r2_outer {
                            let x = (cx + dx) as usize;
                            row[x] = if d2 <= r2_inner { 248 } else { 210 };
                        }
                    }
                }
            }
        }
    }
    pair
}

/// Deterministic 25k-point curved surface patch in mm for TSDF integration & meshing.
fn make_synthetic_surface_frame() -> (Vec<[f64; 3]>, Vec<[f64; 3]>) {
    let nx = 160usize;
    let ny = 160usize;
    let mut pts = Vec::with_capacity(nx * ny);
    let mut norms = Vec::with_capacity(nx * ny);
    for iy in 0..ny {
        let y = (iy as f64 - 80.0) * 0.5;
        for ix in 0..nx {
            let x = (ix as f64 - 80.0) * 0.5;
            let z = 300.0 + 4.0 * (x * 0.08).sin() * (y * 0.08).cos();
            let dzdx = 4.0 * 0.08 * (x * 0.08).cos() * (y * 0.08).cos();
            let dzdy = -4.0 * 0.08 * (x * 0.08).sin() * (y * 0.08).sin();
            let len = (dzdx * dzdx + dzdy * dzdy + 1.0).sqrt();
            pts.push([x, y, z]);
            norms.push([dzdx / len, dzdy / len, -1.0 / len]);
        }
    }
    (pts, norms)
}

fn validate_stripes(rows_pair: &[Vec<Vec<scan_cal::triangulate::VerticalStripePeak>>; 2]) -> Result<(), String> {
    for (eye, rows) in rows_pair.iter().enumerate() {
        if rows.len() != 300
            || rows.iter().enumerate().any(|(r, line)| {
                line.len() != 7
                    || line.iter().enumerate().any(|(i, p)| {
                        let x = (160 + i * 245 + r / 4 - eye * 54) as f64;
                        p.row != r as u32 * 4
                            || !p.subpixel_col.is_finite()
                            || (p.subpixel_col - x).abs() > 0.6
                    })
            })
        {
            return Err(format!("Stripe extraction validation failed on eye {eye}"));
        }
    }
    Ok(())
}

fn run_compute_suite(
    backend: BackendSelection,
    gpu_index: Option<usize>,
    warmup: usize,
    iters: usize,
) -> Result<Value, String> {
    let gpus = scan_compute::gpu::devices();
    let host = collect_host_info(&gpus);
    let cpu_name = read_cpu_model();

    let vulkan_choice = match gpu_index {
        Some(idx) => gpus
            .get(idx)
            .map(|g| g.choice.clone())
            .ok_or_else(|| format!("GPU index {idx} out of range (found {} Vulkan GPUs)", gpus.len()))?,
        None => DeviceChoice::Auto,
    };

    let want_cpu = matches!(backend, BackendSelection::Cpu | BackendSelection::All);
    let want_vulkan = matches!(
        backend,
        BackendSelection::Vulkan | BackendSelection::Auto | BackendSelection::All
    );

    let mut vulkan_note: Option<String> = None;
    let vulkan_ctx = if want_vulkan {
        match scan_compute::gpu::open_device(&vulkan_choice) {
            Ok(Some((ctx, info))) => Some((Arc::new(ctx), info)),
            Ok(None) => None,
            Err(e) => {
                if backend == BackendSelection::Vulkan {
                    return Err(format!("Vulkan requested but unavailable: {e}"));
                }
                vulkan_note = Some(e);
                None
            }
        }
    } else {
        None
    };

    let run_cpu_compute = want_cpu || (backend == BackendSelection::Auto && vulkan_ctx.is_none());

    let stripe_pair = make_synthetic_stripe_pair();
    let stripe_cfg = StripeConfig::default();
    let marker_pair = make_synthetic_marker_pair();
    let marker_cfg = MarkerConfig::default();
    let (surf_pts, surf_norms) = make_synthetic_surface_frame();

    let mut stages = Vec::new();

    if run_cpu_compute {
        let ext = CpuStripeExtractor;
        let check = ext.extract_stereo(&stripe_pair[0], &stripe_pair[1], 1920, 1200, &stripe_cfg)?;
        validate_stripes(&check)?;
        stages.push(time_stage(
            "stripe_extract_1920x1200",
            "cpu",
            &cpu_name,
            "stereo_pairs/s",
            1,
            warmup,
            iters,
            || {
                let res = ext.extract_stereo(&stripe_pair[0], &stripe_pair[1], 1920, 1200, &stripe_cfg)?;
                std::hint::black_box(res);
                Ok(())
            },
        )?);

        let det = CpuMarkerDetector;
        let blobs = det.detect_blobs(
            &marker_pair[0],
            1920,
            1200,
            None,
            &marker_cfg,
            StripeOrientation::Vertical,
        );
        if blobs.len() < 12 {
            return Err(format!(
                "CPU marker detector validation failed: expected >=12 blobs, got {}",
                blobs.len()
            ));
        }
        stages.push(time_stage(
            "marker_detect_1920x1200",
            "cpu",
            &cpu_name,
            "stereo_pairs/s",
            1,
            warmup,
            iters,
            || {
                let b0 = det.detect_blobs(
                    &marker_pair[0],
                    1920,
                    1200,
                    None,
                    &marker_cfg,
                    StripeOrientation::Vertical,
                );
                let b1 = det.detect_blobs(
                    &marker_pair[1],
                    1920,
                    1200,
                    None,
                    &marker_cfg,
                    StripeOrientation::Vertical,
                );
                std::hint::black_box((b0, b1));
                Ok(())
            },
        )?);
    }

    if let Some((ctx, info)) = &vulkan_ctx {
        let gpu_label = format!("{} ({})", info.name, info.driver);
        let ext = VulkanStripeExtractor::new(Arc::clone(ctx));
        let check = ext.extract_stereo(&stripe_pair[0], &stripe_pair[1], 1920, 1200, &stripe_cfg)?;
        validate_stripes(&check)?;
        stages.push(time_stage(
            "stripe_extract_1920x1200",
            "vulkan",
            &gpu_label,
            "stereo_pairs/s",
            1,
            warmup,
            iters,
            || {
                let res = ext.extract_stereo(&stripe_pair[0], &stripe_pair[1], 1920, 1200, &stripe_cfg)?;
                std::hint::black_box(res);
                Ok(())
            },
        )?);

        let det = VulkanMarkerDetector::new(Arc::clone(ctx));
        let blobs = det.detect_blobs(
            &marker_pair[0],
            1920,
            1200,
            None,
            &marker_cfg,
            StripeOrientation::Vertical,
        );
        if blobs.len() < 12 {
            return Err(format!(
                "Vulkan marker detector validation failed: expected >=12 blobs, got {}",
                blobs.len()
            ));
        }
        stages.push(time_stage(
            "marker_detect_1920x1200",
            "vulkan",
            &gpu_label,
            "stereo_pairs/s",
            1,
            warmup,
            iters,
            || {
                let b0 = det.detect_blobs(
                    &marker_pair[0],
                    1920,
                    1200,
                    None,
                    &marker_cfg,
                    StripeOrientation::Vertical,
                );
                let b1 = det.detect_blobs(
                    &marker_pair[1],
                    1920,
                    1200,
                    None,
                    &marker_cfg,
                    StripeOrientation::Vertical,
                );
                std::hint::black_box((b0, b1));
                Ok(())
            },
        )?);
    }

    // TSDF integration (25.6k oriented points per frame, 0.5 mm voxels)
    let pose = Pose3::identity();
    let tsdf_iters = iters.clamp(1, 15);
    let tsdf_warmup = warmup.min(2);
    let mut last_vol = TsdfVolume::new(0.5);
    stages.push(time_stage(
        "tsdf_integrate_0.5mm",
        "cpu",
        &cpu_name,
        "frames/s",
        1,
        tsdf_warmup,
        tsdf_iters,
        || {
            let mut vol = TsdfVolume::new(0.5);
            vol.integrate_points(&surf_pts, &surf_norms, None, &pose);
            last_vol = vol;
            Ok(())
        },
    )?);

    // TSDF surface extraction
    let mut mesh = last_vol.extract_mesh(0.5);
    if mesh.indices.is_empty() {
        return Err("TSDF extraction validation failed: empty mesh".into());
    }
    let mesh_tris = mesh.indices.len() as u64;
    stages.push(time_stage(
        "tsdf_extract_0.5mm",
        "cpu",
        &cpu_name,
        "extracts/s",
        1,
        tsdf_warmup,
        tsdf_iters,
        || {
            let m = last_vol.extract_mesh(0.5);
            std::hint::black_box(m.indices.len());
            mesh = m;
            Ok(())
        },
    )?);

    // C++20 Taubin smoothing
    let base_verts = mesh.vertices.clone();
    let indices = mesh.indices.clone();
    stages.push(time_stage(
        "geom_taubin_smooth_medium",
        "cpp",
        &cpu_name,
        "tris/s",
        mesh_tris,
        tsdf_warmup,
        tsdf_iters,
        || {
            let mut verts = base_verts.clone();
            scan_geom::taubin_smooth_preset(&mut verts, &indices, SmoothStrength::Medium);
            std::hint::black_box(verts);
            Ok(())
        },
    )?);

    let ts = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());

    Ok(json!({
        "schema_version": SCHEMA_VERSION,
        "tier": "compute",
        "workload_id": WORKLOAD_ID,
        "timestamp_utc": ts,
        "package_version": env!("CARGO_PKG_VERSION"),
        "build_profile": if cfg!(debug_assertions) { "debug" } else { "release" },
        "host": host,
        "peak_rss_mib": read_peak_rss_mib(),
        "vulkan_note": vulkan_note,
        "stages": stages.iter().map(StageStats::to_json).collect::<Vec<_>>(),
    }))
}

fn print_compute_table(report: &Value) {
    let host = &report["host"];
    println!(
        "Open3DScan Benchmark ({} / {} / {})",
        report["schema_version"].as_str().unwrap_or("?"),
        report["workload_id"].as_str().unwrap_or("?"),
        report["build_profile"].as_str().unwrap_or("?"),
    );
    println!(
        "Host: {} ({} threads, {} MiB RAM, {})",
        host["cpu"].as_str().unwrap_or("?"),
        host["threads"].as_u64().unwrap_or(0),
        host["ram_mib"].as_u64().unwrap_or(0),
        host["os"].as_str().unwrap_or("?"),
    );
    if let Some(note) = report["vulkan_note"].as_str() {
        println!("Vulkan: unavailable ({note})");
    }
    println!(
        "\n{:<28} {:<8} {:>9} {:>9} {:>9} {:>12}  Device",
        "Stage", "Backend", "p50 (ms)", "p95 (ms)", "p99 (ms)", "Throughput"
    );
    println!("{}", "-".repeat(98));
    if let Some(stages) = report["stages"].as_array() {
        for s in stages {
            println!(
                "{:<28} {:<8} {:>9.2} {:>9.2} {:>9.2} {:>10.1} {}  {}",
                s["name"].as_str().unwrap_or("?"),
                s["backend"].as_str().unwrap_or("?"),
                s["p50_ms"].as_f64().unwrap_or(0.0),
                s["p95_ms"].as_f64().unwrap_or(0.0),
                s["p99_ms"].as_f64().unwrap_or(0.0),
                s["throughput_per_sec"].as_f64().unwrap_or(0.0),
                s["unit"].as_str().unwrap_or(""),
                s["device"].as_str().unwrap_or(""),
            );
        }
    }
    println!(
        "\nPeak RSS: {:.1} MiB",
        report["peak_rss_mib"].as_f64().unwrap_or(0.0)
    );
}

pub(crate) fn raw_report(fingerprint: u64, pairs: usize, rejected: usize, unpaired: usize,
    stages: Vec<Value>, lines: Value) -> Value {
    json!({
        "schema_version": SCHEMA_VERSION, "tier":"raw",
        "workload_id":format!("raw-stereo-v1-{fingerprint:016x}-{pairs}"),
        "package_version":env!("CARGO_PKG_VERSION"),
        "build_profile":if cfg!(debug_assertions) {"debug"} else {"release"},
        "host":collect_host_info(&[]), "pairs":pairs, "rejected":rejected,
        "unpaired":unpaired, "stages": stages, "profile_v3_vs_lines_v2": lines,
        "scope":"camera Z differences by unique sheet/row, not nominal error; pre-fusion CPU only"
    })
}

fn compare_reports(base: &Value, target: &Value) -> Result<String, String> {
    if (base["tier"] == "raw" || target["tier"] == "raw") &&
        (base["tier"] != target["tier"] || base["workload_id"] != target["workload_id"] || !base["workload_id"].is_string()) {
        return Err("Different RAW workload; compare the same recording".into());
    }
    if base["schema_version"].as_str() != Some(SCHEMA_VERSION)
        || target["schema_version"].as_str() != Some(SCHEMA_VERSION)
    {
        return Err(format!(
            "Unsupported schema_version (expected '{SCHEMA_VERSION}')"
        ));
    }
    let mut out = String::new();
    out.push_str(&format!(
        "Base:   {} | {} | {}\n",
        base["host"]["cpu"].as_str().unwrap_or("?"),
        base["build_profile"].as_str().unwrap_or("?"),
        base["workload_id"].as_str().unwrap_or("?"),
    ));
    out.push_str(&format!(
        "Target: {} | {} | {}\n\n",
        target["host"]["cpu"].as_str().unwrap_or("?"),
        target["build_profile"].as_str().unwrap_or("?"),
        target["workload_id"].as_str().unwrap_or("?"),
    ));
    out.push_str(&format!(
        "{:<28} {:<8} {:>10} {:>10} {:>9} {:>9}\n",
        "Stage", "Backend", "Base p50", "Tgt p50", "Delta %", "Speedup"
    ));
    out.push_str(&format!("{}\n", "-".repeat(80)));

    let base_stages = base["stages"].as_array().ok_or("Base report missing stages")?;
    let tgt_stages = target["stages"].as_array().ok_or("Target report missing stages")?;

    let mut matched = 0usize;
    for b in base_stages {
        let name = b["name"].as_str().unwrap_or("");
        let backend = b["backend"].as_str().unwrap_or("");
        if let Some(t) = tgt_stages
            .iter()
            .find(|s| s["name"].as_str() == Some(name) && s["backend"].as_str() == Some(backend))
        {
            let bp = b["p50_ms"].as_f64().unwrap_or(0.0);
            let tp = t["p50_ms"].as_f64().unwrap_or(0.0);
            let delta_pct = if bp > 0.0 { (tp - bp) / bp * 100.0 } else { 0.0 };
            let speedup = if tp > 0.0 { bp / tp } else { 0.0 };
            out.push_str(&format!(
                "{:<28} {:<8} {:>8.2}ms {:>8.2}ms {:>+8.1}% {:>8.2}x\n",
                name, backend, bp, tp, delta_pct, speedup
            ));
            matched += 1;
        }
    }
    if matched == 0 {
        out.push_str("(no matching stage+backend pairs found)\n");
    }
    Ok(out)
}

fn print_bench_usage() {
    eprintln!(
        "Usage:\n\
         \x20 scan-cli bench compute [--backend auto|vulkan|cpu|all] [--gpu INDEX] [--iters N] [--warmup N] [--out FILE.json]\n\
         \x20 scan-cli bench raw <INPUT.raptor-raw> <NEW.json>\n\
         \x20 scan-cli bench compare <BASE.json> <TARGET.json>"
    );
}

pub fn cmd_bench(args: &[String]) -> Result<(), String> {
    let Some(sub) = args.first().map(String::as_str) else {
        print_bench_usage();
        return Ok(());
    };
    match sub {
        "raw" => {
            let [_, input, report] = args else { return Err("bench raw <INPUT.raptor-raw> <NEW.json>".into()); };
            if input == report || std::path::Path::new(report).exists() {
                return Err("Report must be a distinct new file".into());
            }
            crate::recording::process_raw_benchmark(input, report)
        }
        "compute" => {
            let mut backend = BackendSelection::All;
            let mut gpu_index: Option<usize> = None;
            let mut iters: usize = 15;
            let mut warmup: usize = 3;
            let mut out_path: Option<PathBuf> = None;

            let mut i = 1;
            while i < args.len() {
                match args[i].as_str() {
                    "--backend" => {
                        i += 1;
                        let val = args.get(i).ok_or("--backend requires a value")?;
                        backend = match val.as_str() {
                            "auto" => BackendSelection::Auto,
                            "vulkan" => BackendSelection::Vulkan,
                            "cpu" => BackendSelection::Cpu,
                            "all" => BackendSelection::All,
                            other => {
                                return Err(format!(
                                    "Unknown backend '{other}' (expected auto, vulkan, cpu, all)"
                                ));
                            }
                        };
                    }
                    "--gpu" => {
                        i += 1;
                        let val = args.get(i).ok_or("--gpu requires an adapter index")?;
                        gpu_index = Some(
                            val.parse::<usize>()
                                .map_err(|_| format!("Invalid --gpu index '{val}'"))?,
                        );
                    }
                    "--iters" => {
                        i += 1;
                        let val = args.get(i).ok_or("--iters requires a positive integer")?;
                        iters = val
                            .parse::<usize>()
                            .ok()
                            .filter(|&n| n >= 1)
                            .ok_or_else(|| format!("Invalid --iters '{val}'"))?;
                    }
                    "--warmup" => {
                        i += 1;
                        let val = args.get(i).ok_or("--warmup requires an integer")?;
                        warmup = val
                            .parse::<usize>()
                            .map_err(|_| format!("Invalid --warmup '{val}'"))?;
                    }
                    "--out" => {
                        i += 1;
                        let val = args.get(i).ok_or("--out requires a file path")?;
                        out_path = Some(PathBuf::from(val));
                    }
                    "-h" | "--help" => {
                        print_bench_usage();
                        return Ok(());
                    }
                    other => return Err(format!("Unknown option '{other}'")),
                }
                i += 1;
            }

            let report = run_compute_suite(backend, gpu_index, warmup, iters)?;
            print_compute_table(&report);
            if let Some(path) = out_path {
                let pretty = serde_json::to_string_pretty(&report)
                    .map_err(|e| format!("Serialize benchmark report failed: {e}"))?;
                fs::write(&path, format!("{pretty}\n"))
                    .map_err(|e| format!("Write {} failed: {e}", path.display()))?;
                println!("Wrote report: {}", path.display());
            }
            Ok(())
        }
        "compare" => {
            if args.len() != 3 {
                return Err("Usage: scan-cli bench compare <BASE.json> <TARGET.json>".into());
            }
            let base_raw = fs::read_to_string(&args[1])
                .map_err(|e| format!("Read {} failed: {e}", args[1]))?;
            let tgt_raw = fs::read_to_string(&args[2])
                .map_err(|e| format!("Read {} failed: {e}", args[2]))?;
            let base: Value = serde_json::from_str(&base_raw)
                .map_err(|e| format!("Parse {} failed: {e}", args[1]))?;
            let tgt: Value = serde_json::from_str(&tgt_raw)
                .map_err(|e| format!("Parse {} failed: {e}", args[2]))?;
            print!("{}", compare_reports(&base, &tgt)?);
            Ok(())
        }
        "-h" | "--help" | "help" => {
            print_bench_usage();
            Ok(())
        }
        other => Err(format!("Unknown bench subcommand '{other}'")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn raw_requires_new_report_and_matching_input() {
        let error = cmd_bench(&["raw".into(), "x".into(), "x".into()]).unwrap_err();
        assert!(error.contains("distinct"), "{error}");
        let a = json!({"schema_version":"bench-v1", "tier":"raw", "workload_id":"a", "stages":[]});
        let mut b = a.clone();
        b["workload_id"] = json!("b");
        assert!(compare_reports(&a, &b).unwrap_err().contains("workload"));
    }

    #[test]
    fn percentile_computes_expected_quantiles() {
        let data = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0];
        assert!((percentile(&data, 0.50) - 6.0).abs() < 1e-6 || (percentile(&data, 0.50) - 5.0).abs() < 1e-6);
        assert_eq!(percentile(&data, 0.0), 1.0);
        assert_eq!(percentile(&data, 1.0), 10.0);
    }

    #[test]
    fn cpu_compute_benchmark_smoke_and_compare() {
        let report = run_compute_suite(BackendSelection::Cpu, None, 0, 1).unwrap();
        assert_eq!(report["schema_version"].as_str(), Some(SCHEMA_VERSION));
        let stages = report["stages"].as_array().unwrap();
        assert_eq!(stages.len(), 5);
        for s in stages {
            assert!(s["p50_ms"].as_f64().unwrap() >= 0.0);
        }
        let table = compare_reports(&report, &report).unwrap();
        assert!(table.contains("stripe_extract_1920x1200"));
        assert!(table.contains("1.00x"));
    }
}
