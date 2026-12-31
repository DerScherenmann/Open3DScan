//! Offline diagnostic only. One complete seven-line Derived archive, all observations or a spherical
//! measurement selection in archived world coordinates, no project edits or RAW decoding.
//! Run with --help. The selection is not a mesh clip: splats extend beyond the sphere.
use scan_api::ultra_minimum_um as minimum_um;
use scan_io::derived::{DerivedReader, DerivedRecord, Registration};
use scan_slam::{
    Pose3,
    math::{cross, dot, norm, normalize, sub},
    replay_normals::ReplayNormals,
    tsdf::{CHUNK_SIZE, FusionWeighting, TsdfMesh, TsdfVolume, parallel_worker_count},
};
use sha2::{Digest, Sha256};
use std::{
    collections::HashSet,
    fs::{self, File},
    io::{BufReader, BufWriter, Write},
    path::Path,
};
#[cfg(test)]
#[path = "ultra_detail/tests.rs"]
mod tests;
#[path = "ultra_detail/placement.rs"]
mod placement;
#[path = "ultra_detail/two_level.rs"]
mod two_level;
type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;
type Point = [f64; 3];
const USAGE:&str="ultra_detail --ultra INPUT.raptor-derv (--whole | --roi-mm X Y Z R) --voxel-um H --radius-mm T --budget-mib M NEW.obj [--omit-zero-area] [--holdout-from=SEQ] [--diverse-normals] [--native-cut=LEVEL,PASSES]
Optional --ray-radius-mm=R: when normal equals view ray use R in 0.05..T instead of T.
Alternative --plane-radius-mm=R: scale R..T by plane-fit support, no diverse retry.
Optional --stripe-fallback: constrain unsupported normals by same-frame lines; fixed or plane radius only.
Optional --stripe-area: compensate projected line footprint up to T; requires --stripe-fallback and --plane-radius-mm.
Optional --table-trial=FILE: apply explicit recording-bound rigid deltas from scanspray_level.py (whole only, no holdout).
Optional --two-level-frames=N: ROI only, refine 2h cells with points from N distinct frames to h.
Surface Nets by default; optional --tangent-placement for planar interiors only, no filling.
Optional --second-huber-mm=D: frozen TSDF reference, D >= 0.000001 mm, default normals and fixed radius only.
Optional --dual-contouring: use QEF placement instead of Surface Nets on the same TSDF.
Optional --band-voxels=B: normal band 1..8 voxels (default 3; frozen second pass requires 3).
Optional --soft-half-voxels=H: half weight at H voxels (0.5..B, fixed radius, single pass).
Alternative --radial-half-voxels=H: use full point distance instead of normal distance.
Alternative --supported-half-voxels=H: radial at zero plane support, uniform at full support.
Alternative --stripe-ellipse: expand only along projected view, with the same prerequisites and cap.
Optional diagnostic cut: Open3DScan TSDF quality 0..1, 0..32 face diffusion passes. Can remove surface; no island removal. Not a CrealityScan score.
Laser v3 only; world sphere R > 0; H 20..1000 µm subject to original extent and RAM; tangent T 0.05..1 mm (<=8h); budget for additional memory. No Fast/NIR. Experimental open mesh, no certified detail.";
fn main() -> Result<()> {
    let args = std::env::args().skip(1).collect::<Vec<_>>();
    if args == ["--help"] {
        println!("{USAGE}");
        return Ok(());
    }
    run(args)
}
fn pose(m: [f32; 12]) -> Result<Pose3> {
    let a = m.map(f64::from);
    let r: [Point; 3] = std::array::from_fn(|i| [a[i], a[i + 3], a[i + 6]]);
    if !a.iter().all(|v| v.is_finite())
        || (dot(cross(r[0], r[1]), r[2]) - 1.).abs() > 1e-4
        || (0..3).any(|i| (0..3).any(|j| (dot(r[i], r[j]) - f64::from(i == j)).abs() > 1e-4))
    {
        return Err("invalid recorded pose".into());
    }
    Ok(Pose3 {
        r,
        t: [a[9], a[10], a[11]],
    })
}
fn digest(path: &str) -> Result<String> {
    let mut hash = Sha256::new();
    std::io::copy(&mut File::open(path)?, &mut hash)?;
    Ok(format!("{:x}", hash.finalize()))
}
fn kib(file: &str, key: &str) -> Result<u64> {
    let text = fs::read_to_string(file)?;
    let n = text
        .lines()
        .find_map(|s| s.strip_prefix(key))
        .and_then(|s| s.split_whitespace().next())
        .ok_or("missing Linux memory counters")?;
    Ok(n.parse::<u64>()?.checked_mul(1024).ok_or("RAM overflow")?)
}
const MIB: u64 = 1 << 20;
const LIMIT: &str = "memory budget exceeded; reduce ROI or increase voxel size";
struct Budget {
    ram: u64,
    limit: u64,
    baseline: u64,
    workers: usize,
}
impl Budget {
    fn new(mib: u64) -> Result<Self> {
        let mut ram = kib("/proc/meminfo", "MemAvailable:")?;
        if let Ok(max) = fs::read_to_string("/sys/fs/cgroup/memory.max")
            && max.trim() != "max"
        {
            ram = ram.min(
                max.trim().parse::<u64>()?.saturating_sub(
                    fs::read_to_string("/sys/fs/cgroup/memory.current")?
                        .trim()
                        .parse()?,
                ),
            );
        }
        let limits = fs::read_to_string("/proc/self/limits")?;
        if let Some(value) = limits
            .lines()
            .find_map(|s| s.strip_prefix("Max address space"))
            .and_then(|s| s.split_whitespace().next())
            && value != "unlimited"
        {
            ram = ram.min(
                value
                    .parse::<u64>()?
                    .saturating_sub(kib("/proc/self/status", "VmSize:")?),
            );
        }
        let limit = mib.checked_mul(MIB).ok_or(LIMIT)?.min(ram / 10 * 7);
        eprintln!(
            "available_bytes={ram} decimal_GB={:.3} budget_bytes={limit}",
            ram as f64 / 1e9
        );
        Ok(Self {
            ram,
            limit,
            workers: parallel_worker_count(),
            baseline: kib("/proc/self/status", "VmRSS:")?,
        })
    }
    fn monitor(&self) -> Result<()> {
        if kib("/proc/self/status", "VmHWM:")?.saturating_sub(self.baseline) > self.limit {
            return Err(LIMIT.into());
        }
        Ok(())
    }
    // Reserve the bounded Derived decoder, thread stacks, frame buffers, normal tree,
    // dry index and a conservative 1 KiB/cell envelope for chunks + dual mesh scratch.
    fn mesh_plan(&self, chunk_bytes: usize, populated: usize) -> Result<u64> {
        let bytes =
            self.plan(0, 0, 0)? as u128 + 2 * chunk_bytes as u128 + 1024 * populated as u128;
        if bytes > self.limit as u128 {
            return Err(LIMIT.into());
        }
        Ok(bytes as u64)
    }
    fn plan(&self, frames: u64, points: u64, blocks: usize) -> Result<u64> {
        let bytes = (128 + 3 * self.workers as u128) * MIB as u128
            + frames as u128 * 512
            + points as u128 * 256
            // Storage including chunk metadata. Mesh work is checked separately
            // on populated voxels, not every cell in the padded dry-run bounds.
            + blocks as u128 * (CHUNK_SIZE as u128).pow(3) * 64;
        if bytes > self.limit as u128 {
            return Err(LIMIT.into());
        }
        Ok(bytes as u64)
    }
}
struct Frame {
    seq: usize,
    points: Vec<Point>,
    rays: Vec<Point>,
}
fn in_training(seq: u32, holdout: Option<u32>) -> bool {
    holdout.is_none_or(|cut| seq < cut)
}
fn local_radius(normal: Point, ray: Point, tangent: f32, radius: f32) -> Result<f32> {
    if !(0.05..=tangent).contains(&radius) {
        return Err(USAGE.into());
    }
    Ok(if normal == ray { radius } else { tangent })
}
fn incidence(normal: Point, ray: Point) -> f64 {
    let cosine = dot(normal, ray).abs() / (dot(normal, normal) * dot(ray, ray)).sqrt();
    cosine.clamp(0.5, 1.)
}
fn stripe_radius(normal: Point, ray: Point, min: f32, cap: f32) -> f32 {
    (min / incidence(normal, ray).sqrt() as f32).min(cap)
}
fn table_rows(text: &str, hash: &str) -> Result<std::collections::HashMap<u32, Pose3>> {
    let mut lines = text.lines();
    if lines.next() != Some(hash) {
        return Err("table trial: wrong recording".into());
    }
    let mut rows = std::collections::HashMap::new();
    for line in lines {
        let mut fields = line.split_whitespace();
        let seq = fields.next().ok_or("missing sequence")?.parse()?;
        let mut values = [0.; 12];
        for value in &mut values {
            *value = fields.next().ok_or("missing transform")?.parse()?;
        }
        let delta = pose(values)?;
        if fields.next().is_some()
            || norm(delta.t) > 5.
            || (0..3).any(|i| delta.r[i][i] < 0.9998)
            || rows.len() >= 20000
            || rows.insert(seq, delta).is_some()
        {
            return Err("invalid or duplicate table trial row".into());
        }
    }
    Ok(rows)
}
fn run(mut args: Vec<String>) -> Result<()> {
    use scan_slam::tsdf::SurfaceMethod;
    let mut method = SurfaceMethod::SurfaceNets;
    let mut redistribute = false;
    let mut band = None;
    let mut half = None;
    let mut two_level = None;
    let mut radial = false;
    let mut supported = false;
    let mut second = None;
    let mut table = None;
    let mut plane_radius = None;
    let mut ray_radius = None;
    let mut diverse = false;
    let mut stripe = false;
    let mut stripe_area = false;
    let mut ellipse = false;
    let mut holdout = None;
    let mut cut = None;
    while let Some(flag) = args.last() {
        if let Some(value) = flag.strip_prefix("--two-level-frames=")
            && two_level.is_none()
        {
            two_level = Some(value.parse::<usize>()?);
        } else if let Some(value) = flag.strip_prefix("--second-huber-mm=")
            && second.is_none()
        {
            let delta = value.parse::<f32>()?;
            if !delta.is_finite() || delta < 1e-6 {
                return Err(USAGE.into());
            }
            second = Some(delta);
        } else if let Some(path) = flag.strip_prefix("--table-trial=")
            && table.is_none()
        {
            table = Some(path.to_owned());
        } else if let Some(value) = flag.strip_prefix("--supported-half-voxels=")
            && half.is_none()
        {
            supported = true;
            half = Some(value.parse::<f32>()?);
        } else if let Some(value) = flag.strip_prefix("--radial-half-voxels=")
            && half.is_none()
        {
            radial = true;
            half = Some(value.parse::<f32>()?);
        } else if let Some(value) = flag.strip_prefix("--soft-half-voxels=")
            && half.is_none()
        {
            half = Some(value.parse::<f32>()?);
        } else if let Some(value) = flag.strip_prefix("--band-voxels=")
            && band.is_none()
        {
            band = Some(value.parse::<f32>()?);
        } else if flag == "--tangent-placement" && !redistribute {
            redistribute = true;
        } else if flag == "--dual-contouring" && method == SurfaceMethod::SurfaceNets {
            method = SurfaceMethod::DualContouring;
        } else if flag == "--diverse-normals" && !diverse {
            diverse = true;
        } else if flag == "--stripe-fallback" && !stripe {
            stripe = true;
        } else if flag == "--stripe-area" && !stripe_area {
            stripe_area = true;
        } else if flag == "--stripe-ellipse" && !ellipse {
            ellipse = true;
        } else if let Some(value) = flag.strip_prefix("--ray-radius-mm=")
            && ray_radius.is_none()
        {
            ray_radius = Some(value.parse::<f32>()?);
        } else if let Some(value) = flag.strip_prefix("--plane-radius-mm=")
            && plane_radius.is_none()
        {
            plane_radius = Some(value.parse::<f32>()?);
        } else if let Some(n) = flag.strip_prefix("--holdout-from=")
            && holdout.is_none()
        {
            holdout = Some(n.parse::<u32>()?);
        } else if let Some(value) = flag.strip_prefix("--native-cut=")
            && cut.is_none()
        {
            let (level, passes) = value.split_once(',').ok_or(USAGE)?;
            let pair = (level.parse::<f32>()?, passes.parse::<u8>()?);
            if !(0.0..=1.0).contains(&pair.0) || pair.1 > 32 {
                return Err(USAGE.into());
            }
            cut = Some(pair);
        } else {
            break;
        }
        args.pop();
    }
    eprintln!("diverse_normals={diverse} holdout_from={holdout:?}");
    let omit = args.last().is_some_and(|s| s == "--omit-zero-area");
    let (region, settings) = match &args[..args.len() - usize::from(omit)] {
        [mode, _, selector, rest @ ..] if mode == "--ultra" && selector == "--whole" => {
            (None, rest)
        }
        [mode, _, selector, x, y, z, r, rest @ ..]
            if mode == "--ultra" && selector == "--roi-mm" =>
        {
            let center: Point = [x.parse()?, y.parse()?, z.parse()?];
            let radius: f64 = r.parse()?;
            if !center.iter().all(|v| v.is_finite()) || !radius.is_finite() || radius <= 0. {
                return Err(USAGE.into());
            }
            (Some((center, radius)), rest)
        }
        _ => return Err(USAGE.into()),
    };
    let [
        voxel_key,
        voxel,
        radius_key,
        footprint,
        budget_key,
        mib,
        output,
    ] = settings
    else {
        return Err(USAGE.into());
    };
    if voxel_key != "--voxel-um" || radius_key != "--radius-mm" || budget_key != "--budget-mib" {
        return Err(USAGE.into());
    }
    let input = &args[1];
    let out = Path::new(output);
    if !output.ends_with(".obj") || out.try_exists()? {
        return Err("expected a new .obj path".into());
    }
    let um: u64 = voxel.parse()?;
    let h = um as f32 / 1000.;
    let tangent: f32 = footprint.parse()?;
    if !(20..=1000).contains(&um) || !(0.05..=1.).contains(&tangent) || tangent > 8. * h {
        return Err(USAGE.into());
    }
    if (plane_radius.is_some() || stripe) && (diverse || ray_radius.is_some())
        || (stripe_area || ellipse) && (!stripe || plane_radius.is_none())
        || stripe_area && ellipse
        || second.is_some() && (plane_radius.is_some() || ray_radius.is_some() || diverse || stripe)
        || ray_radius
            .or(plane_radius)
            .is_some_and(|r| !(0.05..=tangent).contains(&r))
    {
        return Err(USAGE.into());
    }
    let band = band.unwrap_or(3.);
    if !(1.0..=8.0).contains(&band) || (second.is_some() && band != 3.) {
        return Err(USAGE.into());
    }
    if half.is_some_and(|v| !(0.5..=band).contains(&v))
        || supported && (diverse || stripe)
        || (half.is_some() && (second.is_some() || plane_radius.is_some() || ray_radius.is_some()))
    {
        return Err(USAGE.into());
    }
    if redistribute && (two_level.is_some() || cut.is_some() || method != SurfaceMethod::SurfaceNets) {
        return Err("tangent placement requires uniform Surface Nets without native cut".into());
    }
    if two_level.is_some()
        && (two_level == Some(0)
            || region.is_none()
            || diverse
            || stripe
            || plane_radius.is_some()
            || ray_radius.is_some()
            || half.is_some()
            || second.is_some()
            || cut.is_some()
            || table.is_some()
            || method != SurfaceMethod::SurfaceNets)
    {
        return Err(USAGE.into());
    }
    let budget = Budget::new(mib.parse()?)?;
    budget.plan(0, 0, 0)?;
    let hash = digest(input)?;
    let mut trial_hash = None;
    let mut deltas = if let Some(path) = table {
        use std::io::Read;
        if holdout.is_some() || region.is_some() {
            return Err("table trial requires full replay".into());
        }
        let mut text = String::new();
        File::open(path)?
            .take(8_388_609)
            .read_to_string(&mut text)?;
        if text.len() > 8_388_608 {
            return Err("oversized table trial".into());
        }
        trial_hash = Some(format!("{:x}", Sha256::digest(text.as_bytes())));
        Some(table_rows(&text, &hash)?)
    } else {
        None
    };
    let mut reader = DerivedReader::open(BufReader::new(File::open(input)?))?;
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    let mut frames = Vec::new();
    let mut blocks = HashSet::new();
    let mut calibration = None;
    let mut seqs = HashSet::new();
    let mut right = HashSet::new();
    let (mut absent, mut total, mut selected) = (0u64, 0u64, 0u64);
    let inv = 1. / f64::from(h);
    let pad = (f64::from(band * h).hypot(f64::from(tangent)) * inv).ceil() as i32 + 1;
    while let Some((DerivedRecord::Frame(f), laser)) = reader.next_observed()? {
        let l = laser.ok_or("missing seven-line laser evidence (NIR/legacy unsupported)")?;
        let count = seqs.len() as u64 + 1;
        budget.plan(count, selected, blocks.len())?;
        budget.monitor()?;
        if !seqs.insert(f.frame_seq) || !right.insert(l.ir2_seq) {
            return Err("duplicate frame ID".into());
        }
        if l.calibration_sha256 == [0; 32]
            || *calibration.get_or_insert(l.calibration_sha256) != l.calibration_sha256
        {
            return Err("missing or mixed calibration".into());
        }
        if l.registration == Registration::Unavailable {
            absent += 1;
            continue;
        }
        let original = pose(f.pose)?;
        let p = match &mut deltas {
            Some(rows) => rows
                .remove(&f.frame_seq)
                .ok_or("missing table trial row")?
                .compose(&original),
            None => original,
        };
        let mut frame = Frame {
            seq: f.frame_seq as usize,
            points: vec![],
            rays: vec![],
        };
        if f.points.is_empty() {
            return Err("empty registered frame".into());
        }
        for local in f.points {
            let raw = original.transform_point(local.map(f64::from));
            let q = if deltas.is_some() {
                p.transform_point(local.map(f64::from))
            } else {
                raw
            };
            if !q.iter().all(|x| x.is_finite() && (x * inv).abs() < 1e9) || local[2] <= 0. {
                return Err("invalid laser measurement".into());
            }
            total += 1;
            for i in 0..3 {
                lo[i] = lo[i].min(raw[i]);
                hi[i] = hi[i].max(raw[i]);
            }
            // The admissible grid still uses the entire original extent.
            if !in_training(f.frame_seq, holdout)
                || region.is_some_and(|(center, radius)| norm(sub(q, center)) > radius)
            {
                continue;
            }
            selected += 1;
            budget.plan(count, selected, blocks.len())?;
            frame.points.push(q);
            frame.rays.push(normalize(sub(q, p.t)));
            // Superset of the V2 loop including band, lateral footprint and cell guard.
            let [xs, ys, zs] = q.map(|x| {
                let v = (x * inv).floor() as i32;
                (v - pad).div_euclid(CHUNK_SIZE)..=(v + pad).div_euclid(CHUNK_SIZE)
            });
            for x in xs {
                for y in ys.clone() {
                    for z in zs.clone() {
                        if blocks.insert([x, y, z]) {
                            budget.plan(count, selected, blocks.len())?;
                        }
                    }
                }
            }
        }
        if !frame.points.is_empty() {
            frames.push(frame);
        }
    }
    if total == 0 {
        return Err("no registered measurements".into());
    }
    let gaps =
        u64::from(seqs.iter().max().unwrap() - seqs.iter().min().unwrap()) + 1 - seqs.len() as u64;
    if deltas.is_some_and(|rows| !rows.is_empty()) {
        return Err("unused table trial rows".into());
    }
    let length = sub(hi, lo).into_iter().fold(0., f64::max);
    eprintln!(
        "derived_sha256={hash} records={} sequence_gaps={gaps} no_pose={absent} registered_points={total} original_mm={lo:?}..{hi:?} longest_mm={length} requested_um={um}",
        seqs.len()
    );
    let min = minimum_um((length * 1000.).ceil() as u64, budget.ram)
        .ok_or("Ultra blocked: <=8 GB available or missing extent")?;
    if um < min {
        return Err(format!("below Ultra minimum_um={min}; no automatic adjustment").into());
    }
    if selected == 0 {
        return Err("empty ROI".into());
    }
    let estimate = budget.plan(seqs.len() as u64, selected, blocks.len())?;
    eprintln!(
        "minimum_um={min} effective_mm={h} band_mm={} tangent_mm={tangent} region_mm={region:?} selected_frames={} observations={selected} dry_blocks={} plan_bytes={estimate}",
        band * h,
        frames.len(),
        blocks.len()
    );
    drop(blocks);
    let mut normals = ReplayNormals::new(usize::try_from(selected.checked_mul(64).ok_or(LIMIT)?)?);
    for f in &frames {
        for (&q, &r) in f.points.iter().zip(&f.rays) {
            normals.push(q, r, f.seq)?;
        }
    }
    normals.build(&mut || false)?;
    if let Some(n) = two_level {
        let (mut mesh, report) =
            two_level::replay(&frames, &normals, &budget, n, h, band, tangent)?;
        budget.monitor()?;
        if digest(input)? != hash {
            return Err("archive changed during replay".into());
        }
        prepare_faces(&mut mesh, omit)?;
        let source = format!(
            "{hash} holdout_from={holdout:?} diverse=false voxel_um={um} radius_mm={tangent} {report} region={region:?} omit_zero_area={omit}"
        );
        return export(out, &mesh, &source);
    }
    let mut volume = TsdfVolume::new(h);
    let mut fallback = 0u64;
    for f in &frames {
        let mut radii = Vec::new();
        let mut minor = Vec::new();
        let mut margins = Vec::new();
        let directions: Vec<_> = f
            .points
            .iter()
            .zip(&f.rays)
            .map(|(&q, &r)| {
                let n = if supported {
                    let (n, margin) = normals.estimate_supported(q, r);
                    margins.push(margin);
                    n
                } else if plane_radius.is_some() || stripe {
                    let (n, support) = if stripe {
                        normals.estimate_stripe(q, r, f.seq)
                    } else {
                        normals.estimate_supported(q, r)
                    };
                    if let Some(min) = plane_radius {
                        let base = (min + (tangent - min) * support).clamp(min, tangent);
                        if ellipse {
                            minor.push(base);
                        }
                        radii.push(if ellipse && support == 0. && n != r {
                            (min / incidence(n, r) as f32).min(tangent)
                        } else if stripe_area && support == 0. && n != r {
                            stripe_radius(n, r, min, tangent)
                        } else {
                            base
                        });
                    }
                    n
                } else if diverse {
                    normals.estimate_diverse(q, r)
                } else {
                    normals.estimate(q, r)
                };
                fallback += u64::from(n == r);
                n
            })
            .collect();
        if let Some(radius) = ray_radius {
            radii = directions
                .iter()
                .zip(&f.rays)
                .map(|(&n, &r)| local_radius(n, r, tangent, radius))
                .collect::<Result<Vec<_>>>()?;
        }
        if ellipse {
            volume.integrate_frame_elliptic(&f.points, &directions, &f.rays, band, &radii, &minor)
        } else if plane_radius.is_some() || ray_radius.is_some() {
            volume.integrate_frame_local(
                &f.points,
                &directions,
                &f.rays,
                band,
                &radii,
                &FusionWeighting::UNIFORM,
            )
        } else if let Some(width) = half {
            if supported {
                volume.integrate_frame_supported(
                    &f.points, &directions, &f.rays, band, tangent, width, &margins,
                )
            } else if radial {
                volume.integrate_frame_radial(&f.points, &directions, &f.rays, band, tangent, width)
            } else {
                volume.integrate_frame_soft(&f.points, &directions, &f.rays, band, tangent, width)
            }
        } else {
            volume.integrate_frame_v2(
                &f.points,
                &directions,
                None,
                &f.rays,
                band,
                tangent,
                &FusionWeighting::UNIFORM,
                None,
            )
        }
        .map_err(|e| format!("V2: {e:?}"))?;
        if volume.chunk_bytes() as u64 > budget.limit {
            return Err(LIMIT.into());
        }
        budget.monitor()?;
    }
    let mut min_weight = if half.is_some() {
        f32::MIN_POSITIVE
    } else {
        1.
    };
    if let Some(delta) = second {
        // Identical splats allocate identical chunks. Reserve an extra chunk set for overhead.
        let plan = budget.plan(frames.len() as u64, selected, 0)? as u128
            + 3 * volume.chunk_bytes() as u128;
        if plan > budget.limit as u128 {
            return Err(LIMIT.into());
        }
        eprintln!("second_huber_mm={delta} second_plan_bytes={plan}");
        let prior = std::mem::replace(&mut volume, TsdfVolume::new(h));
        for f in &frames {
            let ns: Vec<_> = f
                .points
                .iter()
                .zip(&f.rays)
                .map(|(&q, &r)| normals.estimate(q, r))
                .collect();
            volume
                .integrate_frame_frozen(&f.points, &ns, &f.rays, &prior, tangent, delta)
                .map_err(|e| format!("second pass: {e:?}"))?;
            budget.monitor()?;
        }
        if volume.voxel_count() != prior.voxel_count() {
            return Err("second pass changed voxel support".into());
        }
        min_weight = f32::MIN_POSITIVE;
    }
    drop(frames);
    drop(normals);
    let opts = scan_slam::tsdf::ExtractOptions {
        min_weight,
        method,
        ..Default::default()
    };
    let mut counted = None;
    let mesh_bytes = budget
        .mesh_plan(volume.chunk_bytes(), volume.voxel_count())
        .or_else(|_| {
            let cells = volume.mesh_cell_count(&opts, || false).ok_or(LIMIT)?;
            counted = Some(cells);
            eprintln!("exact_surface_cells={cells}");
            budget.mesh_plan(volume.chunk_bytes(), cells)
        })?;
    eprintln!(
        "observed_voxels={} mesh_plan_bytes={mesh_bytes}",
        volume.voxel_count()
    );
    let mut mesh = volume.extract_mesh_opts(&opts);
    if counted.is_some_and(|n| n != mesh.vertices.len()) {
        return Err("dual cell count mismatch".into());
    }
    budget.monitor()?;
    eprintln!(
        "V2 half_voxels={half:?}, radial={radial}, supported={supported}, second_huber_mm={second:?}, ray_equal={fallback}, {method:?} weight>={min_weight:e} frames>=1; no thinning, smoothing, repair, masks or component removal. No RAW check, local detail or solid certification. Region boundaries may be incomplete."
    );
    eprintln!(
        "chunk_bytes={} peak_rss_bytes={} vertices={} triangles={}",
        volume.chunk_bytes(),
        kib("/proc/self/status", "VmHWM:")?,
        mesh.vertices.len(),
        mesh.indices.len()
    );
    if digest(input)? != hash {
        return Err("input changed".into());
    }
    drop(volume);
    let mut policy = String::new();
    if redistribute {
        let used = kib("/proc/self/status", "VmHWM:")?.saturating_sub(budget.baseline);
        let moved = placement::place(&mut mesh, h, budget.limit.saturating_sub(used))?;
        budget.monitor()?;
        eprintln!("tangent_placement_moved={moved}");
        policy.push_str(" tangent_placement=true");
    }
    prepare_faces(&mut mesh, omit)?;
    if let Some((level, passes)) = cut {
        let used = kib("/proc/self/status", "VmHWM:")?.saturating_sub(budget.baseline);
        mesh = native_cut(&mesh, level, passes, budget.limit.saturating_sub(used))?;
        budget.monitor()?;
        prepare_faces(&mut mesh, omit)?;
        policy = format!(" native_cut={level},{passes}");
    }
    if let Some(radius) = ray_radius {
        policy.push_str(&format!(" ray_radius_mm={radius}"));
    }
    if let Some(radius) = plane_radius {
        policy.push_str(&format!(" plane_radius_mm={radius}"));
    }
    if stripe {
        policy.push_str(" stripe_fallback=frame-3mm");
    }
    if stripe_area {
        policy.push_str(" stripe_area=true");
    }
    if ellipse {
        policy.push_str(" stripe_ellipse=true");
    }
    if let Some(width) = half {
        let kernel = if supported { "supported" } else if radial { "radial" } else { "soft" };
        policy.push_str(&format!(
            " {kernel}_half_voxels={width} min_weight={min_weight:e}"
        ));
    }
    if band != 3. {
        policy.push_str(&format!(" band_voxels={band}"));
    }
    if method == SurfaceMethod::DualContouring {
        policy.push_str(" extraction=dual-contouring");
    }
    if let Some(key) = trial_hash {
        policy.push_str(&format!(" table_trial_sha256={key}"));
    }
    if let Some(delta) = second {
        policy.push_str(&format!(
            " second_huber_mm={delta} min_weight={min_weight:e}"
        ));
    }
    let source = format!(
        "{hash} holdout_from={holdout:?} diverse={diverse} voxel_um={um} radius_mm={tangent}{policy} region={region:?}"
    );
    export(out, &mesh, &source)
}

/// OBJ-only derivative; never attach old normals or scores to new crossings.
fn native_cut(mesh: &TsdfMesh, level: f32, passes: u8, available: u64) -> Result<TsdfMesh> {
    use scan_slam::credibility::{clip, diffuse};
    if !(0.0..=1.0).contains(&level) || passes > 32 {
        return Err(USAGE.into());
    }
    // Include scratch, index maps, up to two crossings and two faces per triangle.
    let plan = 128 * mesh.vertices.len() as u128 + 512 * mesh.indices.len() as u128;
    if plan > available as u128 {
        return Err(LIMIT.into());
    }
    let field = diffuse(&mesh.quality, &mesh.indices, passes)?;
    let result = clip(&mesh.vertices, &mesh.indices, &field, level)?;
    let crossings = result.origins.iter().filter(|e| e[0] != e[1]).count();
    eprintln!(
        "native_cut={level},{passes} below={} crossings={crossings} vertices={} triangles={}",
        field.iter().filter(|&&s| s < level).count(),
        result.vertices.len(),
        result.faces.len()
    );
    if result.faces.is_empty() {
        return Err("native quality cut left no surface".into());
    }
    Ok(TsdfMesh {
        vertices: result.vertices,
        indices: result.faces,
        ..Default::default()
    })
}

fn prepare_faces(mesh: &mut TsdfMesh, omit: bool) -> Result<()> {
    if mesh.indices.is_empty() || !mesh.vertices.iter().flatten().all(|x| x.is_finite()) {
        return Err("empty or invalid mesh".into());
    }
    let mut bad = 0;
    for tri in &mesh.indices {
        if tri.iter().any(|&i| i as usize >= mesh.vertices.len()) {
            return Err("invalid mesh index".into());
        }
        let [a, b, c] = tri.map(|i| mesh.vertices[i as usize].map(f64::from));
        if norm(cross(sub(b, a), sub(c, a))) == 0. {
            bad += 1;
        }
    }
    if bad != 0 {
        if !omit || bad == mesh.indices.len() {
            return Err(format!("degenerate triangles: {bad}; optional --omit-zero-area").into());
        }
        mesh.indices.retain(|tri| {
            let [a, b, c] = tri.map(|i| mesh.vertices[i as usize].map(f64::from));
            norm(cross(sub(b, a), sub(c, a))) != 0.
        });
    }
    eprintln!(
        "omitted_zero_area={bad} exported_faces={}",
        mesh.indices.len()
    );
    Ok(())
}
fn export(path: &Path, mesh: &TsdfMesh, hash: &str) -> Result<()> {
    // Publish only the completed file. hard_link never replaces an existing path.
    let tmp = path.with_extension(format!("obj.{}.part", std::process::id()));
    let mut w = BufWriter::new(File::create_new(&tmp)?);
    let result = (|| -> Result<()> {
        writeln!(
            w,
            "# Open3DScan experimental open surface, world mm, Derived SHA256 {hash}"
        )?;
        for [x, y, z] in &mesh.vertices {
            writeln!(w, "v {x} {y} {z}")?;
        }
        for [a, b, c] in &mesh.indices {
            writeln!(w, "f {} {} {}", a + 1, b + 1, c + 1)?;
        }
        w.flush()?;
        w.get_ref().sync_all()?;
        fs::hard_link(&tmp, path)?;
        Ok(())
    })();
    fs::remove_file(tmp)?;
    result
}
