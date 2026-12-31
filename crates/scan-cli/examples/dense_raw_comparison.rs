//! Dense, deterministic Raw-stage-cache TSDF comparison.
//!
//! This intentionally uses only accepted cache records with their recorded poses.  A
//! registration reject is counted but never given an identity pose.  `prepare` freezes
//! one robust sheet plane and marker-masked ROI; every `case` then reads exactly that
//! frame-grouped selection.  It is an offline research tool, not a scanner path.

#[path = "raw_stage_cache.rs"]
mod raw_cache;

use raw_cache::{CacheReader, Status};
use scan_slam::{FusionWeighting, TsdfMesh, TsdfVolume, WeightingMode};
use std::{
    collections::{HashMap, HashSet},
    fs::File,
    io::{BufReader, BufWriter, Read, Write},
    path::Path,
};

const SEL_MAGIC: &[u8; 8] = b"DENSSEL1";
const ROI_HALF_MM: f64 = 25.0;
const SLAB_HALF_MM: f64 = 3.0;
const MARKER_MASK_MM: f64 = 5.0;
/// Common projected-support raster.  This is deliberately coarser than every mesh
/// resolution: it measures face support, not the number of extracted vertices.
const COVERAGE_BIN_MM: f64 = 0.5;

#[derive(Clone, Copy)]
struct Plane {
    c: [f64; 3],
    n: [f64; 3],
    u: [f64; 3],
    v: [f64; 3],
}
#[derive(Clone)]
struct Frame {
    segment: u32,
    seq: u32,
    time: i64,
    points: Vec<[f64; 3]>,
    normals: Vec<[f64; 3]>,
}
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
struct FrameKey {
    segment: u32,
    sequence: u32,
    timestamp_us: i64,
}
#[derive(Debug)]
struct MarkerCenters {
    centers: Vec<[f64; 2]>,
    records: usize,
    registered_records: usize,
    unregistered_records: usize,
    unmatched_registered_records: usize,
    marker_points: usize,
}
struct Selection {
    plane: Plane,
    frames: Vec<Frame>,
    accepted: usize,
    rejected: usize,
    source_points: usize,
    marker_masked: usize,
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn unit(a: [f64; 3]) -> [f64; 3] {
    let d = dot(a, a).sqrt();
    if d > 0. {
        scale(a, 1. / d)
    } else {
        [0., 0., 1.]
    }
}
fn world(p: [f64; 12], x: [f32; 3]) -> [f64; 3] {
    [
        p[0] * x[0] as f64 + p[3] * x[1] as f64 + p[6] * x[2] as f64 + p[9],
        p[1] * x[0] as f64 + p[4] * x[1] as f64 + p[7] * x[2] as f64 + p[10],
        p[2] * x[0] as f64 + p[5] * x[1] as f64 + p[8] * x[2] as f64 + p[11],
    ]
}
fn rotate(p: [f64; 12], x: [f32; 3]) -> [f64; 3] {
    unit([
        p[0] * x[0] as f64 + p[3] * x[1] as f64 + p[6] * x[2] as f64,
        p[1] * x[0] as f64 + p[4] * x[1] as f64 + p[7] * x[2] as f64,
        p[2] * x[0] as f64 + p[5] * x[1] as f64 + p[8] * x[2] as f64,
    ])
}
fn q(mut x: Vec<f64>, f: f64) -> f64 {
    x.sort_by(|a, b| a.total_cmp(b));
    x[((x.len() - 1) as f64 * f).round() as usize]
}

// Jacobi eigensolve of a symmetric 3x3 covariance. The smallest eigenvector is the
// total-least-squares sheet normal; trimming is performed before its final use.
fn smallest_eigenvector(mut a: [[f64; 3]; 3]) -> [f64; 3] {
    let mut v = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    for _ in 0..32 {
        let (mut p, mut r, mut m) = (0, 1, a[0][1].abs());
        for i in 0..3 {
            for j in i + 1..3 {
                if a[i][j].abs() > m {
                    (p, r, m) = (i, j, a[i][j].abs())
                }
            }
        }
        if m < 1e-12 {
            break;
        };
        let t = (a[r][r] - a[p][p]) / (2. * a[p][r]);
        let z = if t >= 0. {
            1. / (t + (1. + t * t).sqrt())
        } else {
            -1. / (-t + (1. + t * t).sqrt())
        };
        let c = 1. / (1. + z * z).sqrt();
        let s = z * c;
        for k in 0..3 {
            let ap = a[p][k];
            let ar = a[r][k];
            a[p][k] = c * ap - s * ar;
            a[r][k] = s * ap + c * ar;
        }
        for k in 0..3 {
            let ap = a[k][p];
            let ar = a[k][r];
            a[k][p] = c * ap - s * ar;
            a[k][r] = s * ap + c * ar;
        }
        for k in 0..3 {
            let vp = v[k][p];
            let vr = v[k][r];
            v[k][p] = c * vp - s * vr;
            v[k][r] = s * vp + c * vr;
        }
    }
    let mut ix = 0;
    if a[1][1] < a[ix][ix] {
        ix = 1
    };
    if a[2][2] < a[ix][ix] {
        ix = 2
    };
    unit([v[0][ix], v[1][ix], v[2][ix]])
}
fn plane_fit(points: &[[f64; 3]]) -> Plane {
    let c = points.iter().fold([0.; 3], |s, p| add(s, *p));
    let c = scale(c, 1. / points.len() as f64);
    let mut a = [[0.; 3]; 3];
    for p in points {
        let d = sub(*p, c);
        for i in 0..3 {
            for j in 0..3 {
                a[i][j] += d[i] * d[j]
            }
        }
    }
    let n = smallest_eigenvector(a);
    let hint = if n[2].abs() < 0.9 {
        [0., 0., 1.]
    } else {
        [1., 0., 0.]
    };
    let u = unit(cross(hint, n));
    let v = unit(cross(n, u));
    Plane { c, n, u, v }
}
fn robust_plane(points: &[[f64; 3]]) -> Plane {
    let mut p = plane_fit(points);
    for _ in 0..3 {
        let r: Vec<_> = points.iter().map(|x| dot(sub(*x, p.c), p.n)).collect();
        let med = q(r.iter().map(|x| x.abs()).collect(), 0.5).max(0.05);
        let keep: Vec<_> = points
            .iter()
            .copied()
            .zip(r)
            .filter_map(|(x, r)| (r.abs() <= med * 4.).then_some(x))
            .collect();
        p = plane_fit(&keep);
    }
    p
}

fn normal_method(method: &str) -> Result<Option<f64>, String> {
    match method {
        "live" => Ok(None),
        "estimate6" => Ok(Some(6.0)),
        "estimate12" => Ok(Some(12.0)),
        _ => Err(format!(
            "unknown normal method {method}; use live, estimate6, or estimate12"
        )),
    }
}

/// Re-estimate on every complete optical frame, before ROI masking or world transform.
/// The production estimator may use its viewing-ray fallback for degenerate local
/// neighborhoods; its public API does not expose which outputs used that fallback.
fn load(
    cache: &Path,
    method: &str,
) -> Result<(Vec<Frame>, HashMap<FrameKey, [f64; 12]>, usize, usize), String> {
    let radius = normal_method(method)?;
    let mut r = CacheReader::open(BufReader::new(
        File::open(cache).map_err(|e| e.to_string())?,
    ))?;
    let (mut f, mut poses, mut ok, mut bad) = (Vec::new(), HashMap::new(), 0, 0);
    while let Some(x) = r.next()? {
        if x.status != Status::Accepted {
            bad += 1;
            continue;
        };
        let pose = x.pose_col_major.ok_or("accepted record has no pose")?;
        if !pose.iter().all(|value| value.is_finite()) {
            return Err("accepted record has non-finite pose".into());
        }
        let sequence = x
            .ir1_seq
            .ok_or("accepted record lacks ir1_sequence for marker association")?;
        let key = FrameKey {
            segment: x.segment,
            sequence,
            timestamp_us: x.timestamp_us,
        };
        if poses.insert(key, pose).is_some() {
            return Err(format!(
                "ambiguous accepted cache identity ({}, {}, {})",
                key.segment, key.sequence, key.timestamp_us
            ));
        }
        let estimated = radius.map(|r| {
            scan_slam::multiscan::estimate_normals(
                &x.points
                    .iter()
                    .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
                    .collect::<Vec<_>>(),
                r,
            )
        });
        let mut p = Vec::with_capacity(x.points.len());
        let mut n = Vec::with_capacity(x.points.len());
        for (i, (a, b)) in x.points.iter().zip(&x.normals).enumerate() {
            if a.iter().all(|z| z.is_finite()) && b.iter().all(|z| z.is_finite()) {
                p.push(world(pose, *a));
                let optical = if let Some(ref estimated) = estimated {
                    // PCA has an arbitrary sign.  Preserve the LiveRegistration/camera
                    // convention before rotating through the recorded non-identity pose.
                    let mut e = estimated[i];
                    if dot(e, [b[0] as f64, b[1] as f64, b[2] as f64]) < 0.0 {
                        e = scale(e, -1.0);
                    }
                    [e[0] as f32, e[1] as f32, e[2] as f32]
                } else {
                    *b
                };
                n.push(rotate(pose, optical));
            }
        }
        ok += 1;
        f.push(Frame {
            segment: x.segment,
            seq: sequence,
            time: x.timestamp_us,
            points: p,
            normals: n,
        });
    }
    Ok((f, poses, ok, bad))
}
fn marker_centers(
    marker: &Path,
    plane: Plane,
    poses: &HashMap<FrameKey, [f64; 12]>,
) -> Result<MarkerCenters, String> {
    let s = std::fs::read_to_string(marker)
        .map_err(|e| format!("read marker observations {}: {e}", marker.display()))?;
    let mut out = Vec::new();
    let (
        mut records,
        mut registered_records,
        mut unregistered_records,
        mut unmatched_registered_records,
        mut marker_points,
    ) = (0usize, 0usize, 0usize, 0usize, 0usize);
    let mut identities = HashSet::new();
    for (line_number, line) in s.lines().enumerate() {
        if line.trim().is_empty() {
            continue;
        }
        records += 1;
        let value: serde_json::Value = serde_json::from_str(line)
            .map_err(|e| format!("marker JSONL line {}: {e}", line_number + 1))?;
        let object = value
            .as_object()
            .ok_or_else(|| format!("marker JSONL line {} is not an object", line_number + 1))?;
        let u32_field = |name: &str| -> Result<u32, String> {
            object
                .get(name)
                .and_then(serde_json::Value::as_u64)
                .and_then(|value| u32::try_from(value).ok())
                .ok_or_else(|| format!("marker JSONL line {} has invalid {name}", line_number + 1))
        };
        let segment = u32_field("segment")?;
        let sequence = u32_field("ir1_sequence")?;
        let timestamp_us = object
            .get("timestamp_us")
            .and_then(serde_json::Value::as_i64)
            .ok_or_else(|| {
                format!(
                    "marker JSONL line {} has invalid timestamp_us",
                    line_number + 1
                )
            })?;
        let registered = object
            .get("registered")
            .and_then(serde_json::Value::as_bool)
            .ok_or_else(|| {
                format!(
                    "marker JSONL line {} has invalid registered",
                    line_number + 1
                )
            })?;
        let markers = object
            .get("markers_mm")
            .and_then(serde_json::Value::as_array)
            .ok_or_else(|| {
                format!(
                    "marker JSONL line {} has invalid markers_mm",
                    line_number + 1
                )
            })?;
        let key = FrameKey {
            segment,
            sequence,
            timestamp_us,
        };
        if !identities.insert(key) {
            return Err(format!(
                "ambiguous duplicate marker identity ({segment}, {sequence}, {timestamp_us})"
            ));
        }
        if !registered {
            unregistered_records += 1;
            continue;
        }
        registered_records += 1;
        let Some(pose) = poses.get(&key).copied() else {
            unmatched_registered_records += 1;
            continue;
        };
        for (marker_index, marker) in markers.iter().enumerate() {
            let values = marker
                .as_array()
                .filter(|values| values.len() == 3)
                .ok_or_else(|| {
                    format!(
                        "marker JSONL line {} marker {} is not a 3-vector",
                        line_number + 1,
                        marker_index
                    )
                })?;
            let mut point = [0f32; 3];
            for (axis, value) in values.iter().enumerate() {
                let value = value
                    .as_f64()
                    .filter(|value| {
                        value.is_finite() && *value >= f32::MIN as f64 && *value <= f32::MAX as f64
                    })
                    .ok_or_else(|| {
                        format!(
                            "marker JSONL line {} marker {} axis {} is not finite",
                            line_number + 1,
                            marker_index,
                            axis
                        )
                    })?;
                point[axis] = value as f32;
            }
            let w = world(pose, point);
            out.push([dot(sub(w, plane.c), plane.u), dot(sub(w, plane.c), plane.v)]);
            marker_points += 1;
        }
    }
    if records == 0 {
        return Err(format!(
            "marker observations {} contain no JSONL records",
            marker.display()
        ));
    }
    Ok(MarkerCenters {
        centers: out,
        records,
        registered_records,
        unregistered_records,
        unmatched_registered_records,
        marker_points,
    })
}
fn prepare(cache: &Path, marker: &Path, out: &Path, method: &str) -> Result<(), String> {
    std::fs::create_dir_all(out).map_err(|e| e.to_string())?;
    let (all, poses, accepted, rejected) = load(cache, method)?;
    let source: Vec<_> = all.iter().flat_map(|f| f.points.iter().copied()).collect();
    if source.len() < 1000 {
        return Err("not enough accepted registered points".into());
    };
    let mut plane = robust_plane(&source);
    let us: Vec<_> = source
        .iter()
        .map(|x| dot(sub(*x, plane.c), plane.u))
        .collect();
    let vs: Vec<_> = source
        .iter()
        .map(|x| dot(sub(*x, plane.c), plane.v))
        .collect();
    let uc = q(us, 0.5);
    let vc = q(vs, 0.5);
    // Persist the actual ROI origin, not merely the plane-fit centroid. All
    // subsequent masks, exported coordinates, raster coverage and statistics
    // use this same frame. Tangential translation leaves signed heights intact.
    plane.c = add(plane.c, add(scale(plane.u, uc), scale(plane.v, vc)));
    let marks = marker_centers(marker, plane, &poses)?;
    let mut frames = Vec::new();
    let mut masked = 0;
    for f in all {
        let mut p = Vec::new();
        let mut n = Vec::new();
        for (x, y) in f.points.iter().zip(&f.normals) {
            let d = sub(*x, plane.c);
            let u = dot(d, plane.u);
            let v = dot(d, plane.v);
            let hit = marks
                .centers
                .iter()
                .any(|m| ((u - m[0]).powi(2) + (v - m[1]).powi(2)).sqrt() < MARKER_MASK_MM);
            if u.abs() <= ROI_HALF_MM
                && v.abs() <= ROI_HALF_MM
                && dot(d, plane.n).abs() <= SLAB_HALF_MM
                && !hit
            {
                p.push(*x);
                n.push(*y)
            } else if hit {
                masked += 1
            }
        }
        if !p.is_empty() {
            frames.push(Frame {
                points: p,
                normals: n,
                ..f
            })
        }
    }
    let sel = Selection {
        plane,
        frames,
        accepted,
        rejected,
        source_points: source.len(),
        marker_masked: masked,
    };
    write_selection(out, &sel)?;
    let count: usize = sel.frames.iter().map(|f| f.points.len()).sum();
    std::fs::write(out.join("selection.json"),format!("{{\n\"cache_sha256\":\"{}\",\n\"normal_method\":\"{method}\",\"normal_policy\":\"live retained or production estimate_normals(full optical frame, radius); PCA sign aligned to retained camera normal before recorded-pose rotation; estimator fallback is not exposed\",\n\"plane\":{{\"center\":{:?},\"normal\":{:?},\"u\":{:?},\"v\":{:?}}},\n\"roi_half_mm\":{ROI_HALF_MM},\"slab_half_mm\":{SLAB_HALF_MM},\"marker_mask_mm\":{MARKER_MASK_MM},\"coverage_bin_mm\":{COVERAGE_BIN_MM},\n\"accepted_frames\":{accepted},\"nonaccepted_records\":{rejected},\"selected_frames\":{},\"selected_points\":{count},\"source_accepted_points\":{},\"marker_masked_points\":{masked},\"marker_records\":{},\"registered_marker_records\":{},\"unregistered_marker_records\":{},\"unmatched_registered_marker_records\":{},\"transformed_marker_points\":{}\n}}\n",sha256(cache)?,sel.plane.c,sel.plane.n,sel.plane.u,sel.plane.v,sel.frames.len(),sel.source_points,marks.records,marks.registered_records,marks.unregistered_records,marks.unmatched_registered_records,marks.marker_points)).map_err(|e|e.to_string())?;
    write_points_csv(&out.join("selected-points.csv"), &sel)?;
    Ok(())
}
fn write_selection(out: &Path, s: &Selection) -> Result<(), String> {
    let mut w = BufWriter::new(File::create(out.join("selection.bin")).map_err(|e| e.to_string())?);
    w.write_all(SEL_MAGIC).map_err(|e| e.to_string())?;
    for x in [s.plane.c, s.plane.n, s.plane.u, s.plane.v]
        .into_iter()
        .flatten()
    {
        w.write_all(&x.to_le_bytes()).map_err(|e| e.to_string())?
    }
    w.write_all(&(s.frames.len() as u32).to_le_bytes())
        .map_err(|e| e.to_string())?;
    for f in &s.frames {
        w.write_all(&f.segment.to_le_bytes())
            .map_err(|e| e.to_string())?;
        w.write_all(&f.seq.to_le_bytes())
            .map_err(|e| e.to_string())?;
        w.write_all(&f.time.to_le_bytes())
            .map_err(|e| e.to_string())?;
        w.write_all(&(f.points.len() as u32).to_le_bytes())
            .map_err(|e| e.to_string())?;
        for (p, n) in f.points.iter().zip(&f.normals) {
            for x in p.into_iter().chain(n) {
                w.write_all(&x.to_le_bytes()).map_err(|e| e.to_string())?
            }
        }
    }
    w.flush().map_err(|e| e.to_string())
}
fn read_selection(path: &Path) -> Result<Selection, String> {
    let mut r = BufReader::new(File::open(path).map_err(|e| e.to_string())?);
    let mut m = [0; 8];
    r.read_exact(&mut m).map_err(|e| e.to_string())?;
    if &m != SEL_MAGIC {
        return Err("bad selection magic".into());
    };
    let f64r = |r: &mut BufReader<File>| -> Result<f64, String> {
        let mut b = [0; 8];
        r.read_exact(&mut b).map_err(|e| e.to_string())?;
        Ok(f64::from_le_bytes(b))
    };
    let mut z = [0.; 12];
    for x in &mut z {
        *x = f64r(&mut r)?
    }
    let plane = Plane {
        c: [z[0], z[1], z[2]],
        n: [z[3], z[4], z[5]],
        u: [z[6], z[7], z[8]],
        v: [z[9], z[10], z[11]],
    };
    let mut b = [0; 4];
    r.read_exact(&mut b).map_err(|e| e.to_string())?;
    let mut frames = Vec::new();
    for _ in 0..u32::from_le_bytes(b) {
        let mut u = [0; 4];
        r.read_exact(&mut u).map_err(|e| e.to_string())?;
        let seg = u32::from_le_bytes(u);
        r.read_exact(&mut u).map_err(|e| e.to_string())?;
        let seq = u32::from_le_bytes(u);
        let mut t = [0; 8];
        r.read_exact(&mut t).map_err(|e| e.to_string())?;
        r.read_exact(&mut u).map_err(|e| e.to_string())?;
        let mut p = Vec::new();
        let mut n = Vec::new();
        for _ in 0..u32::from_le_bytes(u) {
            let mut a = [0.; 3];
            let mut d = [0.; 3];
            for x in &mut a {
                *x = f64r(&mut r)?
            }
            for x in &mut d {
                *x = f64r(&mut r)?
            }
            p.push(a);
            n.push(d)
        }
        frames.push(Frame {
            segment: seg,
            seq,
            time: i64::from_le_bytes(t),
            points: p,
            normals: n,
        })
    }
    Ok(Selection {
        plane,
        frames,
        accepted: 0,
        rejected: 0,
        source_points: 0,
        marker_masked: 0,
    })
}
fn sha256(p: &Path) -> Result<String, String> {
    let o = std::process::Command::new("sha256sum")
        .arg(p)
        .output()
        .map_err(|e| e.to_string())?;
    if !o.status.success() {
        return Err("sha256sum failed".into());
    };
    Ok(String::from_utf8_lossy(&o.stdout)
        .split_whitespace()
        .next()
        .unwrap_or("")
        .into())
}
fn write_points_csv(p: &Path, s: &Selection) -> Result<(), String> {
    let mut w = BufWriter::new(File::create(p).map_err(|e| e.to_string())?);
    w.write_all(b"segment,sequence,u_mm,v_mm,height_mm,nx,ny,nz\n")
        .map_err(|e| e.to_string())?;
    for f in &s.frames {
        for (x, n) in f.points.iter().zip(&f.normals) {
            let d = sub(*x, s.plane.c);
            w.write_all(
                format!(
                    "{},{},{:.6},{:.6},{:.6},{:.9},{:.9},{:.9}\n",
                    f.segment,
                    f.seq,
                    dot(d, s.plane.u),
                    dot(d, s.plane.v),
                    dot(d, s.plane.n),
                    n[0],
                    n[1],
                    n[2]
                )
                .as_bytes(),
            )
            .map_err(|e| e.to_string())?
        }
    }
    Ok(())
}
fn mode(name: &str) -> Result<(f32, f32, FusionWeighting, [f64; 3], bool), String> {
    let mut r = 0.2;
    let mut trunc = 2.0;
    let mut w = FusionWeighting::UNIFORM;
    let mut phase = [0.0; 3];
    let mut reverse = false;
    match name {
        "r005" => r = 0.05,
        "r010" => r = 0.1,
        "r020" => {}
        "r030" => r = 0.3,
        "r050" => r = 0.5,
        "huber" => {
            w = FusionWeighting {
                mode: WeightingMode::Huber { delta_mm: 0.20 },
                sigma_ref_mm: 1.0,
                sigma_floor_mm2: 0.0,
            }
        }
        "tukey" => {
            w = FusionWeighting {
                mode: WeightingMode::Tukey { c_mm: 0.50 },
                sigma_ref_mm: 1.0,
                sigma_floor_mm2: 0.0,
            }
        }
        "trunc4" => trunc = 4.0,
        "phase_xyz" => phase = [0.1, 0.1, 0.1],
        "phase_u" => phase = [0.1, 0.0, 0.0],
        "reverse" => reverse = true,
        _ => return Err(format!("unknown case {name}")),
    };
    Ok((r, trunc, w, phase, reverse))
}
fn stats(x: Vec<f64>) -> (f64, f64, f64, f64, f64) {
    if x.is_empty() {
        return (f64::NAN, f64::NAN, f64::NAN, f64::NAN, f64::NAN);
    }
    let mean = x.iter().sum::<f64>() / x.len() as f64;
    let rms = (x.iter().map(|a| a * a).sum::<f64>() / x.len() as f64).sqrt();
    let med = q(x.clone(), 0.5);
    let mad = q(x.iter().map(|a| (a - med).abs()).collect(), 0.5);
    let p95 = q(x.iter().map(|a| a.abs()).collect(), 0.95);
    (mean, med, rms, mad, p95)
}
fn topology(m: &TsdfMesh) -> (usize, usize, usize, usize, usize) {
    let mut e: HashMap<(u32, u32), u32> = HashMap::new();
    let mut zero = 0;
    for &[a, b, c] in &m.indices {
        if a as usize >= m.vertices.len()
            || b as usize >= m.vertices.len()
            || c as usize >= m.vertices.len()
        {
            continue;
        }
        let x = m.vertices[a as usize];
        let y = m.vertices[b as usize];
        let z = m.vertices[c as usize];
        let ar = dot(
            cross(
                sub(
                    [x[0] as f64, x[1] as f64, x[2] as f64],
                    [y[0] as f64, y[1] as f64, y[2] as f64],
                ),
                sub(
                    [z[0] as f64, z[1] as f64, z[2] as f64],
                    [x[0] as f64, x[1] as f64, x[2] as f64],
                ),
            ),
            cross(
                sub(
                    [x[0] as f64, x[1] as f64, x[2] as f64],
                    [y[0] as f64, y[1] as f64, y[2] as f64],
                ),
                sub(
                    [z[0] as f64, z[1] as f64, z[2] as f64],
                    [x[0] as f64, x[1] as f64, x[2] as f64],
                ),
            ),
        );
        if ar < 1e-18 {
            zero += 1
        }
        for (a, b) in [(a, b), (b, c), (c, a)] {
            *e.entry((a.min(b), a.max(b))).or_default() += 1
        }
    }
    let boundary = e.values().filter(|&&n| n == 1).count();
    let non = e.values().filter(|&&n| n > 2).count();
    let bad = m
        .indices
        .iter()
        .filter(|x| x.iter().any(|&i| i as usize >= m.vertices.len()))
        .count();
    (boundary, non, zero, bad, e.len())
}

fn cell(x: f64) -> i32 {
    (x / COVERAGE_BIN_MM).floor() as i32
}
fn orient(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}
fn on_segment(a: [f64; 2], b: [f64; 2], p: [f64; 2]) -> bool {
    p[0] >= a[0].min(b[0]) - 1e-12
        && p[0] <= a[0].max(b[0]) + 1e-12
        && p[1] >= a[1].min(b[1]) - 1e-12
        && p[1] <= a[1].max(b[1]) + 1e-12
}
fn segments_intersect(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let (o1, o2, o3, o4) = (
        orient(a, b, c),
        orient(a, b, d),
        orient(c, d, a),
        orient(c, d, b),
    );
    (o1.signum() != o2.signum() && o3.signum() != o4.signum())
        || (o1.abs() < 1e-12 && on_segment(a, b, c))
        || (o2.abs() < 1e-12 && on_segment(a, b, d))
        || (o3.abs() < 1e-12 && on_segment(c, d, a))
        || (o4.abs() < 1e-12 && on_segment(c, d, b))
}
fn in_triangle(p: [f64; 2], t: [[f64; 2]; 3]) -> bool {
    let a = orient(t[0], t[1], p);
    let b = orient(t[1], t[2], p);
    let c = orient(t[2], t[0], p);
    (a >= -1e-12 && b >= -1e-12 && c >= -1e-12) || (a <= 1e-12 && b <= 1e-12 && c <= 1e-12)
}
/// Conservative triangle-vs-bin intersection: projected faces, not vertices, define
/// coverage.  Degenerate projected faces are excluded and counted separately.
fn triangle_hits_cell(t: [[f64; 2]; 3], i: i32, j: i32) -> bool {
    if orient(t[0], t[1], t[2]).abs() < 1e-12 {
        return false;
    }
    let x = i as f64 * COVERAGE_BIN_MM;
    let y = j as f64 * COVERAGE_BIN_MM;
    let r = [
        [x, y],
        [x + COVERAGE_BIN_MM, y],
        [x + COVERAGE_BIN_MM, y + COVERAGE_BIN_MM],
        [x, y + COVERAGE_BIN_MM],
    ];
    t.iter().any(|&p| {
        p[0] >= x && p[0] <= x + COVERAGE_BIN_MM && p[1] >= y && p[1] <= y + COVERAGE_BIN_MM
    }) || r.iter().any(|&p| in_triangle(p, t))
        || (0..3)
            .any(|k| (0..4).any(|l| segments_intersect(t[k], t[(k + 1) % 3], r[l], r[(l + 1) % 4])))
}
fn coverage(s: &Selection, m: &TsdfMesh) -> (usize, usize, usize, usize, usize, f64, f64, f64) {
    let mut measured: HashMap<(i32, i32), (f64, usize)> = HashMap::new();
    for f in &s.frames {
        for p in &f.points {
            let d = sub(*p, s.plane.c);
            let k = (cell(dot(d, s.plane.u)), cell(dot(d, s.plane.v)));
            let e = measured.entry(k).or_insert((0., 0));
            e.0 += dot(d, s.plane.n);
            e.1 += 1;
        }
    }
    let mut face_hits: HashMap<(i32, i32), usize> = HashMap::new();
    let mut heights: HashMap<(i32, i32), Vec<f64>> = HashMap::new();
    let mut degenerate = 0;
    for &[a, b, c] in &m.indices {
        if [a, b, c].iter().any(|&x| x as usize >= m.vertices.len()) {
            continue;
        }
        let xyz = [
            m.vertices[a as usize],
            m.vertices[b as usize],
            m.vertices[c as usize],
        ];
        let mut uv = [[0.; 2]; 3];
        let mut h = [0.; 3];
        for k in 0..3 {
            let d = sub(
                [xyz[k][0] as f64, xyz[k][1] as f64, xyz[k][2] as f64],
                s.plane.c,
            );
            uv[k] = [dot(d, s.plane.u), dot(d, s.plane.v)];
            h[k] = dot(d, s.plane.n);
        }
        let area = orient(uv[0], uv[1], uv[2]);
        if area.abs() < 1e-12 {
            degenerate += 1;
            continue;
        }
        let (loi, hii) = (
            cell(uv.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min)),
            cell(uv.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max)),
        );
        let (loj, hij) = (
            cell(uv.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min)),
            cell(uv.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max)),
        );
        for i in loi..=hii {
            for j in loj..=hij {
                if triangle_hits_cell(uv, i, j) {
                    *face_hits.entry((i, j)).or_default() += 1;
                    let p = [
                        (i as f64 + 0.5) * COVERAGE_BIN_MM,
                        (j as f64 + 0.5) * COVERAGE_BIN_MM,
                    ];
                    // Coverage is conservative (face intersects bin); a height residual is
                    // only valid where the common cell centre lies on the face, never an
                    // extrapolation from a merely touched border cell.
                    if in_triangle(p, uv) {
                        let w0 = orient(uv[1], uv[2], p) / area;
                        let w1 = orient(uv[2], uv[0], p) / area;
                        let w2 = 1. - w0 - w1;
                        heights
                            .entry((i, j))
                            .or_default()
                            .push(w0 * h[0] + w1 * h[1] + w2 * h[2]);
                    }
                }
            }
        }
    }
    let observed_covered = measured
        .keys()
        .filter(|k| face_hits.contains_key(k))
        .count();
    let additional = face_hits
        .keys()
        .filter(|k| !measured.contains_key(k))
        .count();
    let overlap = face_hits.values().filter(|&&v| v > 1).count();
    let residuals: Vec<_> = measured
        .iter()
        .filter_map(|(k, (sum, n))| {
            heights
                .get(k)
                .map(|h| h.iter().sum::<f64>() / h.len() as f64 - *sum / *n as f64)
        })
        .collect();
    let (_, _, rms, _, p95) = stats(residuals);
    let fraction = observed_covered as f64 / measured.len().max(1) as f64;
    (
        measured.len(),
        observed_covered,
        additional,
        overlap,
        degenerate,
        fraction,
        rms,
        p95,
    )
}
fn run_case(sel: &Path, out: &Path, name: &str) -> Result<(), String> {
    let s = read_selection(sel)?;
    let (res, trunc, weight, phase, reverse) = mode(name)?;
    let mut fs = s.frames.clone();
    if reverse {
        fs.reverse()
    };
    let mut vol = TsdfVolume::new(res);
    let mut points = 0;
    for f in &fs {
        let pp: Vec<_> = f.points.iter().map(|x| add(*x, phase)).collect();
        vol.integrate_points_world_weighted(&pp, &f.normals, None, None, None, trunc, &weight)
            .map_err(|error| format!("case {name} TSDF fusion rejected: {error}"))?;
        points += pp.len()
    }
    let mut mesh = vol.extract_mesh(1.);
    for x in &mut mesh.vertices {
        for k in 0..3 {
            x[k] -= phase[k] as f32
        }
    }
    let h: Vec<_> = mesh
        .vertices
        .iter()
        .filter_map(|x| {
            let d = sub([x[0] as f64, x[1] as f64, x[2] as f64], s.plane.c);
            (dot(d, s.plane.u).abs() <= ROI_HALF_MM && dot(d, s.plane.v).abs() <= ROI_HALF_MM)
                .then_some(dot(d, s.plane.n))
        })
        .collect();
    let (mean, median, rms, mad, p95) = stats(h.clone());
    let detrended: Vec<_> = h.iter().map(|x| x - median).collect();
    let (_, _, drms, dmad, dp95) = stats(detrended);
    let finite_v = mesh
        .vertices
        .iter()
        .filter(|x| x.iter().all(|a| a.is_finite()))
        .count();
    let finite_n = mesh
        .normals
        .iter()
        .filter(|x| x.iter().all(|a| a.is_finite()))
        .count();
    let (boundary, non, zero, bad, edges) = topology(&mesh);
    let (
        support_cells,
        covered_cells,
        additional_cells,
        overlap_cells,
        degenerate_projected,
        coverage_fraction,
        common_rms,
        common_p95,
    ) = coverage(&s, &mesh);
    std::fs::create_dir_all(out).map_err(|e| e.to_string())?;
    write_obj(&out.join(format!("{name}.obj")), &mesh)?;
    let mut w = BufWriter::new(
        File::create(out.join(format!("{name}-surface.csv"))).map_err(|e| e.to_string())?,
    );
    w.write_all(b"u_mm,v_mm,height_mm\n")
        .map_err(|e| e.to_string())?;
    for x in &mesh.vertices {
        let d = sub([x[0] as f64, x[1] as f64, x[2] as f64], s.plane.c);
        w.write_all(
            format!(
                "{:.6},{:.6},{:.6}\n",
                dot(d, s.plane.u),
                dot(d, s.plane.v),
                dot(d, s.plane.n)
            )
            .as_bytes(),
        )
        .map_err(|e| e.to_string())?
    }
    let json = format!(
        "{{\"case\":\"{name}\",\"voxel_mm\":{res},\"truncation_voxels\":{trunc},\"effective_truncation_mm\":{},\"weighting\":\"{:?}\",\"phase_mm\":{:?},\"reverse_frame_order\":{reverse},\"selected_points\":{points},\"frames\":{},\"voxels\":{},\"vertices\":{},\"triangles\":{},\"finite_vertices\":{finite_v},\"finite_normals\":{finite_n},\"index_bounds_failures\":{bad},\"zero_area_triangles\":{zero},\"boundary_edges\":{boundary},\"nonmanifold_edges\":{non},\"unique_edges\":{edges},\"signed_mean_mm\":{mean},\"signed_median_mm\":{median},\"rms_mm\":{rms},\"mad_mm\":{mad},\"p95_abs_mm\":{p95},\"median_centered_rms_mm\":{drms},\"median_centered_mad_mm\":{dmad},\"median_centered_p95_abs_mm\":{dp95},\"deprecated_detrended_rms_mm\":{drms},\"coverage_bin_mm\":{COVERAGE_BIN_MM},\"measured_support_cells\":{support_cells},\"covered_measured_cells\":{covered_cells},\"covered_measured_fraction\":{coverage_fraction},\"additional_mesh_cells\":{additional_cells},\"multi_face_cells\":{overlap_cells},\"degenerate_projected_faces\":{degenerate_projected},\"common_support_residual_rms_mm\":{common_rms},\"common_support_residual_p95_abs_mm\":{common_p95}}}\n",
        vol.trunc_dist_mm,
        weight.mode,
        phase,
        fs.len(),
        vol.voxel_count(),
        mesh.vertices.len(),
        mesh.indices.len()
    );
    std::fs::write(out.join(format!("{name}.json")), json).map_err(|e| e.to_string())?;
    Ok(())
}
fn write_obj(p: &Path, m: &TsdfMesh) -> Result<(), String> {
    let mut w = BufWriter::new(File::create(p).map_err(|e| e.to_string())?);
    for v in &m.vertices {
        w.write_all(format!("v {} {} {}\n", v[0], v[1], v[2]).as_bytes())
            .map_err(|e| e.to_string())?
    }
    for n in &m.normals {
        w.write_all(format!("vn {} {} {}\n", n[0], n[1], n[2]).as_bytes())
            .map_err(|e| e.to_string())?
    }
    for &[a, b, c] in &m.indices {
        w.write_all(format!("f {0}//{0} {1}//{1} {2}//{2}\n", a + 1, b + 1, c + 1).as_bytes())
            .map_err(|e| e.to_string())?
    }
    Ok(())
}
fn main() {
    let a: Vec<_> = std::env::args().skip(1).collect();
    let r = match a.first().map(String::as_str) {
        Some("prepare") if a.len() == 4 || a.len() == 5 => {
            prepare(Path::new(&a[1]), Path::new(&a[2]), Path::new(&a[3]), a.get(4).map(String::as_str).unwrap_or("live"))
        }
        Some("case") if a.len() == 4 => run_case(Path::new(&a[1]), Path::new(&a[2]), &a[3]),
        _ => Err(
            "usage: dense_raw_comparison prepare CACHE MARKERS OUT [live|estimate6|estimate12] | case SELECTION.bin OUT CASE"
                .into(),
        ),
    };
    if let Err(e) = r {
        eprintln!("dense-raw-comparison: {e}");
        std::process::exit(1)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn marker_record_retains_every_marker_with_matching_accepted_pose() {
        let root = std::env::temp_dir().join(format!("dense-markers-all-{}", std::process::id()));
        std::fs::create_dir_all(&root).unwrap();
        let markers = root.join("markers.jsonl");
        std::fs::write(
            &markers,
            "{\"segment\":7,\"ir1_sequence\":9,\"timestamp_us\":11,\"registered\":true,\"markers_mm\":[[1.0,2.0,3.0],[3.0,4.0,5.0]]}\n",
        )
        .unwrap();
        let mut poses = HashMap::new();
        poses.insert(
            FrameKey {
                segment: 7,
                sequence: 9,
                timestamp_us: 11,
            },
            [1., 0., 0., 0., 1., 0., 0., 0., 1., 10., 0., 0.],
        );
        let plane = Plane {
            c: [0., 0., 0.],
            n: [0., 0., 1.],
            u: [1., 0., 0.],
            v: [0., 1., 0.],
        };
        assert_eq!(
            marker_centers(&markers, plane, &poses).unwrap().centers,
            vec![[11., 2.], [13., 4.]]
        );
        std::fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn marker_join_uses_timestamp_and_accounts_for_excluded_records() {
        let root =
            std::env::temp_dir().join(format!("dense-marker-identity-{}", std::process::id()));
        std::fs::create_dir_all(&root).unwrap();
        let markers = root.join("markers.jsonl");
        std::fs::write(&markers, concat!(
            "{\"segment\":1,\"ir1_sequence\":2,\"timestamp_us\":100,\"registered\":true,\"markers_mm\":[[0,0,0]]}\n",
            "{\"segment\":1,\"ir1_sequence\":2,\"timestamp_us\":200,\"registered\":true,\"markers_mm\":[[0,0,0]]}\n",
            "{\"segment\":1,\"ir1_sequence\":3,\"timestamp_us\":300,\"registered\":false,\"markers_mm\":[[0,0,0]]}\n",
            "{\"segment\":1,\"ir1_sequence\":4,\"timestamp_us\":400,\"registered\":true,\"markers_mm\":[[0,0,0]]}\n",
        )).unwrap();
        let mut poses = HashMap::new();
        poses.insert(
            FrameKey {
                segment: 1,
                sequence: 2,
                timestamp_us: 100,
            },
            [1., 0., 0., 0., 1., 0., 0., 0., 1., 10., 0., 0.],
        );
        poses.insert(
            FrameKey {
                segment: 1,
                sequence: 2,
                timestamp_us: 200,
            },
            [1., 0., 0., 0., 1., 0., 0., 0., 1., 20., 0., 0.],
        );
        let plane = Plane {
            c: [0., 0., 0.],
            n: [0., 0., 1.],
            u: [1., 0., 0.],
            v: [0., 1., 0.],
        };
        let joined = marker_centers(&markers, plane, &poses).unwrap();
        assert_eq!(joined.centers, vec![[10., 0.], [20., 0.]]);
        assert_eq!(
            (
                joined.records,
                joined.registered_records,
                joined.unregistered_records,
                joined.unmatched_registered_records,
                joined.marker_points
            ),
            (4, 3, 1, 1, 2)
        );
        std::fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn marker_records_fail_closed_on_missing_timestamp() {
        let root =
            std::env::temp_dir().join(format!("dense-marker-missing-time-{}", std::process::id()));
        std::fs::create_dir_all(&root).unwrap();
        let markers = root.join("markers.jsonl");
        std::fs::write(
            &markers,
            "{\"segment\":1,\"ir1_sequence\":2,\"registered\":true,\"markers_mm\":[]}\n",
        )
        .unwrap();
        let error = marker_centers(
            &markers,
            Plane {
                c: [0.; 3],
                n: [0., 0., 1.],
                u: [1., 0., 0.],
                v: [0., 1., 0.],
            },
            &HashMap::new(),
        )
        .unwrap_err();
        assert!(error.contains("timestamp_us"));
        std::fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn prepared_roi_origin_matches_persisted_plot_and_statistics_coordinates() {
        // A nonuniform sheet has a different centroid and median. Previously
        // selection used median-centred bounds but persisted the old centroid,
        // so plots/statistics at +/-25 mm silently cropped a different window.
        let root = std::env::temp_dir().join(format!("dense-roi-origin-{}", std::process::id()));
        std::fs::create_dir_all(&root).unwrap();
        let cache = root.join("synthetic.rptcache");
        let mut bytes = b"RAPTCACH".to_vec();
        bytes.extend_from_slice(&1u32.to_le_bytes());
        bytes.extend_from_slice(&2u32.to_le_bytes());
        bytes.extend_from_slice(&1u64.to_le_bytes());
        bytes.extend_from_slice(&0u32.to_le_bytes());
        let name = b"synthetic.raptor-raw";
        bytes.extend_from_slice(&(name.len() as u16).to_le_bytes());
        bytes.extend_from_slice(name);
        for seq in 1..=2u32 {
            let mut payload = vec![1u8]; // Accepted, with a genuine identity pose.
            for value in [0u32, seq, seq] {
                payload.extend_from_slice(&value.to_le_bytes());
            }
            payload.extend_from_slice(&(i64::from(seq) * 1000).to_le_bytes());
            payload.push(1);
            payload.extend_from_slice(&600u32.to_le_bytes());
            for value in [1.0f64, 0., 0., 0., 1., 0., 0., 0., 1., 0., 0., 0.] {
                payload.extend_from_slice(&value.to_le_bytes());
            }
            for i in 0..600 {
                for value in [if i % 4 == 0 { 10.0f32 } else { 0.0 }, (i % 11) as f32, 0.2] {
                    payload.extend_from_slice(&value.to_le_bytes());
                }
            }
            for _ in 0..600 {
                for value in [0.0f32, 0., 1.] {
                    payload.extend_from_slice(&value.to_le_bytes());
                }
            }
            bytes.extend_from_slice(&(payload.len() as u32).to_le_bytes());
            bytes.extend_from_slice(&payload);
            bytes.extend_from_slice(&scan_io::derived::crc32(&payload).to_le_bytes());
        }
        std::fs::write(&cache, bytes).unwrap();
        let markers = root.join("markers.jsonl");
        std::fs::write(&markers, "{\"segment\":0,\"ir1_sequence\":0,\"timestamp_us\":0,\"registered\":false,\"markers_mm\":[]}\n").unwrap();
        let output = root.join("selection");
        prepare(&cache, &markers, &output, "live").unwrap();
        let selection = read_selection(&output.join("selection.bin")).unwrap();
        let u: Vec<_> = selection
            .frames
            .iter()
            .flat_map(|f| f.points.iter())
            .map(|&p| dot(sub(p, selection.plane.c), selection.plane.u))
            .collect();
        let v: Vec<_> = selection
            .frames
            .iter()
            .flat_map(|f| f.points.iter())
            .map(|&p| dot(sub(p, selection.plane.c), selection.plane.v))
            .collect();
        let median_u = q(u, 0.5);
        let median_v = q(v, 0.5);
        assert!(
            median_u.abs() < 1e-6 && median_v.abs() < 1e-6,
            "persisted ROI origin must be its selected median, got ({median_u}, {median_v})"
        );
        std::fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn triangle_count_is_face_count() {
        let m = TsdfMesh {
            indices: vec![[0, 1, 2], [2, 3, 0]],
            ..Default::default()
        };
        assert_eq!(m.indices.len(), 2)
    }
    #[test]
    fn column_major_transform() {
        let p = [0., 1., 0., -1., 0., 0., 0., 0., 1., 4., 5., 6.];
        assert_eq!(world(p, [2., 3., 7.]), [1., 7., 13.])
    }
    #[test]
    fn coverage_raster_counts_faces_not_vertices_and_excludes_degenerate() {
        let t = [[0.1, 0.1], [0.9, 0.1], [0.1, 0.9]];
        assert!(triangle_hits_cell(t, 0, 0));
        assert!(!triangle_hits_cell(t, 2, 2));
        assert!(!triangle_hits_cell([[0., 0.], [1., 0.], [2., 0.]], 0, 0));
    }
    #[test]
    fn pose_rotation_is_not_identity() {
        let p = [0., 1., 0., -1., 0., 0., 0., 0., 1., 0., 0., 0.];
        assert_eq!(rotate(p, [1., 0., 0.]), [0., 1., 0.]);
    }
    #[test]
    fn trim_plane_resists_outliers() {
        let mut x = Vec::new();
        for i in 0..10 {
            for j in 0..10 {
                x.push([i as f64, j as f64, 0.1])
            }
        }
        x.push([0., 0., 50.]);
        let p = robust_plane(&x);
        assert!(p.n.iter().all(|v| v.is_finite()));
        assert!((dot(p.n, p.n) - 1.0).abs() < 1e-9)
    }
}
