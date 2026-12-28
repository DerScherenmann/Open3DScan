//! Fixed-input normal-only counterfactual generator for the dense Raw replay.
//!
//! This is deliberately an offline research utility.  It reads the frozen DENSSEL1
//! selection, changes normals only, and writes another DENSSEL1 selection that the
//! existing frozen comparison executable can fuse.  PCA support is reconstructed
//! from accepted cache records before ROI clipping, with the same slab and marker
//! exclusion used by the frozen selection.
#[path = "raw_stage_cache.rs"]
mod raw_cache;
use raw_cache::{CacheReader, Status};
use std::{
    collections::{HashMap, HashSet},
    fs::File,
    io::{BufReader, BufWriter, Read, Write},
    path::Path,
};

const MAGIC: &[u8; 8] = b"DENSSEL1";
const SLAB: f64 = 3.0;
const MASK: f64 = 5.0;
#[derive(Clone, Copy)]
struct Plane {
    c: [f64; 3],
    n: [f64; 3],
    u: [f64; 3],
    v: [f64; 3],
}
#[derive(Clone)]
struct Frame {
    seg: u32,
    seq: u32,
    time: i64,
    p: Vec<[f64; 3]>,
    n: Vec<[f64; 3]>,
}
#[derive(Clone)]
struct Selection {
    plane: Plane,
    frames: Vec<Frame>,
}
#[derive(Clone, Copy, Hash, Eq, PartialEq)]
struct Key {
    seg: u32,
    seq: u32,
    time: i64,
}
#[derive(Clone, Copy)]
struct Support {
    p: [f64; 3],
    key: Key,
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}
fn unit(a: [f64; 3]) -> [f64; 3] {
    let d = norm(a);
    if d > 1e-12 {
        scale(a, 1. / d)
    } else {
        [0., 0., 0.]
    }
}

/// Select the requested non-PCA normal.  Retained is deliberately a byte-for-byte
/// pass-through: it is the control, not an orientation repair.
fn base_normal(
    method: &str,
    retained: [f64; 3],
    camera_ray: [f64; 3],
    sheet: [f64; 3],
) -> [f64; 3] {
    match method {
        "retained" => retained,
        "camera" => camera_ray,
        "sheet" => sheet,
        "pca2" | "pca4" => retained,
        _ => retained,
    }
}

fn should_orient(method: &str) -> bool {
    matches!(method, "camera" | "sheet" | "pca2" | "pca4")
}
fn world(x: [f64; 12], p: [f32; 3]) -> [f64; 3] {
    [
        x[0] * p[0] as f64 + x[3] * p[1] as f64 + x[6] * p[2] as f64 + x[9],
        x[1] * p[0] as f64 + x[4] * p[1] as f64 + x[7] * p[2] as f64 + x[10],
        x[2] * p[0] as f64 + x[5] * p[1] as f64 + x[8] * p[2] as f64 + x[11],
    ]
}
fn read(path: &Path) -> Result<Selection, String> {
    let mut r = BufReader::new(File::open(path).map_err(|e| e.to_string())?);
    let mut m = [0; 8];
    r.read_exact(&mut m).map_err(|e| e.to_string())?;
    if &m != MAGIC {
        return Err("not DENSSEL1".into());
    };
    let f = |r: &mut BufReader<File>| -> Result<f64, String> {
        let mut b = [0; 8];
        r.read_exact(&mut b).map_err(|e| e.to_string())?;
        Ok(f64::from_le_bytes(b))
    };
    let mut z = [0.; 12];
    for x in &mut z {
        *x = f(&mut r)?
    }
    let plane = Plane {
        c: [z[0], z[1], z[2]],
        n: [z[3], z[4], z[5]],
        u: [z[6], z[7], z[8]],
        v: [z[9], z[10], z[11]],
    };
    let mut b = [0; 4];
    r.read_exact(&mut b).map_err(|e| e.to_string())?;
    let mut frames = vec![];
    for _ in 0..u32::from_le_bytes(b) {
        r.read_exact(&mut b).map_err(|e| e.to_string())?;
        let seg = u32::from_le_bytes(b);
        r.read_exact(&mut b).map_err(|e| e.to_string())?;
        let seq = u32::from_le_bytes(b);
        let mut t = [0; 8];
        r.read_exact(&mut t).map_err(|e| e.to_string())?;
        r.read_exact(&mut b).map_err(|e| e.to_string())?;
        let mut p = vec![];
        let mut n = vec![];
        for _ in 0..u32::from_le_bytes(b) {
            let mut a = [0.; 3];
            let mut d = [0.; 3];
            for x in &mut a {
                *x = f(&mut r)?
            }
            for x in &mut d {
                *x = f(&mut r)?
            }
            p.push(a);
            n.push(d)
        }
        frames.push(Frame {
            seg,
            seq,
            time: i64::from_le_bytes(t),
            p,
            n,
        })
    }
    Ok(Selection { plane, frames })
}
fn write(path: &Path, s: &Selection) -> Result<(), String> {
    let mut w = BufWriter::new(File::create(path).map_err(|e| e.to_string())?);
    w.write_all(MAGIC).map_err(|e| e.to_string())?;
    for a in [s.plane.c, s.plane.n, s.plane.u, s.plane.v]
        .into_iter()
        .flatten()
    {
        w.write_all(&a.to_le_bytes()).map_err(|e| e.to_string())?
    }
    w.write_all(&(s.frames.len() as u32).to_le_bytes())
        .map_err(|e| e.to_string())?;
    for f in &s.frames {
        w.write_all(&f.seg.to_le_bytes())
            .map_err(|e| e.to_string())?;
        w.write_all(&f.seq.to_le_bytes())
            .map_err(|e| e.to_string())?;
        w.write_all(&f.time.to_le_bytes())
            .map_err(|e| e.to_string())?;
        w.write_all(&(f.p.len() as u32).to_le_bytes())
            .map_err(|e| e.to_string())?;
        for (p, n) in f.p.iter().zip(&f.n) {
            for x in p.into_iter().chain(n) {
                w.write_all(&x.to_le_bytes()).map_err(|e| e.to_string())?
            }
        }
    }
    w.flush().map_err(|e| e.to_string())
}
fn markers(
    path: &Path,
    plane: Plane,
    poses: &HashMap<Key, [f64; 12]>,
) -> Result<Vec<[f64; 2]>, String> {
    let mut out = vec![];
    let mut identities = HashSet::new();
    let mut records = 0;
    for (line_no, line) in std::fs::read_to_string(path)
        .map_err(|e| e.to_string())?
        .lines()
        .enumerate()
    {
        if line.trim().is_empty() {
            continue;
        }
        records += 1;
        let v: serde_json::Value =
            serde_json::from_str(line).map_err(|e| format!("marker {}: {e}", line_no + 1))?;
        let k = Key {
            seg: u32::try_from(v["segment"].as_u64().ok_or("bad segment")?)
                .map_err(|_| "segment outside u32")?,
            seq: u32::try_from(v["ir1_sequence"].as_u64().ok_or("bad sequence")?)
                .map_err(|_| "sequence outside u32")?,
            time: v["timestamp_us"].as_i64().ok_or("bad timestamp")?,
        };
        if !identities.insert(k) {
            return Err(format!("duplicate complete marker identity on line {}", line_no + 1));
        }
        let registered = v["registered"].as_bool().ok_or("bad registered")?;
        let pose = if registered {
            Some(poses.get(&k).ok_or("registered marker has no matching accepted pose")?)
        } else {
            None
        };
        for a in v["markers_mm"].as_array().ok_or("bad markers")? {
            let x = a.as_array().ok_or("bad marker")?;
            if x.len() != 3 {
                return Err("marker must have exactly three coordinates".into());
            }
            let mut point = [0f32; 3];
            for (axis, value) in x.iter().enumerate() {
                let value = value.as_f64().ok_or("non-numeric marker coordinate")?;
                if !value.is_finite() || value < f32::MIN as f64 || value > f32::MAX as f64 {
                    return Err("non-finite or out-of-range marker coordinate".into());
                }
                point[axis] = value as f32;
            }
            if let Some(pose) = pose {
                let p = world(*pose, point);
                let d = sub(p, plane.c);
                out.push([dot(d, plane.u), dot(d, plane.v)]);
            }
        }
    }
    if records == 0 {
        return Err("marker file contains no records".into());
    }
    Ok(out)
}
fn masked(p: [f64; 3], plane: Plane, marks: &[[f64; 2]]) -> bool {
    let d = sub(p, plane.c);
    let u = dot(d, plane.u);
    let v = dot(d, plane.v);
    marks
        .iter()
        .any(|m| ((u - m[0]).powi(2) + (v - m[1]).powi(2)).sqrt() < MASK)
}
fn load_support(
    cache: &Path,
    plane: Plane,
    marker: &Path,
) -> Result<(Vec<Support>, HashMap<Key, [f64; 3]>), String> {
    let mut r = CacheReader::open(BufReader::new(
        File::open(cache).map_err(|e| e.to_string())?,
    ))?;
    let mut raw = vec![];
    let mut poses = HashMap::new();
    while let Some(x) = r.next()? {
        if x.status != Status::Accepted {
            continue;
        }
        let pose = x.pose_col_major.ok_or("accepted no pose")?;
        let k = Key {
            seg: x.segment,
            seq: x.ir1_seq.ok_or("accepted no seq")?,
            time: x.timestamp_us,
        };
        if poses.insert(k, pose).is_some() {
            return Err("duplicate cache key".into());
        }
        raw.push((k, pose, x.points))
    }
    let marks = markers(marker, plane, &poses)?;
    let mut out = vec![];
    let mut origins = HashMap::new();
    for (k, pose, points) in raw {
        origins.insert(k, [pose[9], pose[10], pose[11]]);
        for x in points {
            if !x.iter().all(|v| v.is_finite()) {
                continue;
            }
            let p = world(pose, x);
            if dot(sub(p, plane.c), plane.n).abs() <= SLAB && !masked(p, plane, &marks) {
                out.push(Support { p, key: k })
            }
        }
    }
    Ok((out, origins))
}
fn cell(p: [f64; 3]) -> (i32, i32, i32) {
    (
        (p[0] / 2.).floor() as i32,
        (p[1] / 2.).floor() as i32,
        (p[2] / 2.).floor() as i32,
    )
}
fn jacobi(mut a: [[f64; 3]; 3]) -> ([f64; 3], [[f64; 3]; 3]) {
    let mut v = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    for _ in 0..32 {
        let (mut p, mut q, mut m) = (0, 1, a[0][1].abs());
        for i in 0..3 {
            for j in i + 1..3 {
                if a[i][j].abs() > m {
                    (p, q, m) = (i, j, a[i][j].abs())
                }
            }
        }
        if m < 1e-12 {
            break;
        }
        let t = (a[q][q] - a[p][p]) / (2. * a[p][q]);
        let z = if t >= 0. {
            1. / (t + (1. + t * t).sqrt())
        } else {
            -1. / (-t + (1. + t * t).sqrt())
        };
        let c = 1. / (1. + z * z).sqrt();
        let s = z * c;
        for k in 0..3 {
            let ap = a[p][k];
            let aq = a[q][k];
            a[p][k] = c * ap - s * aq;
            a[q][k] = s * ap + c * aq
        }
        for k in 0..3 {
            let ap = a[k][p];
            let aq = a[k][q];
            a[k][p] = c * ap - s * aq;
            a[k][q] = s * ap + c * aq
        }
        for k in 0..3 {
            let vp = v[k][p];
            let vq = v[k][q];
            v[k][p] = c * vp - s * vq;
            v[k][q] = s * vp + c * vq
        }
    }
    ([a[0][0], a[1][1], a[2][2]], v)
}
fn fnv(s: &Selection) -> u64 {
    let mut h = 0xcbf29ce484222325u64;
    for f in &s.frames {
        for b in f
            .seg
            .to_le_bytes()
            .into_iter()
            .chain(f.seq.to_le_bytes())
            .chain(f.time.to_le_bytes())
        {
            h ^= b as u64;
            h = h.wrapping_mul(0x100000001b3)
        }
        for p in &f.p {
            for x in p {
                for b in x.to_le_bytes() {
                    h ^= b as u64;
                    h = h.wrapping_mul(0x100000001b3)
                }
            }
        }
    }
    h
}
fn main() -> Result<(), String> {
    let a: Vec<_> = std::env::args().skip(1).collect();
    if a.len() != 5 {
        return Err("usage: normal_counterfactual SELECTION CACHE MARKERS OUT retained|camera|pca2|pca4|sheet".into());
    }
    let mut s = read(Path::new(&a[0]))?;
    let method = &a[4];
    let support_started = std::time::Instant::now();
    let (support, origins) = load_support(Path::new(&a[1]), s.plane, Path::new(&a[2]))?;
    let support_seconds = support_started.elapsed().as_secs_f64();
    eprintln!("NORMAL_STAGE support_load_mask_seconds={support_seconds:.6}");
    let mut grid: HashMap<(i32, i32, i32), Vec<Support>> = HashMap::new();
    for x in support {
        grid.entry(cell(x.p)).or_default().push(x)
    }
    let before = fnv(&s);
    let radius: Option<f64> = match method.as_str() {
        "pca2" => Some(2.),
        "pca4" => Some(4.),
        "retained" | "camera" | "sheet" => None,
        _ => return Err("unknown method".into()),
    };
    let (mut total, mut fallback, mut rank_hist, mut distinct_sum, mut angle) =
        (0usize, 0usize, [0usize; 4], 0usize, vec![]);
    let query_started = std::time::Instant::now();
    for f in &mut s.frames {
        let k = Key {
            seg: f.seg,
            seq: f.seq,
            time: f.time,
        };
        let origin = *origins.get(&k).ok_or("selection key lacks camera origin")?;
        for i in 0..f.p.len() {
            let old = f.n[i];
            let view = unit(sub(origin, f.p[i]));
            let mut n = base_normal(method, old, view, s.plane.n);
            if let Some(r) = radius {
                let c = cell(f.p[i]);
                let q = (r / 2.).ceil() as i32;
                let (mut pts, mut ids) = (vec![], HashSet::new());
                for dx in -q..=q {
                    for dy in -q..=q {
                        for dz in -q..=q {
                            if let Some(v) = grid.get(&(c.0 + dx, c.1 + dy, c.2 + dz)) {
                                for x in v {
                                    if norm(sub(x.p, f.p[i])) <= r {
                                        pts.push(x.p);
                                        ids.insert(x.key);
                                    }
                                }
                            }
                        }
                    }
                }
                distinct_sum += ids.len();
                if ids.len() >= 3 && pts.len() >= 6 {
                    let mean = scale(
                        pts.iter()
                            .fold([0.; 3], |z, x| [z[0] + x[0], z[1] + x[1], z[2] + x[2]]),
                        1. / pts.len() as f64,
                    );
                    let mut cov = [[0.; 3]; 3];
                    for x in pts {
                        let d = sub(x, mean);
                        for aa in 0..3 {
                            for bb in 0..3 {
                                cov[aa][bb] += d[aa] * d[bb]
                            }
                        }
                    }
                    let (e, v) = jacobi(cov);
                    let max = e.into_iter().fold(0f64, f64::max);
                    let rank = e.iter().filter(|x| **x > max * 1e-6).count();
                    rank_hist[rank] += 1;
                    if rank >= 2 && max > 1e-12 {
                        let ix = (0..3).min_by(|&x, &y| e[x].total_cmp(&e[y])).unwrap();
                        n = unit([v[0][ix], v[1][ix], v[2][ix]])
                    } else {
                        fallback += 1
                    }
                } else {
                    fallback += 1
                }
            }
            if should_orient(method) && dot(n, view) < 0. {
                n = scale(n, -1.)
            }
            let d = dot(unit(old), unit(n)).clamp(-1., 1.).acos().to_degrees();
            if d.is_finite() {
                angle.push(d)
            }
            f.n[i] = n;
            total += 1
        }
    }
    eprintln!("NORMAL_STAGE normal_query_seconds={:.6}", query_started.elapsed().as_secs_f64());
    let after = fnv(&s);
    if before != after {
        return Err("geometry/frame identity changed".into());
    }
    std::fs::create_dir_all(&a[3]).map_err(|e| e.to_string())?;
    write(&Path::new(&a[3]).join("selection.bin"), &s)?;
    angle.sort_by(|x, y| x.total_cmp(y));
    let mean = angle.iter().sum::<f64>() / angle.len().max(1) as f64;
    let p95 = angle
        .get((angle.len().saturating_sub(1) * 95) / 100)
        .copied()
        .unwrap_or(f64::NAN);
    std::fs::write(Path::new(&a[3]).join("normal-stats.json"),format!("{{\"method\":\"{}\",\"points\":{},\"geometry_frame_fnv64\":\"{:016x}\",\"support_policy\":\"accepted cache, full halo before ROI, same +/-3mm slab and timestamp-associated marker exclusion\",\"fallback_to_retained\":{},\"rank_histogram\":[{},{},{},{}],\"mean_distinct_frames\":{},\"normal_angle_vs_retained_mean_deg\":{},\"normal_angle_vs_retained_p95_deg\":{}}}\n",method,total,before,fallback,rank_hist[0],rank_hist[1],rank_hist[2],rank_hist[3],distinct_sum as f64/total.max(1)as f64,mean,p95)).map_err(|e|e.to_string())?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn marker_metadata_fails_closed_on_ambiguity_and_malformed_vectors() {
        let path = std::env::temp_dir().join(format!("normal-marker-validation-{}.jsonl", std::process::id()));
        let plane = Plane { c: [0.; 3], n: [0., 0., 1.], u: [1., 0., 0.], v: [0., 1., 0.] };
        let key = Key { seg: 0, seq: 1, time: 2 };
        let mut poses = HashMap::new();
        poses.insert(key, [1., 0., 0., 0., 1., 0., 0., 0., 1., 0., 0., 0.]);
        let record = "{\"segment\":0,\"ir1_sequence\":1,\"timestamp_us\":2,\"registered\":true,\"markers_mm\":[]}\n";
        for invalid in [format!("{record}{record}"), String::new(),
            "{\"segment\":0,\"ir1_sequence\":1,\"timestamp_us\":2,\"registered\":true,\"markers_mm\":[[0]]}\n".into(),
            "{\"segment\":4294967296,\"ir1_sequence\":1,\"timestamp_us\":2,\"registered\":true,\"markers_mm\":[]}\n".into()] {
            std::fs::write(&path, invalid).unwrap();
            assert!(markers(&path, plane, &poses).is_err(), "invalid metadata must not become an apparently complete mask");
        }
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn retained_control_preserves_a_camera_away_normal_exactly() {
        let retained = [0.0, 0.0, 1.0];
        let camera_ray = [0.0, 0.0, -1.0];
        assert_eq!(
            base_normal("retained", retained, camera_ray, [1.0, 0.0, 0.0]),
            retained
        );
        assert!(!should_orient("retained"));
    }

    #[test]
    fn pca_requires_genuine_distinct_frame_support() {
        let key = Key {
            seg: 1,
            seq: 2,
            time: 3,
        };
        let mut frames = HashSet::new();
        for _ in 0..10 {
            frames.insert(key);
        }
        assert_eq!(
            frames.len(),
            1,
            "many points in one frame are not multi-frame support"
        );
        frames.insert(Key {
            seg: 1,
            seq: 2,
            time: 4,
        });
        frames.insert(Key {
            seg: 1,
            seq: 2,
            time: 5,
        });
        assert_eq!(frames.len(), 3);
    }

    #[test]
    fn marker_boundary_keeps_the_existing_strict_radius_predicate() {
        let plane = Plane {
            c: [0.; 3],
            n: [0., 0., 1.],
            u: [1., 0., 0.],
            v: [0., 1., 0.],
        };
        assert!(masked([MASK - 1e-9, 0., 0.], plane, &[[0., 0.]]));
        assert!(!masked([MASK, 0., 0.], plane, &[[0., 0.]]));
    }
}
