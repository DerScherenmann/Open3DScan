//! Offline accounting of the production per-frame PCA normal branches stored in a
//! Raw-stage cache.  This tool never changes points, poses, or normals.

#[path = "raw_stage_cache.rs"]
mod raw_cache;

use raw_cache::{CacheReader, Status};
use scan_slam::multiscan::{NormalEstimateKind, estimate_normals_diagnostic};
use std::{
    fs::File,
    io::{BufReader, BufWriter, Write},
    path::Path,
};

const RADIUS_MM: f64 = 9.0;
/// A float32-normalized cached camera ray can differ from its f64 reconstruction by
/// a few microdegrees.  0.01 degrees is deliberately much wider than that roundoff.
const RAY_MATCH_DEG: f64 = 0.01;

#[derive(Default)]
struct Counts {
    points: usize,
    pca: usize,
    degenerate: usize,
    too_few: usize,
    ray_match: usize,
    degenerate_ray_match: usize,
    angle_sum: f64,
    angle_max: f64,
}

fn unit(p: [f64; 3]) -> [f64; 3] {
    let d = p.iter().map(|x| x * x).sum::<f64>().sqrt();
    if d > 1e-12 {
        [p[0] / d, p[1] / d, p[2] / d]
    } else {
        [0., 0., -1.]
    }
}
fn angle_deg(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]).clamp(-1., 1.);
    d.acos().to_degrees()
}

fn update(c: &mut Counts, kind: NormalEstimateKind, cached: [f32; 3], p: [f32; 3]) {
    c.points += 1;
    match kind {
        NormalEstimateKind::Pca => c.pca += 1,
        NormalEstimateKind::DegeneratePca => c.degenerate += 1,
        NormalEstimateKind::TooFewNeighbors => c.too_few += 1,
    }
    let a = angle_deg(
        unit([cached[0] as f64, cached[1] as f64, cached[2] as f64]),
        unit([-(p[0] as f64), -(p[1] as f64), -(p[2] as f64)]),
    );
    c.angle_sum += a;
    c.angle_max = c.angle_max.max(a);
    if a <= RAY_MATCH_DEG {
        c.ray_match += 1;
        if kind == NormalEstimateKind::DegeneratePca {
            c.degenerate_ray_match += 1;
        }
    }
}
fn row(
    w: &mut dyn Write,
    label: &str,
    segment: u32,
    seq: Option<u32>,
    c: &Counts,
) -> Result<(), String> {
    if c.points == 0 {
        return Ok(());
    }
    writeln!(
        w,
        "{label},{segment},{},{},{},{},{},{},{:.9},{:.9},{}",
        seq.map(|x| x.to_string()).unwrap_or_default(),
        c.points,
        c.pca,
        c.degenerate,
        c.too_few,
        c.ray_match,
        c.angle_sum / c.points as f64,
        c.angle_max,
        c.degenerate_ray_match
    )
    .map_err(|e| e.to_string())
}
fn run(cache: &Path, out: &Path, label: &str) -> Result<(), String> {
    std::fs::create_dir_all(out).map_err(|e| e.to_string())?;
    let mut r = CacheReader::open(BufReader::new(
        File::open(cache).map_err(|e| e.to_string())?,
    ))?;
    let mut w = BufWriter::new(
        File::create(out.join(format!("{label}-normal-fallback.csv")))
            .map_err(|e| e.to_string())?,
    );
    writeln!(w, "capture,segment,ir1_sequence,points,pca,degenerate_pca,too_few_neighbors,cached_ray_match_0_01deg,mean_cached_ray_angle_deg,max_cached_ray_angle_deg,degenerate_cached_ray_match_0_01deg").map_err(|e| e.to_string())?;
    let mut total = Counts::default();
    while let Some(frame) = r.next()? {
        if frame.status != Status::Accepted {
            continue;
        }
        let points: Vec<[f64; 3]> = frame
            .points
            .iter()
            .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
            .collect();
        let diagnostic = estimate_normals_diagnostic(&points, RADIUS_MM);
        if diagnostic.len() != frame.normals.len() {
            return Err("normal length mismatch".into());
        }
        let mut per_frame = Counts::default();
        for ((d, n), p) in diagnostic.iter().zip(&frame.normals).zip(&frame.points) {
            update(&mut per_frame, d.kind, *n, *p);
            update(&mut total, d.kind, *n, *p);
        }
        row(&mut w, label, frame.segment, frame.ir1_seq, &per_frame)?;
    }
    row(&mut w, label, u32::MAX, None, &total)?;
    w.flush().map_err(|e| e.to_string())
}
fn main() {
    let a: Vec<_> = std::env::args_os().skip(1).collect();
    if a.len() != 3 {
        eprintln!("usage: normal_fallback_diagnosis CACHE OUT_DIR LABEL");
        std::process::exit(2);
    }
    if let Err(e) = run(Path::new(&a[0]), Path::new(&a[1]), &a[2].to_string_lossy()) {
        eprintln!("normal fallback diagnosis: {e}");
        std::process::exit(1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fallback_ray_matches_are_joint_counts_not_equal_marginals() {
        let mut counts = Counts::default();
        // Equal fallback and ray-match totals need not describe the same points.
        update(&mut counts, NormalEstimateKind::DegeneratePca, [1., 0., 0.], [0., 0., 10.]);
        update(&mut counts, NormalEstimateKind::Pca, [0., 0., -1.], [0., 0., 10.]);
        assert_eq!(counts.degenerate, counts.ray_match);
        let mut output = Vec::new();
        row(&mut output, "fixture", 0, Some(1), &counts).unwrap();
        let text = String::from_utf8(output).unwrap();
        let fields: Vec<_> = text.trim().split(',').collect();
        assert_eq!(fields.get(10).copied(), Some("0"), "report the actual intersection of fallback and cached-ray matches");
    }
}
