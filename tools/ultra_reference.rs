//! Offline helper for ultra_reference.py. One oriented export, no camera model.
use scan_slam::tsdf::{FusionWeighting, MarkerHole, TsdfVolume};
use std::io::{self, BufRead, BufWriter, Write};

fn main() -> io::Result<()> {
    let mut inputs = std::env::args().skip(1).peekable();
    let studio = inputs.next_if(|s| s == "--positive-support").is_some();
    // Probe in local coordinates (origin at marker, +Z outward).
    let marker = inputs.next_if(|s| s == "--marker-6mm").is_some();
    let args: Vec<f32> = inputs.map(|s| s.parse().unwrap()).collect();
    let [pitch, radius, band]: [f32; 3] = args.try_into().unwrap();
    assert!((0.02..=0.25).contains(&pitch) && (0.05..=0.3).contains(&band));
    let (mut points, mut normals) = (Vec::new(), Vec::new());
    for row in io::stdin().lock().lines() {
        let values: Vec<f64> = row?
            .split_whitespace()
            .map(|s| s.parse().unwrap())
            .collect();
        assert!(points.len() < 100_000 && values.iter().all(|v| v.is_finite()));
        let [x, y, z, nx, ny, nz]: [f64; 6] = values.try_into().unwrap();
        points.push([x, y, z]);
        normals.push([nx, ny, nz]);
    }
    assert!(!points.is_empty());
    let mut volume = TsdfVolume::new(pitch);
    if radius == 0. {
        volume
            .integrate_oriented_cloud(&points, &normals, None, band / pitch)
            .unwrap();
    } else {
        // Mandatory slice; view_bucket([0;3]) returns None. Never use normals as rays.
        let unknown = vec![[0.; 3]; points.len()];
        volume
            .integrate_frame_v2(
                &points,
                &normals,
                None,
                &unknown,
                band / pitch,
                radius,
                &FusionWeighting::UNIFORM,
                None,
            )
            .unwrap();
    }
    // Match only the single-observation extraction rule; this oriented export
    // is not a laser journal and cannot exercise the entire Studio pipeline.
    let weight = if studio { f32::MIN_POSITIVE } else { 1. };
    if marker {
        let filled = volume.fill_marker_holes(
            &[MarkerHole {
                center_mm: [0.; 3],
                normal: [0., 0., 1.],
                inner_diameter_mm: 6.,
            }],
            weight,
        );
        eprintln!("filled={filled}");
    }
    let mesh = volume.extract_mesh(weight);
    let mut out = BufWriter::new(io::stdout().lock());
    for index in mesh.indices.iter().flatten() {
        for v in mesh.vertices[*index as usize] {
            out.write_all(&v.to_le_bytes())?;
        }
    }
    out.flush()
}
