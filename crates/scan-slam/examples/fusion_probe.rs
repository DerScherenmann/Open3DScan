//! Offline only. Run through tools/fusion_curve.py in a fresh temporary directory.
use scan_slam::tsdf::{ExtractOptions, SurfaceMethod, TsdfVolume};
use std::{
    fs::File,
    io::{self, BufRead, BufWriter, Write},
};
fn main() {
    let mut p = vec![];
    let mut n = vec![];
    for l in io::stdin().lock().lines() {
        let vals: Vec<f64> = l
            .unwrap()
            .split_whitespace()
            .map(|s| s.parse().unwrap())
            .collect();
        assert_eq!(vals.len(), 6);
        assert!(p.len() < 100_000 && vals.iter().all(|v| v.is_finite()));
        p.push([vals[0], vals[1], vals[2]]);
        n.push([vals[3], vals[4], vals[5]]);
    }
    assert!(!p.is_empty());
    for h in [0.25f32, 0.15, 0.10, 0.075, 0.05, 0.02] {
        let mut vol = TsdfVolume::new(h);
        vol.integrate_oriented_cloud(&p, &n, None, 3.).unwrap();
        for method in [SurfaceMethod::SurfaceNets, SurfaceMethod::DualContouring] {
            let m = vol.extract_mesh_opts(&ExtractOptions {
                method,
                ..Default::default()
            });
            let mut f = BufWriter::new(File::create_new(format!("{h:.3}-{method:?}.dat")).unwrap());
            f.write_all(&(m.vertices.len() as u64).to_le_bytes())
                .unwrap();
            for v in m.vertices.iter().flatten() {
                f.write_all(&v.to_le_bytes()).unwrap();
            }
            for i in m.indices.iter().flatten() {
                f.write_all(&i.to_le_bytes()).unwrap();
            }
            f.flush().unwrap();
            println!("{h} {method:?} {} {}", m.vertices.len(), m.indices.len());
        }
    }
}
