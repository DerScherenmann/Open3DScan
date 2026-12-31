//! Private, read-only replay. The output contains local geometry: never commit it.
use super::*;
use std::io::{BufWriter, Write};
mod edit_mask;

#[test]
#[ignore = "requires private project and new SCAN_DIRECTION_OUTPUT file outside the repository"]
fn private_direction_samples() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let path = std::env::var_os("SCAN_CONNECTIVITY_PROJECT").unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut vec![],
        ProjectCmd::OpenProject(path.into()),
    )
    .unwrap();
    let id = SceneNodeId(1);
    let t = store.timelines[&id].lock().unwrap();
    let frames = t.path(t.cursor).unwrap();
    assert_eq!(frames.len(), 3854);
    let out = std::env::var_os("SCAN_DIRECTION_OUTPUT").unwrap();
    let mut writer = BufWriter::new(std::fs::File::create_new(out).unwrap());
    for (i, (_, f)) in frames.iter().enumerate() {
        assert_eq!(f.points.len(), f.rays.len());
        for (p, r) in f.points.iter().zip(&f.rays) {
            writer.write_all(&(i as u32).to_le_bytes()).unwrap();
            for value in p.iter().chain(r) {
                writer.write_all(&(*value as f32).to_le_bytes()).unwrap();
            }
        }
    }
    writer.flush().unwrap();
}

#[test]
#[ignore = "requires segmented scan and a fresh private SCAN_ROI_OUTPUT directory"]
fn private_roi_sweep() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let path = std::env::var_os("SCAN_CONNECTIVITY_PROJECT").unwrap();
    let dir = std::path::PathBuf::from(std::env::var_os("SCAN_ROI_OUTPUT").unwrap());
    std::fs::create_dir(&dir).unwrap();
    let output = |name: String| BufWriter::new(std::fs::File::create_new(dir.join(name)).unwrap());
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut vec![],
        ProjectCmd::OpenProject(path.into()),
    )
    .unwrap();
    let t = store.timelines[&SceneNodeId(1)].lock().unwrap();
    let frames = t.path(t.cursor).unwrap();
    assert_eq!(frames.len(), 3854);
    assert_eq!(t.noise, scan_api::NoiseFilter::Classic);
    let centers = [
        [-103., -31., -116.],
        [-110., -29., -38.],
        [-124., -28., 31.],
    ];
    let inside = |p: [f64; 3]| {
        centers
            .iter()
            .any(|c| (0..3).map(|i| (p[i] - c[i]).powi(2)).sum::<f64>() <= 14.0_f64.powi(2))
    };
    let samples: Vec<_> = frames
        .iter()
        .map(|(_, f)| {
            assert_eq!(f.points.len(), f.rays.len());
            let (p, r): (Vec<_>, Vec<_>) = f
                .points
                .iter()
                .copied()
                .zip(f.rays.iter().copied())
                .filter(|&(p, _)| inside(p))
                .unzip();
            (f.prune, p, r)
        })
        .collect();
    let weighting_sweep = std::env::var_os("SCAN_ROI_WEIGHTING").is_some();
    let topology = std::env::var_os("SCAN_ROI_TOPOLOGY").is_some();
    let keep_stale = std::env::var_os("SCAN_ROI_KEEP_STALE").is_some();
    assert!(!keep_stale || topology, "only for topology controls");
    assert!(!(weighting_sweep && topology));
    if topology {
        // Full precision and frame clock for isolated offline integration experiments.
        let mut f = output("samples.bin".into());
        f.write_all(b"ROIF64V1").unwrap();
        f.write_all(&t.thresholds().0.to_le_bytes()).unwrap();
        for (prune, p, r) in &samples {
            f.write_all(&[u8::from(*prune && !keep_stale)]).unwrap();
            f.write_all(&(p.len() as u64).to_le_bytes()).unwrap();
            for (point, ray) in p.iter().zip(r) {
                for x in point.iter().chain(ray) {
                    f.write_all(&x.to_le_bytes()).unwrap();
                }
            }
        }
        f.flush().unwrap();
    }
    for fold in 0..5 {
        let held = |i: usize| (i / 10) % 5 == fold;
        let mut reference = output(format!("{fold}.xyz"));
        for (i, (_, points, _)) in samples.iter().enumerate() {
            if held(i) {
                for [x, y, z] in points {
                    writeln!(reference, "{x} {y} {z}").unwrap();
                }
            }
        }
        reference.flush().unwrap();
        // Keep the original sweep layout; compare weighting at a fixed pitch.
        let cases: &[(f32, bool, bool)] = if topology {
            &[(0.25, false, false)]
        } else if weighting_sweep {
            &[(0.25, true, false), (0.25, false, true), (0.25, true, true)]
        } else {
            &[
                (0.25, false, false),
                (0.5, false, false),
                (0.15, false, false),
            ]
        };
        for &(h, balance, robust) in cases {
            let mut weighting = scan_slam::FusionWeighting::UNIFORM;
            if robust {
                weighting.mode = scan_slam::WeightingMode::Huber { delta_mm: h * 0.5 };
            }
            let prefix = if weighting_sweep {
                format!("{}{}_", u8::from(balance), u8::from(robust))
            } else {
                String::new()
            };
            for band in [2., 3., 4.] {
                let mut v = scan_slam::TsdfVolume::new(h);
                let mut report = scan_slam::tsdf::SplatReport::default();
                for (i, (prune, p, r)) in samples.iter().enumerate() {
                    if *prune && !keep_stale {
                        v.prune_noise_voxels(t.thresholds().0, 180);
                    }
                    let n = if held(i) { 0 } else { p.len() };
                    v.integrate_frame_reported(
                        &p[..n],
                        &r[..n],
                        None,
                        Some(&r[..n]),
                        None,
                        band,
                        &weighting,
                        balance.then_some(&mut report),
                    )
                    .unwrap();
                }
                if topology {
                    let mut field = output(format!("{fold}_{band}.tsdf"));
                    v.write_snapshot(&mut field).unwrap();
                    field.flush().unwrap();
                }
                for support in [1, 2, 3] {
                    let m = v.extract_mesh_filtered(1., support, 0);
                    if topology && support == 1 {
                        let dc = v.extract_mesh_opts(&scan_slam::ExtractOptions {
                            min_weight: 1.,
                            min_obs_frames: 1,
                            min_component_faces: 0,
                            method: scan_slam::SurfaceMethod::DualContouring,
                            topology: scan_slam::MeshTopology::Triangles,
                            edit_mask: None,
                        });
                        assert_ne!(dc.vertices, m.vertices);
                        assert_eq!(dc.vertices.len(), m.vertices.len());
                        assert!(dc.indices == m.indices, "DC changed face connectivity");
                    }
                    let mut out = output(format!("{prefix}{fold}_{h}_{band}_{support}.dat"));
                    out.write_all(&(m.vertices.len() as u64).to_le_bytes())
                        .unwrap();
                    for v in m.vertices.iter().flatten() {
                        out.write_all(&v.to_le_bytes()).unwrap();
                    }
                    for i in m.indices.iter().flatten() {
                        out.write_all(&i.to_le_bytes()).unwrap();
                    }
                    out.flush().unwrap();
                }
                eprintln!("{prefix}fold={fold} h={h} band={band}");
            }
        }
    }
}
