//! Final, reversible smoothing pass. Always start from the reconstructed base,
//! never feed a smoothed result into the next edit.
use scan_api::{MeshBuffer, PaintPlan};
use std::sync::Arc;

pub(super) fn apply(
    mesh: &mut MeshBuffer,
    plan: &PaintPlan,
    refine: impl FnOnce(&mut MeshBuffer, &[Option<usize>]) -> Result<(), String>,
) -> Result<Arc<[f32]>, String> {
    let (owners, complete) = plan.resolve(mesh);
    if !complete || (!plan.regions.is_empty() && !owners.iter().any(Option::is_some)) {
        return Err("Pinselregion nicht eindeutig auf dem Netz gefunden. Auswahl prüfen.".into());
    }
    let mut delta = vec![0.; mesh.positions.len()];
    if plan.iterations == 0 && !plan.regions.iter().any(|r| r.detail_mm.is_some()) {
        return Ok(delta.into());
    }
    let original = mesh.positions.clone();
    refine(mesh, &owners)?;
    let quads = mesh.quad_indices.as_deref().unwrap_or_default();
    let mut sums = vec![([0f32; 3], 0u32); original.len()];
    for _ in 0..plan.iterations {
        sums.fill(([0.; 3], 0));
        for face in mesh
            .indices
            .iter()
            .map(|t| t.as_slice())
            .chain(quads.iter().map(|q| q.as_slice()))
        {
            for (&a, &b) in face.iter().zip(face.iter().cycle().skip(1)) {
                for (i, j) in [(a as usize, b as usize), (b as usize, a as usize)] {
                    let (sum, count) = &mut sums[i];
                    for (k, v) in sum.iter_mut().enumerate() {
                        *v += mesh.positions[j][k] - mesh.positions[i][k];
                    }
                    *count += 1;
                }
            }
        }
        for (i, (sum, count)) in sums.iter().enumerate() {
            if *count == 0 {
                continue;
            }
            let weight = match owners[i] {
                Some(layer) if plan.regions[layer].protect => continue,
                Some(_) => 0.4,
                None => 0.2,
            };
            for (p, d) in mesh.positions[i].iter_mut().zip(sum) {
                *p += weight * d / (*count as f32);
            }
        }
    }
    for ((d, a), b) in delta.iter_mut().zip(&original).zip(&mesh.positions) {
        *d = a
            .iter()
            .zip(b)
            .map(|(x, y)| (x - y).powi(2))
            .sum::<f32>()
            .sqrt();
        if !d.is_finite() {
            return Err("Ungültiger Punkt nach Glättung".into());
        }
    }
    mesh.normals = scan_geom::recompute_normals_mixed(&mesh.positions, &mesh.indices, quads);
    mesh.deviation_mm = None;
    Ok(delta.into())
}

#[test]
#[ignore = "requires private_roi_sweep TSDF directory in SCAN_PAINT_ROI"]
fn private_paint_roi() {
    let root = std::path::PathBuf::from(std::env::var_os("SCAN_PAINT_ROI").unwrap());
    let mut total = [0usize; 3];
    for fold in 0..5 {
        let input = std::fs::File::open(root.join(format!("{fold}_2.tsdf"))).unwrap();
        let field = scan_slam::TsdfVolume::read_snapshot(std::io::BufReader::new(input)).unwrap();
        let m = field.extract_mesh_filtered(1., 1, 0);
        let mut mesh = MeshBuffer {
            positions: m.vertices,
            normals: m.normals,
            indices: m.indices,
            ..Default::default()
        };
        let mut plan = PaintPlan {
            iterations: 2,
            ..Default::default()
        };
        for center in [
            [-103., -31., -116.],
            [-110., -29., -38.],
            [-124., -28., 31.],
        ] {
            let distance = |i: usize| {
                (0..3)
                    .map(|k| (mesh.positions[i][k] - center[k]).powi(2))
                    .sum::<f32>()
            };
            let i = mesh
                .indices
                .iter()
                .flatten()
                .map(|&i| i as usize)
                .min_by(|&a, &b| distance(a).total_cmp(&distance(b)))
                .unwrap();
            assert!(distance(i) < 64.);
            plan.regions.push(scan_api::PaintRegion {
                detail_mm: None,
                name: format!("ROI {}", plan.regions.len()),
                protect: true,
                strokes: vec![scan_api::PaintStroke {
                    radius_mm: 2.,
                    erase: false,
                    samples: vec![(mesh.positions[i], mesh.normals[i])],
                }],
            });
        }
        let owners = plan.mask(&mesh);
        for i in 0..3 {
            assert!(owners.contains(&Some(i)));
        }
        let before = mesh.positions.clone();
        let change = apply(&mut mesh, &plan, |_, _| Ok(())).unwrap();
        let mut counts = [0usize; 3];
        for (i, owner) in owners.iter().enumerate() {
            if owner.is_some() {
                assert_eq!(before[i], mesh.positions[i]);
                assert_eq!(change[i], 0.);
                counts[0] += 1;
            } else if change[i] > 0. {
                counts[1] += 1;
            } else {
                counts[2] += 1;
            }
        }
        assert!(counts[1] > 0);
        for i in 0..3 {
            total[i] += counts[i];
        }
        println!("fold={fold}, protected/moved/unchanged={counts:?}");
    }
    println!("all folds protected/moved/unchanged={total:?}");
}
