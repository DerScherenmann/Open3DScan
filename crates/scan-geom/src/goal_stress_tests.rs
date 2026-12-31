use crate::*;

#[test]
fn guard_rejects_retriangulated_orientation_flip() {
    let m = RepairMesh {
        positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
        tri_faces: vec![[0, 1, 2]],
        ..Default::default()
    };
    let mut reversed = m.clone();
    reversed.tri_faces[0] = [0, 2, 1];
    assert!(
        safety::validate_stage(&m, &m, &reversed, 0.1, false).is_err(),
        "reversed winding accepted"
    );
}

#[test]
fn simplification_guard_rejects_new_slivers_even_on_supported_planes() {
    let before = RepairMesh {
        positions: vec![
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [10.0, 10.0, 0.0],
            [0.0, 10.0, 0.0],
        ],
        tri_faces: vec![[0, 1, 2], [0, 2, 3]],
        ..Default::default()
    };
    let after = RepairMesh {
        positions: vec![
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [10.0, 10.0, 0.0],
            [0.0, 10.0, 0.0],
            [5.0, 0.00001, 0.0],
        ],
        tri_faces: vec![[0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]],
        ..Default::default()
    };
    assert!(
        safety::validate_stage(&before, &before, &after, 0.1, false).is_err(),
        "supported but nearly degenerate new sliver accepted"
    );
}

fn noisy_plane() -> RepairMesh {
    let n = 16usize;
    let mut m = RepairMesh::default();
    for y in 0..=n {
        for x in 0..=n {
            m.positions.push([
                x as f32,
                y as f32,
                if (x + y) % 2 == 0 { 0.08 } else { -0.08 },
            ]);
            m.quality.push(VertexQuality {
                quality: 0.01,
                residual: 0.95,
                view_diversity: 1.0,
            });
        }
    }
    for y in 0..n {
        for x in 0..n {
            let a = (y * (n + 1) + x) as u32;
            m.tri_faces.extend([
                [a, a + 1, a + n as u32 + 2],
                [a, a + n as u32 + 2, a + n as u32 + 1],
            ]);
        }
    }
    m
}

#[test]
fn safety_characterization_accepts_large_supported_planar_faces_not_gap_bridges() {
    let mut m = noisy_plane();
    for p in &mut m.positions {
        p[2] = 0.0;
    }
    let large = RepairMesh {
        positions: vec![
            [0.0, 0.0, 0.0],
            [16.0, 0.0, 0.0],
            [16.0, 16.0, 0.0],
            [0.0, 16.0, 0.0],
        ],
        tri_faces: vec![[0, 1, 2], [0, 2, 3]],
        ..Default::default()
    };
    assert!(safety::validate_stage(&m, &m, &large, 0.1, false).is_ok());
    m.tri_faces.retain(|t| {
        t.iter().all(|&i| {
            let p = m.positions[i as usize];
            p[0] < 6.0 || p[0] > 10.0
        })
    });
    assert!(safety::validate_stage(&m, &m, &large, 0.1, false).is_err());
}

#[test]
fn safety_characterization_accepts_bounded_inferred_holes_and_rejects_bad_buffers() {
    let mut m = noisy_plane();
    for p in &mut m.positions {
        p[2] = 0.0;
    }
    m.tri_faces.retain(|t| {
        !t.iter().any(|&i| {
            let p = m.positions[i as usize];
            p[0] > 6.0 && p[0] < 10.0 && p[1] > 6.0 && p[1] < 10.0
        })
    });
    let mut filled = m.clone();
    let added = fill_boundary_holes(&mut filled, 20.0);
    assert!(added > 0);
    assert!(safety::validate_stage(&m, &m, &filled, 0.1, true).is_ok());
    let mut invalid = m.clone();
    invalid.tri_faces.push([0, 1, u32::MAX]);
    assert!(safety::validate_stage(&m, &m, &invalid, 0.1, false).is_err());
    let mut invalid = m.clone();
    invalid.positions[0][0] = f32::NAN;
    assert!(safety::validate_stage(&m, &m, &invalid, 0.1, false).is_err());
}

#[test]
fn low_confidence_smoothing_must_not_generate_huge_triangles() {
    let mut m = noisy_plane();
    let original = m.positions.clone();
    goal_repair(
        &mut m,
        &RepairParams {
            smooth_lambda: 0.62,
            smooth_iterations_flat: 12,
            smooth_iterations_round: 9,
            artifact_extra_iterations: 2,
            sharpen_iterations: 0,
            ..Default::default()
        },
    );
    let max_move = m
        .positions
        .iter()
        .zip(&original)
        .map(|(a, b)| {
            ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
        })
        .fold(0.0f32, f32::max);
    assert!(
        max_move < 2.0,
        "smoothing generated a spike: max displacement={max_move} mm"
    );
}

#[test]
#[ignore = "empirical CSV sweep; set SCAN_STRESS_CSV"]
fn smoothing_failure_onset_sweep() {
    use std::io::Write;
    let path = std::env::var("SCAN_STRESS_CSV").expect("SCAN_STRESS_CSV");
    let mut f = std::fs::File::create(path).unwrap();
    writeln!(
        f,
        "lambda,iterations,residual,max_displacement_mm,max_edge_mm"
    )
    .unwrap();
    for lambda in [0.35, 0.45, 0.5, 0.55, 0.62] {
        for iterations in [1, 3, 6, 9, 12] {
            for residual in [0.0, 0.25, 0.5, 0.95] {
                let mut m = noisy_plane();
                for q in &mut m.quality {
                    q.residual = residual;
                }
                let original = m.positions.clone();
                goal_repair(
                    &mut m,
                    &RepairParams {
                        smooth_lambda: lambda,
                        smooth_iterations_flat: iterations,
                        smooth_iterations_round: iterations,
                        sharpen_iterations: 0,
                        ..Default::default()
                    },
                );
                let max_move = m
                    .positions
                    .iter()
                    .zip(&original)
                    .map(|(a, b)| {
                        ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2))
                            .sqrt()
                    })
                    .fold(0.0f32, f32::max);
                let max_edge = m
                    .tri_faces
                    .iter()
                    .flat_map(|t| [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])])
                    .map(|(a, b)| {
                        let a = m.positions[a as usize];
                        let b = m.positions[b as usize];
                        ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2))
                            .sqrt()
                    })
                    .fold(0.0f32, f32::max);
                writeln!(f, "{lambda},{iterations},{residual},{max_move},{max_edge}").unwrap();
            }
        }
    }
}
