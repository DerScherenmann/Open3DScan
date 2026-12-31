use scan_geom::solid::{close, validate};

#[test]
#[ignore = "requires OPEN3DSCAN_SOLID_PYTHON with the offline dependencies"]
fn offline_copy_passes_studio_solid_validation() {
    use scan_geom::solid_copy::{Settings, reconstruct};
    let (vertices, faces) = cube();
    let settings = Settings {
        grid_mm: 0.3,
        base_mm: 0.,
        trim_mm: 0.,
        keep: 1.,
        gap_mm: 12.,
        preserve: true,
        pca: false,
        end_arc: false,
    };
    for source in [&faces[..], &faces[..10]] {
        let ((v, f), report) = reconstruct(&vertices, source, &settings).unwrap();
        let volume = validate(&v, &f).unwrap();
        assert!((volume - 30.).abs() < 0.001, "{report}: {volume}");
    }

    // The local cap adds a redundant center vertex that can be removed exactly.
    let reduced = Settings {
        keep: 0.85,
        ..settings
    };
    let ((v, f), report) = reconstruct(&vertices, &faces[..10], &reduced).unwrap();
    assert!(report.contains("lokal ergänzt"), "{report}");
    assert_eq!(f.len(), faces.len(), "{report}");
    assert!((validate(&v, &f).unwrap() - 30.).abs() < 0.001, "{report}");
}

#[test]
#[ignore = "requires OPEN3DSCAN_SOLID_PYTHON with the offline dependencies"]
fn offline_degenerate_outlier_does_not_change_reconstruction() {
    use scan_geom::solid_copy::{Settings, reconstruct};
    let (mut vertices, mut faces) = cube();
    faces.truncate(10);
    let settings = Settings {
        grid_mm: 0.2,
        base_mm: 0.,
        trim_mm: 0.2,
        keep: 0.85,
        gap_mm: 12.,
        preserve: true,
        pca: true,
        end_arc: false,
    };
    let (clean, _) = reconstruct(&vertices, &faces, &settings).unwrap();
    vertices.extend([[0., 0., -10000.], [1., 0., -10000.], [2., 0., -10000.]]);
    faces.push([8, 9, 10]);
    let (actual, _) = reconstruct(&vertices, &faces, &settings).unwrap();
    assert_eq!(actual, clean);
    assert!(reconstruct(&vertices, &faces[10..], &settings).is_err());
}

#[test]
fn concave_u_is_capped_without_bridging_the_slot() {
    let mut p = vec![];
    let mut t = vec![];
    for z in [0., 2.] {
        for [x, y] in [
            [0., 0.],
            [4., 0.],
            [4., 4.],
            [3., 4.],
            [3., 1.],
            [1., 1.],
            [1., 4.],
            [0., 4.],
        ] {
            p.push([x, y, z]);
        }
    }
    for i in 0..8 {
        let j = (i + 1) % 8;
        t.extend([[i, j, j + 8], [i, j + 8, i + 8]]);
    }
    let r = close(&p, &mut t, 22.).unwrap();
    assert_eq!(r.filled, 2);
    assert!((r.volume_mm3 - 20.).abs() < 1e-10);
}

#[test]
fn rounding_is_local_bounded_and_progressive() {
    let (p, t) = cube();
    let mut previous = 0.;
    for level in [0., 0.3, 1.] {
        let mut m = scan_geom::RepairMesh {
            positions: p.clone(),
            tri_faces: t.clone(),
            ..Default::default()
        };
        scan_geom::solid::round_creases(&mut m, level, 0.15);
        let moved = m.positions[0].iter().map(|x| x * x).sum::<f32>().sqrt();
        if level == 0. {
            assert_eq!(m.positions, p);
        } else {
            assert!(moved > previous && moved <= 0.15001);
        }
        previous = moved;
        validate(&m.positions, &m.tri_faces).unwrap();
    }
}

fn cube() -> (Vec<[f32; 3]>, Vec<[u32; 3]>) {
    (
        vec![
            [0., 0., 0.],
            [2., 0., 0.],
            [2., 3., 0.],
            [0., 3., 0.],
            [0., 0., 5.],
            [2., 0., 5.],
            [2., 3., 5.],
            [0., 3., 5.],
        ],
        vec![
            [0, 2, 1],
            [0, 3, 2],
            [0, 1, 5],
            [0, 5, 4],
            [1, 2, 6],
            [1, 6, 5],
            [2, 3, 7],
            [2, 7, 6],
            [3, 0, 4],
            [3, 4, 7],
            [4, 5, 6],
            [4, 6, 7],
        ],
    )
}

#[test]
fn cap_only_within_limit_and_correct_winding() {
    let (p, mut t) = cube();
    t.truncate(10);
    t[2].swap(1, 2);
    assert!(close(&p, &mut t, 9.99).is_err());
    assert_eq!(t.len(), 10);
    let report = close(&p, &mut t, 10.).unwrap();
    assert_eq!(report.filled, 1);
    assert!((validate(&p, &t).unwrap() - 30.).abs() < 1e-10);
    for tri in &mut t {
        tri.swap(0, 1)
    }
    assert!(validate(&p, &t).is_err());
    assert_eq!(close(&p, &mut t, 0.).unwrap().volume_mm3, 30.);
}

#[test]
fn reject_open_duplicate_disconnected_flat_and_crossing() {
    let (mut p, mut t) = cube();
    assert!(validate(&p, &t[..11]).is_err());
    let mut dup = t.clone();
    dup.push(t[0]);
    assert!(validate(&p, &dup).is_err());
    let mut flat = p.clone();
    for v in &mut flat {
        v[2] = 0.;
    }
    assert!(validate(&flat, &t).is_err());
    let mut bad = p.clone();
    bad[6] = [1., 2., -1.];
    assert!(validate(&bad, &t).is_err());
    p.extend(p.clone().into_iter().map(|[x, y, z]| [x + 10., y, z]));
    t.extend(t.clone().into_iter().map(|f| f.map(|v| v + 8)));
    assert!(validate(&p, &t).is_err());
    assert!(close(&p, &mut t, 50.).is_err());
}

#[test]
fn real_through_bore_is_not_a_boundary() {
    let mut p = Vec::new();
    let mut t = Vec::new();
    for z in [0., 3.] {
        for s in [2., 1.] {
            for (x, y) in [(-s, -s), (s, -s), (s, s), (-s, s)] {
                p.push([x, y, z]);
            }
        }
    }
    for i in 0..4 {
        let j = (i + 1) % 4;
        for [a, b, c, d] in [
            [i, j, j + 8, i + 8],
            [i + 4, i + 12, j + 12, j + 4],
            [i, i + 4, j + 4, j],
            [i + 8, j + 8, j + 12, i + 12],
        ] {
            t.extend([[a, b, c], [a, c, d]]);
        }
    }
    let result = close(&p, &mut t, 50.).unwrap();
    assert_eq!(result.filled, 0);
    assert!((result.volume_mm3 - 36.).abs() < 1e-9);
}
