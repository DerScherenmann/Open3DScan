use super::*;

#[test]
fn equal_face_normals_ignore_area_and_preserve_winding() {
    let v = [
        [0., 0., 0.],
        [1., 0., 0.],
        [0., 1., 0.],
        [0., 0., 100.],
        [1.; 3],
    ];
    let f = [[0, 1, 2], [0, 3, 1], [1, 1, 2]];
    let n = scan_slam::tsdf::equal_face_normals(&v, &f).unwrap();
    let h = std::f32::consts::FRAC_1_SQRT_2;
    assert_eq!(n[0], [0., h, h]);
    assert_eq!(n[2], [0., 0., 1.]);
    assert_eq!(n[4], [0.; 3]);
    assert!(scan_slam::tsdf::equal_face_normals(&v, &[[0, 1, 5]]).is_err());
}

#[test]
fn two_level_counts_frames_not_points_and_bounds_padding() {
    let frames = [1, 2].map(|seq| Frame {
        seq,
        points: vec![[-0.01, 0.1, 0.1]; 3],
        rays: vec![[0., 0., 1.]; 3],
    });
    let domain = |f: &[Frame], limit| two_level::roots(f, 0.2, 0.05, 2, limit);
    assert_eq!(
        domain(&frames[..1], 2).unwrap(),
        [([-1, 0, 0], false), ([0; 3], false)]
    );
    assert_eq!(
        domain(&frames, 9).unwrap(),
        [([-1, 0, 0], true), ([0; 3], false)]
    );
    assert!(domain(&frames, 8).is_err());
    assert!(domain(&frames, 1).is_err());
    let mut reversed = frames;
    reversed.reverse();
    assert!(domain(&reversed, 9).is_err());
}

#[test]
fn table_trial_requires_exact_recording_and_small_rigid_motion() {
    let row = "7 1 0 0 0 1 0 0 0 1 0.1 0 0";
    let text = format!("abc\n{row}");
    assert!(table_rows(&text, "xyz").is_err());
    assert!(table_rows(&format!("{text}\n{row}"), "abc").is_err());
    assert!(table_rows("abc\n7 1 0 0 0 -1 0 0 0 1 0 0 0", "abc").is_err());
    assert!(table_rows("abc\n7 1 0 0 0 1 0 0 0 1 20 0 0", "abc").is_err());
    let map = table_rows(&text, "abc").unwrap();
    assert!((map[&7].transform_point([1., 0., 0.])[0] - 1.1).abs() < 1e-6);
}

#[test]
fn projected_stripe_area_respects_cap_and_preserves_plane_radius() {
    let ray = [0., 0., 1.];
    let tilt = [0.6, 0., 0.8];
    assert_eq!(stripe_radius(ray, ray, 0.25, 0.4), 0.25);
    let radius = stripe_radius(tilt, ray, 0.25, 0.4);
    assert!((radius * radius * 0.8 - 0.25 * 0.25).abs() < 1e-7);
    assert_eq!(stripe_radius(tilt, ray, 0.39, 0.4), 0.4);
}

#[test]
fn ray_only_radius_cannot_expand_past_the_preflight() {
    let ray = [0., 0., 1.];
    assert_eq!(local_radius(ray, ray, 0.5, 0.25).unwrap(), 0.25);
    assert_eq!(local_radius([0., 1., 0.], ray, 0.5, 0.25).unwrap(), 0.5);
    assert!(local_radius(ray, ray, 0.25, 0.5).is_err());
    assert!(local_radius(ray, ray, 0.5, f32::NAN).is_err());
}

#[test]
fn native_cut_is_explicit_and_never_mutates_observations() {
    let mesh = TsdfMesh {
        vertices: vec![[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]],
        indices: vec![[0, 1, 2]],
        quality: vec![0., 1., 1.],
        ..Default::default()
    };
    let cut = native_cut(&mesh, 0.5, 0, 1 << 20).unwrap();
    assert_eq!(cut.indices.len(), 2);
    assert_eq!(cut.vertices.len(), 4);
    assert_eq!(native_cut(&mesh, 0.5, 5, 1 << 20).unwrap().indices.len(), 1);
    assert_eq!(mesh.quality, [0., 1., 1.]);
    assert_eq!(mesh.indices, [[0, 1, 2]]);
    assert!(native_cut(&mesh, 0.5, 0, 1).is_err());
    assert!(native_cut(&mesh, f32::NAN, 5, 1 << 20).is_err());
    assert!(native_cut(&mesh, 0.9, 5, 1 << 20).is_err());
}

#[test]
fn explicit_export_policy_keeps_vertices_and_nonzero_faces() {
    let mut mesh = TsdfMesh {
        vertices: vec![[0., 0., 0.], [1., 0., 0.], [2., 0., 0.], [0., 1e-8, 0.]],
        indices: vec![[0, 1, 2], [0, 1, 3]],
        ..Default::default()
    };
    assert!(prepare_faces(&mut mesh, false).is_err());
    assert_eq!(mesh.indices.len(), 2);
    prepare_faces(&mut mesh, true).unwrap();
    assert_eq!(mesh.indices, [[0, 1, 3]]);
    assert_eq!(mesh.vertices.len(), 4);
    mesh.indices = vec![[0, 1, 2]];
    assert!(prepare_faces(&mut mesh, true).is_err());
    mesh.indices = vec![[0, 1, 9]];
    assert!(prepare_faces(&mut mesh, true).is_err());
}
#[test]
fn holdout_is_exclusive_and_unset_means_all() {
    assert!(in_training(1360, Some(1361)));
    assert!(!in_training(1361, Some(1361)));
    assert!(in_training(u32::MAX, None));
}
#[test]
fn whole_scan_reaches_memory_preflight_without_roi() {
    let args = [
        "--ultra",
        "input.raptor-derv",
        "--whole",
        "--voxel-um",
        "150",
        "--radius-mm",
        "0.25",
        "--budget-mib",
        "0",
        "unwritten-test.obj",
    ];
    let err = run(args.map(String::from).to_vec()).unwrap_err();
    assert_eq!(err.to_string(), LIMIT);
    let mut dc = args.map(String::from).to_vec();
    dc.push("--dual-contouring".into());
    assert_eq!(run(dc.clone()).unwrap_err().to_string(), LIMIT);
    dc.push("--dual-contouring".into());
    assert_eq!(run(dc).unwrap_err().to_string(), USAGE);
    let mut radial = args.map(String::from).to_vec();
    radial.push("--radial-half-voxels=1".into());
    assert_eq!(run(radial.clone()).unwrap_err().to_string(), LIMIT);
    radial.push("--soft-half-voxels=1".into());
    assert_eq!(run(radial).unwrap_err().to_string(), USAGE);
    let mut supported = args.map(String::from).to_vec();
    supported.push("--supported-half-voxels=1".into());
    assert_eq!(run(supported.clone()).unwrap_err().to_string(), LIMIT);
    supported.push("--diverse-normals".into());
    assert_eq!(run(supported).unwrap_err().to_string(), USAGE);
    for (half, expected) in [
        ("2", LIMIT),
        ("0.25", USAGE),
        ("NaN", USAGE),
        ("2.5", USAGE),
    ] {
        let mut trial = args.map(String::from).to_vec();
        trial.push(format!("--soft-half-voxels={half}"));
        trial.push("--band-voxels=2".into());
        assert_eq!(run(trial).unwrap_err().to_string(), expected);
    }
    for (band, expected) in [("2", LIMIT), ("0", USAGE), ("NaN", USAGE), ("9", USAGE)] {
        let mut trial = args.map(String::from).to_vec();
        trial.push(format!("--band-voxels={band}"));
        assert_eq!(run(trial).unwrap_err().to_string(), expected);
    }
    let mut trial = args.map(String::from).to_vec();
    trial.push("--stripe-fallback".into());
    assert_eq!(run(trial.clone()).unwrap_err().to_string(), LIMIT);
    let mut ellipse = trial.clone();
    ellipse.push("--stripe-ellipse".into());
    assert_eq!(run(ellipse.clone()).unwrap_err().to_string(), USAGE);
    ellipse.push("--plane-radius-mm=0.20".into());
    assert_eq!(run(ellipse.clone()).unwrap_err().to_string(), LIMIT);
    ellipse.push("--stripe-area".into());
    assert_eq!(run(ellipse).unwrap_err().to_string(), USAGE);
    trial.push("--diverse-normals".into());
    assert_eq!(run(trial).unwrap_err().to_string(), USAGE);
}

// Explicitly opt into the local recording test; no capture data in the repository.
#[test]
#[ignore = "requires ULTRA_CAPTURE and a fresh ULTRA_OBJ path"]
fn stationary_replay() {
    let input = std::env::var("ULTRA_CAPTURE").unwrap();
    let path = std::env::var("ULTRA_OBJ").unwrap();
    let mut args = [
        "--ultra",
        &input,
        "--roi-mm",
        "-51.5",
        "-41.5",
        "-65.5",
        "4",
        "--voxel-um",
        "80",
        "--radius-mm",
        "0.2",
        "--budget-mib",
        "512",
        &path,
    ]
    .map(String::from)
    .to_vec();
    args[8] = "70".into();
    assert!(
        run(args.clone())
            .unwrap_err()
            .to_string()
            .contains("minimum_um=80")
    );
    assert!(!std::path::Path::new(&path).exists());
    args[8] = "80".into();
    run(args.clone()).unwrap();
    let obj = std::fs::read_to_string(&path).unwrap();
    assert!(obj.contains("\nv ") && obj.contains("\nf "));
    assert!(run(args).is_err());
    assert_eq!(std::fs::read_to_string(path).unwrap(), obj);
}
#[test]
fn ultra_limits() {
    for (length, expected) in [
        (0, None),
        (80_000, Some(20)),
        (100_000, Some(20)),
        (100_001, Some(30)),
        (180_000, Some(60)),
        (180_001, Some(70)),
        (300_000, Some(100)),
        (400_000, Some(100)),
        (500_001, Some(110)),
        (530_000, Some(110)),
        (800_001, Some(200)),
    ] {
        assert_eq!(minimum_um(length, 32_000_000_000), expected);
    }
    assert_eq!(minimum_um(80_000, 8_000_000_000), None);
    assert_eq!(minimum_um(80_000, 8_000_000_001), Some(100));
    assert_eq!(minimum_um(80_000, 16_000_000_000), Some(100));
    assert_eq!(minimum_um(80_000, 16_000_000_001), Some(20));
}
#[test]
fn rejects_reflections_and_nonfinite_poses() {
    let mut transform = [1., 0., 0., 0., 1., 0., 0., 0., 1., 2., 3., 4.];
    assert_eq!(pose(transform).unwrap().t, [2., 3., 4.]);
    transform[0] = -1.;
    assert!(pose(transform).is_err());
    transform[0] = 1.;
    transform[9] = f32::NAN;
    assert!(pose(transform).is_err());
}
#[test]
fn budget_rejects_overflow_and_excess_before_integration() {
    let b = Budget {
        ram: 32_000_000_000,
        baseline: 0,
        limit: 160 * MIB,
        workers: 2,
    };
    assert!(b.plan(1, 1, 1).is_ok());
    // Empty cells in a sparse block need storage but no mesh scratch.
    assert!(b.plan(1, 1, 500).is_ok());
    assert!(b.plan(1, 1, 1000).is_err());
    assert!(b.plan(u64::MAX, u64::MAX, usize::MAX).is_err());
    // When the populated-voxel upper bound fails, count actual dual cells.
    assert!(b.mesh_plan(10 << 20, 1000).is_ok());
    assert!(b.mesh_plan(10 << 20, 10000).is_err());
    assert!(b.mesh_plan(usize::MAX, usize::MAX).is_err());
}
