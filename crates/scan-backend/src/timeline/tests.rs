use super::*;

fn sample(t: &mut Timeline, x: f64) {
    let pts: Vec<_> = (0..10)
        .flat_map(|i| (0..10).map(move |j| [x + i as f64 * 0.1, j as f64 * 0.1, 0.]))
        .collect();
    let rays = vec![[0., 0., 1.]; pts.len()];
    let markers = vec![
        MarkerHole {
            center_mm: [x, 0., 0.],
            normal: [0., 0., 1.],
            inner_diameter_mm: 3.
        };
        4
    ];
    t.push(20000, false, pts, rays, None, markers, None);
}

#[test]
fn laser_plus_preserves_mixed_steps_and_rejects_misaligned_ids() {
    let mut t = Timeline::new(0.5, 2., [7; 32], NoiseFilter::Classic);
    sample(&mut t, 0.);
    let legacy = pack(b"source", &t).unwrap();
    assert!(legacy.starts_with(MAGIC));
    let (_, mut t) = unpack(&legacy).unwrap();
    sample(&mut t, 1.);
    let detail = LaserDetail {
        pose: [1.,0.,0., 0.,1.,0., 0.,0.,1., 2.,3.,4.],
        marker_rms_mm: Some(0.12),
        ids: (0..100).map(|i| i % 7).collect(),
    };
    Arc::get_mut(&mut t.frames[1]).unwrap().laser = Some(Box::new(detail.clone()));
    let (src, saved) = unpack(&pack(b"source", &t).unwrap()).unwrap();
    assert_eq!(src, b"source");
    assert!(saved.preview()[0].laser.is_none());
    assert_eq!(saved.frames[1].laser.as_deref(), Some(&detail));
    assert_eq!(saved.preview()[1].laser.unwrap().counts, [15,15,14,14,14,14,14]);
    let d = Arc::get_mut(&mut t.frames[1]).unwrap().laser.as_mut().unwrap();
    d.ids.pop();
    assert!(pack(&[], &t).is_err());
    Arc::get_mut(&mut t.frames[1]).unwrap().laser.as_mut().unwrap().ids.push(7);
    assert!(pack(&[], &t).is_err());
}

#[test]
fn density_balance_caps_only_same_line_view_and_continuous_visits() {
    let mut t = Timeline::new(0.5, 2., [0; 32], NoiseFilter::Off);
    let ray = [0., 0., 1.];
    for (time, id, dir) in [
        (0, 0, ray), (20000, 0, ray), (40000, 0, ray), (60000, 0, ray),
        (80000, 1, ray), (100000, 0, [0.6, 0., 0.8]), (500000, 0, ray),
    ] {
        let detail = LaserDetail { pose: [0.; 12], marker_rms_mm: None, ids: vec![id; 2] };
        t.push(time, false, vec![[0.12,0.,0.], [0.15,0.,0.]], vec![dir; 2],
            Some(vec![[1,2,3]; 2]), vec![], Some(Box::new(detail)));
    }
    let (_, total, suppressed) = t.balanced(3).unwrap();
    assert_eq!((total, suppressed), (14, 2));
    assert_eq!(t.frames[3].points.len(), 2);
    t.cursor = 3;
    let (_, total, suppressed) = t.balanced(3).unwrap();
    assert_eq!((total, suppressed), (6, 0));
    assert!(t.balanced(0).is_err());
}

#[test]
fn rewind_removes_only_later_geometry_and_keeps_old_branch() {
    let mut t = Timeline::new(0.1, 2.0, [42; 32], NoiseFilter::Off);
    sample(&mut t, 0.);
    sample(&mut t, 30.);
    let before = t.rebuild(2).unwrap();
    let short = t.rebuild(1).unwrap();
    assert!(short.voxel_count() < before.voxel_count());
    assert!(short.extract_mesh(1.).vertices.iter().all(|p| p[0] < 10.));
    t.cursor = 1;
    sample(&mut t, -30.);
    assert_eq!(t.frames.len(), 3);
    let fork = t.rebuild(3).unwrap().extract_mesh(1.);
    assert!(fork.vertices.iter().any(|p| p[0] < -20.));
    assert!(fork.vertices.iter().all(|p| p[0] < 10.));
    assert!(
        t.rebuild(2)
            .unwrap()
            .extract_mesh(1.)
            .vertices
            .iter()
            .any(|p| p[0] > 20.)
    );
    assert!(t.rebuild(0).is_err() && t.rebuild(4).is_err());
}

#[test]
fn project_envelope_is_lossless_and_checks_corruption() {
    let mut t = Timeline::new(0.1, 2., [3; 32], NoiseFilter::Off);
    sample(&mut t, 1.);
    sample(&mut t, 3.);
    t.cursor = 1;
    let original = vec![123; 100000];
    let mut packed = pack(&original, &t).unwrap();
    assert!(packed.len() < original.len());
    let (source, restored) = unpack(&packed).unwrap();
    assert_eq!(source, original);
    assert_eq!(restored.cursor, 1);
    assert_eq!(restored.frames[1].points, t.frames[1].points);
    assert_eq!(restored.frames[1].markers[0].center_mm, [3., 0., 0.]);
    assert!(unpack(&packed[..packed.len() - 4]).is_err());
    packed[23] ^= 1;
    assert!(unpack(&packed).is_err());
}
