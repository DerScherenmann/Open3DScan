use super::*;

#[test]
fn journal_idle_retries_resumed_clone_without_checkpoint() {
    let mut original = Timeline::new(0.5, 2., [0; 32], NoiseFilter::Classic);
    for i in 0..64 {
        sample(&mut original, i as f64);
    }
    let dir = std::env::temp_dir().join(format!("o3d-journal-idle-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let _guard = scan_slam::ssd::test_workspace(&dir, 1 << 24);
    let mut t = original.clone();
    t.cursor = 3;
    sample(&mut t, -1.);
    let start = std::time::Instant::now();
    loop {
        t.retry_journal();
        if let Some(Ok(entry)) = std::fs::read_dir(&dir).unwrap().next()
            && let Ok(recovered) = Timeline::recover(&entry.path())
            && recovered.frames.len() == 65
        {
            assert_eq!(pack(&[], &recovered).unwrap(), pack(&[], &t).unwrap());
            break;
        }
        assert!(start.elapsed().as_secs() < 5, "{:?}", t.journal_error());
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn journal_recovery_limits_cumulative_decoded_memory() {
    let dir = std::env::temp_dir().join(format!("o3d-journal-budget-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let _guard = scan_slam::ssd::test_workspace(&dir, 1 << 24);
    let mut t = Timeline::new(0.5, 2., [0; 32], NoiseFilter::Classic);
    sample(&mut t, 0.);
    let path = t.checkpoint().unwrap().unwrap();
    let recover = || journal::read_stream(std::fs::File::open(&path).unwrap(), 18_000);
    assert_eq!(recover().unwrap().frames.len(), 1);
    sample(&mut t, 1.);
    t.checkpoint().unwrap();
    let result = recover();
    std::fs::remove_dir_all(dir).unwrap();
    assert_eq!(result.err().unwrap().kind(), io::ErrorKind::OutOfMemory);
}

#[cfg(target_os = "linux")]
#[test]
fn journal_recovery_rejects_symlink_and_fifo() {
    let dir = std::env::temp_dir().join(format!("o3d-journal-special-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let _guard = scan_slam::ssd::test_workspace(&dir, 1 << 24);
    let mut t = Timeline::new(0.5, 2., [0; 32], NoiseFilter::Classic);
    sample(&mut t, 0.);
    let path = t.checkpoint().unwrap().unwrap();
    let link = dir.join("link.o3dt");
    std::os::unix::fs::symlink(path, &link).unwrap();
    let rejected = Timeline::recover(&link).is_err();
    let fifo = dir.join("fifo.o3dt");
    assert!(
        std::process::Command::new("mkfifo")
            .arg(&fifo)
            .status()
            .unwrap()
            .success()
    );
    let (tx, rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || tx.send(Timeline::recover(&fifo).is_err()).unwrap());
    let fifo_rejected = rx.recv_timeout(std::time::Duration::from_secs(2));
    std::fs::remove_dir_all(dir).unwrap();
    assert!(rejected, "followed symlink");
    assert_eq!(fifo_rejected, Ok(true));
}

#[test]
fn journal_push_writes_without_checkpoint() {
    let dir = std::env::temp_dir().join(format!("o3d-journal-live-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let _guard = scan_slam::ssd::test_workspace(&dir, 1 << 24);
    let mut t = Timeline::new(0.5, 2., [0; 32], NoiseFilter::Classic);
    sample(&mut t, 0.);
    let start = std::time::Instant::now();
    loop {
        if let Some(Ok(entry)) = std::fs::read_dir(&dir).unwrap().next()
            && let Ok(recovered) = Timeline::recover(&entry.path())
        {
            assert_eq!(pack(&[], &recovered).unwrap(), pack(&[], &t).unwrap());
            break;
        }
        assert!(start.elapsed().as_secs() < 5, "{:?}", t.journal_error());
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn journal_rejects_unrecoverable_frame_and_keeps_durable_prefix() {
    let dir = std::env::temp_dir().join(format!("o3d-journal-invalid-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let _guard = scan_slam::ssd::test_workspace(&dir, 1 << 24);
    let mut t = Timeline::new(0.5, 2., [0; 32], NoiseFilter::Classic);
    sample(&mut t, 0.);
    let path = t.checkpoint().unwrap().unwrap();
    sample(&mut t, f64::NAN);
    assert!(t.checkpoint().is_err());
    assert!(t.journal_error().is_some());
    assert_eq!(Timeline::recover(&path).unwrap().frames.len(), 1);
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn journal_branch_resume_retries_backlog_and_ignores_torn_tail() {
    let mut t = Timeline::new(0.5, 2., [7; 32], NoiseFilter::Classic);
    for i in 0..64 {
        sample(&mut t, i as f64);
    }
    let dir = std::env::temp_dir().join(format!("o3d-journal-branch-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let _guard = scan_slam::ssd::test_workspace(&dir, 1 << 24);
    let (_, mut loaded) = unpack(&pack(&[], &t).unwrap()).unwrap();
    assert!(std::fs::read_dir(&dir).unwrap().next().is_none());
    loaded.cursor = 3;
    sample(&mut loaded, -1.);
    sample(&mut loaded, -2.);
    let path = loaded.checkpoint().unwrap().unwrap();
    let prefix = std::fs::read(&path).unwrap();
    let mut fork = loaded.clone();
    fork.cursor = 2;
    sample(&mut fork, -3.);
    fork.cursor = 1;
    let other = fork.checkpoint().unwrap().unwrap();
    assert_ne!(other, path);
    assert_eq!(
        pack(&[], &Timeline::recover(&other).unwrap()).unwrap(),
        pack(&[], &fork).unwrap()
    );
    let before = pack(&[], &loaded).unwrap();
    sample(&mut loaded, -4.);
    assert_eq!(loaded.checkpoint().unwrap().unwrap(), path);
    assert!(std::fs::read(&path).unwrap().starts_with(&prefix));
    std::fs::OpenOptions::new()
        .write(true)
        .open(&path)
        .unwrap()
        .set_len(prefix.len() as u64 + 40)
        .unwrap();
    let mut recovered = Timeline::recover(&path).unwrap();
    assert_eq!(pack(&[], &recovered).unwrap(), before);
    sample(&mut recovered, -5.);
    let resumed = recovered.checkpoint().unwrap().unwrap();
    assert_ne!(path, resumed);
    assert_eq!(
        pack(&[], &Timeline::recover(&resumed).unwrap()).unwrap(),
        pack(&[], &recovered).unwrap()
    );
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn journal_push_reports_quota_failure_without_losing_frames() {
    let mut t = Timeline::new(0.5, 2., [0; 32], NoiseFilter::Classic);
    sample(&mut t, 0.);
    assert!(t.checkpoint().unwrap().is_none());
    let dir = std::env::temp_dir().join(format!("o3d-journal-limit-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let _guard = scan_slam::ssd::test_workspace(&dir, 1);
    sample(&mut t, 1.);
    assert!(t.journal_error().unwrap().contains("quota"));
    assert!(t.checkpoint().is_err());
    assert_eq!(t.frames.len(), 2);
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn journal_resumes_ordered_backlog_after_quota_release() {
    let dir = std::env::temp_dir().join(format!("o3d-journal-retry-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    for idle in [true, false] {
        let _guard = scan_slam::ssd::test_workspace(&dir, 1 << 24);
        let mut t = Timeline::new(0.5, 2., [0; 32], NoiseFilter::Classic);
        sample(&mut t, 0.);
        let path = t.checkpoint().unwrap().unwrap();
        let used = path.metadata().unwrap().len();
        let held = scan_slam::ssd::reserve((1 << 24) - used).unwrap();
        sample(&mut t, 1.);
        sample(&mut t, 2.);
        assert!(t.checkpoint().unwrap_err().contains("quota"));
        assert!(t.journal_error().unwrap().contains("quota"));
        drop(held);
        if idle {
            t.retry_journal();
            assert_eq!(t.journal_error(), None);
        }
        assert_eq!(t.checkpoint().unwrap().unwrap(), path);
        assert_eq!(t.journal_error(), None);
        let recovered = Timeline::recover(&path).unwrap();
        assert_eq!(pack(&[], &recovered).unwrap(), pack(&[], &t).unwrap());
    }
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn journal_checkpoint_recovers_exact_project_data() {
    let dir = std::env::temp_dir().join(format!("o3d-journal-roundtrip-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let _guard = scan_slam::ssd::test_workspace(&dir, 1 << 24);
    let mut t = Timeline::new(0.5, 2., [7; 32], NoiseFilter::Adaptive);
    sample(&mut t, 3.);
    t.push(
        42,
        true,
        vec![[1.; 3]],
        vec![[0., 0., 1.]],
        Some(vec![[3, 2, 1]]),
        vec![],
        Some(Box::new(LaserDetail {
            pose: [1.; 12],
            marker_rms_mm: Some(0.2),
            ids: vec![6],
        })),
    );
    t.geometry = [5; 32];
    let path = t.checkpoint().unwrap().unwrap();
    assert_eq!(path.extension().unwrap(), "o3dt");
    let r = Timeline::recover(&path).unwrap();
    assert_eq!(pack(&[], &r).unwrap(), pack(&[], &t).unwrap());
    assert_eq!(t.journal_error(), None);
    std::fs::remove_dir_all(dir).unwrap();
}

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
        pose: [1., 0., 0., 0., 1., 0., 0., 0., 1., 2., 3., 4.],
        marker_rms_mm: Some(0.12),
        ids: (0..100).map(|i| i % 7).collect(),
    };
    Arc::get_mut(&mut t.frames[1]).unwrap().laser = Some(Box::new(detail.clone()));
    let (src, saved) = unpack(&pack(b"source", &t).unwrap()).unwrap();
    assert_eq!(src, b"source");
    assert!(saved.preview()[0].laser.is_none());
    assert_eq!(saved.frames[1].laser.as_deref(), Some(&detail));
    assert_eq!(
        saved.preview()[1].laser.unwrap().counts,
        [15, 15, 14, 14, 14, 14, 14]
    );
    let d = Arc::get_mut(&mut t.frames[1])
        .unwrap()
        .laser
        .as_mut()
        .unwrap();
    d.ids.pop();
    assert!(pack(&[], &t).is_err());
    Arc::get_mut(&mut t.frames[1])
        .unwrap()
        .laser
        .as_mut()
        .unwrap()
        .ids
        .push(7);
    assert!(pack(&[], &t).is_err());
}

#[test]
fn density_balance_caps_only_same_line_view_and_continuous_visits() {
    let mut t = Timeline::new(0.5, 2., [0; 32], NoiseFilter::Off);
    let ray = [0., 0., 1.];
    for (time, id, dir) in [
        (0, 0, ray),
        (20000, 0, ray),
        (40000, 0, ray),
        (60000, 0, ray),
        (80000, 1, ray),
        (100000, 0, [0.6, 0., 0.8]),
        (500000, 0, ray),
    ] {
        let detail = LaserDetail {
            pose: [0.; 12],
            marker_rms_mm: None,
            ids: vec![id; 2],
        };
        t.push(
            time,
            false,
            vec![[0.12, 0., 0.], [0.15, 0., 0.]],
            vec![dir; 2],
            Some(vec![[1, 2, 3]; 2]),
            vec![],
            Some(Box::new(detail)),
        );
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
