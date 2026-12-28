use super::{tests::FIXTURE, *};

fn anchors() -> GlobalMarkerMap {
    let mut map = GlobalMarkerMap::new();
    for &p in &FIXTURE[..4] {
        map.insert_frozen(p, [0., 0., -1.], 6.);
    }
    map
}

fn track(map: &mut GlobalMarkerMap, obs: &[[f64; 3]]) -> Option<MarkerMapMatch> {
    map.track_local_with_prior(obs, None, Some(Pose3::identity()), None, 1., 1., 3, 5.)
}

#[test]
fn reference_only_blocks_growth_and_seeding_even_in_recovery() {
    let mut map = anchors();
    for _ in 0..4 {
        track(&mut map, &FIXTURE).unwrap();
    }
    map.set_growth_enabled(false);
    assert!(map.pending.is_empty());
    for mut locked in [map.clone(), map.recovery_view(2)] {
        for _ in 0..10 {
            let m = track(&mut locked, &FIXTURE).unwrap();
            assert_eq!((m.matched_known, m.newly_added), (4, 0));
        }
        assert_eq!(locked.markers_world, FIXTURE[..4]);
    }
    let mut empty = GlobalMarkerMap::default();
    empty.set_growth_enabled(false);
    for _ in 0..6 {
        assert!(track(&mut empty, &FIXTURE).is_none());
    }
    assert!(empty.is_empty());
}
#[test]
fn hybrid_confirms_only_after_validated_local_poses_and_preserves_origins() {
    let mut map = anchors();
    map.set_growth_enabled(true);
    for _ in 0..6 {
        assert_eq!(
            map.seed_or_match(&FIXTURE, 1., 1., 3, 5.)
                .unwrap()
                .newly_added,
            0
        );
    }
    for _ in 0..4 {
        assert_eq!(track(&mut map, &FIXTURE).unwrap().newly_added, 0);
    }
    assert!(track(&mut map, &FIXTURE[3..]).is_none());
    for _ in 0..4 {
        assert_eq!(track(&mut map, &FIXTURE).unwrap().newly_added, 0);
    }
    assert_eq!(track(&mut map, &FIXTURE).unwrap().newly_added, 1);
    assert!((0..4).all(|i| map.is_reference(i)));
    assert!(!map.is_reference(4));
    // A resumed local marker can be frozen without becoming a reference.
    map.set_reference(1, false);
    assert_eq!(map.obs_counts[1], u32::MAX);
    map.exclude_indices(&[0]).unwrap();
    let occluded = [FIXTURE[1], FIXTURE[3], FIXTURE[4]];
    for _ in 0..150 {
        track(&mut map, &occluded).unwrap();
    }
    map.optimize_bundle(3);
    assert_eq!(map.markers_world[..3], FIXTURE[1..4]);
    for _ in 0..10 {
        track(&mut map, &FIXTURE).unwrap();
    }
    assert_eq!(map.len(), 4);
    assert!(!map.markers_world.contains(&FIXTURE[0]));
    let mut view = map.recovery_view(2);
    let origins = |m: &GlobalMarkerMap| (0..m.len()).map(|i| m.is_reference(i)).collect::<Vec<_>>();
    assert_eq!(origins(&view), [false, true, true, false]);
    view.insert_frozen([100., 90., 300.], [0., 0., -1.], 6.);
    view.trust.fill(0.);
    assert_eq!(view.prune_dead_markers(), 1);
    assert_eq!(origins(&view), [false, true, true, true]);
    view.reset();
    for _ in 0..5 {
        track(&mut view, &FIXTURE);
    }
    assert_eq!(origins(&view), [false; 5]);
    view.set_reference(2, true);
    assert!(view.is_reference(2));
    assert_ne!(view.obs_counts[2], u32::MAX);
}
#[test]
fn invalid_reference_rows_reject_the_whole_file() {
    let path =
        std::env::temp_dir().join(format!("turntable-{}.raptor-markers", std::process::id()));
    let load = |row: &str| {
        use std::io::Write;
        let mut file = std::fs::File::create_new(&path).unwrap();
        let written = writeln!(file, "# RAPTOR_GLOBAL_MARKERS v1\n0 0 300\n{row}");
        drop(file);
        let result = written.and_then(|_| GlobalMarkerMap::load_from_file(&path));
        std::fs::remove_file(&path).unwrap();
        result
    };
    for row in [
        "1 bad 2 3",
        "NaN 2 3",
        "1 2 3 4",
        "1 2 3 0 0 0",
        "1 2 3 0 0 inf",
        "1 2 3 0 0 -1 -3",
        "1 2 3 0 0 -1 inf",
        "0 0 300",
    ] {
        assert_eq!(
            load(row).unwrap_err().kind(),
            std::io::ErrorKind::InvalidData,
            "{row}"
        );
    }
    let map = load("1 2 3 0 0 -1").unwrap();
    assert!(map.is_reference(0) && map.is_reference(1));
}
