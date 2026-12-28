use scan_slam::tsdf::live_adaptive::*;
fn obs(position_mm: [f64; 3], toward_sensor: [f64; 3]) -> LiveObservation {
    LiveObservation {
        position_mm,
        direction: LiveDirection::TowardSensor(toward_sensor),
        sigma_mm: None,
    }
}
#[test]
fn sparse_sample_budget_tracks_observed_band_instead_of_empty_corners() {
    let mut field = LiveAdaptiveTsdf::new(LiveAdaptiveConfig {
        max_samples: 27,
        ..Default::default()
    })
    .unwrap();
    let frame = (0..3).map(|i| obs([i as f64 * 2. + 0.01, 0.01, 0.01], [0., 0., 1.]));
    let report = field.integrate_frame(0, frame).unwrap();
    assert!(!report.capacity_limited);
    assert_eq!(field.counts().roots, 3);
    assert_eq!(field.counts().samples, report.sample_updates);
    assert_eq!(field.counts().samples, 18);
    assert!(field.sample([32, 0, 2]).is_some());
    let _ = field.extract(1);
}
#[test]
fn default_budget_covers_more_than_twenty_thousand_independent_regions() {
    let mut field = LiveAdaptiveTsdf::new(Default::default()).unwrap();
    let frame = (0..20001).map(|i| obs([i as f64 * 2. + 0.01, 0.01, 0.01], [0., 0., 1.]));
    let report = field.integrate_frame(0, frame).unwrap();
    assert!(!report.capacity_limited);
    assert_eq!(field.counts().roots, 20001);
}
#[test]
fn preview_revisits_only_changed_neighborhood_and_rechecks_threshold() {
    let mut field = LiveAdaptiveTsdf::new(Default::default()).unwrap();
    let plane = |x: f64| {
        (0..4).flat_map(move |i| {
            (0..4).map(move |j| {
                obs(
                    [x + 0.04 + i as f64 * 0.12, 0.04 + j as f64 * 0.12, 0.13],
                    [0., 0., 1.],
                )
            })
        })
    };
    for i in 0..2 {
        field
            .integrate_frame(i, plane(0.).chain(plane(10.)))
            .unwrap();
    }
    let (m, n) = field.preview(2);
    assert_eq!(n, 2);
    assert_eq!(m.vertices.len(), 2);
    assert!(m.vertices.iter().all(|p| (p[2] - 0.13).abs() < 1e-5));
    assert_eq!(field.preview(2).1, 0);
    field.integrate_frame(2, plane(0.)).unwrap();
    let (m, n) = field.preview(2);
    assert_eq!(n, 1);
    assert_eq!(m.vertices.len(), 2);
    let (m, n) = field.preview(3);
    assert_eq!(n, 2);
    assert_eq!(m.vertices.len(), 1);
    assert!(!field.extract(2).indices.is_empty());
}
#[test]
fn coherent_shift_is_flagged_but_a_new_local_step_is_not() {
    let mut field = LiveAdaptiveTsdf::new(Default::default()).unwrap();
    let patch = |shift: usize| {
        (0..16).flat_map(move |k| {
            (0..16).map(move |i| {
                obs(
                    [
                        0.03 + (k % 4) as f64 * 0.5 + (i % 4) as f64 * 0.12,
                        0.03 + (k / 4) as f64 * 0.5 + (i / 4) as f64 * 0.12,
                        if k < shift { 0.33 } else { 0.08 },
                    ],
                    [0., 0., 1.],
                )
            })
        })
    };
    for i in 0..6 {
        field.integrate_frame(i, patch(0)).unwrap();
    }
    let prior = field.sample([2, 2, 2]).unwrap();
    let jump = field.integrate_frame(6, patch(16)).unwrap();
    assert_eq!(jump.sample_updates, 0);
    assert!((jump.suspect_shift_mm.unwrap() - 0.25).abs() < 1e-6);
    assert_eq!(field.sample([2, 2, 2]).unwrap().frames, prior.frames);
    assert!(field.integrate_frame(7, patch(2)).unwrap().sample_updates > 0);
}
#[test]
fn dense_plane_cache_keeps_recent_originals_without_full_history() {
    let mut field = LiveAdaptiveTsdf::new(Default::default()).unwrap();
    for i in 0..50 {
        field
            .integrate_frame(
                i,
                (0..16).map(|k| {
                    obs(
                        [
                            0.03 + (k % 4) as f64 * 0.12,
                            0.03 + (k / 4) as f64 * 0.12,
                            0.08,
                        ],
                        [0., 0., 1.],
                    )
                }),
            )
            .unwrap();
    }
    assert_eq!(field.counts().cached_points, 48);
    assert_eq!(field.sample([2, 2, 2]).unwrap().frames, 50);
}
