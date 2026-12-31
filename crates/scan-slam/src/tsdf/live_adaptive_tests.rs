use super::live_adaptive::*;

fn obs(position_mm: [f64; 3], toward_sensor: [f64; 3]) -> LiveObservation {
    LiveObservation {
        position_mm,
        direction: LiveDirection::TowardSensor(toward_sensor),
        sigma_mm: None,
    }
}

fn plane(z: f64, view: [f64; 3]) -> Vec<LiveObservation> {
    (0..8)
        .flat_map(|x| {
            (0..8).map(move |y| obs([0.03 + x as f64 * 0.1, 0.03 + y as f64 * 0.1, z], view))
        })
        .collect()
}

#[test]
fn calibrated_stream_uses_fixed_policy_without_legacy_fallback() {
    let policy = super::FusionWeighting {
        mode: super::WeightingMode::Tukey { c_mm: 0.03 },
        sigma_ref_mm: 0.05,
        sigma_floor_mm2: 0.,
    };
    let mut field = LiveAdaptiveTsdf::calibrated(Default::default(), policy).unwrap();
    assert!(field.integrate_frame(1, plane(0.13, [0., 0., 1.])).is_err());
    let observations = |z, s| {
        plane(z, [0., 0., 1.])
            .into_iter()
            .map(move |p| LiveObservation {
                direction: LiveDirection::GeometricNormal([0., 0., 1.]),
                sigma_mm: Some(s),
                ..p
            })
    };
    field.integrate_frame(1, observations(0.13, 0.05)).unwrap();
    let first = field.sample([2, 2, 2]).unwrap();
    assert!((first.weight() - 1.).abs() < 1e-6);
    let report = field.integrate_frame(2, observations(0.2, 0.05)).unwrap();
    assert!(report.rejected_updates > 0);
    assert_eq!(field.sample([2, 2, 2]).unwrap().frames, 1);
}

#[test]
fn metric_noise_single_adaptive_frame_never_confirms_itself() {
    let mut f = LiveAdaptiveTsdf::new(Default::default()).unwrap();
    f.set_metric_noise(true);
    f.integrate_controlled(1, plane(0.13, [0., 0., 1.]), false, true)
        .unwrap();
    assert!(f.preview(2).0.vertices.is_empty());
    assert!(f.extract(2).indices.is_empty());
    f.integrate_frame(2, plane(0.13, [0., 0., 1.])).unwrap();
    assert!(!f.preview(2).0.vertices.is_empty());
    assert!(!f.extract(2).indices.is_empty());
}

#[test]
fn manual_detail_pins_only_current_hits_and_replays_history() {
    let mut f = LiveAdaptiveTsdf::new(LiveAdaptiveConfig::default()).unwrap();
    f.integrate_frame(0, plane(0.13, [0., 0., 1.])).unwrap();
    let hit = obs([0.13, 0.13, 0.13], [0., 0., 1.]);
    let report = f.integrate_controlled(1, [hit], false, true).unwrap();
    assert!(report.replayed_updates > 0);
    assert_eq!(f.counts().fine_leaves, 8);
    for i in 2..30 {
        let ray = if i % 2 == 0 {
            [0., 0., 1.]
        } else {
            [0.6, 0., 0.8]
        };
        f.integrate_frame(i, plane(0.13, ray)).unwrap();
    }
    assert_eq!(f.root_is_refined([0, 0, 0]), Some(true));
    assert_eq!(f.counts().fine_leaves, 8);
    assert!(!f.extract(1).indices.is_empty());
}

#[test]
fn dense_flat_unknown_sigma_does_not_refine_from_different_sight_rays() {
    let mut field = LiveAdaptiveTsdf::new(LiveAdaptiveConfig::default()).unwrap();
    let mut skipped = 0;
    for i in 0..12 {
        let direction = if i % 2 == 0 {
            [0.0, 0.0, 1.0]
        } else {
            [0.6, 0.0, 0.8]
        };
        skipped += field
            .integrate_frame(i, plane(0.13, direction))
            .unwrap()
            .redundant_points;
    }
    let counts = field.counts();
    assert!(counts.coarse_leaves > 0);
    assert_eq!(counts.fine_leaves, 0);
    assert!(skipped > 0);
    let sample = field
        .sample([2, 2, 1])
        .or_else(|| field.sample([2, 2, 0]))
        .unwrap();
    assert_eq!(sample.calibrated_frames, 0);
    assert!(sample.variance_mm2().is_some());
    assert!(!field.extract(2).indices.is_empty());
}

#[test]
fn two_observed_sheets_refine_locally_and_replay_original_observations() {
    let mut field = LiveAdaptiveTsdf::new(LiveAdaptiveConfig::default()).unwrap();
    for i in 0..3 {
        field
            .integrate_frame(i, plane(0.10, [0.0, 0.0, -1.0]))
            .unwrap();
    }
    assert_eq!(field.counts().fine_leaves, 0);
    let mut frame = plane(0.35, [0.0, 0.0, 1.0]);
    frame.extend(plane(0.10, [0.0, 0.0, -1.0]));
    frame.extend(plane(0.13, [0.0, 0.0, 1.0]).into_iter().map(|mut p| {
        p.position_mm[0] += 10.0;
        p
    }));
    let first_detail = field.integrate_frame(3, frame.clone()).unwrap();
    assert_eq!(first_detail.replayed_updates, 0);
    let report = field.integrate_frame(4, frame).unwrap();
    assert!(report.replayed_updates > 0);
    assert!(field.counts().fine_leaves > 0);
    assert_ne!(field.root_is_refined([20, 0, 0]), Some(true));
    assert!(field.sample([1, 1, 1]).unwrap().frames > 2);
    let mesh = field.extract(2);
    let covers = |lo, hi| {
        mesh.vertices.iter().any(|&[x, y, z]| {
            (0.13..0.40).contains(&x) && (0.13..0.40).contains(&y) && (lo..hi).contains(&z)
        })
    };
    assert!(covers(0.06, 0.16), "missing observed front sheet");
    assert!(covers(0.30, 0.43), "missing observed back sheet");
}

#[test]
fn unique_frames_and_hard_budgets_survive_dense_input() {
    let cfg = LiveAdaptiveConfig {
        max_roots: 2,
        max_samples: 60,
        max_cached_points: 10,
        max_frame_points: 20,
        ..Default::default()
    };
    let mut field = LiveAdaptiveTsdf::new(cfg).unwrap();
    let first = obs([0.05, 0.05, 0.13], [0.0, 0.0, 1.0]);
    let report = field
        .integrate_frame(1, std::iter::repeat_n(first, 200))
        .unwrap();
    assert!(!report.capacity_limited);
    assert_eq!(field.sample([0, 0, 0]).unwrap().frames, 1);
    assert!(field.integrate_frame(1, [first]).is_err());
    let report = field
        .integrate_frame(
            2,
            [
                first,
                obs([4.04, 0.06, 0.13], [0.0, 0.0, 1.0]),
                obs([8.04, 0.06, 0.13], [0.0, 0.0, 1.0]),
            ],
        )
        .unwrap();
    assert!(report.capacity_limited);
    assert_eq!(report.retained_points, 2);
    for i in 3..40 {
        field
            .integrate_frame(
                i,
                std::iter::once(first).chain(plane(0.13, [0.0, 0.0, 1.0])),
            )
            .unwrap();
    }
    let counts = field.counts();
    assert!(counts.roots <= cfg.max_roots);
    assert!(counts.samples <= cfg.max_samples);
    assert!(counts.cached_points <= cfg.max_cached_points);
    assert!(field.sample([0, 0, 0]).unwrap().frames > 1);
}

#[test]
fn early_stripe_does_not_spend_later_surface_root_budget_on_empty_padding() {
    let mut field = LiveAdaptiveTsdf::new(LiveAdaptiveConfig {
        max_roots: 2,
        max_samples: 54,
        ..Default::default()
    })
    .unwrap();
    let first = obs([0.04, 0.06, 0.13], [0.0, 0.0, 1.0]);
    let later = obs([4.04, 0.06, 0.13], [0.0, 0.0, 1.0]);
    field.integrate_frame(1, [first]).unwrap();
    let report = field.integrate_frame(2, [later]).unwrap();
    assert_eq!(
        report.retained_points, 1,
        "later measured surface lost to padding"
    );
    assert_eq!(field.root_is_refined([8, 0, 0]), Some(false));
    assert_eq!(field.counts().roots, 2);
    // Do not reserve empty corners of a sparsely observed root.
    assert!(field.counts().samples < 54);
    assert!(field.sample([32, 0, 0]).is_some());
}

#[test]
fn oblique_rays_preserve_a_position_supported_planar_patch() {
    let mut field = LiveAdaptiveTsdf::new(LiveAdaptiveConfig::default()).unwrap();
    let plane_height = 0.13;
    // Two measured parallel stripes within each root provide independent lateral
    // support. The viewing direction need not match the surface normal.
    let points: Vec<_> = (0..4)
        .flat_map(|x| {
            (0..8).map(move |y| {
                obs(
                    [
                        0.025 + f64::from(x) * 0.25,
                        0.025 + f64::from(y) * 0.125,
                        plane_height,
                    ],
                    [0.8, 0.0, 0.6],
                )
            })
        })
        .collect();
    for i in 1..=4 {
        field.integrate_frame(i, points.iter().copied()).unwrap();
    }
    let mesh = field.extract(2);
    assert!(
        mesh.indices.len() > 25,
        "insufficient support for planar mesh"
    );
    let worst = mesh
        .vertices
        .iter()
        .map(|p| (f64::from(p[2]) - plane_height).abs())
        .fold(0.0, f64::max);
    assert!(worst < 0.015, "known planar error {worst:.4} mm");
    assert_eq!(field.sample([2, 2, 2]).unwrap().calibrated_frames, 0);
}

#[test]
fn rank_deficient_stripe_keeps_projective_signing_without_an_inferred_normal() {
    let mut field = LiveAdaptiveTsdf::new(LiveAdaptiveConfig::default()).unwrap();
    let ray = [0.8, 0.0, 0.6];
    // A diagonal stripe occupies seven distinct bins but supplies only one
    // direction of positional variation, so a surface normal is unobservable.
    let points: Vec<_> = (0..7)
        .map(|i| {
            let t = f64::from(i) * 0.0625;
            obs([0.025 + t, 0.085 + t, 0.13], ray)
        })
        .collect();
    field.integrate_frame(1, points).unwrap();
    let near = field.sample([0, 0, 0]).unwrap();
    assert!(
        (near.sdf_mm + 0.098).abs() < 1e-12,
        "signing must remain projective"
    );
}

#[test]
fn unstable_projective_distances_do_not_trigger_flat_throttling() {
    let mut field = LiveAdaptiveTsdf::new(LiveAdaptiveConfig::default()).unwrap();
    for i in 0..10 {
        let rays = if i % 2 == 0 {
            [0.0, 0.0, 1.0]
        } else {
            [1.0, 0.0, 0.0]
        };
        let result = field.integrate_frame(i, plane(0.13, rays)).unwrap();
        assert_eq!(result.redundant_points, 0);
    }
    assert_eq!(field.counts().fine_leaves, 0);
}

#[test]
fn large_calibrated_sigma_prevents_refinement_of_ambiguous_shape() {
    let mut field = LiveAdaptiveTsdf::new(LiveAdaptiveConfig::default()).unwrap();
    let mut frame = plane(0.10, [0.0, 0.0, -1.0]);
    frame.extend(plane(0.35, [0.0, 0.0, 1.0]));
    for p in &mut frame {
        p.sigma_mm = Some(0.15);
    }
    for i in 0..4 {
        field.integrate_frame(i, frame.iter().copied()).unwrap();
    }
    assert_eq!(field.counts().fine_leaves, 0);
    assert_eq!(field.sample([2, 2, 2]).unwrap().calibrated_frames, 4);
    let original = field.counts();
    frame[0].sigma_mm = Some(0.0);
    assert!(field.integrate_frame(4, frame).is_err());
    assert_eq!(field.counts().samples, original.samples);
    assert_eq!(field.counts().cached_points, original.cached_points);
    assert_eq!(field.sample([2, 2, 2]).unwrap().frames, 4);
}

#[test]
fn right_angle_and_submillimeter_radius_refine_from_position_support() {
    let top = [0.0, 0.0, 1.0];
    let mut corner = Vec::new();
    let mut curved = Vec::new();
    for i in 0..5 {
        for j in 0..5 {
            let a = 0.03 + f64::from(i) * 0.10;
            let b = 0.03 + f64::from(j) * 0.10;
            corner.push(obs([a, b, 0.03], top));
            corner.push(obs([0.03, b, a], top));
            // A 0.19 mm radius cylinder sampled around its full circumference.
            let angle = f64::from(i) * std::f64::consts::TAU / 5.0;
            curved.push(obs(
                [0.25 + 0.19 * angle.cos(), b, 0.25 + 0.19 * angle.sin()],
                top,
            ));
        }
    }
    for frame in [corner, curved] {
        let mut field = LiveAdaptiveTsdf::new(LiveAdaptiveConfig::default()).unwrap();
        field.integrate_frame(0, frame.iter().copied()).unwrap();
        assert_eq!(field.root_is_refined([0, 0, 0]), Some(false));
        field.integrate_frame(1, frame.iter().copied()).unwrap();
        assert_eq!(field.root_is_refined([0, 0, 0]), Some(true));
    }
}

#[test]
fn interleaved_rank_deficient_laser_stripes_can_refine_after_repeated_coverage() {
    let mut field = LiveAdaptiveTsdf::new(LiveAdaptiveConfig::default()).unwrap();
    for frame in 0..16 {
        // Each frame has one line, too little for a 2D fit. Repeated sweeps
        // cover two measured depths at two lateral positions within a root.
        let line = frame % 4;
        let x = if line % 2 == 0 { 0.06 } else { 0.42 };
        let (z, ray) = if line < 2 {
            (0.09, [0.0, 0.0, -1.0])
        } else {
            (0.38, [0.0, 0.0, 1.0])
        };
        let points = (0..4).map(|i| obs([x, 0.06 + f64::from(i) * 0.125, z], ray));
        field.integrate_frame(frame, points).unwrap();
        if frame < 4 {
            assert_eq!(field.root_is_refined([0, 0, 0]), Some(false));
        }
    }
    assert_eq!(field.root_is_refined([0, 0, 0]), Some(true));
}
#[test]
fn confirmed_flat_releases_fine_lattice_then_detail_returns() {
    let mut f = LiveAdaptiveTsdf::new(Default::default()).unwrap();
    let mut sheets = plane(0.10, [0., 0., -1.]);
    sheets.extend(plane(0.35, [0., 0., 1.]));
    for i in 0..4 {
        f.integrate_frame(i, sheets.clone()).unwrap();
    }
    let peak = f.counts().samples;
    assert!(f.counts().fine_leaves > 0);
    for i in 4..20 {
        f.integrate_frame(i, plane(0.35, [0., 0., 1.])).unwrap();
    }
    assert!(f.counts().fine_leaves > 0);
    for i in 20..45 {
        f.integrate_frame(
            i,
            plane(
                0.35,
                if i % 2 == 0 {
                    [0., 0., 1.]
                } else {
                    [0.6, 0., 0.8]
                },
            ),
        )
        .unwrap();
    }
    assert_eq!(f.root_is_refined([0, 0, 0]), Some(false));
    assert!(f.counts().samples < peak);
    assert!(!f.extract(2).vertices.is_empty());
    for i in 45..50 {
        f.integrate_frame(i, sheets.clone()).unwrap();
    }
    assert_eq!(f.root_is_refined([0, 0, 0]), Some(true));
}
#[test]
fn actual_cells_show_unknown_sigma_and_coverage() {
    let mut f = LiveAdaptiveTsdf::new(Default::default()).unwrap();
    f.integrate_frame(1, plane(0.13, [0., 0., 1.])).unwrap();
    let d = f.diagnostics(1);
    assert_eq!(d.len(), 1);
    assert_eq!(d[0].center_mm, [0.25; 3]);
    assert_eq!(d[0].sigma_mm, None);
    assert_eq!(d[0].frames, 1);
    assert!(!d[0].reason.is_empty());
}
#[test]
fn edge_between_roots_and_isolated_normal_are_distinct() {
    let mut field = LiveAdaptiveTsdf::new(Default::default()).unwrap();
    for i in 0..4 {
        let mut a = plane(0.13, [0., 0., 1.]);
        a.retain(|p| p.position_mm[0] < 0.5);
        let mut b = a.clone();
        for p in &mut b {
            let [x, y, _] = p.position_mm;
            p.position_mm = [0.51, y, x];
            p.direction = LiveDirection::TowardSensor([-1., 0., 0.]);
        }
        let mut c = a.clone();
        for p in &mut c {
            p.position_mm[0] += 5.;
            p.direction = LiveDirection::GeometricNormal([0., 0., 1.]);
        }
        c[0].direction = LiveDirection::GeometricNormal([1., 0., 0.]);
        field
            .integrate_frame(i, a.into_iter().chain(b).chain(c))
            .unwrap();
    }
    assert_eq!(field.root_is_refined([0, 0, 0]), Some(true));
    assert_eq!(field.root_is_refined([10, 0, 0]), Some(false));
}
#[test]
fn unrelated_scatter_and_pose_jump_do_not_confirm_a_detail() {
    let mut field = LiveAdaptiveTsdf::new(Default::default()).unwrap();
    let mut rng = 7u32;
    for i in 0..15 {
        let mut a = plane(0.23, [0., 0., 1.]);
        for p in &mut a {
            rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
            p.position_mm[2] += 0.24 * (f64::from(rng) / 4294967296. - 0.5);
        }
        let mut b = plane(if i % 2 == 0 { 0.12 } else { 0.34 }, [0., 0., 1.]);
        for p in &mut b {
            p.position_mm[0] += 5.;
        }
        field.integrate_frame(i, a.into_iter().chain(b)).unwrap();
    }
    assert_eq!(field.root_is_refined([0, 0, 0]), Some(false));
    assert_eq!(field.root_is_refined([10, 0, 0]), Some(false));
}
#[test]
fn exact_grid_plane_survives_both_view_orientations() {
    for sign in [-1., 1.] {
        let mut f = LiveAdaptiveTsdf::new(Default::default()).unwrap();
        for i in 0..3 {
            f.integrate_frame(i, plane(0., [0., 0., sign])).unwrap();
        }
        let mesh = f.extract(2);
        assert!(!mesh.indices.is_empty());
        assert!(mesh.vertices.iter().all(|p| p[2].abs() < 1e-6));
    }
}
