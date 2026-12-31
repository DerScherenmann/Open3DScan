use super::super::project::handle_project_cmd;
use super::*;
use scan_api::{ProjectCmd, SceneNodeId};

fn reopen(store: &mut SceneStore, s: &mut AppStateSnapshot) {
    let path = std::env::temp_dir().join(format!("cross-{}.raptor-proj", std::process::id()));
    handle_project_cmd(store, s, &mut vec![], ProjectCmd::SaveProject(path.clone())).unwrap();
    let mut fresh = SceneStore::new();
    let mut opened = AppStateSnapshot::default();
    handle_project_cmd(
        &mut fresh,
        &mut opened,
        &mut vec![],
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    // A later save re-reads capture metadata from the open project.
    if s.datums.is_empty() {
        std::fs::remove_file(path).unwrap();
    }
    assert_eq!(opened.datums, s.datums);
    assert!(opened.cylinder_measurements == s.cylinder_measurements);
    *store = fresh;
    *s = opened;
}

fn check_target(r: &scan_api::CylinderMeasurementReport) {
    let [_, y, z] = r.axis;
    assert!(y.hypot(z) < 1e-6, "{:?}", r.axis);
    assert!((r.center_mm[1] + 17.).hypot(r.center_mm[2] - 26.) < 1e-5);
    assert!((r.radius_mm - 7.).abs() < 1e-5);
    assert!(!r.needs_recompute);
}

// Poses, centers and radii: independent datum-fit/cross_node_oracle.py, B.
#[test]
fn cross_node_click_fresh_open_and_tombstones() {
    for (a, b) in [
        ([120., -40., 35.], [-25., 80., 11.]),
        ([-50., 20., 90.], [200., 30., -40.]),
    ] {
        let mut store = SceneStore::new();
        let mut s = AppStateSnapshot::default();
        let (mut p, mut n) = bore_wall(3., 12., 360., &mut Rng(13), 0.);
        for q in &mut p {
            q[0] += 4.;
            q[1] += 5.;
        }
        let seed = p[576];
        // A remote flat pad in the same frame supplies the datum seed.
        for i in 0..40 {
            for j in 0..40 {
                p.push([100. + i as f32, 100. + j as f32, 0.]);
                n.push([0., 0., 1.]);
            }
        }
        let src = insert_cloud_node(&mut store, &mut s, p, n, "reference");
        s.scene[0].transform = [
            [1., 0., 0., 0.],
            [0., 0., 1., 0.],
            [0., -1., 0., 0.],
            [a[0], a[1], a[2], 1.],
        ];
        let datum = add_datum_from_seed(&mut store, &mut s, src, [120., 120., 0.], "A");
        let (mut p, mut n) = bore_wall(7., 12., 360., &mut Rng(21), 0.);
        for q in p.iter_mut().chain(&mut n) {
            q.swap(0, 2);
        }
        for q in &mut p {
            q[0] += 25.;
            q[1] -= 17.;
            q[2] += 26.;
        }
        let wall = p[576];
        let dst = insert_cloud_node(&mut store, &mut s, p.clone(), n, "target");
        s.scene[1].transform = [
            [0., 1., 0., 0.],
            [-1., 0., 0., 0.],
            [0., 0., 1., 0.],
            [b[0], b[1], b[2], 1.],
        ];
        let perp = PerpendicularToDatum(datum);
        let parallel = ParallelToMeasurement { report_index: 0 };
        run(&mut store, &mut s, src, seed, perp, None);
        assert!((s.cylinder_measurements[0].radius_mm - 3.).abs() < 1e-5);
        for pass in 0..2 {
            for link in [perp, parallel] {
                run(&mut store, &mut s, dst, wall, link, None);
                let r = s.cylinder_measurements.last().unwrap();
                assert_eq!(r.axis_constraint, Some(link));
                check_target(r);
            }
            if pass == 0 {
                reopen(&mut store, &mut s);
                check_target(&s.cylinder_measurements[2]);
            }
        }
        let before = s.cylinder_measurements.clone();
        let mut events = vec![];
        handle_metrology_cmd(
            &mut store,
            &mut s,
            &mut events,
            MetrologyCmd::RenameDatum {
                datum,
                name: "Planfläche".into(),
            },
        )
        .unwrap();
        assert!(
            handle_metrology_cmd(
                &mut store,
                &mut s,
                &mut events,
                MetrologyCmd::DeleteDatum {
                    datum,
                    force: false
                }
            )
            .is_err()
        );
        assert_eq!(s.datums[0].geometry_revision, 1);
        assert!(s.cylinder_measurements == before);
        handle_metrology_cmd(
            &mut store,
            &mut s,
            &mut events,
            MetrologyCmd::MoveDatum {
                datum,
                point: [0., 0., 2.],
                normal: [0., 0.1, 1.],
            },
        )
        .unwrap();
        assert!(s.cylinder_measurements.iter().all(|r| r.needs_recompute));
        let invalid = click(&s, dst, wall, parallel, None);
        assert!(handle_metrology_cmd(&mut store, &mut s, &mut events, invalid).is_err());
        reopen(&mut store, &mut s);
        assert_eq!(s.datums[0].name, "Planfläche");
        assert_eq!(s.datums[0].geometry_revision, 2);
        handle_metrology_cmd(
            &mut store,
            &mut s,
            &mut events,
            MetrologyCmd::DeleteDatum { datum, force: true },
        )
        .unwrap();
        reopen(&mut store, &mut s);
        let new_id = add_datum_from_seed(&mut store, &mut s, src, [120., 120., 0.], "A");
        assert!(new_id.0 > datum.0);
        for (r, mut old) in s.cylinder_measurements.iter().zip(before) {
            old.needs_recompute = true;
            assert!(*r == old);
        }
        assert_eq!(store.clouds[&dst].positions, p);
    }
}

fn run(
    store: &mut SceneStore,
    s: &mut AppStateSnapshot,
    id: SceneNodeId,
    seed: [f32; 3],
    link: scan_api::AxisConstraint,
    held: Option<f32>,
) {
    let cmd = click(s, id, seed, link, held);
    let count = s.cylinder_measurements.len();
    handle_metrology_cmd(store, s, &mut vec![], cmd).unwrap();
    assert_eq!(s.cylinder_measurements.len(), count + 1);
}

#[test]
fn wrong_direction_compares_on_frozen_indices() {
    let mut store = SceneStore::new();
    let mut s = AppStateSnapshot::default();
    let (p, n) = plane_patch(0.5, 20, &mut Rng(33), 0.);
    let src = insert_cloud_node(&mut store, &mut s, p, n, "pad");
    let datum = add_datum_from_seed(&mut store, &mut s, src, [3., 0., 3.], "A");
    handle_metrology_cmd(
        &mut store,
        &mut s,
        &mut vec![],
        MetrologyCmd::MoveDatum {
            datum,
            point: [0.; 3],
            normal: [0.6, 0., 0.8],
        },
    )
    .unwrap();
    let (p, n) = bore_wall(7., 16., 360., &mut Rng(25), 0.005);
    let seed = p[622];
    let dst = insert_cloud_node(&mut store, &mut s, p.clone(), n, "wall");
    handle_metrology_cmd(
        &mut store,
        &mut s,
        &mut vec![],
        MetrologyCmd::FitCylinderFromPoint {
            target: dst,
            seed_mm: seed,
            sigma_factor: 3.,
            held_radius_mm: None,
            window_inset_mm: Some([0.5, 0.5]),
        },
    )
    .unwrap();
    let frozen = s.cylinder_measurements[0].used.clone();
    assert!(frozen.len() < s.cylinder_measurements[0].region.len());
    for held in [None, Some(6.75)] {
        run(
            &mut store,
            &mut s,
            dst,
            seed,
            PerpendicularToDatum(datum),
            held,
        );
        let r = s.cylinder_measurements.last().unwrap();
        assert!(frozen == r.used);
        assert!((r.axis[0].abs() - 0.6).abs() < 1e-10);
        if held.is_some() {
            assert_eq!(r.radius_mm, 6.75);
        }
        let rms = |r: &scan_api::CylinderMeasurementReport| {
            let sum = frozen
                .iter()
                .map(|&i| {
                    let [x, y, z]: [f64; 3] =
                        std::array::from_fn(|j| f64::from(p[i as usize][j]) - r.center_mm[j]);
                    let [a, b, c] = r.axis;
                    ((y * c - z * b).hypot(z * a - x * c).hypot(x * b - y * a) - r.radius_mm)
                        .powi(2)
                })
                .sum::<f64>();
            (sum / frozen.len() as f64).sqrt()
        };
        let free = rms(&s.cylinder_measurements[0]);
        assert!((free - r.free_fit.unwrap().rms_mm).abs() < 1e-10);
        assert!((rms(r) - r.sigma_mm).abs() < 1e-10 && r.sigma_mm > free + 1.);
        println!(
            "{} frozen: free {free:.8} locked {:.8} mm",
            frozen.len(),
            r.sigma_mm
        );
    }
    store.delete_node(src, &mut s, &mut vec![]);
    assert!(!s.cylinder_measurements[0].needs_recompute);
    assert!(
        s.cylinder_measurements[1..]
            .iter()
            .all(|r| r.needs_recompute)
    );
}
