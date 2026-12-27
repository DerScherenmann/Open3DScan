use super::super::project::handle_project_cmd;
use super::*;
use scan_api::{AxisConstraint::WorldAxis, ProjectCmd};

#[test]
fn surface_project_roundtrip() {
    // Two separated wall bands and a planar pad, all in one coordinate system.
    let (mut pts, mut normals) = bore_wall(6.35, 12., 360., &mut Rng(51), 0.045);
    for p in &mut pts {
        if p[2] > 6. {
            p[2] += 3.;
        }
    }
    for x in -32..=32 {
        for y in -32..=32 {
            if x * x + y * y > 14 * 14 {
                pts.push([x as f32 * 0.5, y as f32 * 0.5, 0.]);
                normals.push([0., 0., 1.]);
            }
        }
    }
    let mut store = SceneStore::new();
    let mut s = AppStateSnapshot::default();
    let target = insert_cloud_node(&mut store, &mut s, pts, normals, "Prüfkörper · synthetisch");
    let project_epoch = s.project_epoch;
    let fit = |plane, seeds, constraint| MetrologyCmd::FitSurface {
        target,
        project_epoch,
        revision: 1,
        plane,
        seeds,
        automatic: 2,
        constraint,
        sigma_factor: 0.,
        held_radius_mm: None,
        window_inset_mm: None,
    };
    let wall = vec![[6.35, 0., 3.], [0., 6.35, 12.]];
    let mut events = vec![];
    handle_metrology_cmd(
        &mut store,
        &mut s,
        &mut events,
        fit(true, vec![[-10., -10., 0.], [10., 10., 0.]], None),
    )
    .unwrap();
    let datum = s.datums[0].id;
    for link in [
        PerpendicularToDatum(datum),
        ParallelToMeasurement { report_index: 0 },
        WorldAxis(2),
    ] {
        handle_metrology_cmd(
            &mut store,
            &mut s,
            &mut events,
            fit(false, wall.clone(), Some(link)),
        )
        .unwrap();
        let r = s.cylinder_measurements.last().unwrap();
        assert_eq!(r.axis_constraint, Some(link));
        assert!(
            r.axis[2].abs() > 0.99999 && r.support_mm > 10. && (r.radius_mm - 6.35).abs() < 0.01
        );
    }
    let path = std::env::temp_dir().join(format!("surface-fit-{}.raptor-proj", std::process::id()));
    assert!(!path.exists());
    handle_project_cmd(
        &mut store,
        &mut s,
        &mut events,
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    let mut opened = AppStateSnapshot::default();
    handle_project_cmd(
        &mut SceneStore::new(),
        &mut opened,
        &mut vec![],
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    if let Some(dir) = std::env::var_os("SCAN_FIT_EXAMPLE_DIR") {
        let out = std::path::PathBuf::from(dir).join("Messprobe.raptor-proj");
        assert!(!out.exists());
        std::fs::copy(&path, out).unwrap();
    }
    std::fs::remove_file(path).unwrap();
    assert_eq!(opened.datums, s.datums);
    assert!(opened.cylinder_measurements == s.cylinder_measurements);
}
