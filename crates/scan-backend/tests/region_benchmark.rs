//! Opt-in measurement on a copy of a pre-envelope single scan. No scanner access.
use scan_api::{EditCmd, MeshCmd, MeshGoals, ProjectCmd, ScannerBackend, SceneCmd, UiCommand};
use scan_backend::MockScannerBackend;
use std::{fs, time::Instant};

#[test]
#[ignore = "SCAN_ORIGINAL_PROJECT: single legacy scan project (read only)"]
fn region_shared_real() {
    let input = std::env::var_os("SCAN_ORIGINAL_PROJECT").unwrap();
    let mut b = MockScannerBackend::new();
    b.send(UiCommand::Project(ProjectCmd::OpenProject(input.into())))
        .unwrap();
    let snap = b.snapshot();
    let node = snap.cloud_originals[0].node;
    let epoch = snap.project_epoch;
    let dir = std::env::temp_dir().join(format!("roi-bench-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    let n = b.point_cloud_buffer(node).unwrap().positions.len();
    let full = dir.join("full.raptor-proj");
    let mut previous = 0;
    for i in 1..=2 {
        let t = Instant::now();
        b.send(UiCommand::Project(ProjectCmd::CloneOriginal {
            node,
            epoch,
        }))
        .unwrap();
        let elapsed = t.elapsed();
        b.send(UiCommand::Project(ProjectCmd::EstimateProject {
            request: i,
            epoch,
        }))
        .unwrap();
        let sizes = b.snapshot().project_sizes.unwrap();
        b.send(UiCommand::Project(ProjectCmd::SaveProject(full.clone())))
            .unwrap();
        assert_eq!(sizes.full_bytes, fs::metadata(&full).unwrap().len());
        eprintln!(
            "clones={i} bytes={} clone_time={elapsed:?}",
            sizes.full_bytes
        );
        if i > 1 {
            assert!(sizes.full_bytes - previous < 1024);
        }
        previous = sizes.full_bytes;
    }
    b.send(UiCommand::Project(ProjectCmd::OpenProject(full.clone())))
        .unwrap();
    let snap = b.snapshot();
    let active = snap.active_node.unwrap();
    let cloud = b.point_cloud_buffer(active).unwrap();
    assert_eq!(cloud.positions.len(), n);
    assert!(std::ptr::eq(cloud, b.point_cloud_buffer(node).unwrap()));
    let center = cloud.positions[n / 2];
    let mut indices: Vec<_> = (0..n as u32).collect();
    let dist = |i: u32| {
        cloud.positions[i as usize]
            .iter()
            .zip(center)
            .map(|(x, y)| (x - y).powi(2))
            .sum::<f32>()
    };
    let count = n / 100;
    indices.select_nth_unstable_by(count, |&a, &b| dist(a).total_cmp(&dist(b)));
    indices.truncate(count);
    let start = Instant::now();
    b.send(UiCommand::Edit(EditCmd::SelectPoints {
        target: active,
        indices,
        additive: false,
        deselect: false,
    }))
    .unwrap();
    let picked = start.elapsed();
    let start = Instant::now();
    b.send(UiCommand::Project(ProjectCmd::ExtractSelection {
        node: active,
        epoch: snap.project_epoch,
        revision: b.snapshot().active_cloud_revision.unwrap(),
    }))
    .unwrap();
    let extracted = start.elapsed();
    let roi = b.snapshot().active_node.unwrap();
    assert_eq!(b.point_cloud_buffer(roi).unwrap().positions.len(), count);
    eprintln!("input={n} region={count} select={picked:?} extract={extracted:?}");
    let start = Instant::now();
    b.send(UiCommand::Mesh(MeshCmd::GoalMesh {
        source: roi,
        goals: MeshGoals::BALANCED,
        topology: None,
        method: None,
    }))
    .unwrap();
    let mesh = b.mesh_buffer(b.snapshot().active_node.unwrap()).unwrap();
    eprintln!(
        "region mesh={:?} vertices={} triangles={}",
        start.elapsed(),
        mesh.positions.len(),
        mesh.indices.len()
    );
    assert!(!mesh.indices.is_empty() && mesh.positions.len() < n);
    b.send(UiCommand::Scene(SceneCmd::SetNodeVisible(active, true)))
        .unwrap();
    b.send(UiCommand::Scene(SceneCmd::SelectNode(Some(active))))
        .unwrap();
    let start = Instant::now();
    b.send(UiCommand::Edit(EditCmd::OnSelection {
        target: active,
        epoch: snap.project_epoch,
        revision: b.snapshot().active_cloud_revision.unwrap(),
        command: Box::new(EditCmd::RemoveOutliers {
            target: active,
            std_ratio: 2.,
        }),
    }))
    .unwrap();
    let edited = b.point_cloud_buffer(active).unwrap();
    let removed = n - edited.positions.len();
    eprintln!("outliers in-place={:?} removed={removed}", start.elapsed());
    assert!(removed <= count);
    if removed > 0 {
        b.send(UiCommand::Scene(SceneCmd::Undo)).unwrap();
    }
    assert_eq!(b.point_cloud_buffer(active).unwrap().positions.len(), n);
    b.send(UiCommand::Edit(EditCmd::ClearSelection { target: active }))
        .unwrap();
    for target in [roi, active] {
        b.send(UiCommand::Scene(SceneCmd::SelectNode(Some(target))))
            .unwrap();
        let start = Instant::now();
        b.send(UiCommand::Edit(EditCmd::RemoveOutliers {
            target,
            std_ratio: 2.,
        }))
        .unwrap();
        if target == roi {
            assert_eq!(
                count - b.point_cloud_buffer(roi).unwrap().positions.len(),
                removed
            );
        }
        eprintln!(
            "outliers {}={:?}",
            if target == roi { "ROI" } else { "full" },
            start.elapsed()
        );
    }
    assert_eq!(b.point_cloud_buffer(node).unwrap().positions.len(), n);
    fs::remove_dir_all(dir).unwrap();
}
