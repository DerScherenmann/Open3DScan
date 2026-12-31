use scan_api::{EditCmd, ProjectCmd, ScannerBackend, SceneCmd, UiCommand};
use scan_backend::MockScannerBackend;

#[test]
fn original_cloud_branches_are_independent_and_undoable() {
    let mut b = MockScannerBackend::new();
    let start = b.snapshot();
    let node = start.active_node.unwrap();
    let original = b.point_cloud_buffer(node).unwrap().positions.clone();
    assert_eq!(start.cloud_originals[0].points, original.len());
    let clone = || {
        UiCommand::Project(ProjectCmd::CloneOriginal {
            node,
            epoch: start.project_epoch,
        })
    };
    b.send(UiCommand::Edit(EditCmd::SelectPoints {
        target: node,
        indices: vec![0, 1],
        additive: false,
        deselect: false,
    }))
    .unwrap();
    b.send(UiCommand::Edit(EditCmd::DeleteSelectedPoints))
        .unwrap();
    b.send(clone()).unwrap();
    let a = b.snapshot().active_node.unwrap();
    assert_ne!(a, node);
    assert_eq!(b.point_cloud_buffer(a).unwrap().positions, original);
    assert!(b.point_cloud_buffer(a).unwrap().selected.is_empty());
    assert!(
        !b.snapshot()
            .scene
            .iter()
            .find(|n| n.id == node)
            .unwrap()
            .visible
    );
    b.send(UiCommand::Scene(SceneCmd::Undo)).unwrap();
    assert!(b.point_cloud_buffer(a).is_none());
    assert_eq!(b.snapshot().cloud_originals.len(), 1);
    b.send(UiCommand::Scene(SceneCmd::Redo)).unwrap();
    b.send(UiCommand::Edit(EditCmd::SelectPoints {
        target: a,
        indices: vec![2],
        additive: false,
        deselect: false,
    }))
    .unwrap();
    b.send(UiCommand::Edit(EditCmd::DeleteSelectedPoints))
        .unwrap();
    b.send(clone()).unwrap();
    let second = b.snapshot().active_node.unwrap();
    assert_ne!(a, second);
    assert_eq!(b.point_cloud_buffer(second).unwrap().positions, original);
    assert_eq!(b.point_cloud_buffer(node).unwrap().positions, original[2..]);
    assert_eq!(
        b.point_cloud_buffer(a).unwrap().positions.len(),
        original.len() - 1
    );
    b.send(UiCommand::Scene(SceneCmd::DeleteNode(node)))
        .unwrap();
    assert!(b.send(clone()).is_err());
    assert!(b.snapshot().cloud_originals.iter().all(|o| o.node != node));
    b.send(UiCommand::Project(ProjectCmd::NewProject)).unwrap();
    assert!(b.snapshot().cloud_originals.is_empty());
    assert!(b.send(clone()).is_err());
}

#[test]
fn original_cloud_sizes_match_files_and_compact_never_replaces_primary() {
    let mut b = MockScannerBackend::new();
    let epoch = b.snapshot().project_epoch;
    let dir = std::env::temp_dir().join(format!("cloud-save-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let full = dir.join("full.raptor-proj");
    let compact = dir.join("compact.raptor-proj");
    let node = b.snapshot().active_node.unwrap();
    let original = b.point_cloud_buffer(node).unwrap().clone();
    b.send(UiCommand::Edit(EditCmd::SelectPoints {
        target: node,
        indices: vec![1],
        additive: false,
        deselect: false,
    }))
    .unwrap();
    b.send(UiCommand::Edit(EditCmd::DeleteSelectedPoints))
        .unwrap();
    let estimate = UiCommand::Project(ProjectCmd::EstimateProject { request: 7, epoch });
    b.send(estimate.clone()).unwrap();
    let sizes = b.snapshot().project_sizes.unwrap();
    assert_eq!(sizes.request, 7);
    assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 0);
    b.send(UiCommand::Project(ProjectCmd::SaveProject(full.clone())))
        .unwrap();
    let copy = |path| UiCommand::Project(ProjectCmd::SaveCompactCopy { path, epoch });
    let bytes = std::fs::read(&full).unwrap();
    assert!(b.send(copy(full.clone())).is_err());
    assert_eq!(std::fs::read(&full).unwrap(), bytes);
    b.send(copy(compact.clone())).unwrap();
    assert_eq!(b.snapshot().project_path.as_ref(), Some(&full));
    assert!(b.send(copy(compact.clone())).is_err());
    assert_eq!(sizes.full_bytes, bytes.len() as u64);
    assert_eq!(sizes.compact_bytes, compact.metadata().unwrap().len());
    assert!(sizes.full_bytes > sizes.compact_bytes);
    assert!(b.snapshot().can_undo);
    let mut fresh = MockScannerBackend::new();
    fresh
        .send(UiCommand::Project(ProjectCmd::OpenProject(full.clone())))
        .unwrap();
    assert!(!fresh.snapshot().can_undo);
    assert!(fresh.snapshot().cloud_originals[0].from_scan);
    assert_eq!(
        fresh.point_cloud_buffer(node).unwrap().positions.len(),
        original.positions.len() - 1
    );
    fresh
        .send(UiCommand::Project(ProjectCmd::CloneOriginal {
            node,
            epoch: fresh.snapshot().project_epoch,
        }))
        .unwrap();
    let cloned = fresh
        .point_cloud_buffer(fresh.snapshot().active_node.unwrap())
        .unwrap();
    assert_eq!(cloned.positions, original.positions);
    assert_eq!(cloned.colors_rgba, original.colors_rgba);
    assert_eq!(cloned.deviation_mm, original.deviation_mm);
    assert_eq!(cloned.markers[0].image_uv, original.markers[0].image_uv);
    let mut corrupt = scan_io::project::RaptorProject::load(bytes.as_slice()).unwrap();
    let blob = &mut corrupt.nodes[0].reconstruction;
    *blob.last_mut().unwrap() ^= 1;
    let bad = dir.join("bad.raptor-proj");
    corrupt.save(std::fs::File::create(&bad).unwrap()).unwrap();
    let before = fresh.snapshot();
    assert!(
        fresh
            .send(UiCommand::Project(ProjectCmd::OpenProject(bad)))
            .is_err()
    );
    assert_eq!(before.project_epoch, fresh.snapshot().project_epoch);
    assert_eq!(before.active_node, fresh.snapshot().active_node);
    b.send(UiCommand::Project(ProjectCmd::OpenProject(compact.clone())))
        .unwrap();
    assert!(b.snapshot().project_sizes.is_none());
    assert!(b.send(estimate).is_err());
    assert!(b.send(copy(dir.join("stale"))).is_err());
    assert!(!b.snapshot().cloud_originals[0].from_scan);
    assert_eq!(
        b.snapshot().cloud_originals[0].points,
        original.positions.len() - 1
    );
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
#[ignore = "SCAN_ORIGINAL_PROJECT: existing nonempty scan project (read only)"]
fn original_cloud_real_project() {
    let input = std::env::var_os("SCAN_ORIGINAL_PROJECT").unwrap();
    let dir = std::env::temp_dir().join(format!("original-roundtrip-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let full = dir.join("full.raptor-proj");
    let compact = dir.join("compact.raptor-proj");
    let mut b = MockScannerBackend::new();
    b.send(UiCommand::Project(ProjectCmd::OpenProject(input.into())))
        .unwrap();
    let start = b.snapshot();
    let epoch = start.project_epoch;
    let node = start.cloud_originals[0].node;
    let initial = b.point_cloud_buffer(node).unwrap().clone();
    b.send(UiCommand::Scene(SceneCmd::SelectNode(Some(node))))
        .unwrap();
    b.send(UiCommand::Edit(EditCmd::SelectPoints {
        target: node,
        indices: (0..initial.positions.len() as u32).step_by(5).collect(),
        additive: false,
        deselect: false,
    }))
    .unwrap();
    b.send(UiCommand::Edit(EditCmd::DeleteSelectedPoints))
        .unwrap();
    let edited = b.point_cloud_buffer(node).unwrap().positions.clone();
    assert!(edited.len() < initial.positions.len());
    b.send(UiCommand::Project(ProjectCmd::EstimateProject {
        request: 1,
        epoch,
    }))
    .unwrap();
    let sizes = b.snapshot().project_sizes.unwrap();
    b.send(UiCommand::Project(ProjectCmd::SaveCompactCopy {
        path: compact.clone(),
        epoch,
    }))
    .unwrap();
    b.send(UiCommand::Project(ProjectCmd::SaveProject(full.clone())))
        .unwrap();
    assert_eq!(sizes.full_bytes, full.metadata().unwrap().len());
    assert_eq!(sizes.compact_bytes, compact.metadata().unwrap().len());
    drop(b);
    let mut fresh = MockScannerBackend::new();
    fresh
        .send(UiCommand::Project(ProjectCmd::OpenProject(full)))
        .unwrap();
    assert_eq!(fresh.point_cloud_buffer(node).unwrap().positions, edited);
    fresh
        .send(UiCommand::Project(ProjectCmd::CloneOriginal {
            node,
            epoch: fresh.snapshot().project_epoch,
        }))
        .unwrap();
    let clone = fresh
        .point_cloud_buffer(fresh.snapshot().active_node.unwrap())
        .unwrap();
    assert_eq!(clone.positions, initial.positions);
    assert_eq!(clone.quality, initial.quality);
    assert_eq!(clone.normals, initial.normals);
    assert_eq!(clone.colors_rgba, initial.colors_rgba);
    assert_eq!(clone.markers.len(), initial.markers.len());
    eprintln!(
        "points={} edited={} restored={} sizes={sizes:?}",
        initial.positions.len(),
        edited.len(),
        clone.positions.len()
    );
    let copy =
        scan_io::project::RaptorProject::load(std::fs::File::open(&compact).unwrap()).unwrap();
    assert!(
        copy.nodes
            .iter()
            .all(|n| n.reconstruction.is_empty() && n.iterations.is_empty())
    );
    fresh
        .send(UiCommand::Project(ProjectCmd::OpenProject(compact)))
        .unwrap();
    assert_eq!(fresh.point_cloud_buffer(node).unwrap().positions, edited);
    assert!(!fresh.snapshot().cloud_originals[0].from_scan);
    std::fs::remove_dir_all(dir).unwrap();
}
