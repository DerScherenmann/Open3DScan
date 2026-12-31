use scan_api::{EditCmd, ProjectCmd, ScannerBackend, SceneCmd, UiCommand};
use scan_backend::MockScannerBackend;
use scan_io::project::RaptorProject;
use std::fs;

#[test]
fn selection_region_is_small_independent_and_revision_bound() {
    let mut b = MockScannerBackend::new();
    let start = b.snapshot();
    let node = start.active_node.unwrap();
    let epoch = start.project_epoch;
    let extract = |revision| {
        UiCommand::Project(ProjectCmd::ExtractSelection {
            node,
            epoch,
            revision,
        })
    };
    let revision = start.active_cloud_revision.unwrap();
    assert!(b.send(extract(revision)).is_err());
    b.send(UiCommand::Edit(EditCmd::SelectPoints {
        target: node,
        indices: vec![1, 13, 20, 35, 40],
        additive: false,
        deselect: false,
    }))
    .unwrap();
    assert!(b.send(extract(revision)).is_err());
    let before = b.point_cloud_buffer(node).unwrap().clone();
    let revision = b.snapshot().active_cloud_revision.unwrap();
    let scoped = |command| {
        UiCommand::Edit(EditCmd::OnSelection {
            target: node,
            epoch,
            revision,
            command: Box::new(command),
        })
    };
    assert!(b.send(scoped(EditCmd::DeleteSelectedPoints)).is_err());
    assert!(
        b.send(scoped(EditCmd::RemoveOutliers {
            target: scan_api::SceneNodeId(99),
            std_ratio: 1.
        }))
        .is_err()
    );
    b.send(extract(revision)).unwrap();
    let roi = b.snapshot().active_node.unwrap();
    assert_ne!(roi, node);
    let part = b.point_cloud_buffer(roi).unwrap();
    assert_eq!(part.positions.len(), 5);
    for (i, k) in [1, 13, 20, 35, 40].into_iter().enumerate() {
        assert_eq!(part.positions[i], before.positions[k]);
        assert_eq!(part.colors_rgba[i], before.colors_rgba[k]);
        assert_eq!(part.normals[i], before.normals[k]);
        assert_eq!(
            part.deviation_mm.as_ref().unwrap()[i],
            before.deviation_mm.as_ref().unwrap()[k]
        );
    }
    assert!(part.selected.is_empty() && part.markers.is_empty());
    assert!(
        !b.snapshot()
            .cloud_originals
            .iter()
            .find(|c| c.node == roi)
            .unwrap()
            .from_scan
    );
    assert!(b.send(extract(revision)).is_err());
    b.send(UiCommand::Scene(SceneCmd::Undo)).unwrap();
    assert!(b.point_cloud_buffer(roi).is_none());
    assert_eq!(
        b.point_cloud_buffer(node).unwrap().selected,
        before.selected
    );
    b.send(UiCommand::Scene(SceneCmd::Redo)).unwrap();
    assert_eq!(b.point_cloud_buffer(roi).unwrap().positions.len(), 5);
    assert_eq!(
        b.point_cloud_buffer(node).unwrap().positions,
        before.positions
    );
}

#[test]
fn shared_original_saved_once_even_after_owner_removal_and_reload() {
    let mut b = MockScannerBackend::new();
    let dir = std::env::temp_dir().join(format!("shared-original-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    let full = dir.join("full.raptor-proj");
    let mut owner = b.snapshot().active_node.unwrap();
    let initial = b.point_cloud_buffer(owner).unwrap().positions.clone();
    for round in 0..2 {
        let epoch = b.snapshot().project_epoch;
        for i in 0..3 {
            b.send(UiCommand::Project(ProjectCmd::CloneOriginal {
                node: owner,
                epoch,
            }))
            .unwrap();
            let target = b.snapshot().active_node.unwrap();
            assert_eq!(b.point_cloud_buffer(target).unwrap().positions, initial);
            if i == 2 {
                // A red highlight changes the edit revision but not geometry.
                b.send(UiCommand::Edit(EditCmd::SelectPoints {
                    target,
                    indices: vec![13],
                    additive: false,
                    deselect: false,
                }))
                .unwrap();
                break;
            }
            b.send(UiCommand::Edit(EditCmd::SelectPoints {
                target,
                indices: vec![i],
                additive: false,
                deselect: false,
            }))
            .unwrap();
            b.send(UiCommand::Edit(EditCmd::DeleteSelectedPoints))
                .unwrap();
        }
        b.send(UiCommand::Project(ProjectCmd::EstimateProject {
            request: round,
            epoch,
        }))
        .unwrap();
        let size = b.snapshot().project_sizes.unwrap();
        b.send(UiCommand::Project(ProjectCmd::SaveProject(full.clone())))
            .unwrap();
        assert_eq!(full.metadata().unwrap().len(), size.full_bytes);
        let compact = dir.join(format!("compact-{round}.raptor-proj"));
        b.send(UiCommand::Project(ProjectCmd::SaveCompactCopy {
            path: compact.clone(),
            epoch,
        }))
        .unwrap();
        assert_eq!(compact.metadata().unwrap().len(), size.compact_bytes);
        let plain = RaptorProject::load(fs::File::open(compact).unwrap()).unwrap();
        assert!(
            plain
                .nodes
                .iter()
                .all(|n| !n.positions.is_empty() && n.reconstruction.is_empty())
        );
        let project = RaptorProject::load(fs::File::open(&full).unwrap()).unwrap();
        assert_eq!(
            project
                .nodes
                .iter()
                .filter(|n| n.reconstruction.starts_with(b"SCNBASE1")
                    || n.reconstruction.starts_with(b"SCNSAME1"))
                .count(),
            1
        );
        assert!(
            project.nodes.last().unwrap().positions.is_empty(),
            "unchanged clone must not duplicate geometry"
        );
        for n in &project.nodes[1..] {
            assert!(n.reconstruction.len() < 128);
        }
        let mut bad = project.clone();
        bad.nodes.remove(0);
        let broken = dir.join("bad.raptor-proj");
        bad.save(fs::File::create(&broken).unwrap()).unwrap();
        assert!(
            b.send(UiCommand::Project(ProjectCmd::OpenProject(broken)))
                .is_err()
        );
        assert_eq!(b.snapshot().project_epoch, epoch);
        b.send(UiCommand::Project(ProjectCmd::OpenProject(full.clone())))
            .unwrap();
        for n in &project.nodes {
            let expected = if n.positions.is_empty() {
                &initial
            } else {
                &n.positions
            };
            assert_eq!(
                &b.point_cloud_buffer(scan_api::SceneNodeId(n.id))
                    .unwrap()
                    .positions,
                expected
            );
        }
        b.send(UiCommand::Scene(SceneCmd::DeleteNode(owner)))
            .unwrap();
        owner = b.snapshot().scene[0].id;
    }
    fs::remove_dir_all(dir).unwrap();
}
