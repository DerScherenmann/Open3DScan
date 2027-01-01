use scan_api::{EditCmd, ScannerBackend, SceneCmd, UiCommand};
use scan_backend::MockScannerBackend;

#[test]
fn connected_body_crop_and_undo_preserve_original_points() {
    let mut b = MockScannerBackend::new();
    let snap = b.snapshot();
    let target = snap.active_node.unwrap();
    let original = b.point_cloud_buffer(target).unwrap().clone();
    let click = |revision, epoch| UiCommand::Edit(EditCmd::SelectBody {
        target,
        epoch,
        revision,
        seed: 0,
        gap_mm: 0.01,
        additive: false,
        deselect: false,
    });
    assert!(b.send(click(original.revision, snap.project_epoch + 1)).is_err());
    b.send(click(original.revision, snap.project_epoch)).unwrap();
    let picked = b.point_cloud_buffer(target).unwrap().clone();
    assert!(picked.selected[0]);
    assert_eq!(picked.positions, original.positions);
    assert!(b.send(click(original.revision, snap.project_epoch)).is_err());
    b.send(UiCommand::Edit(EditCmd::InvertSelection { target })).unwrap();
    b.send(UiCommand::Edit(EditCmd::DeleteSelectedPoints)).unwrap();
    let cropped = b.point_cloud_buffer(target).unwrap();
    assert_eq!(cropped.positions.len(), picked.selected.iter().filter(|&&s| s).count());
    assert!(cropped.positions.len() < original.positions.len());
    b.send(UiCommand::Scene(SceneCmd::Undo)).unwrap();
    assert_eq!(b.point_cloud_buffer(target).unwrap().positions, original.positions);
}
