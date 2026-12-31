//! Opt-in end-to-end probe for a full project with one selected, visible scan.
use scan_api::{
    AppStateSnapshot, BackendEvent, FusionRequest, MeshCmd, ProjectCmd, ScannerBackend, SceneCmd,
    UiCommand,
};
use scan_backend::WorkerBackend;
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    time::{Duration, Instant},
};

fn idle(worker: &mut WorkerBackend, cancelled: bool) -> AppStateSnapshot {
    let start = Instant::now();
    loop {
        worker.tick(0.0);
        let state = worker.snapshot();
        for event in worker.poll_events() {
            if let BackendEvent::ToastError(message) = event {
                assert!(cancelled && message.contains("abgebrochen"), "{message}");
            }
        }
        if state.active_job.is_none() {
            return state;
        }
        assert!(start.elapsed() < Duration::from_secs(180), "worker timeout");
        std::thread::sleep(Duration::from_millis(10));
    }
}

#[test]
#[ignore = "requires SCAN_FUSION_PROJECT; run in a hardware-free namespace"]
fn fusion_worker_real_roundtrip() {
    let input = std::env::var_os("SCAN_FUSION_PROJECT").unwrap();
    let output =
        std::env::temp_dir().join(format!("fusion-worker-{}.raptor-proj", std::process::id()));
    assert!(!output.exists());
    let mut worker = WorkerBackend::for_dashboard();
    worker
        .send(UiCommand::Project(ProjectCmd::OpenProject(input.into())))
        .unwrap();
    let before = idle(&mut worker, false);
    let source = before.active_node.unwrap();
    let timeline = before.timelines.iter().find(|t| t.node == source).unwrap();
    let r = FusionRequest {
        source,
        epoch: before.project_epoch,
        cursor: timeline.cursor,
        revision: before.active_cloud_revision.unwrap(),
        voxel: 0.25,
        band: 0.5,
        raster: 0.,
        filter: false,
        robust: false,
        v2: None,
        local_normals: false,
        balance: false,
        optimize: false,
        support: 1,
    };
    let stop = Arc::new(AtomicBool::new(false));
    worker
        .send(UiCommand::Mesh(MeshCmd::FusionPreview(r, stop.clone())))
        .unwrap();
    assert!(worker.snapshot().active_job.is_some());
    stop.store(true, Ordering::Release);
    worker.send(UiCommand::Mesh(MeshCmd::FusionCancel)).unwrap();
    let cancelled = idle(&mut worker, true);
    assert_eq!(cancelled.can_undo, before.can_undo);
    assert!(cancelled.fusion_preview.is_none());
    let start = Instant::now();
    worker
        .send(UiCommand::Mesh(MeshCmd::FusionPreview(
            r,
            Default::default(),
        )))
        .unwrap();
    let preview = idle(&mut worker, false).fusion_preview.unwrap();
    eprintln!(
        "worker preview {:?}, steps={} points={} chunks_bytes={}",
        start.elapsed(),
        preview.frames,
        preview.full,
        preview.bytes
    );
    worker
        .send(UiCommand::Mesh(MeshCmd::FusionApply(r)))
        .unwrap();
    let result = idle(&mut worker, false);
    let id = result.active_node.unwrap();
    assert_ne!(source, id);
    assert_eq!(result.scene.len(), before.scene.len() + 1);
    assert_eq!(
        worker.point_cloud_buffer(id).unwrap().positions,
        preview.cloud.positions
    );
    worker.send(UiCommand::Scene(SceneCmd::Undo)).unwrap();
    assert_eq!(idle(&mut worker, false).active_node, Some(source));
    worker.send(UiCommand::Scene(SceneCmd::Redo)).unwrap();
    assert_eq!(idle(&mut worker, false).active_node, Some(id));
    worker
        .send(UiCommand::Project(ProjectCmd::SaveProject(output.clone())))
        .unwrap();
    idle(&mut worker, false);
    drop(worker);
    eprintln!("archive bytes={}", output.metadata().unwrap().len());
    let mut fresh = WorkerBackend::for_dashboard();
    fresh
        .send(UiCommand::Project(ProjectCmd::OpenProject(output.clone())))
        .unwrap();
    let reopened = idle(&mut fresh, false);
    assert!(
        reopened
            .timelines
            .iter()
            .any(|t| t.node == source && t.cursor == r.cursor)
    );
    assert!(reopened.cloud_originals.iter().any(|o| o.node == id));
    let restored = fresh.point_cloud_buffer(id).unwrap();
    assert_eq!(restored.positions, preview.cloud.positions);
    assert_eq!(restored.quality, preview.cloud.quality);

    fresh
        .send(UiCommand::Scene(SceneCmd::SetNodeVisible(source, true)))
        .unwrap();
    idle(&mut fresh, false);
    fresh
        .send(UiCommand::Scene(SceneCmd::SelectNode(Some(source))))
        .unwrap();
    let active = idle(&mut fresh, false);
    let r = FusionRequest {
        epoch: active.project_epoch,
        revision: active.active_cloud_revision.unwrap(),
        ..r
    };
    fresh
        .send(UiCommand::Mesh(MeshCmd::FusionPreview(
            r,
            Default::default(),
        )))
        .unwrap();
    let rev = idle(&mut fresh, false)
        .fusion_preview
        .unwrap()
        .cloud
        .revision;
    fresh
        .send(UiCommand::Mesh(MeshCmd::FusionModel(r, rev)))
        .unwrap();
    let result = idle(&mut fresh, false);
    let model = result.active_node.unwrap();
    let node = result.scene.iter().find(|n| n.id == model).unwrap();
    assert!(node.visible && node.triangle_count > 0);
    eprintln!(
        "visible model: {} vertices, {} triangles",
        node.vertex_count, node.triangle_count
    );
    let archive =
        std::env::temp_dir().join(format!("fusion-model-{}.raptor-proj", std::process::id()));
    assert!(!archive.exists());
    fresh
        .send(UiCommand::Project(ProjectCmd::SaveProject(archive.clone())))
        .unwrap();
    idle(&mut fresh, false);
    let mut verify = WorkerBackend::for_dashboard();
    verify
        .send(UiCommand::Project(ProjectCmd::OpenProject(archive.clone())))
        .unwrap();
    let restored = idle(&mut verify, false);
    assert!(restored.scene.iter().any(|n| n.id == model && n.visible));
    assert_eq!(
        verify.mesh_buffer(model).unwrap().indices,
        fresh.mesh_buffer(model).unwrap().indices
    );
    std::fs::remove_file(archive).unwrap();
    std::fs::remove_file(output).unwrap();
}
