use super::*;
use scan_api::{NoiseFilter, ProjectCmd};
use scan_io::raw_recording::RawReader;

fn marker_scan() -> (LiveScannerBackend, SceneNodeId) {
    use std::sync::Mutex;
    let mut b = LiveScannerBackend::offline();
    let id = b.store.alloc_id();
    let mut t = crate::timeline::Timeline::new(0.5, 2., [0; 32], NoiseFilter::Classic);
    let points: Vec<_> = (0..32)
        .flat_map(|x| (0..24).map(move |y| [x as f64 * 0.5, y as f64 * 0.5, 0.]))
        .collect();
    let holes: Vec<_> = (0..6).map(|i| MarkerHole {
        center_mm: [30. + i as f64 * 20., 2. + (i % 2) as f64 * 25., -300.], normal: [0., 0., 1.], inner_diameter_mm: 6.,
    }).collect();
    for frame in 1..=6 {
        t.push(frame * 20000, false, points.clone(), vec![[0., 0., 1.]; points.len()],
            None, if frame < 4 { holes[2..].to_vec() } else { holes.clone() }, None);
    }
    let v = t.rebuild(t.cursor).unwrap();
    let mesh = v.extract_mesh(1.);
    b.store.volumes.insert(id, Arc::new(Mutex::new(v)));
    b.store.timelines.insert(id, Arc::new(Mutex::new(t)));
    b.state.scene.push(SceneNode {
        id, name: "Plane".into(), kind: SceneNodeKind::PointCloud, visible: true,
        locked: false, vertex_count: mesh.vertices.len(), triangle_count: 0,
        bounds_mm: compute_bounds(&mesh.vertices), transform: identity_mat4(),
    });
    b.state.active_node = Some(id);
    b.state.markers = history::markers_from(&holes);
    b.state.device.live_resolution = ResolutionMode::Fixed { voxel_mm: 0.5 };
    b.state.device.tracking_mode = TrackingMode::Marker;
    b.state.device.scan_mode = ScanMode::BlueLaser7Line;
    b.state.device.noise_filter = NoiseFilter::Classic;
    b.store.clouds.insert(id, Arc::new(PointCloudBuffer {
        positions: mesh.vertices, normals: mesh.normals, markers: b.state.markers.clone(),
        point_spacing_mm: 0.5, ..Default::default()
    }));
    b.seal_history(id);
    (b, id)
}

#[test]
fn scan_finish_only_after_stop_and_final_surface() {
    let (mut b, id) = marker_scan();
    b.active_scan_node = Some(id);
    b.state.device.session_state = ScanSessionState::Paused;
    b.send(UiCommand::Capture(CaptureCmd::StopScan)).unwrap();
    b.notify_scan_finished();
    assert!(!b.events.iter().any(|e| matches!(e, BackendEvent::ScanFinalized { .. })));
    let (tx, rx) = std::sync::mpsc::channel();
    let mesh = b.store.volumes[&id].lock().unwrap().extract_mesh(1.);
    tx.send(FinalSurface { mesh, ..Default::default() }).unwrap();
    b.final_surface = Some((id, rx));
    b.poll_final_surface();
    b.notify_scan_finished();
    b.send(UiCommand::Capture(CaptureCmd::StopScan)).unwrap();
    b.notify_scan_finished();
    let finished: Vec<_> = b.events.iter().filter_map(|e| match e {
        BackendEvent::ScanFinalized { epoch, node, revision, cursor } => Some((*epoch, *node, *revision, *cursor)),
        _ => None,
    }).collect();
    assert_eq!(finished, [(b.state.project_epoch, id, b.store.clouds[&id].revision, 6)]);
    let (epoch, source, revision, cursor) = finished[0];
    let request = scan_api::FusionRequest {
        epoch, source, revision, cursor, voxel: 0.4, band: 0.8, support: 1,
        filter: false, raster: 0., optimize: false, local_normals: true,
        v2: Some(scan_api::FusionV2 { ultra: false, supported: true, radius_mm: 0.35, isolated: false, outliers: false }),
        robust: false, balance: false,
    };
    let bound = |cmd| UiCommand::WithCloudSource {
        project_epoch: epoch, source, revision, command: Box::new(UiCommand::Mesh(cmd)),
    };
    let original = b.store.clouds[&id].clone();
    b.send(bound(MeshCmd::FusionPreview(request, Default::default()))).unwrap();
    let preview = b.snapshot().fusion_preview.unwrap();
    assert_eq!(preview.frames, cursor);
    b.send(bound(MeshCmd::FusionApply(request))).unwrap();
    assert!(Arc::ptr_eq(&original, &b.store.clouds[&id]));
    assert_eq!(b.store.clouds.len(), 2);
    assert!(Arc::ptr_eq(&preview.cloud, &b.store.clouds[&b.state.active_node.unwrap()]));
    assert!(b.snapshot().fusion_preview.is_none());
    assert!(b.send(bound(MeshCmd::FusionApply(request))).is_err());
    assert_eq!(b.store.clouds[&b.state.active_node.unwrap()].point_spacing_mm, 0.4);
    assert!(b.store.meshes.is_empty());
}

#[test]
fn global_setup_roundtrip_does_not_replace_selected_cloud() {
    let (mut b, id) = marker_scan();
    let original = b.store.clouds[&id].clone();
    let path = std::env::temp_dir().join(format!("setup-{}.markers", std::process::id()));
    b.send_inner(UiCommand::Capture(CaptureCmd::SaveGlobalMarkers(path.clone()))).unwrap();
    b.active_scan_node = Some(id);
    b.send_inner(UiCommand::Capture(CaptureCmd::LoadGlobalMarkers(path.clone()))).unwrap();
    std::fs::remove_file(path).unwrap();
    assert!(Arc::ptr_eq(&original, &b.store.clouds[&id]));
    assert_eq!(b.snapshot().markers, original.markers);
    assert_eq!(b.snapshot().reference_count, 6);
    assert_eq!(b.snapshot().marker_mode, MarkerMode::Hybrid);
    b.send_inner(UiCommand::Capture(CaptureCmd::ClearGlobalMarkers)).unwrap();
    assert_eq!(b.snapshot().reference_count, 0);
    assert_eq!(b.snapshot().marker_mode, MarkerMode::Local);
    assert!(Arc::ptr_eq(&original, &b.store.clouds[&id]));
    assert_eq!(b.snapshot().markers, original.markers);
}

#[test]
fn global_setup_requires_a_template_and_an_idle_scanner() {
    for backend in [&mut marker_scan().0 as &mut dyn ScannerBackend, &mut crate::MockScannerBackend::new()] {
        assert!(backend.send(UiCommand::Capture(CaptureCmd::SetMarkerMode(scan_api::MarkerMode::Hybrid))).is_err());
        assert!(backend.send(UiCommand::Capture(CaptureCmd::SetMarkerMode(scan_api::MarkerMode::Reference))).is_err());
    }
    let (mut b, _) = marker_scan();
    b.state.device.session_state = ScanSessionState::Paused;
    assert!(b.send_inner(UiCommand::Capture(CaptureCmd::ClearGlobalMarkers)).is_err());
}

fn grow_map(b: &mut LiveScannerBackend) {
    let mut obs = b.marker_map.markers_world.clone();
    obs.push([190., 300., 27.]);
    for _ in 0..8 {
        b.marker_map.track_local_with_prior(&obs, None, Some(Pose3::identity()), None,
            1., 1., 4, 8.).unwrap();
    }
    b.sync_persistent_markers_to_state();
}

#[test]
fn global_setup_is_fresh_per_scan_and_never_adopts_scan_a_additions() {
    use scan_api::MarkerRole::*;
    let (mut b, id) = marker_scan();
    let path = std::env::temp_dir().join(format!("fresh-{}.markers", std::process::id()));
    b.send_inner(UiCommand::Capture(CaptureCmd::SaveGlobalMarkers(path.clone()))).unwrap();
    b.send_inner(UiCommand::Capture(CaptureCmd::LoadGlobalMarkers(path.clone()))).unwrap();
    std::fs::remove_file(&path).unwrap();
    let original = b.state.markers.clone();
    b.begin_marker_scan();
    assert!(b.gravity_locked);
    assert!(b.map_matches(&original));
    grow_map(&mut b);
    assert_eq!(b.state.marker_roles, [Reference, Reference, Reference, Reference, Reference, Reference, Local]);
    b.active_scan_node = Some(id);
    b.clear_stream_preview_state().unwrap();
    assert_eq!(b.snapshot().scan_marker_mode, MarkerMode::Hybrid);
    assert!(b.send_inner(UiCommand::Capture(CaptureCmd::SaveGlobalMarkers(path.clone()))).is_err());
    assert!(!path.exists());
    b.send_inner(delete(&b, vec![1])).unwrap();
    b.send_inner(UiCommand::Capture(CaptureCmd::SetMarkerMode(MarkerMode::Reference))).unwrap();
    b.begin_marker_scan();
    assert!(b.map_matches(&original));
    grow_map(&mut b);
    assert_eq!(b.state.marker_roles, [Reference; 6]);
    b.send_inner(UiCommand::Capture(CaptureCmd::SetMarkerMode(MarkerMode::Local))).unwrap();
    b.begin_marker_scan();
    assert!(b.marker_map.is_empty() && b.state.markers.is_empty());
    assert_eq!(b.state.reference_count, 6);
}


#[test]
fn global_setup_continue_uses_selected_roles_after_history_and_reopen() {
    use scan_api::MarkerRole::*;
    let (mut b, id) = marker_scan();
    let roles = [Reference, Reference, Reference, Reference, Local, Local];
    b.store.record_marker_roles(id, MarkerMode::Hybrid, &b.state.markers, &roles).unwrap();
    let cmd = CaptureCmd::SetMarkerRole { epoch: b.state.project_epoch, node: id,
        expected: b.state.markers.clone(), indices: vec![4], role: Object };
    b.send_inner(UiCommand::Capture(cmd)).unwrap();
    b.send_inner(UiCommand::Scene(SceneCmd::Undo)).unwrap();
    assert_eq!(b.snapshot().marker_roles, roles);
    b.send_inner(UiCommand::Scene(SceneCmd::Redo)).unwrap();
    let path = std::env::temp_dir().join(format!("hybrid-{}.raptor-proj", std::process::id()));
    b.send_inner(UiCommand::Project(ProjectCmd::SaveProject(path.clone()))).unwrap();
    b.send_inner(UiCommand::Project(ProjectCmd::OpenProject(path.clone()))).unwrap();
    std::fs::remove_file(path).unwrap();
    let epoch = b.state.project_epoch;
    b.seek_scan(id, epoch, 3).unwrap();
    assert_eq!(b.snapshot().marker_roles, [Reference, Reference, Object, Local]);
    b.seek_scan(id, epoch, 4).unwrap();
    let p = b.prepare_resume(id, epoch).unwrap();
    b.resume_setup(p);
    assert_eq!(b.state.marker_mode, MarkerMode::Local);
    assert_eq!(b.state.scan_marker_mode, MarkerMode::Hybrid);
    assert!(b.marker_map.is_reference(0));
    assert!(!b.marker_map.is_reference(4));
    grow_map(&mut b);
    assert_eq!(b.state.marker_roles, [Reference, Reference, Reference, Reference, Object, Local, Local]);
    b.clear_stream_preview_state().unwrap();
    assert_eq!(b.snapshot().markers, b.store.clouds[&id].markers, "empty attempt must not replace the source");
}

#[test]
fn global_setup_selection_never_borrows_identical_cloud_quality_or_exclusions() {
    let (mut b, id) = marker_scan();
    let other = b.store.alloc_id();
    let mut node = b.state.scene[0].clone();
    node.id = other;
    b.state.scene.push(node);
    b.store.clouds.insert(other, b.store.clouds[&id].clone());
    b.active_scan_node = Some(id);
    b.world_origin_mm = Some([0.; 3]);
    for m in &b.state.markers {
        b.marker_map.insert_frozen(scan_markers::optical(m.position_mm), scan_markers::optical(m.normal), 6.);
    }
    b.send_inner(UiCommand::Scene(SceneCmd::SelectNode(Some(other)))).unwrap();
    assert!(b.snapshot().device.marker_assessments.is_empty());
    b.send_inner(delete(&b, vec![1])).unwrap();
    assert_eq!(b.marker_map.len(), 6);
    b.send_inner(UiCommand::Scene(SceneCmd::SelectNode(Some(id)))).unwrap();
    assert_eq!(b.snapshot().markers, b.store.clouds[&id].markers);
    assert_eq!(b.snapshot().device.marker_assessments.len(), 6);
}

#[test]
fn global_setup_mock_preserves_previous_scan_and_saves_hybrid_roles() {
    use scan_api::MarkerRole::*;
    let mut b = crate::MockScannerBackend::new();
    let old = b.snapshot();
    let path = std::env::temp_dir().join(format!("mock-{}.markers", std::process::id()));
    b.send(UiCommand::Capture(CaptureCmd::SaveGlobalMarkers(path.clone()))).unwrap();
    b.send(UiCommand::Capture(CaptureCmd::LoadGlobalMarkers(path.clone()))).unwrap();
    std::fs::remove_file(path).unwrap();
    b.send(UiCommand::Capture(CaptureCmd::StartScan)).unwrap();
    b.tick(0.1);
    let active = b.snapshot();
    assert_eq!(active.scan_marker_mode, MarkerMode::Hybrid);
    assert_eq!(active.marker_roles.len(), active.markers.len());
    assert_eq!(active.marker_roles.iter().filter(|&&r| r == Reference).count(), old.markers.len());
    assert!(active.marker_roles.contains(&Local));
    b.send(UiCommand::Capture(CaptureCmd::StopScan)).unwrap();
    let stopped = b.snapshot();
    assert_ne!(stopped.active_node, old.active_node);
    assert_eq!(stopped.marker_roles, active.marker_roles);
    assert_eq!(b.point_cloud_buffer(old.active_node.unwrap()).unwrap().markers, old.markers);
    b.send(UiCommand::Capture(CaptureCmd::ClearGlobalMarkers)).unwrap();
    b.send(UiCommand::Capture(CaptureCmd::StartScan)).unwrap();
    let local = b.snapshot();
    assert_eq!(local.scan_marker_mode, MarkerMode::Local);
    assert_eq!(local.marker_roles, vec![Object; local.markers.len()]);
    b.send(UiCommand::Capture(CaptureCmd::StopScan)).unwrap();
    b.send(UiCommand::Capture(CaptureCmd::StartScan)).unwrap();
    assert_ne!(b.snapshot().active_node, local.active_node);
}

#[test]
fn global_setup_reference_continue_ignores_different_hybrid_template() {
    let (mut b, id) = marker_scan();
    let path = std::env::temp_dir().join(format!("other-{}.markers", std::process::id()));
    std::fs::write(&path, "0 0 300\n50 0 300\n20 60 300\n10 40 310\n").unwrap();
    b.send_inner(UiCommand::Capture(CaptureCmd::LoadGlobalMarkers(path.clone()))).unwrap();
    std::fs::remove_file(path).unwrap();
    b.store.record_marker_roles(id, MarkerMode::Reference, &b.state.markers, &[MarkerRole::Reference; 6]).unwrap();
    let p = b.prepare_resume(id, b.state.project_epoch).unwrap();
    b.resume_setup(p);
    grow_map(&mut b);
    assert!(b.map_matches(&b.store.clouds[&id].markers));
    assert_eq!(b.state.marker_roles, [MarkerRole::Reference; 6]);
    b.clear_stream_preview_state().unwrap();
    b.begin_marker_scan();
    assert_eq!(b.state.scan_marker_mode, MarkerMode::Hybrid);
    assert_eq!(b.marker_map.len(), 4);
}

#[test]
fn global_setup_balanced_copy_keeps_roles() {
    let (mut b, id) = marker_scan();
    let roles = [MarkerRole::Reference; 6];
    b.store.record_marker_roles(id, MarkerMode::Reference, &b.state.markers, &roles).unwrap();
    b.balance_scan(id, b.state.project_epoch, 6, 3).unwrap();
    assert_ne!(b.state.active_node, Some(id));
    assert_eq!(b.snapshot().marker_roles, roles);
}

#[test]
fn idle_stop_without_timeline_preserves_manual_roles_and_geometry() {
    let (mut b, id) = marker_scan();
    b.store.timelines.remove(&id);
    b.active_scan_node = Some(id);
    b.world_origin_mm = Some([0.; 3]);
    for m in &b.state.markers {
        b.marker_map.insert_frozen(scan_markers::optical(m.position_mm), scan_markers::optical(m.normal), 6.);
    }
    b.send(UiCommand::Capture(CaptureCmd::SetMarkerRole {
        epoch: b.state.project_epoch, node: id, expected: b.state.markers.clone(),
        indices: vec![1], role: MarkerRole::Local,
    })).unwrap();
    let cloud = b.store.clouds[&id].clone();
    for _ in 0..2 {
        b.send(UiCommand::Capture(CaptureCmd::StopScan)).unwrap();
        assert_eq!(b.snapshot().marker_roles[1], MarkerRole::Local);
        assert!(Arc::ptr_eq(&cloud, &b.store.clouds[&id]));
        assert!(b.final_surface.is_none());
    }
}

#[test]
fn global_setup_preview_only_markers_are_not_reusable() {
    let (mut b, id) = marker_scan();
    b.active_scan_node = Some(id);
    assert!(b.marker_map.is_empty());
    b.clear_stream_preview_state().unwrap();
    assert!(b.store.clouds[&id].markers.is_empty());
}

#[test]
fn global_setup_rejects_duplicate_or_incomplete_fixtures_without_replacement() {
    let (mut b, _) = marker_scan();
    let path = std::env::temp_dir().join(format!("bad-{}.markers", std::process::id()));
    b.send_inner(UiCommand::Capture(CaptureCmd::SaveGlobalMarkers(path.clone()))).unwrap();
    let load = UiCommand::Capture(CaptureCmd::LoadGlobalMarkers(path.clone()));
    b.send_inner(load.clone()).unwrap();
    for input in ["1 2 3\n", "0 1 2\n0 1 2\n0 1 2\n0 1 2\n"] {
        std::fs::write(&path, input).unwrap();
        assert!(b.send_inner(load.clone()).is_err());
        assert_eq!(b.snapshot().reference_count, 6);
    }
    std::fs::remove_file(path).unwrap();
}

fn delete(b: &LiveScannerBackend, indices: Vec<usize>) -> UiCommand {
    UiCommand::Capture(CaptureCmd::DeleteScanMarkers {
        node: b.state.active_node.unwrap(), epoch: b.state.project_epoch,
        expected: b.snapshot().markers, indices,
    })
}

#[test]
fn scan_marker_delete_preserves_resume_and_undo() {
    let (mut b, id) = marker_scan();
    let epoch = b.state.project_epoch;
    b.prepare_resume(id, epoch).unwrap();
    let old = b.state.markers.clone();
    b.send_inner(delete(&b, vec![1, 4])).unwrap();
    let kept = vec![old[0], old[2], old[3], old[5]];
    assert_eq!(b.snapshot().markers, kept);
    assert_eq!(b.store.clouds[&id].markers, kept);
    b.prepare_resume(id, epoch).unwrap();
    b.send_inner(UiCommand::Scene(SceneCmd::Undo)).unwrap();
    assert_eq!(b.snapshot().markers, old);
    assert_eq!(b.snapshot().device.detected_markers, 6);
    b.prepare_resume(id, epoch).unwrap();
    b.send_inner(UiCommand::Scene(SceneCmd::Redo)).unwrap();
    assert_eq!(b.snapshot().markers, kept);
    b.prepare_resume(id, epoch).unwrap();
}

#[test]
fn scan_marker_delete_updates_tracking_map_and_assessments() {
    let (mut b, id) = marker_scan();
    check_marker_delete_redo(&mut b, id);
}

#[test]
fn scan_marker_delete_redo_with_unsealed_geometry() {
    let (mut b, id) = marker_scan();
    Arc::make_mut(b.store.clouds.get_mut(&id).unwrap()).positions[0][0] += 1.;
    let original = b.store.timelines[&id].clone();
    check_marker_delete_redo(&mut b, id);
    assert!(Arc::ptr_eq(&original, &b.store.timelines[&id]));
    assert!(b.prepare_resume(id, b.state.project_epoch).is_err());
}

#[test]
fn scan_marker_delete_redo_without_timeline() {
    let (mut b, id) = marker_scan();
    b.store.timelines.remove(&id);
    check_marker_delete_redo(&mut b, id);
    assert!(!b.store.timelines.contains_key(&id));
}

fn check_marker_delete_redo(b: &mut LiveScannerBackend, id: SceneNodeId) {
    b.active_scan_node = Some(id);
    b.world_origin_mm = Some([0.; 3]);
    for m in &b.state.markers {
        b.marker_map.insert_frozen(scan_markers::optical(m.position_mm), scan_markers::optical(m.normal), 6.);
    }
    let before = b.marker_map.markers_world.clone();
    b.send_inner(delete(b, vec![1])).unwrap();
    assert_eq!(b.marker_map.len(), 5);
    assert_eq!(b.marker_map.markers_world[1], before[2]);
    assert_eq!(b.snapshot().device.marker_assessments.len(), 5);
    b.send_inner(UiCommand::Scene(SceneCmd::Undo)).unwrap();
    assert_eq!(b.marker_map.markers_world, before);
    b.send_inner(UiCommand::Scene(SceneCmd::Redo)).unwrap();
    assert_eq!(b.marker_map.len(), 5);
    for _ in 0..8 {
        b.marker_map.track_local_with_prior(&before, None, Some(Pose3::identity()), None,
            1., 1., 4, 8.).unwrap();
    }
    assert_eq!(b.marker_map.len(), 5, "redo must restore exclusions");
}

#[test]
fn scan_marker_delete_survives_reopen_seek_and_resume() {
    let (mut b, id) = marker_scan();
    b.send_inner(delete(&b, vec![1])).unwrap();
    let path = std::env::temp_dir().join(format!("marker-edit-{}.raptor-proj", std::process::id()));
    assert!(!path.exists());
    b.send_inner(UiCommand::Project(ProjectCmd::SaveProject(path.clone()))).unwrap();
    b.send_inner(UiCommand::Project(ProjectCmd::OpenProject(path.clone()))).unwrap();
    std::fs::remove_file(path).unwrap();
    assert_eq!(b.snapshot().markers.len(), 5);
    let epoch = b.state.project_epoch;
    // The deleted reference was not observed yet at frame 3. A later
    // seek must not resurrect it, or lose the other late reference.
    b.seek_scan(id, epoch, 3).unwrap();
    assert_eq!(b.snapshot().markers.len(), 4);
    b.seek_scan(id, epoch, 4).unwrap();
    assert_eq!(b.snapshot().markers.len(), 5);
    let p = b.prepare_resume(id, epoch).unwrap();
    b.resume_setup(p);
    assert_eq!(b.marker_map.len(), 5);
    assert_eq!(b.marker_map.markers_world[1], [70., 300., 2.]);
    let mut obs = b.marker_map.markers_world.clone();
    obs.push([50., 300., 27.]);
    obs.push([190., 300., 27.]);
    for _ in 0..8 {
        b.marker_map.track_local_with_prior(&obs, None, Some(Pose3::identity()), None,
            1., 1., 4, 8.).unwrap();
    }
    assert_eq!(b.marker_map.len(), 6);
    assert!((b.marker_map.markers_world[5][0] - 190.).abs() < 0.01);
}

#[test]
fn scan_marker_delete_rejects_stale_busy_or_unsafe_requests() {
    let (mut b, id) = marker_scan();
    let original = b.store.clouds[&id].clone();
    let cmd = delete(&b, vec![1]);
    b.state.project_epoch += 1;
    assert!(b.send_inner(cmd).is_err());
    let cmd = delete(&b, vec![1]);
    b.state.active_node = None;
    assert!(b.send_inner(cmd.clone()).is_err());
    b.state.active_node = Some(id);
    b.state.scene[0].locked = true;
    assert!(b.send_inner(cmd.clone()).is_err());
    b.state.scene[0].locked = false;
    b.state.markers.swap(0, 1);
    assert!(b.send_inner(cmd.clone()).is_err());
    assert!(b.send_inner(delete(&b, vec![1])).is_err());
    b.state.markers.swap(0, 1);
    b.state.recording_raw = true;
    assert!(b.send_inner(cmd.clone()).is_err());
    b.state.recording_raw = false;
    b.state.active_job = Some(scan_api::JobProgress { label: "busy".into(), fraction: None });
    assert!(b.send_inner(cmd.clone()).is_err());
    b.state.active_job = None;
    b.state.timeline_preview = Some((id, Default::default()));
    assert!(b.send_inner(cmd.clone()).is_err());
    b.state.timeline_preview = None;
    for session in [ScanSessionState::Scanning, ScanSessionState::Paused] {
        b.state.device.session_state = session;
        assert!(b.send_inner(cmd.clone()).is_err());
    }
    b.state.device.session_state = ScanSessionState::Ready;
    for indices in [vec![], vec![1, 1], vec![1, 6], vec![0, 2, 4]] {
        assert!(b.send_inner(delete(&b, indices)).is_err());
    }
    assert!(Arc::ptr_eq(&original, &b.store.clouds[&id]));
    assert!(!b.state.can_undo);
    Arc::make_mut(b.store.clouds.get_mut(&id).unwrap()).positions[0][0] += 1.;
    b.send_inner(cmd).unwrap();
    assert!(b.prepare_resume(id, b.state.project_epoch).is_err());
}

#[test]
fn scan_marker_delete_mock_uses_stored_markers_after_stop() {
    let mut b = crate::MockScannerBackend::new();
    let id = b.snapshot().active_node.unwrap();
    b.send(UiCommand::Capture(CaptureCmd::StartScan)).unwrap();
    b.tick(0.5);
    b.send(UiCommand::Capture(CaptureCmd::StopScan)).unwrap();
    let snap = b.snapshot();
    let cmd = UiCommand::Capture(CaptureCmd::DeleteScanMarkers {
        node: id, epoch: snap.project_epoch, expected: snap.markers.clone(), indices: vec![1],
    });
    b.send(cmd.clone()).unwrap();
    assert!(b.send(cmd).is_err());
    assert_eq!(b.snapshot().markers.len(), snap.markers.len() - 1);
    assert_eq!(b.point_cloud_buffer(id).unwrap().markers, b.snapshot().markers);
    b.send(UiCommand::Scene(SceneCmd::Undo)).unwrap();
    assert_eq!(b.snapshot().markers, snap.markers);
}

fn finish(b: &mut LiveScannerBackend) {
    b.state.device.session_state = ScanSessionState::Ready;
    b.finish_resume();
    b.publish_surface();
    b.clear_stream_preview_state().unwrap();
    b.fusion.share_volume().unwrap();
    b.poll_fusion_updates();
    b.poll_final_surface();
    assert!(b.final_surface.is_none());
}

#[test]
fn original_cloud_waits_for_final_surface_even_without_timeline() {
    let mut b = LiveScannerBackend::offline();
    let id = b.store.alloc_id();
    b.active_scan_node = Some(id);
    b.store.clouds.insert(id, Arc::new(PointCloudBuffer::default()));
    b.state.scene.push(SceneNode {
        id, name: "No timeline".into(), kind: SceneNodeKind::PointCloud, visible: true,
        locked: false, vertex_count: 0, triangle_count: 0,
        bounds_mm: compute_bounds(&[]), transform: identity_mat4(),
    });
    let (tx, rx) = std::sync::mpsc::channel();
    b.final_surface = Some((id, rx));
    let estimate = UiCommand::Project(ProjectCmd::EstimateProject { request: 1, epoch: b.state.project_epoch });
    assert!(b.send_inner(estimate.clone()).is_err());
    assert!(b.state.cloud_originals.is_empty());
    tx.send(FinalSurface {
        mesh: scan_slam::tsdf::TsdfMesh { vertices: vec![[1., 2., 3.]], ..Default::default() },
        ..Default::default()
    }).unwrap();
    b.poll_final_surface();
    assert_eq!(b.state.cloud_originals[0].points, 1);
    assert!(b.state.cloud_originals[0].from_scan);
    b.send_inner(estimate).unwrap();
    let sizes = b.state.project_sizes.unwrap();
    assert!(sizes.full_bytes > sizes.compact_bytes);
}

#[test]
fn density_balance_preserves_cleanup_and_alignment_after_reopen() {
    use scan_api::EditCmd;
    use std::sync::Mutex;

    let mut b = LiveScannerBackend::offline();
    let id = b.store.alloc_id();
    let mut t = crate::timeline::Timeline::new(0.5, 2., [0; 32], NoiseFilter::Adaptive);
    let points: Vec<_> = (0..32)
        .flat_map(|x| (0..24).map(move |y| [x as f64 * 0.5, y as f64 * 0.5, 0.]))
        .collect();
    for frame in 1..=6 {
        t.push(frame * 20000, false, points.clone(), vec![[0., 0., 1.]; points.len()],
            None, vec![], None);
    }
    let v = t.rebuild(t.cursor).unwrap();
    let mesh = v.extract_mesh(1.);
    assert!(mesh.vertices.len() > 200);
    b.store.volumes.insert(id, Arc::new(Mutex::new(v)));
    b.store.timelines.insert(id, Arc::new(Mutex::new(t)));
    b.state.scene.push(SceneNode {
        id, name: "Plane".into(), kind: SceneNodeKind::PointCloud, visible: true,
        locked: false, vertex_count: mesh.vertices.len(), triangle_count: 0,
        bounds_mm: compute_bounds(&mesh.vertices), transform: identity_mat4(),
    });
    b.state.active_node = Some(id);
    let quality = mesh.vertices.iter().map(|p| if p[1] < 3. { 0.1 } else { 0.9 }).collect();
    b.store.clouds.insert(id, Arc::new(PointCloudBuffer {
        positions: mesh.vertices, normals: mesh.normals, quality: Some(quality),
        point_spacing_mm: 0.5, ..Default::default()
    }));
    b.seal_history(id);
    let uncut = b.store.clouds[&id].clone();
    b.send_inner(UiCommand::Edit(EditCmd::RemoveLowQualityPoints {
        target: id, min_quality: 0.18,
    })).unwrap();
    let indices = b.store.clouds[&id].positions.iter().enumerate()
        .filter_map(|(i, p)| (p[0] < 4. || i == 150).then_some(i as u32)).collect();
    b.send_inner(UiCommand::Edit(EditCmd::SelectPoints {
        target: id, indices, additive: false, deselect: false,
    })).unwrap();
    assert!(b.balance_scan(id, b.state.project_epoch, 6, 3).is_err());
    assert_eq!(b.state.active_node, Some(id));
    b.send_inner(UiCommand::Edit(EditCmd::DeleteSelectedPoints)).unwrap();
    let run = |epoch| UiCommand::Capture(CaptureCmd::BalanceScan {
        node: id, epoch, cursor: 6, cap: 3,
    });
    let epoch = b.state.project_epoch;
    assert!(b.seek_scan(id, epoch, 3).is_err());
    let edited = b.store.clouds[&id].clone();
    assert!(edited.positions.iter().all(|p| p[0] >= 4. && p[1] >= 3.));
    b.send_inner(run(epoch)).unwrap();
    let result = b.state.active_node.unwrap();
    assert_ne!(id, result);
    assert_eq!(b.store.clouds[&result].positions, edited.positions);
    assert!(Arc::ptr_eq(&edited, &b.store.clouds[&id]));
    b.send_inner(UiCommand::Scene(SceneCmd::Undo)).unwrap();
    assert_eq!(b.store.clouds[&id].positions, edited.positions);
    assert!(!b.store.clouds.contains_key(&result));

    let pose = Pose3 { r: [[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]], t: [100., 12., 1.] };
    crate::ops::apply_pose_to_node(&mut b.store, &mut b.state, &mut b.events, id, &pose).unwrap();
    let aligned = b.store.clouds[&id].clone();
    let path = std::env::temp_dir().join(format!("density-cut-{}.raptor-proj", std::process::id()));
    assert!(!path.exists());
    b.send_inner(UiCommand::Project(ProjectCmd::SaveProject(path.clone()))).unwrap();
    b.send_inner(UiCommand::Project(ProjectCmd::OpenProject(path.clone()))).unwrap();
    let mut demo = crate::MockScannerBackend::new();
    demo.send(UiCommand::Project(ProjectCmd::OpenProject(path.clone()))).unwrap();
    std::fs::remove_file(path).unwrap();
    assert!(b.send_inner(run(epoch)).is_err());
    demo.send(run(demo.snapshot().project_epoch)).unwrap();
    assert_eq!(demo.point_cloud_buffer(demo.snapshot().active_node.unwrap()).unwrap().positions, aligned.positions);
    let r = scan_api::FusionRequest { source: id, epoch:b.state.project_epoch, cursor:6,
        revision:b.store.clouds[&id].revision, voxel:0.5, band:1., support:1, filter:false,
        raster:0., optimize:false, robust:false, v2: None, local_normals: false, balance:false };
    b.send_inner(UiCommand::Mesh(scan_api::MeshCmd::FusionPreview(r, Default::default()))).unwrap();
    let p = b.snapshot().fusion_preview.unwrap();
    assert!(p.cloud.positions.iter().all(|v| v[1] > 15.));
    b.send_inner(UiCommand::Mesh(scan_api::MeshCmd::FusionCancel)).unwrap();
    assert!(b.store.sources_for(id)[0].volume.lock().unwrap().metric_noise_enabled());
    b.send_inner(run(b.state.project_epoch)).unwrap();
    let result = b.state.active_node.unwrap();
    assert_ne!(id, result);
    let copy = &b.store.clouds[&result];
    assert_eq!(copy.positions, aligned.positions);
    assert_eq!(copy.normals, aligned.normals);
    assert_eq!(copy.quality.as_ref().unwrap().len(), copy.positions.len());
    assert_eq!(b.store.sources_for(result)[0].pose, pose);
    assert_eq!(b.store.clouds[&id].positions, aligned.positions);
    b.send_inner(UiCommand::Project(ProjectCmd::CloneOriginal {
        node: id, epoch: b.state.project_epoch,
    })).unwrap();
    let fork = b.state.active_node.unwrap();
    assert_eq!(b.store.clouds[&fork].positions.len(), uncut.positions.len());
    assert_eq!(b.store.clouds[&fork].positions, uncut.positions);
    assert_eq!(b.store.clouds[&fork].quality, uncut.quality);
    assert_eq!(b.store.clouds[&fork].normals, uncut.normals);
    let source = &b.store.sources_for(fork)[0];
    assert_eq!(source.pose, Pose3::identity());
    assert_eq!(source.owners, uncut.positions);
    assert!(Arc::ptr_eq(&source.volume, &b.store.sources_for(id)[0].volume));
    assert!(source.volume.lock().unwrap().metric_noise_enabled());
    assert!(!b.store.timelines.contains_key(&fork));
    assert_eq!(b.store.clouds[&id].positions, aligned.positions);
}

#[test]
#[ignore = "SCAN_BALANCE_PROJECT: saved fixed-grid marker scan with repeated observations"]
fn density_balance_real_project() {
    let mut b = LiveScannerBackend::offline();
    let input = std::env::var_os("SCAN_BALANCE_PROJECT").unwrap();
    b.send_inner(UiCommand::Project(ProjectCmd::OpenProject(input.into()))).unwrap();
    let t = b.snapshot().timelines[0].clone();
    let source = t.node;
    b.state.active_node = Some(source);
    let mut cut = None;
    if std::env::var_os("SCAN_BALANCE_CLEANUP").is_some() {
        use scan_api::EditCmd;
        let start_count = b.store.clouds[&source].positions.len();
        b.send_inner(UiCommand::Edit(EditCmd::RemoveOutliers {
            target: source, std_ratio: 2.,
        })).unwrap();
        assert!(b.store.clouds[&source].positions.len() < start_count);
        let marker_count = b.store.clouds[&source].markers.len();
        b.send_inner(UiCommand::Edit(EditCmd::DeleteMarkers {
            target: source, indices: vec![0, 1],
        })).unwrap();
        assert_eq!(b.store.clouds[&source].markers.len(), marker_count - 2);
        let pts = &b.store.clouds[&source].positions;
        let mut xs: Vec<_> = pts.iter().map(|p| p[0]).collect();
        let x = *xs.select_nth_unstable_by(pts.len() / 5, f32::total_cmp).1;
        cut = Some(x);
        let indices = pts.iter().enumerate()
            .filter_map(|(i, p)| (p[0] < x).then_some(i as u32)).collect();
        b.send_inner(UiCommand::Edit(EditCmd::SelectPoints {
            target: source, indices, additive: false, deselect: false,
        })).unwrap();
        b.send_inner(UiCommand::Edit(EditCmd::DeleteSelectedPoints)).unwrap();
        b.send_inner(UiCommand::Edit(EditCmd::RemoveIsolatedComponents {
            target: source, min_ratio: 0.01,
        })).unwrap();
        b.send_inner(UiCommand::Edit(EditCmd::RemoveLowQualityPoints {
            target: source, min_quality: 0.18,
        })).unwrap();
        eprintln!("cleanup: {start_count} -> {}, cut x >= {x}, markers {} -> {}",
            b.store.clouds[&source].positions.len(), marker_count, b.store.clouds[&source].markers.len());
    }
    let original = b.store.clouds[&source].clone();
    let epoch = b.state.project_epoch;
    let run = |cursor| UiCommand::Capture(CaptureCmd::BalanceScan { node: source, epoch, cursor, cap: 3 });
    assert!(b.send_inner(run(0)).is_err());
    let start = std::time::Instant::now();
    b.send_inner(run(t.cursor)).unwrap();
    let id = b.state.active_node.unwrap();
    assert_ne!(id, source);
    assert!(Arc::ptr_eq(&original, &b.store.clouds[&source]));
    let copy = b.store.clouds[&id].clone();
    eprintln!("density replay {:?}: original={} copy={} {}", start.elapsed(), original.positions.len(), copy.positions.len(), b.state.scene.last().unwrap().name);
    assert_eq!(copy.quality.as_ref().unwrap().len(), copy.positions.len());
    if let Some(x) = cut {
        assert!(copy.positions.iter().all(|p| p[0] >= x - t.voxel_mm));
        assert_eq!(copy.markers.len(), original.markers.len());
    }
    assert!(!b.store.timelines.contains_key(&id));
    b.send_inner(UiCommand::Scene(SceneCmd::Undo)).unwrap();
    assert!(!b.store.clouds.contains_key(&id));
    assert!(b.state.scene.iter().any(|n| n.id == source && n.visible));
    b.send_inner(UiCommand::Scene(SceneCmd::Redo)).unwrap();
    let path = std::env::temp_dir().join(format!("density-{}.raptor-proj", std::process::id()));
    assert!(!path.exists());
    b.send_inner(UiCommand::Project(ProjectCmd::SaveProject(path.clone()))).unwrap();
    b.send_inner(UiCommand::Project(ProjectCmd::OpenProject(path.clone()))).unwrap();
    assert_eq!(b.store.clouds[&source].positions, original.positions);
    assert_eq!(b.store.clouds[&id].quality, copy.quality);
    assert_eq!(b.store.clouds[&id].positions, copy.positions);
    assert_eq!(b.store.clouds[&id].markers.len(), copy.markers.len());
    assert_eq!(b.snapshot().timelines[0].cursor, t.cursor);
    b.send_inner(UiCommand::Mesh(scan_api::MeshCmd::GoalMesh {
        source: id, goals: scan_api::MeshGoals::METROLOGY, topology: None, method: None,
    })).unwrap();
    assert!(b.state.mesh_report.as_ref().unwrap().used_retained_volume);
    eprintln!("mesh vertices={}", b.store.meshes[&b.state.active_node.unwrap()].positions.len());
    if let Some(x) = cut {
        let min_x = b.store.meshes[&b.state.active_node.unwrap()].positions.iter()
            .map(|p| p[0]).fold(f32::INFINITY, f32::min);
        eprintln!("mesh minimum x = {min_x}");
        assert!(min_x >= x - 3. * t.voxel_mm);
    }
    std::fs::remove_file(path).unwrap();
}

#[test]
#[ignore = "SCAN_BLUE_RAW and SCAN_BLUE_START_US: calibrated seven-line recording with visible markers"]
fn timeline_real_recording() {
    let ssd = std::env::var_os("OPEN3DSCAN_SSD_DIR").is_some();
    if ssd { scan_slam::ssd::initialize().unwrap(); }
    let mut b = LiveScannerBackend::offline();
    let plus = std::env::var_os("SCAN_LASER_PLUS").is_some();
    let mut elapsed = Vec::new();
    let mode = ScanMode::BlueLaser7Line;
    let id = b.store.alloc_id();
    b.state.device.scan_mode = mode;
    b.state.device.capabilities.apply_mode_distance_bounds(mode);
    b.state.device.tracking_mode = TrackingMode::Marker;
    b.state.device.driver_id = "creality-raptor".into();
    let device = ScannerId("offline-replay".into());
    b.state.device.active_scanner_id = Some(device.clone());
    let driver = b.registry.driver_for("creality-raptor").unwrap();
    b.pipeline =
        DepthPipeline::cpu_reference(profile_from_overrides(&driver.compute_overrides(mode)));
    let mm = 0.1;
    b.state.device.live_resolution = ResolutionMode::Fixed { voxel_mm: mm };
    b.state.device.noise_filter = NoiseFilter::Classic;
    b.ensure_capture_recording(if plus { crate::CaptureProfile::LaserPlus } else { crate::CaptureProfile::Classic }).unwrap();
    assert!(b.recorder.is_none() && b.derived_archive.is_none());
    b.pipeline.profile.tsdf.voxel_size_mm = mm;
    b.reset_live_fusion(mm).unwrap();
    b.store.volumes.insert(id, b.fusion.share_volume().unwrap());
    b.state.scene.push(SceneNode {
        id,
        name: "test".into(),
        kind: SceneNodeKind::PointCloud,
        visible: true,
        locked: false,
        vertex_count: 0,
        triangle_count: 0,
        bounds_mm: [[0.; 3]; 2],
        transform: identity_mat4(),
    });
    b.store
        .clouds
        .insert(id, Arc::new(PointCloudBuffer::default()));
    b.active_scan_node = Some(id);
    b.state.active_node = Some(id);
    b.state.device.session_state = ScanSessionState::Scanning;
    b.capture_after_us = 0;
    let src = std::env::var_os("SCAN_BLUE_RAW").unwrap();
    let after = std::env::var("SCAN_BLUE_START_US")
        .unwrap()
        .parse::<i64>()
        .unwrap();
    let mut r =
        RawReader::open(std::io::BufReader::new(std::fs::File::open(src).unwrap())).unwrap();
    let mut sync = StereoSynchronizer::default();
    let path =
        std::env::temp_dir().join(format!("timeline-test-{}.raptor-proj", std::process::id()));
    assert!(!path.exists());
    let mut n = 0;
    let mut old_len = 0;
    while let Some(rec) = r.next_record().unwrap() {
        if rec.kind == StreamKind::CalibBlob
            && rec.sequence == scan_cal::capture::ACTIVE_CALIBRATION_RECORD_ID
        {
            b.calibration =
                Some(scan_cal::capture::decode_active_calibration(&rec.payload).unwrap());
            b.timeline_start(id);
        }
        if rec.timestamp_us < after || !matches!(rec.kind, StreamKind::Ir1 | StreamKind::Ir2) {
            continue;
        }
        let (width, height) = (u32::from(rec.width), u32::from(rec.height));
        let Ok(gray8) =
            scan_driver::rle::decode_mjpg_gray(&rec.payload, width as usize, height as usize)
        else {
            continue;
        };
        let (sequence, timestamp_us) = (rec.sequence, rec.timestamp_us);
        let pkt = if rec.kind == StreamKind::Ir1 {
            SessionPacket::Ir1 {
                sequence,
                timestamp_us,
                width,
                height,
                gray8,
                is_laser_frame: true,
            }
        } else {
            SessionPacket::Ir2 {
                sequence,
                timestamp_us,
                width,
                height,
                gray8,
            }
        };
        let Some(pair) = sync.push(pkt) else { continue };
        let start = std::time::Instant::now();
        b.process_pair(pair);
        elapsed.push(start.elapsed().as_micros());
        n += 1;
        if ![70, 120, 165].contains(&n) {
            continue;
        }
        finish(&mut b);
        let t = b.snapshot().timelines[0].clone();
        eprintln!(
            "pairs={n} frames={} points={} markers={}",
            t.frames,
            b.store.clouds[&id].positions.len(),
            b.store.clouds[&id].markers.len()
        );
        assert!(t.frames > old_len && t.cursor == t.frames);
        if ssd {
            let journal = b.store.timelines[&id].lock().unwrap().checkpoint().unwrap().unwrap();
            let mut recovered = LiveScannerBackend::offline();
            recovered.send_inner(UiCommand::Project(ProjectCmd::OpenProject(journal.clone()))).unwrap();
            let restored = recovered.snapshot().timelines[0].clone();
            assert_eq!(restored.cursor, t.cursor);
            assert_eq!(restored.frames, t.frames);
            let target = recovered.state.active_node.unwrap();
            assert_eq!(recovered.store.clouds[&target].positions, b.store.clouds[&id].positions);
            eprintln!("SSD restored {} frames, journal bytes={}", restored.frames, journal.metadata().unwrap().len());
        }
        assert!(t.steps.iter().all(|s| s.laser.is_some() == plus));
        if plus {
            assert!(t.steps.iter().all(|s| s.laser.unwrap().counts.iter().sum::<u32>() > 0));
            assert!(t.steps.iter().any(|s| s.laser.unwrap().marker_rms_mm.is_some()));
        }
        assert_eq!(b.state.scene.len(), 1);
        assert_eq!(b.state.scene[0].id, id);
        if old_len > 0 {
            assert_eq!(
                t.steps[old_len].parent,
                old_len - 10,
                "discarded tail must not be re-integrated"
            );
        }
        if n == 165 {
            break;
        }
        old_len = t.frames;
        b.send_inner(UiCommand::Project(ProjectCmd::SaveProject(path.clone())))
            .unwrap();
        eprintln!(
            "compressed project bytes={}",
            path.metadata().unwrap().len()
        );
        b.send_inner(UiCommand::Project(ProjectCmd::OpenProject(path.clone())))
            .unwrap();
        assert_eq!(b.snapshot().timelines[0].frames, t.frames);
        for (a, saved) in t.steps.iter().zip(b.snapshot().timelines[0].steps.iter()) {
            assert_eq!(a.laser, saved.laser);
        }
        let epoch = b.state.project_epoch;
        assert!(b.seek_scan(id, epoch + 1, 1).is_err());
        let previous = b.store.clouds[&id].clone();
        b.seek_scan(id, epoch, t.frames - 10).unwrap();
        assert_eq!(b.snapshot().timelines[0].cursor, t.frames - 10);
        assert_ne!(b.store.clouds[&id].positions, previous.positions);
        b.send_inner(UiCommand::Scene(SceneCmd::Undo)).unwrap();
        assert_eq!(b.store.clouds[&id].positions, previous.positions);
        b.send_inner(UiCommand::Scene(SceneCmd::Redo)).unwrap();
        b.state.device.live_resolution = ResolutionMode::Fixed { voxel_mm: 0.5 };
        assert!(b.prepare_resume(id, epoch).is_err());
        b.state.device.live_resolution = ResolutionMode::Fixed { voxel_mm: mm };
        let unchanged = b.store.clouds[&id].clone();
        let attempt = b.prepare_resume(id, epoch).unwrap();
        b.fusion.adopt(attempt.volume.clone()).unwrap();
        b.resume_setup(attempt);
        finish(&mut b);
        assert!(Arc::ptr_eq(&unchanged, &b.store.clouds[&id]));
        assert_eq!(b.snapshot().timelines[0].cursor, t.frames - 10);
        let p = b.prepare_resume(id, epoch).unwrap();
        let cal = b.calibration.as_ref().unwrap();
        assert!(p.compatible(&ScannerId("other".into()), cal, 2.).is_err());
        p.compatible(&device, cal, b.pipeline.profile.tsdf.truncation_voxels)
            .unwrap();
        b.fusion.adopt(p.volume.clone()).unwrap();
        b.resume_setup(p);
        b.current_marker_pose = None;
        b.last_marker_timestamp = None;
        b.registration = LiveRegistration::default();
        b.reloc.reset();
        b.state.device.tracking_health = TrackingHealth::Idle;
        b.state.device.session_state = ScanSessionState::Scanning;
    }
    assert_eq!(n, 165);
    elapsed.sort_unstable();
    let dev = &b.state.device;
    eprintln!("plus={plus} process_pair us median={} p95={} dropped={} rejected={} unpaired={} skipped_fusion={}",
        elapsed[n/2], elapsed[n*95/100], dev.dropped_packets, dev.rejected_frames, dev.unpaired_frames, dev.skipped_fusion);
    std::fs::remove_file(path).unwrap();
}
