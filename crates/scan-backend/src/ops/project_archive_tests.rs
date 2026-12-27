use super::*;
use scan_io::archive::ArchiveEntryKind as K;
use scan_io::project::{ProjectCaptureMetadata, ProjectDependency};
use scan_io::raw_recording::{RawReader, RawRecord, RawWriter, StreamKind};
use std::path::PathBuf;

fn fixture_dir(label: &str) -> PathBuf {
    let p = std::env::temp_dir().join(format!("portable-{label}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&p);
    std::fs::create_dir_all(&p).unwrap();
    p
}

#[test]
fn original_cloud_derived_baseline_keeps_attributes_and_compact_omits_archives() {
    let dir = fixture_dir("derived-baseline");
    let full = dir.join("full.raptor-proj");
    let compact = dir.join("compact.raptor-proj");
    let (mut store, mut state, source, result) = crate::ops::source_workflow_tests::archive_fixture();
    let cloud = Arc::make_mut(store.clouds.get_mut(&source).unwrap());
    cloud.colors_rgba = vec![[20, 40, 60, 128]; cloud.positions.len()];
    store.volumes[&source].lock().unwrap().set_metric_noise(true);
    store.retain_original(&mut state, source, false);
    state.capture_integrity_report = Some("capture report".into());
    let recipe: Arc<[u8]> = b"opaque versioned recipe".as_slice().into();
    store.branch_recipes.push(recipe.clone());
    let mut run = |cmd| handle_project_cmd(&mut store, &mut state, &mut Vec::new(), cmd).unwrap();
    run(ProjectCmd::EstimateProject { request: 1, epoch: 0 });
    run(ProjectCmd::SaveCompactCopy { path: compact.clone(), epoch: 0 });
    run(ProjectCmd::SaveProject(full.clone()));
    let sizes = state.project_sizes.unwrap();
    assert_eq!(sizes.full_bytes, full.metadata().unwrap().len());
    assert_eq!(sizes.compact_bytes, compact.metadata().unwrap().len());
    let (copy, metadata) = RaptorProject::load_with_metadata(File::open(compact).unwrap()).unwrap();
    assert!(metadata.dependencies.is_empty() && metadata.integrity_report.is_none());
    assert!(split_branches(&metadata.cylinders).unwrap().0.is_empty());
    assert!(copy.nodes.iter().all(|n| n.iterations.is_empty() && n.reconstruction.is_empty()));
    assert!(copy.nodes.iter().any(|n| n.id == result.0 && !n.indices.is_empty()));
    handle_project_cmd(&mut store, &mut state, &mut Vec::new(), ProjectCmd::OpenProject(full)).unwrap();
    assert!(!state.cloud_originals[0].from_scan);
    assert_eq!(store.branch_recipes, [recipe]);
    assert!(!store.iterations[&result].is_empty());
    let epoch = state.project_epoch;
    handle_project_cmd(&mut store, &mut state, &mut Vec::new(), ProjectCmd::CloneOriginal { node: source, epoch }).unwrap();
    let cloned = state.active_node.unwrap();
    assert_eq!(store.clouds[&cloned].colors_rgba[0], [20, 40, 60, 128]);
    assert!(store.sources_for(cloned)[0].volume.lock().unwrap().metric_noise_enabled());
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn portable_save_relocate_import_open_replays_original_capture() {
    let dir = fixture_dir("relocate");
    let original = dir.join("original");
    std::fs::create_dir(&original).unwrap();
    let raw = original.join("take.raptor-raw");
    let record = RawRecord {
        kind: StreamKind::Ir1,
        width: 2,
        height: 1,
        fourcc: 0,
        sequence: 17,
        timestamp_us: 12345,
        payload: vec![7, 42],
    };
    {
        let mut w = RawWriter::create(File::create(&raw).unwrap()).unwrap();
        w.write_record(&record).unwrap();
        w.write_end_record(12346).unwrap();
        w.flush().unwrap();
    }
    let raw_before = std::fs::read(&raw).unwrap();
    let derived_frame = scan_io::derived::DerivedRecord::Frame(scan_io::derived::FrameDerived {
        frame_seq: 17,
        timestamp_us: 12345,
        pose: [1., 0., 0., 0., 1., 0., 0., 0., 1., 0., 0., 0.],
        tracking_quality: 0.9,
        points: vec![[1., 2., 3.]],
        sigmas_mm: vec![],
        normals: vec![],
    });
    {
        let reference = scan_io::derived::RawReference {
            name: "take.raptor-raw".into(),
            size_bytes: raw_before.len() as u64,
            crc32: scan_io::derived::crc32(&raw_before),
        };
        let mut w = scan_io::derived::DerivedWriter::create(
            File::create(original.join("take.raptor-derv")).unwrap(),
            &reference,
        )
        .unwrap();
        w.write_record(&derived_frame).unwrap();
        w.finish().unwrap();
    }
    let derived_before = std::fs::read(original.join("take.raptor-derv")).unwrap();
    std::fs::write(
        original.join("take.integrity.txt"),
        b"RawRecordReplay: PASS\nRGB: MISSING",
    )
    .unwrap();
    let project_path = original.join("source.raptor-proj");
    let meta = ProjectCaptureMetadata {
        color_keyframes: vec![scan_io::project::ColorKeyframe {
            source_id: [1; 32],
            frame_id: 23,
            host_timestamp_us: 501,
            exposure_start_us: Some(440),
            exposure_us: Some(40),
            white_pulse_us: Some(35),
            calibration_sha256: Some([2; 32]),
            camera_to_source: Some([0., 0., 0., 1., 0., 0., 45.]),
            color_confidence: Some(0.7),
            width: 2,
            height: 1,
            pixels: scan_io::project::ColorPixels::Yuyv422(vec![24, 80, 57, 91].into()),
        }],
        cylinders: Vec::new(),
        dependencies: vec![
            ProjectDependency {
                path: "take.raptor-raw".into(),
                kind: K::RawRecording,
            },
            ProjectDependency {
                path: "take.raptor-derv".into(),
                kind: K::Derived,
            },
            ProjectDependency {
                path: "take.integrity.txt".into(),
                kind: K::Other,
            },
        ],
        integrity_report: Some("RawRecordReplay: PASS\nRGB: MISSING".into()),
    };
    let iteration = scan_io::project::ProjectIteration {
        id: 8,
        created_us: 23,
        algorithm: "capture-rc/1:uniform-cpu;derived-v2;goals-unavailable".into(),
        calibration_ref: "fixture-device:fixture-firmware:active-calibration".into(),
        source_raw: Some("take.raptor-raw".into()),
        goals: [0.5; 8],
        vertex_count: 1,
        face_count: 0,
        deviation_rms_mm: 0.0,
        edge_dihedral_deg: 0.0,
        detail: None,
    };
    let project = RaptorProject {
        active_node_id: Some(1),
        nodes: vec![ProjectNode {
            id: 1,
            name: "fixture capture".into(),
            kind: ProjectNodeKind::PointCloud,
            visible: true,
            locked: false,
            transform: [
                [1., 0., 0., 0.],
                [0., 1., 0., 0.],
                [0., 0., 1., 0.],
                [0., 0., 0., 1.],
            ],
            positions: vec![[1., 2., 3.], [3., 1., 2.]],
            normals: vec![],
            colors: vec![],
            indices: vec![],
            uvs: vec![],
            point_spacing_mm: 0.1,
            markers: vec![],
            deviation_mm: None,
            cross_section: vec![],
            reconstruction: vec![],
            quality: Some(vec![0.9, 0.1]),
            quads: vec![],
            iterations: vec![iteration.clone()],
        }],
    };
    project
        .save_with_metadata(File::create(&project_path).unwrap(), &meta)
        .unwrap();
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let mut events = Vec::new();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::OpenProject(project_path.clone()),
    )
    .unwrap();
    let archive = dir.join("capture.raptor-archive");
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::ExportPortable {
            out: archive.clone(),
            extras: vec![],
        },
    )
    .unwrap();
    assert_eq!(
        state.project_path.as_ref(),
        Some(&project_path),
        "export must not point at deleted staging project"
    );
    assert_eq!(std::fs::read(&raw).unwrap(), raw_before);
    std::fs::remove_dir_all(&original).unwrap();
    let relocated = dir.join("relocated");
    std::fs::create_dir(&relocated).unwrap();
    let moved = relocated.join("capture.raptor-archive");
    std::fs::rename(archive, &moved).unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::OpenProject(moved),
    )
    .unwrap();
    let imported = state.project_path.clone().unwrap();
    assert_eq!(imported.extension().unwrap(), "raptor-proj");
    let (imported_project, imported_meta) =
        RaptorProject::load_with_metadata(File::open(&imported).unwrap()).unwrap();
    assert_eq!(imported_meta.dependencies.len(), 3);
    assert_eq!(imported_meta.color_keyframes, meta.color_keyframes);
    assert_eq!(
        imported_project.nodes[0].iterations[0].calibration_ref,
        iteration.calibration_ref
    );
    assert_eq!(imported_project.nodes[0].iterations[0].id, 8);
    assert_eq!(
        imported_project.nodes[0].iterations[0]
            .source_raw
            .as_deref(),
        Some("take.raptor-raw")
    );
    assert_eq!(
        std::fs::read(imported.parent().unwrap().join("take.raptor-derv")).unwrap(),
        derived_before
    );
    let mut derived_reader = scan_io::derived::DerivedReader::open(
        File::open(imported.parent().unwrap().join("take.raptor-derv")).unwrap(),
    )
    .unwrap();
    assert_eq!(derived_reader.next_record().unwrap(), Some(derived_frame));
    assert!(derived_reader.next_record().unwrap().is_none());
    assert_eq!(state.capture_integrity_report, meta.integrity_report);
    for dep in &imported_meta.dependencies {
        assert!(!std::path::Path::new(&dep.path).is_absolute());
        assert!(imported.parent().unwrap().join(&dep.path).exists());
    }
    let raw_dep = imported_meta
        .dependencies
        .iter()
        .find(|d| d.kind == K::RawRecording)
        .unwrap();
    let raw_imported = imported.parent().unwrap().join(&raw_dep.path);
    assert_eq!(std::fs::read(&raw_imported).unwrap(), raw_before);
    let mut reader = RawReader::open(File::open(raw_imported).unwrap()).unwrap();
    assert_eq!(reader.next_record().unwrap(), Some(record));
    assert_eq!(
        reader.next_record().unwrap().unwrap().kind,
        StreamKind::RecordingEnd
    );
    assert!(reader.next_record().unwrap().is_none());
    // Save/reopen the imported project must preserve references and reports.
    let target = SceneNodeId(1);
    crate::ops::handle_edit_cmd(
        &mut store,
        &mut state,
        &mut events,
        scan_api::EditCmd::RemoveLowQualityPoints {
            target,
            min_quality: 0.5,
        },
    )
    .unwrap();
    assert_eq!(store.clouds[&target].positions, [[1., 2., 3.]]);
    assert!(store.undo(&mut state, &mut events));
    assert_eq!(store.clouds[&target].positions.len(), 2);
    assert!(store.redo(&mut state, &mut events));
    assert_eq!(store.color_keyframes, meta.color_keyframes);
    let saved = relocated.join("resaved.raptor-proj");
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::SaveProject(saved.clone()),
    )
    .unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::ExportPortable {
            out: relocated.join("resaved.raptor-archive"),
            extras: vec![],
        },
    )
    .unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::OpenProject(saved),
    )
    .unwrap();
    assert_eq!(state.capture_integrity_report, meta.integrity_report);
    assert_eq!(store.clouds[&target].positions, [[1., 2., 3.]]);
    assert_eq!(store.color_keyframes, meta.color_keyframes);
    println!("portable artifact demonstration: {}", dir.display());
}
#[test]
fn capture_rc_missing_derived_is_a_required_dependency_not_silently_omitted() {
    let dir = fixture_dir("missing-derived");
    let raw = dir.join("take.raptor-raw");
    std::fs::write(&raw, b"raw").unwrap();
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    store.iterations.insert(
        SceneNodeId(1),
        vec![scan_io::project::ProjectIteration {
            id: 1,
            created_us: 0,
            algorithm: "capture-rc/1:uniform-cpu;derived-v2;goals-unavailable".into(),
            calibration_ref: "active-calibration".into(),
            source_raw: Some(raw.to_str().unwrap().into()),
            goals: [f32::NAN; 8],
            vertex_count: 0,
            face_count: 0,
            deviation_rms_mm: f32::NAN,
            edge_dihedral_deg: f32::NAN,
            detail: None,
        }],
    );
    let output = dir.join("missing.raptor-archive");
    let result = handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::ExportPortable {
            out: output.clone(),
            extras: vec![],
        },
    );
    assert!(result.is_err(), "capture sidecar was silently omitted");
    assert!(result.unwrap_err().contains("take.raptor-derv"));
    assert!(!output.exists());
    assert!(state.project_path.is_none());
}
#[test]
fn new_project_does_not_export_previous_capture_references() {
    let dir = fixture_dir("new");
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    store.iterations.insert(
        SceneNodeId(1),
        vec![scan_io::project::ProjectIteration {
            id: 1,
            created_us: 0,
            algorithm: "capture-rc/1".into(),
            calibration_ref: "old".into(),
            source_raw: Some(dir.join("missing.raptor-raw").to_str().unwrap().into()),
            goals: [0.; 8],
            vertex_count: 0,
            face_count: 0,
            deviation_rms_mm: 0.,
            edge_dihedral_deg: 0.,
            detail: None,
        }],
    );
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::NewProject,
    )
    .unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::ExportPortable {
            out: dir.join("new.arc"),
            extras: vec![],
        },
    )
    .unwrap();
    assert!(store.iterations.is_empty());
}
#[test]
fn portable_duplicate_basenames_are_rejected_without_overwriting_anything() {
    let dir = fixture_dir("duplicate");
    for sub in ["a", "b"] {
        std::fs::create_dir(dir.join(sub)).unwrap();
        std::fs::write(dir.join(sub).join("same.raw"), sub).unwrap();
    }
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let output = dir.join("collision.arc");
    let error = handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::ExportPortable {
            out: output.clone(),
            extras: vec![dir.join("a/same.raw"), dir.join("b/same.raw")],
        },
    )
    .unwrap_err();
    assert!(error.contains("basename collision"));
    assert!(!output.exists());
    assert!(state.project_path.is_none());
    assert_eq!(std::fs::read(dir.join("a/same.raw")).unwrap(), b"a");
    assert_eq!(std::fs::read(dir.join("b/same.raw")).unwrap(), b"b");
}

#[test]
fn invalid_portable_dependencies_do_not_replace_scene_or_leave_import_directory() {
    let dir = fixture_dir("unsafe-reference");
    let output = dir.join("unsafe.arc");
    for (i, reference) in ["missing.raptor-derv", "../escape", "/absolute/raw"]
        .iter()
        .enumerate()
    {
        let meta = ProjectCaptureMetadata {
            color_keyframes: Vec::new(),
            cylinders: Vec::new(),
            dependencies: vec![ProjectDependency {
                path: (*reference).into(),
                kind: K::Derived,
            }],
            integrity_report: None,
        };
        let mut bytes = Vec::new();
        RaptorProject::default()
            .save_with_metadata(&mut bytes, &meta)
            .unwrap();
        let archive = output.with_extension(format!("{i}.arc"));
        scan_io::archive::export_archive(
            &archive,
            &[scan_io::archive::ArchiveEntry {
                kind: K::Project,
                name: "project.raptor-proj".into(),
                data: bytes,
            }],
        )
        .unwrap();
        let mut store = SceneStore::new();
        let mut state = AppStateSnapshot::default();
        state.capture_integrity_report = Some("previous scene".into());
        assert!(
            handle_project_cmd(
                &mut store,
                &mut state,
                &mut Vec::new(),
                ProjectCmd::OpenProject(archive.clone())
            )
            .unwrap_err()
            .contains("Missing or unsafe")
        );
        assert!(!archive.with_extension("imported").exists());
        assert_eq!(
            state.capture_integrity_report.as_deref(),
            Some("previous scene")
        );
    }
}

#[test]
fn no_scene_completed_capture_survives_save_export_relocation_import() {
    let dir = fixture_dir("no-scene-capture");
    let original = dir.join("original");
    std::fs::create_dir(&original).unwrap();
    let raw = original.join("no-scene.raptor-raw");
    let mut writer =
        scan_io::raw_recording::RawWriter::create(File::create(&raw).unwrap()).unwrap();
    writer.write_end_record(100).unwrap();
    drop(writer);
    let raw_before = std::fs::read(&raw).unwrap();
    let derived = raw.with_extension("raptor-derv");
    let writer = scan_io::derived::DerivedWriter::create(
        File::create(&derived).unwrap(),
        &scan_io::derived::RawReference {
            name: "no-scene.raptor-raw".into(),
            size_bytes: raw_before.len() as u64,
            crc32: scan_io::derived::crc32(&raw_before),
        },
    )
    .unwrap();
    writer.finish().unwrap();
    let report_path = raw.with_extension("integrity.txt");
    let report = scan_io::capture_integrity::inspect_capture(&raw, Some(&derived))
        .unwrap()
        .to_text();
    std::fs::write(&report_path, &report).unwrap();
    let mut store = SceneStore::new();
    use scan_io::project::{ColorKeyframe, ColorPixels};
    let color = ColorKeyframe {
        source_id: [4; 32],
        frame_id: 7,
        host_timestamp_us: 40,
        exposure_start_us: None,
        exposure_us: None,
        white_pulse_us: None,
        calibration_sha256: None,
        camera_to_source: None,
        color_confidence: None,
        width: 1,
        height: 1,
        pixels: ColorPixels::Rgb8(vec![0, 0, 0].into()),
    };
    store.color_keyframes.push(color.clone());
    let recipe: std::sync::Arc<[u8]> = b"opaque versioned recipe".as_slice().into();
    store.branch_recipes.push(recipe.clone());
    for (path, kind) in [
        (raw.clone(), K::RawRecording),
        (derived, K::Derived),
        (report_path, K::Other),
    ] {
        store.capture_dependencies.push(ProjectDependency {
            path: path.to_str().unwrap().into(),
            kind,
        });
    }
    let mut state = AppStateSnapshot {
        capture_integrity_report: Some(report.clone()),
        ..Default::default()
    };
    assert!(state.scene.is_empty() && store.iterations.is_empty());
    let saved = original.join("empty-scene.raptor-proj");
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::SaveProject(saved.clone()),
    )
    .unwrap();
    let (_, metadata) = RaptorProject::load_with_metadata(File::open(&saved).unwrap()).unwrap();
    assert_eq!(metadata.dependencies.len(), 3);
    let archive = original.join("empty-scene.arc");
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::ExportPortable {
            out: archive.clone(),
            extras: vec![],
        },
    )
    .unwrap();
    let relocated = dir.join("moved.raptor-archive");
    std::fs::rename(archive, &relocated).unwrap();
    assert_eq!(std::fs::read(&raw).unwrap(), raw_before);
    std::fs::remove_dir_all(&original).unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::NewProject,
    )
    .unwrap();
    assert!(store.capture_dependencies.is_empty());
    assert!(store.color_keyframes.is_empty());
    assert!(store.branch_recipes.is_empty());
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::OpenProject(relocated),
    )
    .unwrap();
    assert!(state.scene.is_empty());
    assert_eq!(
        state.capture_integrity_report.as_deref(),
        Some(report.as_str())
    );
    assert_eq!(store.capture_dependencies.len(), 3);
    assert_eq!(store.color_keyframes, [color]);
    assert_eq!(store.branch_recipes, [recipe]);
    let imported = state.project_path.as_ref().unwrap().parent().unwrap();
    let replay = scan_io::capture_integrity::inspect_capture(
        &imported.join("no-scene.raptor-raw"),
        Some(&imported.join("no-scene.raptor-derv")),
    )
    .unwrap();
    assert!(
        replay.raw_record_replay_passed
            && replay.derived.replay_passed
            && replay.derived.raw_reference_matches
    );
    assert!(
        !replay.passed(),
        "no-scene empty sensor capture must still show absent streams"
    );
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn save_project_never_clobbers_a_preexisting_staging_file() {
    let dir = fixture_dir("save-staging-collision");
    let output = dir.join("existing.raptor-proj");
    let staging = dir.join("existing.raptor-proj.tmp");
    std::fs::write(&output, b"original usable project").unwrap();
    std::fs::write(&staging, b"unrelated staging contents").unwrap();
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let result = handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::SaveProject(output.clone()),
    );
    result.unwrap();
    RaptorProject::load_with_metadata(File::open(&output).unwrap()).unwrap();
    assert_eq!(
        std::fs::read(staging).unwrap(),
        b"unrelated staging contents"
    );
    assert_eq!(state.project_path.as_ref(), Some(&output));
}

#[test]
fn portable_streams_sidecars_larger_than_old_64_mib_limit() {
    let dir = fixture_dir("large");
    let sidecar = dir.join("large.raw");
    let file = File::create(&sidecar).unwrap();
    let size = std::env::var("OPEN3DSCAN_PORTABLE_TEST_BYTES")
        .ok()
        .map(|s| s.parse::<u64>().expect("valid stress-test byte count"))
        .unwrap_or(65 * 1024 * 1024);
    assert!(size >= 65 * 1024 * 1024);
    file.set_len(size).unwrap();
    drop(file);
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let output = dir.join("large.arc");
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::ExportPortable {
            out: output.clone(),
            extras: vec![sidecar.clone()],
        },
    )
    .unwrap();
    assert_eq!(scan_io::archive::verify_archive(&output).unwrap().0, 2);
    let original = std::fs::metadata(&output).unwrap().len();
    assert!(
        handle_project_cmd(
            &mut store,
            &mut state,
            &mut Vec::new(),
            ProjectCmd::ExportPortable {
                out: output.clone(),
                extras: vec![sidecar]
            }
        )
        .unwrap_err()
        .contains("exists")
    );
    assert_eq!(std::fs::metadata(&output).unwrap().len(), original);
    // Exercise the same import/open command without ever loading the large sidecar.
    std::fs::remove_file(dir.join("large.raw")).unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::OpenProject(output.clone()),
    )
    .unwrap();
    let imported = state.project_path.as_ref().unwrap().parent().unwrap();
    assert_eq!(
        std::fs::metadata(imported.join("large.raw")).unwrap().len(),
        size
    );
    println!("streamed export/CRC verify/import/open: {size} sidecar bytes; no whole-file Vec");
    std::fs::remove_dir_all(dir).unwrap();
}
