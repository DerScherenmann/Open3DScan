use super::*;
use std::path::Path;
impl SceneStore {
    pub(crate) fn checkpoint_job(
        &self,
        state: &AppStateSnapshot,
        path: &Path,
    ) -> Result<std::thread::JoinHandle<Result<(), String>>, String> {
        let path = path.to_owned();
        let mut state = state.clone();
        // The in-memory dependency list is already resolved. Never reopen the previous
        // multi-GiB file or redirect Save to an internal recovery file.
        let mut snapshot = Self {
            clouds: self.clouds.clone(),
            meshes: self.meshes.clone(),
            originals: self.originals.clone(),
            timelines: self.timelines.clone(),
            volumes: self.volumes.clone(),
            volume_poses: self.volume_poses.clone(),
            merged_sources: self.merged_sources.clone(),
            cross_sections: self.cross_sections.clone(),
            iterations: self.iterations.clone(),
            iteration_seq: self.iteration_seq,
            iteration_base_path: self
                .iteration_base_path
                .clone()
                .or_else(|| state.project_path.clone()),
            capture_dependencies: self.capture_dependencies.clone(),
            color_keyframes: self.color_keyframes.clone(),
            branch_recipes: self.branch_recipes.clone(),
            mesh_resolution: self.mesh_resolution,
            next_id: self.next_id,
            ..Self::default()
        };
        state.project_path = None;
        std::thread::Builder::new()
            .name("project-checkpoint".into())
            .spawn(scan_slam::ssd::scoped_job(move || {
                project_command(
                    &mut snapshot,
                    &mut state,
                    &mut vec![],
                    ProjectCmd::SaveProject(path),
                    true,
                )
            }))
            .map_err(|e| e.to_string())
    }
}
#[cfg(unix)]
#[test]
fn missing_export_under_aliased_recovery_is_protected() {
    use std::os::unix::fs::symlink;
    let dir = std::env::temp_dir().join(format!("ssd-parents-{}", std::process::id()));
    let root = dir.join("recovery");
    std::fs::create_dir_all(root.join("nested")).unwrap();
    let workspace = dir.join("workspace");
    symlink(&root, &workspace).unwrap();
    symlink(root.join("nested"), dir.join("alias")).unwrap();
    let _guard = scan_slam::ssd::test_workspace(&workspace, 8 << 20);
    let path = dir.join("alias/new.ply");
    let err = handle_project_cmd(
        &mut SceneStore::new(),
        &mut AppStateSnapshot::default(),
        &mut vec![],
        ProjectCmd::ExportNode {
            target: SceneNodeId(999),
            format: ExportFormat::Ply,
            path: path.clone(),
        },
    )
    .unwrap_err();
    assert!(err.contains("geschützt"), "{err}");
    assert!(!path.exists());
    std::fs::remove_dir_all(dir).unwrap();
}
#[test]
fn export_replaces_hardlink_without_modifying_recovery() {
    let dir = std::env::temp_dir().join(format!("ssd-hardlink-{}", std::process::id()));
    let root = dir.join("recovery");
    std::fs::create_dir_all(&root).unwrap();
    let _guard = scan_slam::ssd::test_workspace(&root, 8 << 20);
    let source = root.join("auto.o3dp");
    let path = dir.join("export.ply");
    std::fs::write(&source, b"untouched").unwrap();
    std::fs::hard_link(&source, &path).unwrap();
    let mut store = SceneStore::new();
    let target = SceneNodeId(1);
    store.clouds.insert(target, Arc::new(PointCloudBuffer {
        positions: vec![[1., 2., 3.]],
        ..Default::default()
    }));
    let mut export = |target| handle_project_cmd(
        &mut store,
        &mut AppStateSnapshot::default(),
        &mut vec![],
        ProjectCmd::ExportNode { target, format: ExportFormat::Ply, path: path.clone() },
    );
    export(target).unwrap();
    assert_eq!(std::fs::read(&source).unwrap(), b"untouched");
    let ply = std::fs::read(&path).unwrap();
    assert!(ply.starts_with(b"ply"));
    assert!(export(SceneNodeId(999)).is_err());
    assert_eq!(std::fs::read(&path).unwrap(), ply);
    assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 2);
    std::fs::remove_dir_all(dir).unwrap();
}
#[test]
fn ordinary_save_can_create_missing_parent_without_workspace() {
    let dir = std::env::temp_dir().join(format!("ssd-save-parent-{}", std::process::id()));
    let path = dir.join("new/project.raptor-proj");
    handle_project_cmd(
        &mut SceneStore::new(),
        &mut AppStateSnapshot::default(),
        &mut vec![],
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    assert!(path.is_file());
    std::fs::remove_dir_all(dir).unwrap();
}
#[test]
fn ssd_export_guard() {
    let dir = std::env::temp_dir().join(format!("ssd-export-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    #[cfg(unix)]
    {
        let archive = dir.join("source.archive");
        std::fs::write(&archive, scan_io::archive::ARCHIVE_MAGIC).unwrap();
        let link = dir.join("alias.o3dp");
        std::os::unix::fs::symlink(archive, &link).unwrap();
        let err = handle_project_cmd(
            &mut store,
            &mut state,
            &mut vec![],
            ProjectCmd::OpenProject(link),
        )
        .unwrap_err();
        assert!(err.starts_with("SSD checkpoint:"), "{err}");
    }
    for path in [dir.join("auto.o3dp"), dir.join("frame.o3dt")] {
        std::fs::write(&path, b"untouched").unwrap();
        let cmd = ProjectCmd::ExportNode {
            target: SceneNodeId(999),
            format: ExportFormat::Ply,
            path: path.clone(),
        };
        assert!(handle_project_cmd(&mut store, &mut state, &mut vec![], cmd).is_err());
        assert_eq!(std::fs::read(&path).unwrap(), b"untouched");
    }
    std::fs::remove_dir_all(dir).unwrap();
}
#[test]
fn checkpoint_can_reopen_without_changing_user_save_target() {
    let dir = std::env::temp_dir().join(format!("project-delta-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let _guard = scan_slam::ssd::test_workspace(&dir, 8 << 20);
    let path = dir.join("auto.o3dp");
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let id = SceneNodeId(1);
    state.scene.push(SceneNode {
        id,
        name: "old".into(),
        kind: SceneNodeKind::PointCloud,
        visible: true,
        locked: false,
        vertex_count: 1,
        triangle_count: 0,
        bounds_mm: [[0.; 3]; 2],
        transform: crate::ops::identity_mat4(),
    });
    store.clouds.insert(
        id,
        Arc::new(PointCloudBuffer {
            positions: vec![[1., 2., 3.]],
            point_spacing_mm: 0.2,
            ..Default::default()
        }),
    );
    let job = store.checkpoint_job(&state, &path).unwrap();
    state.scene[0].name = "new".into();
    job.join().unwrap().unwrap();
    assert!(state.project_path.is_none());
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut vec![],
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    assert_eq!(state.scene[0].name, "old");
    assert_eq!(store.clouds[&id].positions, vec![[1., 2., 3.]]);
    assert!(state.project_path.is_none());
    assert!(
        handle_project_cmd(
            &mut store,
            &mut state,
            &mut vec![],
            ProjectCmd::SaveProject(path)
        )
        .is_err()
    );
    std::fs::remove_dir_all(dir).unwrap();
}
