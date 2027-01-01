//! Project persistence (`NewProject`, `OpenProject`, `SaveProject`) and 3D/CAD file export.

#[cfg(test)]
#[path = "project_archive_tests.rs"]
mod archive_tests;
#[cfg(test)]
mod export_tests;
mod export;
mod delta;
mod cleanup;
pub use cleanup::clean_unused_recovery;
pub(crate) use cleanup::retire_recovery;
mod checkpoint;

use std::fs::File;
use std::io::{BufReader, BufWriter, Write};
use std::sync::Arc;

use scan_api::{
    AppStateSnapshot, BackendEvent, DetectedMarker, ExportFormat, LogLevel, MeshBuffer,
    PointCloudBuffer, ProjectCmd, SceneNode, SceneNodeId, SceneNodeKind,
};
use scan_io::mesh_export::{
    write_dxf_cross_section, write_glb_mesh, write_obj_mesh, write_ply_points, write_stl_binary,
};
use scan_io::project::{ProjectMarker, ProjectNode, ProjectNodeKind, RaptorProject};

use super::{SceneStore, compute_bounds, compute_planar_uvs, push_log};

// Optional envelope inside the existing size-limited, checksummed history trailer.
// Standard builds round-trip experimental records without interpreting the model.
fn with_branches(recipes: &[Arc<[u8]>], history: Vec<u8>) -> Result<Vec<u8>, String> {
    if recipes.is_empty() {
        return Ok(history);
    }
    if recipes.len() > 4096 {
        return Err("too many reconstruction branches".into());
    }
    let mut bytes = b"RAPTBR01".to_vec();
    bytes.extend((recipes.len() as u32).to_le_bytes());
    for r in recipes {
        if r.is_empty()
            || bytes.len() + 4 + r.len() + history.len() > scan_io::project::MAX_CYLINDER_BYTES
        {
            return Err("empty or oversized reconstruction history".into());
        }
        bytes.extend((r.len() as u32).to_le_bytes());
        bytes.extend_from_slice(r);
    }
    bytes.extend(history);
    Ok(bytes)
}

fn split_branches(data: &[u8]) -> Result<(Vec<Arc<[u8]>>, &[u8]), String> {
    let Some(mut buf) = data.strip_prefix(b"RAPTBR01") else {
        return Ok((vec![], data));
    };
    fn size(buf: &mut &[u8]) -> Result<usize, String> {
        let (n, rest) = buf
            .split_first_chunk::<4>()
            .ok_or("truncated branch header")?;
        *buf = rest;
        Ok(u32::from_le_bytes(*n) as usize)
    }
    let n = size(&mut buf)?;
    if !(1..=4096).contains(&n) {
        return Err("invalid branch count".into());
    }
    let mut recipes = Vec::new();
    for _ in 0..n {
        let len = size(&mut buf)?;
        if len == 0 {
            return Err("empty reconstruction recipe".into());
        }
        let (recipe, rest) = buf
            .split_at_checked(len)
            .ok_or("truncated reconstruction recipe")?;
        recipes.push(Arc::from(recipe));
        buf = rest;
    }
    Ok((recipes, buf))
}

const HUBER: &str = "measured-tsdf/1:huber:";

pub(super) fn recipe_owner(bytes: &[u8]) -> Option<SceneNodeId> {
    if let Some(id) = super::fusion::owner(bytes) { return Some(id); }
    let end = bytes.iter().take(128).position(|&b| b == b'\n')?;
    let (version, id, _, _): (String, u64, u32, usize) =
        serde_json::from_slice(&bytes[..end]).ok()?;
    (version == "laser-result/1").then_some(SceneNodeId(id))
}

// Even standard builds must reject detached results before replacing the scene.
// Unknown future envelopes remain opaque. Model evaluation is explicit and T14 only.
fn validate_recipes(nodes: &[ProjectNode], recipes: &[Arc<[u8]>]) -> Result<(), String> {
    use sha2::{Digest, Sha256};
    let mut bindings = std::collections::HashMap::new();
    let mut role_owners = std::collections::HashSet::new();
    for r in recipes {
        if super::marker_roles::is_recipe(r) {
            super::marker_roles::validate(r)?;
            let id = super::marker_roles::owner(r).ok_or("Missing marker role owner")?;
            if !role_owners.insert(id) {
                return Err("Duplicate marker role owner".into());
            }
            continue;
        }
        if !r.starts_with(b"[\"laser-result/1\"") {
            continue;
        }
        let owner = recipe_owner(r).ok_or("Invalid laser recipe header")?;
        if bindings
            .insert(owner, format!("{HUBER}{:x}", Sha256::digest(r)))
            .is_some()
        {
            return Err("Duplicate laser recipe owner".into());
        }
    }
    for node in nodes {
        if node.kind == ProjectNodeKind::PointCloud {
            role_owners.remove(&SceneNodeId(node.id));
        }
        for it in &node.iterations {
            if it.algorithm.starts_with(HUBER)
                && (node.kind != ProjectNodeKind::Mesh
                    || it.source_raw.is_none()
                    || bindings.remove(&SceneNodeId(node.id)).as_ref() != Some(&it.algorithm))
            {
                return Err("Missing or mismatched laser recipe".into());
            }
        }
    }
    if !role_owners.is_empty() {
        return Err("Orphan marker role history".into());
    }
    if !bindings.is_empty() {
        return Err("Orphan laser recipe".into());
    }
    Ok(())
}

/// One binding check for both publication and restoration of historical results.
fn validate_archived_result(
    node: &ProjectNode,
    iteration: &scan_io::project::ProjectIteration,
) -> Result<(), String> {
    let Some(detail) = &iteration.detail else {
        return Ok(());
    };
    if detail.result_node_id != node.id {
        return Err("Archived iteration is not owned by its result mesh".into());
    }
    if node.kind != ProjectNodeKind::Mesh {
        return Err("Archive result is not a mesh".into());
    }
    // Frozen results are already in scene coordinates, not movable local meshes.
    if node.transform != super::identity_mat4() {
        return Err("Archived result transform must be identity (frozen scene coordinates)".into());
    }
    let hash = scan_io::variant_result::ResultMesh {
        positions: &node.positions,
        normals: &node.normals,
        triangles: &node.indices,
        quads: &node.quads,
        deviation: node.deviation_mm.as_deref(),
    }
    .digest()
    .map_err(|e| format!("Archived result geometry invalid: {e}"))?;
    if hash != detail.result_sha256 {
        return Err("Archived result-mesh digest mismatch".into());
    }
    let report = scan_io::variant_codec::Report::decode(&detail.report)
        .map_err(|e| format!("Archived report invalid: {e}"))?;
    if report.vertex_count != node.positions.len() as u64
        || report.triangle_count != node.indices.len() as u64
        || report.quad_count != node.quads.len() as u64
    {
        return Err("Archived report geometry count mismatch".into());
    }
    use super::sources::ArchiveInput;
    let fields = super::sources::decode_sources(&detail.frozen_sources)
        .map_err(|e| format!("Archived source snapshot invalid: {e}"))?;
    let input = ArchiveInput::classify(&fields).ok_or("Archived source provenance missing")?;
    if report.used_retained_volume != (input == ArchiveInput::Original)
        || detail.algorithm_version != input.algorithm()
    {
        return Err("Archived source provenance disagrees with report or algorithm".into());
    }
    Ok(())
}

fn resolve_dependency(
    path: &std::path::Path,
    project: Option<&std::path::Path>,
) -> std::path::PathBuf {
    if path.is_absolute() {
        return path.to_path_buf();
    }
    let base = project
        .and_then(|p| p.parent())
        .unwrap_or_else(|| std::path::Path::new("."));
    let resolved = base.join(path);
    if resolved.is_absolute() {
        resolved
    } else {
        std::env::current_dir().unwrap_or_default().join(resolved)
    }
}
fn add_dependency(
    metadata: &mut scan_io::project::ProjectCaptureMetadata,
    path: std::path::PathBuf,
    kind: Option<scan_io::archive::ArchiveEntryKind>,
) -> Result<(), String> {
    use scan_io::archive::ArchiveEntryKind as K;
    let kind = kind.unwrap_or_else(|| match path.extension().and_then(|e| e.to_str()) {
        Some("raptor-raw") => K::RawRecording,
        Some("raptor-derv") => K::Derived,
        _ => K::Other,
    });
    let path = path
        .to_str()
        .ok_or("Capture dependency path is not UTF-8")?
        .to_string();
    if !metadata.dependencies.iter().any(|d| d.path == path) {
        metadata
            .dependencies
            .push(scan_io::project::ProjectDependency { path, kind });
    }
    Ok(())
}
fn metadata_for_save(
    store: &SceneStore,
    state: &AppStateSnapshot,
) -> Result<scan_io::project::ProjectCaptureMetadata, String> {
    let mut metadata = if let Some(path) = &state.project_path {
        let (_, mut m) = RaptorProject::load_with_metadata(BufReader::new(
            File::open(path).map_err(|e| format!("Read previous project metadata: {e}"))?,
        ))
        .map_err(|e| e.to_string())?;
        for d in &mut m.dependencies {
            d.path = resolve_dependency(std::path::Path::new(&d.path), Some(path))
                .to_str()
                .ok_or("Non UTF-8 capture path")?
                .to_string();
        }
        m
    } else {
        scan_io::project::ProjectCaptureMetadata::default()
    };
    metadata.color_keyframes.clone_from(&store.color_keyframes);
    if state.capture_integrity_report.is_some() {
        metadata.integrity_report = state.capture_integrity_report.clone();
    }
    for dependency in &store.capture_dependencies {
        add_dependency(
            &mut metadata,
            resolve_dependency(
                std::path::Path::new(&dependency.path),
                state.project_path.as_deref(),
            ),
            Some(dependency.kind),
        )?;
    }
    // A recorded raw dependency marks an explicit artifact ownership list. Take
    // this snapshot before legacy iteration inference adds any raw references.
    let owned_raws: std::collections::HashSet<_> = metadata
        .dependencies
        .iter()
        .filter(|d| d.kind == scan_io::archive::ArchiveEntryKind::RawRecording)
        .map(|d| std::path::PathBuf::from(&d.path))
        .collect();
    for iteration in store.iterations.values().flatten() {
        if let Some(raw) = &iteration.source_raw {
            let raw = resolve_dependency(
                std::path::Path::new(raw),
                store
                    .iteration_base_path
                    .as_deref()
                    .or(state.project_path.as_deref()),
            );
            if iteration.algorithm.starts_with("measured-tsdf/1:") {
                add_dependency(
                    &mut metadata,
                    raw.clone(),
                    Some(scan_io::archive::ArchiveEntryKind::RawRecording),
                )?;
                add_dependency(
                    &mut metadata,
                    raw.with_extension("raptor-derv"),
                    Some(scan_io::archive::ArchiveEntryKind::Derived),
                )?;
                continue;
            }
            if owned_raws.contains(&raw) {
                // Publication failures deliberately omit unowned report/derived
                // paths. Neither Save nor portable export may rediscover them.
                continue;
            }
            if iteration.algorithm.starts_with("capture-rc/") {
                return Err(format!(
                    "Unowned required capture artifact: {}; explicit capture dependencies are missing",
                    raw.with_extension("raptor-derv").display()
                ));
            }
            add_dependency(
                &mut metadata,
                raw.clone(),
                Some(scan_io::archive::ArchiveEntryKind::RawRecording),
            )?;
            for ext in ["raptor-derv", "integrity.txt"] {
                let sidecar = raw.with_extension(ext);
                if sidecar.exists() {
                    add_dependency(&mut metadata, sidecar, None)?;
                }
            }
        }
    }
    Ok(metadata)
}
fn absolutize_iteration_paths(project: &mut RaptorProject, previous: Option<&std::path::Path>) {
    for node in &mut project.nodes {
        for it in &mut node.iterations {
            if let Some(raw) = &mut it.source_raw {
                *raw = resolve_dependency(std::path::Path::new(raw), previous)
                    .to_string_lossy()
                    .to_string();
            }
        }
    }
}
fn unique_staging_directory() -> Result<std::path::PathBuf, String> {
    use std::sync::atomic::{AtomicU64, Ordering};
    static NEXT: AtomicU64 = AtomicU64::new(0);
    for _ in 0..100 {
        let dir = std::env::temp_dir().join(format!(
            "raptor-portable-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        match std::fs::create_dir(&dir) {
            Ok(()) => return Ok(dir),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => (),
            Err(e) => return Err(e.to_string()),
        }
    }
    Err("Unable to reserve portable staging directory".into())
}
fn is_portable_archive(path: &std::path::Path) -> Result<bool, String> {
    use std::io::Read;
    let mut file = File::open(path).map_err(|e| format!("Open failed: {e}"))?;
    let mut magic = [0; 8];
    file.read_exact(&mut magic)
        .map_err(|e| format!("Open failed: {e}"))?;
    Ok(&magic == scan_io::archive::ARCHIVE_MAGIC)
}
struct LoadedCloud {
    sources: Arc<Vec<super::sources::TsdfSource>>,
    history: Option<crate::timeline::Shared>,
}

fn decode_cloud(
    node: &ProjectNode,
    pool: &mut super::originals::PoolReader,
    revision: u64,
    imports: &std::collections::HashMap<SceneNodeId, SceneNodeId>,
) -> std::io::Result<LoadedCloud> {
    use super::originals::Original;
    if let Some(sources) = pool.resolve(node)? {
        return Ok(LoadedCloud { sources, history: None });
    }
    let (data, original) = Original::split(SceneNodeId(node.id), &node.reconstruction)?;
    if original.is_some() && node.kind != ProjectNodeKind::PointCloud {
        return Err(std::io::Error::other("Original has no point-cloud owner"));
    }
    let (mut sources, history) = decode_scan(data)?;
    // Validate original references against the persisted flags first. Older
    // FUSION01 imports marked their derived single surface as measured.
    let mut baseline = original.map(|bytes| Original::decode(bytes, &sources, revision)).transpose()?;
    if let Some(&origin) = imports.get(&SceneNodeId(node.id)) {
        let normalize = |fields: &mut [super::sources::TsdfSource]| {
            if let [field] = fields && field.origin == origin { field.original = false; }
        };
        normalize(&mut sources);
        if let Some(base) = &mut baseline {
            normalize(Arc::make_mut(&mut base.sources).as_mut_slice());
        }
    }
    if let Some(base) = baseline {
        pool.define(node, base)?;
    }
    Ok(LoadedCloud { sources: Arc::new(sources), history })
}

fn decode_scan(
    data: &[u8],
) -> std::io::Result<(
    Vec<super::sources::TsdfSource>,
    Option<crate::timeline::Shared>,
)> {
    if data.starts_with(crate::timeline::MAGIC) || data.starts_with(crate::timeline::LASER_MAGIC) {
        let (source, timeline) = crate::timeline::unpack(data)?;
        let sources = super::sources::decode_sources(&source)?;
        if sources.len() != 1 || sources[0].volume.lock().unwrap().voxel_size_mm != timeline.voxel {
            return Err(std::io::Error::other("Timeline has no matching TSDF"));
        }
        // TSDFRAW1 stores observations, not the extraction policy. The original
        // surface must use the same support rule when transferring edits on replay.
        if timeline.noise == scan_api::NoiseFilter::Adaptive {
            sources[0].volume.lock().unwrap().set_metric_noise(true);
        }
        Ok((
            sources,
            Some(std::sync::Arc::new(std::sync::Mutex::new(timeline))),
        ))
    } else {
        Ok((super::sources::decode_sources(data)?, None))
    }
}

fn import_portable_project(
    archive: &std::path::Path,
    destination: &std::path::Path,
) -> Result<std::path::PathBuf, String> {
    let entries = scan_io::archive::extract_archive(archive, destination)
        .map_err(|e| format!("Portable import failed: {e}"))?;
    let result = (|| {
        let projects: Vec<_> = entries
            .iter()
            .filter(|e| e.kind == scan_io::archive::ArchiveEntryKind::Project)
            .collect();
        if projects.len() != 1 {
            return Err("Portable archive must contain exactly one project".into());
        }
        let path = destination.join(&projects[0].name);
        let (project, metadata) = RaptorProject::load_with_metadata(BufReader::new(
            File::open(&path).map_err(|e| e.to_string())?,
        ))
        .map_err(|e| e.to_string())?;
        let dependencies = metadata.dependencies.iter().map(|d| d.path.as_str()).chain(
            project
                .nodes
                .iter()
                .flat_map(|n| n.iterations.iter().filter_map(|i| i.source_raw.as_deref())),
        );
        for dep in dependencies {
            // Every portable reference must name an entry, never an external file.
            if !entries
                .iter()
                .any(|e| e.name == dep && e.kind != scan_io::archive::ArchiveEntryKind::Project)
            {
                return Err(format!("Missing or unsafe portable dependency: {dep}"));
            }
        }
        let mut pool = super::originals::PoolReader::default();
        for node in &project.nodes {
            decode_cloud(node, &mut pool, 1, &Default::default())
                .map_err(|e| format!("Invalid archived reconstruction: {e}"))?;
        }
        Ok(path)
    })();
    if result.is_err() {
        let _ = std::fs::remove_dir_all(destination);
    }
    result
}

// Count through the real writer, including variable-length replay and archive data.
#[derive(Default)]
struct ByteCount(u64);
impl Write for ByteCount {
    fn write(&mut self, data: &[u8]) -> std::io::Result<usize> {
        self.0 = self.0.checked_add(data.len() as u64)
            .ok_or_else(|| std::io::Error::other("Project size overflow"))?;
        Ok(data.len())
    }
    fn flush(&mut self) -> std::io::Result<()> { Ok(()) }
}

// RAPTPRJ1 v5: the counting writer already includes the empty arrays' lengths,
// channel flags and point spacing. Add only the variable-size point data. This
// keeps estimation independent of the number of copies of a large buffer.
fn point_payload_bytes(cloud: &PointCloudBuffer) -> Result<u64, String> {
    let len = |n: usize| u32::try_from(n).map(u64::from).map_err(|_| "Too many project points");
    let channel = |values: &Option<Vec<f32>>| -> Result<u64, &str> {
        match values { Some(v) => Ok(4 + 4 * len(v.len())?), None => Ok(0) }
    };
    Ok(12 * (len(cloud.positions.len())? + len(cloud.normals.len())?)
        + 3 * len(cloud.colors_rgba.len())? + 29 * len(cloud.markers.len())?
        + channel(&cloud.deviation_mm)? + channel(&cloud.quality)?)
}

fn serialized_size(project: &RaptorProject, metadata: &scan_io::project::ProjectCaptureMetadata) -> Result<u64, String> {
    let mut counter = ByteCount::default();
    project.save_with_metadata(&mut counter, metadata).map_err(|e| e.to_string())?;
    Ok(counter.0)
}

fn checked_destination(path: &std::path::Path) -> Result<std::path::PathBuf, String> {
    const PROTECTED: &str = "Wiederherstellungsdatei geschützt – als .raptor-proj speichern";
    let reserved = |p: &std::path::Path| p.extension().is_some_and(|s| s == "o3dp" || s == "o3dt");
    if reserved(path) {
        return Err(PROTECTED.into());
    }
    let parent = path.parent().filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| std::path::Path::new("."));
    let root = scan_slam::ssd::recovery_directory();
    let parent = match parent.canonicalize() {
        Ok(parent) => parent,
        // Ordinary project saves can create directories when no recovery root is configured.
        Err(e) if root.is_none() && e.kind() == std::io::ErrorKind::NotFound => {
            return Ok(path.to_owned());
        }
        Err(_) => return Err(PROTECTED.into()),
    };
    let destination = parent.join(path.file_name().ok_or(PROTECTED)?);
    if let Some(root) = &root && path.starts_with(root) {
        return Err(PROTECTED.into());
    }
    let root = root.map(std::fs::canonicalize).transpose().map_err(|_| PROTECTED)?;
    let in_recovery = |p: &std::path::Path| root.as_ref().is_some_and(|r| p.starts_with(r));
    if in_recovery(&destination) {
        return Err(PROTECTED.into());
    }
    // Only an absent leaf is safe to create. A dangling symlink is not absent.
    match destination.symlink_metadata() {
        Ok(_) => {
            let resolved = destination.canonicalize().map_err(|_| PROTECTED)?;
            if reserved(&resolved) || in_recovery(&resolved) {
                return Err(PROTECTED.into());
            }
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
        Err(_) => return Err(PROTECTED.into()),
    }
    Ok(destination)
}

fn atomic_node_export(
    path: &std::path::Path,
    write: impl FnOnce(&mut BufWriter<File>) -> Result<(), String>,
) -> Result<(), String> {
    // Resolve parent links once; never open the destination inode for writing.
    let destination = checked_destination(path)?;
    let tmp = destination.with_file_name(format!(
        ".open3dscan-{}-{}.export.tmp", std::process::id(), scan_driver::monotonic_us()
    ));
    let file = File::create_new(&tmp).map_err(|e| format!("Export create failed: {e}"))?;
    let result = (|| {
        let mut writer = BufWriter::new(file);
        write(&mut writer)?;
        writer.flush().map_err(|e| format!("Export flush failed: {e}"))?;
        drop(writer);
        if checked_destination(path)? != destination {
            return Err("Export directory changed".into());
        }
        std::fs::rename(&tmp, &destination).map_err(|e| format!("Export rename failed: {e}"))
    })();
    if result.is_err() {
        let _ = std::fs::remove_file(tmp);
    }
    result
}

#[cfg(all(test, target_os = "linux"))]
#[test]
fn full_save_propagates_directory_sync_failure_after_rename() {
    let dir = std::env::temp_dir().join(format!("project-sync-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let tmp = dir.join("staging");
    let path = dir.join("saved.raptor-proj");
    std::fs::write(&tmp, b"saved").unwrap();
    let err = publish_project(&tmp, &path, |parent| {
        assert_eq!(parent, dir);
        assert_eq!(std::fs::read(&path).unwrap(), b"saved");
        Err(std::io::Error::other("sync failed"))
    }).unwrap_err();
    assert!(err.contains("sync failed"));
    std::fs::remove_dir_all(dir).unwrap();
}

fn publish_project(
    tmp: &std::path::Path,
    path: &std::path::Path,
    _sync: impl FnOnce(&std::path::Path) -> std::io::Result<()>,
) -> Result<(), String> {
    std::fs::rename(tmp, path).map_err(|e| {
        let _ = std::fs::remove_file(tmp);
        format!("Save failed: {e}")
    })?;
    // Do not acknowledge the save (and retire recovery) until the directory
    // entry itself is durable, including saves relative to the working dir.
    #[cfg(target_os = "linux")]
    {
        let parent = path.parent().filter(|p| !p.as_os_str().is_empty())
            .unwrap_or_else(|| std::path::Path::new("."));
        _sync(parent).map_err(|e| format!("Save directory sync failed: {e}"))?;
    }
    Ok(())
}

pub fn handle_project_cmd(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    cmd: ProjectCmd,
) -> Result<(), String> {
    if let ProjectCmd::SaveProject(path) | ProjectCmd::SaveCompactCopy { path, .. }
        | ProjectCmd::ExportPortable { out: path, .. } = &cmd
    {
        checked_destination(path)?;
    }
    project_command(store, state, events, cmd, false)
}

fn project_command(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    cmd: ProjectCmd,
    checkpoint: bool,
) -> Result<(), String> {
    match cmd {
        ProjectCmd::CloneOriginal { node, epoch } => {
            store.clone_original(state, events, node, epoch)?;
        }
        ProjectCmd::ExtractSelection { node, epoch, revision } => {
            store.extract_selection(state, events, node, epoch, revision)?;
        }
        ProjectCmd::DiscardProject { .. } => return Err("Discard requires worker epoch validation".into()),
        ProjectCmd::NewProject => {
            super::fusion::cancel(store,state);
            let epoch = state
                .project_epoch
                .checked_add(1)
                .ok_or("Project generation exhausted")?;
            state.project_epoch = epoch;
            state.voxel_preview = None;
            store.capture_dependencies.clear();
            store.color_keyframes.clear();
            store.branch_recipes.clear();
            state.parametric.clear();
            state.overlap_maps.clear();
            state.merges.clear();
            state.cuts.clear();
            store.timelines.clear();
            store.originals.clear();
            state.cloud_originals.clear();
            state.project_sizes = None;
            store.iterations.clear();
            store.iteration_base_path = None;
            store.clouds.clear();
            store.meshes.clear();
            store.cross_sections.clear();
            store.volumes.clear();
            store.volume_poses.clear();
            store.merged_sources.clear();
            state.mesh_report = None;
            state.mesh_report_node = None;
            state.selected_archived_variant = None;
            state.archived_variant_show = None;
            state.selected_archive_detail = None;
            state.archived_variants.clear();
            state.capture_integrity_report = None;
            state.cylinder_measurements.clear();
            state.datums.clear();
            state.datum_high_water = 0;
            state.precision_history.clear();
            state.feature_maps.clear();
            state.feature_meshes.clear();
            state.precision_preview = None;
            store.clear_history(state);
            state.scene.clear();
            state.active_node = None;
            state.markers.clear();
            state.project_path = None;
            state.device.total_points = 0;
            state.device.detected_markers = 0;
            push_log(state, events, LogLevel::Info, "Started new empty project");
        }
        ProjectCmd::SaveProject(_) | ProjectCmd::SaveCompactCopy { .. } | ProjectCmd::EstimateProject { .. } => {
            if let ProjectCmd::SaveCompactCopy { epoch, .. } | ProjectCmd::EstimateProject { epoch, .. } = &cmd
                && *epoch != state.project_epoch
            {
                return Err("Project changed while saving".into());
            }
            let compact = matches!(cmd, ProjectCmd::SaveCompactCopy { .. });
            if compact && state.scene.is_empty() {
                return Err("A compact copy needs scene geometry".into());
            }
            let estimating = matches!(cmd, ProjectCmd::EstimateProject { .. });
            let mut pool = super::originals::PoolWriter::new(store);
            let mut reconstruction_bytes = ByteCount::default();
            let (mut full_points, mut compact_points) = (0u64, 0u64);
            if estimating {
                state.project_sizes = None;
            }
            let mut proj = RaptorProject {
                active_node_id: state.active_node.map(|id| id.0),
                nodes: Vec::with_capacity(state.scene.len()),
            };
            for node in &state.scene {
                let kind = match node.kind {
                    SceneNodeKind::PointCloud => ProjectNodeKind::PointCloud,
                    SceneNodeKind::Mesh => ProjectNodeKind::Mesh,
                    SceneNodeKind::CadReference => ProjectNodeKind::CadReference,
                    SceneNodeKind::FittedPrimitive => ProjectNodeKind::FittedPrimitive,
                    SceneNodeKind::CrossSection => ProjectNodeKind::CrossSection,
                };
                if let Some(cloud) = store.clouds.get(&node.id) {
                    // While estimating, count and release one payload at a time.
                    // The writer still counts the fixed u64 length prefix for
                    // an empty reconstruction, so only add the payload bytes.
                    let mut reconstruction = if compact { Vec::new() } else {
                        pool.encode(store, node.id).map_err(|e| e.to_string())?
                    };
                    if estimating {
                        reconstruction_bytes.write_all(&reconstruction).map_err(|e| e.to_string())?;
                        reconstruction = Vec::new();
                        let bytes = point_payload_bytes(cloud)?;
                        compact_points = compact_points.checked_add(bytes).ok_or("Project size overflow")?;
                        if !pool.aliases.contains(&node.id) {
                            full_points = full_points.checked_add(bytes).ok_or("Project size overflow")?;
                        }
                    }
                    let empty = PointCloudBuffer::default();
                    let cloud = if estimating || pool.aliases.contains(&node.id) { &empty } else { cloud.as_ref() };
                    proj.nodes.push(ProjectNode {
                        id: node.id.0,
                        name: node.name.clone(),
                        kind,
                        visible: node.visible,
                        locked: node.locked,
                        transform: node.transform,
                        positions: cloud.positions.clone(),
                        normals: cloud.normals.clone(),
                        colors: cloud
                            .colors_rgba
                            .iter()
                            .map(|c| [c[0], c[1], c[2]])
                            .collect(),
                        indices: Vec::new(),
                        uvs: Vec::new(),
                        point_spacing_mm: cloud.point_spacing_mm,
                        markers: cloud
                            .markers
                            .iter()
                            .map(|m| ProjectMarker {
                                position_mm: m.position_mm,
                                normal: m.normal,
                                diameter_mm: m.diameter_mm,
                                visible: m.visible,
                            })
                            .collect(),
                        deviation_mm: cloud.deviation_mm.clone(),
                        cross_section: store.cross_sections.get(&node.id).cloned().unwrap_or_default(),
                        reconstruction,
                        quality: cloud.quality.clone(),
                        quads: Vec::new(),
                        iterations: store.iterations.get(&node.id).cloned().unwrap_or_default(),
                    });
                } else if let Some(mesh) = store.meshes.get(&node.id) {
                    proj.nodes.push(ProjectNode {
                        id: node.id.0,
                        name: node.name.clone(),
                        kind,
                        visible: node.visible,
                        locked: node.locked,
                        transform: node.transform,
                        positions: mesh.positions.clone(),
                        normals: mesh.normals.clone(),
                        colors: mesh
                            .colors_rgba
                            .iter()
                            .map(|c| [c[0], c[1], c[2]])
                            .collect(),
                        indices: mesh.indices.clone(),
                        uvs: mesh.uvs.clone(),
                        point_spacing_mm: 0.0,
                        markers: Vec::new(),
                        deviation_mm: mesh.deviation_mm.clone(),
                        cross_section: Vec::new(),
                        reconstruction: Vec::new(),
                        quality: None,
                        quads: mesh.quad_indices.clone().unwrap_or_default(),
                        iterations: store.iterations.get(&node.id).cloned().unwrap_or_default(),
                    });
                } else if let Some(cs) = store.cross_sections.get(&node.id) {
                    proj.nodes.push(ProjectNode {
                        id: node.id.0,
                        name: node.name.clone(),
                        kind,
                        visible: node.visible,
                        locked: node.locked,
                        transform: node.transform,
                        positions: Vec::new(),
                        normals: Vec::new(),
                        colors: Vec::new(),
                        indices: Vec::new(),
                        uvs: Vec::new(),
                        point_spacing_mm: 0.0,
                        markers: Vec::new(),
                        deviation_mm: None,
                        cross_section: cs.clone(),
                        reconstruction: Vec::new(),
                        quality: None,
                        quads: Vec::new(),
                        iterations: store.iterations.get(&node.id).cloned().unwrap_or_default(),
                    });
                }
            }
            // Validate actual current buffers before creating directories/staging
            // or touching a destination. Portable export uses this same Save path.
            proj.validate_node_ids()
                .map_err(|e| format!("Save failed: {e}"))?;
            validate_recipes(&proj.nodes, &store.branch_recipes)?;
            for node in &proj.nodes {
                for iteration in &node.iterations {
                    validate_archived_result(node, iteration)?;
                }
            }
            let mut capture_metadata = if compact { Default::default() } else { metadata_for_save(store, state)? };
            super::metrology::refresh(store, state);
            capture_metadata.cylinders = super::features::archive::encode(state, super::precision::encode(state)?)?;
            absolutize_iteration_paths(&mut proj, store.iteration_base_path.as_deref().or(state.project_path.as_deref()));
            // Eligibility is current cloud data, not disposable reconstruction history.
            let compact_roles = || store.branch_recipes.iter()
                .filter(|r| super::marker_roles::is_recipe(r)).cloned().collect::<Vec<_>>();
            // Compact copies intentionally omit reconstruction recipes.
            let full_history = |history, nodes: &[ProjectNode]| {
                let mut records = store.branch_recipes.clone();
                super::parametric_storage::append(&mut records, state, nodes)?;
                super::overlap_storage::append(&mut records, state, store)?;
                super::merge_history::append(&mut records, state)?;
                super::cuts::append(&mut records, state, store)?;
                with_branches(&records, history)
            };
            if let ProjectCmd::EstimateProject { request, .. } = cmd {
                // Compact files are standalone, even for an untouched branch.
                let archives: Vec<_> = proj.nodes.iter_mut().map(|n| std::mem::take(&mut n.iterations)).collect();
                let compact_metadata = scan_io::project::ProjectCaptureMetadata {
                    cylinders: with_branches(&compact_roles(), capture_metadata.cylinders.clone())?, ..Default::default()
                };
                let compact_bytes = serialized_size(&proj, &compact_metadata)?
                    .checked_add(compact_points).ok_or("Project size overflow")?;
                capture_metadata.cylinders = full_history(capture_metadata.cylinders, &proj.nodes)?;
                for (n, iterations) in proj.nodes.iter_mut().zip(archives) {
                    n.iterations = iterations;
                }
                let full_bytes = serialized_size(&proj, &capture_metadata)?
                    .checked_add(full_points).ok_or("Project size overflow")?
                    .checked_add(reconstruction_bytes.0).ok_or("Project size overflow")?;
                state.project_sizes = Some(scan_api::ProjectSizes { request, full_bytes, compact_bytes });
                return Ok(());
            }
            if compact {
                capture_metadata.cylinders = with_branches(&compact_roles(), capture_metadata.cylinders)?;
                for node in &mut proj.nodes { node.iterations.clear(); }
            } else {
                capture_metadata.cylinders = full_history(capture_metadata.cylinders, &proj.nodes)?;
            }
            let mut path = match cmd {
                ProjectCmd::SaveProject(path) | ProjectCmd::SaveCompactCopy { path, .. } => path,
                _ => unreachable!(),
            };
            if path.extension().is_none() {
                path.set_extension("raptor-proj");
            }
            if checkpoint {
                return delta::save(&path, |out| {
                    proj.save_with_metadata(BufWriter::with_capacity(256 * 1024, out), &capture_metadata)
                }).map_err(|e| format!("SSD checkpoint: {e}"));
            }
            if let Some(parent) = path.parent()
                && !parent.as_os_str().is_empty()
            {
                std::fs::create_dir_all(parent).map_err(|e| format!("Save failed: {e}"))?;
            }
            // Unique, exclusively-created sibling staging never follows or clobbers
            // a stale .tmp path (including a symlink) from another process.
            use std::sync::atomic::{AtomicU64, Ordering};
            static NEXT_SAVE: AtomicU64 = AtomicU64::new(0);
            let (tmp_path, file) = (0..100)
                .find_map(|_| {
                    let mut tmp = path.clone().into_os_string();
                    tmp.push(format!(
                        ".tmp-{}-{}",
                        std::process::id(),
                        NEXT_SAVE.fetch_add(1, Ordering::Relaxed)
                    ));
                    let tmp = std::path::PathBuf::from(tmp);
                    match std::fs::OpenOptions::new()
                        .write(true)
                        .create_new(true)
                        .open(&tmp)
                    {
                        Ok(file) => Some(Ok((tmp, file))),
                        Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => None,
                        Err(e) => Some(Err(format!("Save staging failed: {e}"))),
                    }
                })
                .ok_or("Unable to reserve project staging file")??;
            let mut writer = BufWriter::new(file);
            let write_result: std::io::Result<()> = (|| {
                proj.save_with_metadata(&mut writer, &capture_metadata)?;
                writer.flush()?;
                writer.get_ref().sync_all()
            })();
            write_result.map_err(|e| {
                let _ = std::fs::remove_file(&tmp_path);
                format!("Save failed: {e}")
            })?;
            drop(writer);
            if compact {
                // Atomic create-if-absent: aliases, symlinks and racing writers cannot
                // overwrite the full project. Never fall back to a replacing rename.
                let result = std::fs::hard_link(&tmp_path, &path);
                let _ = std::fs::remove_file(&tmp_path);
                result.map_err(|e| format!("Choose a new file for the compact copy: {e}"))?;
                push_log(state, events, LogLevel::Info, format!("Saved compact copy to {}", path.display()));
                return Ok(());
            }
            publish_project(&tmp_path, &path, |dir| File::open(dir)?.sync_all())?;
            state.project_path = Some(path.clone());
            push_log(
                state,
                events,
                LogLevel::Info,
                format!(
                    "Saved project ({} nodes) to {}",
                    proj.nodes.len(),
                    path.display()
                ),
            );
        }
        ProjectCmd::OpenProject(path) => {
            let recovery = path.extension().is_some_and(|e| e == "o3dp");
            if !recovery && is_portable_archive(&path)? {
                let destination = path.with_extension("imported");
                let result =
                    import_portable_project(&path, &destination).and_then(|project_path| {
                        handle_project_cmd(
                            store,
                            state,
                            events,
                            ProjectCmd::OpenProject(project_path),
                        )
                    });
                // Existing destinations are never deleted or overwritten.
                return result;
            }
            let input: Box<dyn std::io::Read + '_> = if recovery {
                Box::new(delta::open(&path).map_err(|e| format!("SSD checkpoint: {e}"))?)
            } else {
                Box::new(File::open(&path).map_err(|e| format!("Open failed: {e}"))?)
            };
            let (proj, metadata) = RaptorProject::load_with_metadata(BufReader::new(input))
                .map_err(|e| format!("Load failed: {e}"))?;
            let epoch = state
                .project_epoch
                .checked_add(1)
                .ok_or("Project generation exhausted")?;
            let (mut branches, history) = split_branches(&metadata.cylinders)?;
            let parametric = super::parametric_storage::take(&mut branches, &proj.nodes)?;
            let maps = super::overlap_storage::take(&mut branches, &proj.nodes)?;
            let mut merges = super::merge_history::take(&mut branches, &proj.nodes)?;
            let cuts = super::cuts::take(&mut branches)?;
            // Reserve missing input IDs too: frozen recipes must never point to a later import.
            let next_node = proj
                .nodes
                .iter()
                .map(|n| n.id)
                .chain(parametric.iter().map(|r| r.source.0))
                .chain(maps.iter().map(|m| m.source.0))
                .chain(parametric.iter().filter_map(|r| r.fusion.map(|f| f.source.0)))
                .max()
                .unwrap_or(0)
                .checked_add(1)
                .filter(|id| *id < u64::MAX)
                .ok_or("Load failed: no remaining node ID capacity")?;
            // Validate every reconstruction payload before replacing the scene.
            let imports = branches.iter().filter_map(|record| {
                let owner = super::fusion::owner(record)?;
                let origin = SceneNodeId(u64::from_le_bytes(record.get(19..27)?.try_into().ok()?));
                super::fusion::from_import(record).then_some((owner, origin))
            }).collect();
            let mut reconstruction = std::collections::HashMap::new();
            let mut pool = super::originals::PoolReader::default();
            let loaded_rev = store.clouds.values().map(|c| c.revision)
                .chain(store.meshes.values().map(|m| m.revision))
                .max().unwrap_or(0).checked_add(1).ok_or("Load failed: geometry revision capacity exhausted")?;
            let mut timelines = std::collections::HashMap::new();
            for node in &proj.nodes {
                let LoadedCloud { sources, history } = decode_cloud(node, &mut pool, loaded_rev, &imports)
                    .map_err(|e| format!("Load reconstruction failed: {e}"))?;
                if let Some(log) = history {
                    timelines.insert(SceneNodeId(node.id), log);
                }
                if !sources.is_empty() {
                    reconstruction.insert(SceneNodeId(node.id), sources);
                }
            }
            // T7: restore the iteration history per source node.
            let mut iterations = std::collections::HashMap::new();
            let mut max_iter_id = 0u64;
            let mut iteration_ids = std::collections::HashSet::new();
            let mut summaries = Vec::new();
            let mut selected_report = None;
            let mut selected_detail = None;
            for node in &proj.nodes {
                if !node.iterations.is_empty() {
                    for iteration in &node.iterations {
                        if !iteration_ids.insert(iteration.id) {
                            return Err(format!(
                                "Load failed: duplicate iteration id {}",
                                iteration.id
                            ));
                        }
                        max_iter_id = max_iter_id.max(iteration.id);
                        validate_archived_result(node, iteration)?;
                        if let Some(detail) = &iteration.detail {
                            let decoded = scan_io::variant_codec::Report::decode(&detail.report)
                                .map_err(|e| e.to_string())?;
                            let report = super::mesh::archive_codec::report_api(&decoded)?;
                            summaries.push(scan_api::ArchivedVariantSummary {
                                iteration_id: iteration.id,
                                result_node: SceneNodeId(node.id),
                                source_node: SceneNodeId(detail.source_node_id),
                                input_sha256: detail.input_sha256,
                                voxel_mm: report.voxel_mm,
                                observed_count: report.deviation_observed_count,
                                unknown_count: report.deviation_unknown_count,
                                deviation_rms_mm: report.deviation_rms_mm,
                            });
                            if proj.active_node_id == Some(node.id) {
                                selected_detail =
                                    super::mesh::archive_codec::selected_detail(iteration)?;
                                selected_report = Some((
                                    scan_api::ArchivedVariantSelection {
                                        project_epoch: epoch,
                                        result_node: SceneNodeId(node.id),
                                        iteration_id: iteration.id,
                                    },
                                    report,
                                ));
                            }
                        }
                    }
                    let mut loaded_iterations = node.iterations.clone();
                    for iteration in &mut loaded_iterations {
                        // Rich metadata is historical evidence: retain its literal
                        // binding for Open and later selection. Save/export already
                        // resolve references against the current project path.
                        if iteration.detail.is_some() {
                            continue;
                        }
                        if let Some(raw) = &mut iteration.source_raw {
                            *raw = resolve_dependency(std::path::Path::new(raw), Some(&path))
                                .to_string_lossy()
                                .to_string();
                        }
                    }
                    iterations.insert(SceneNodeId(node.id), loaded_iterations);
                }
            }
            validate_recipes(&proj.nodes, &branches)?;
            let (features, measurements) = super::features::archive::decode(history, &proj.nodes, &pool.aliases)?;
            (state.datum_high_water, state.datums, state.cylinder_measurements, state.precision_history) =
                super::precision::decode(measurements)?;
            (state.feature_maps, state.feature_meshes) = features;
            state.precision_preview = None;
            store.iteration_seq = store.iteration_seq.max(max_iter_id);
            state.project_epoch = epoch;
            state.project_sizes = None;
            state.voxel_preview = None;
            store.clouds.clear();
            store.meshes.clear();
            store.cross_sections.clear();
            store.volumes.clear();
            store.volume_poses.clear();
            store.merged_sources.clear();
            summaries.sort_by_key(|s| s.iteration_id);
            state.archived_variants = summaries;
            state.mesh_report_node = selected_report
                .as_ref()
                .map(|(selection, _)| selection.result_node);
            state.selected_archived_variant =
                selected_report.as_ref().map(|(selection, _)| *selection);
            state.selected_archive_detail = selected_detail;
            state.archived_variant_show = None;
            state.mesh_report = selected_report.map(|(_, report)| report);
            store.clear_history(state);
            state.scene.clear();
            for pn in proj.nodes {
                let id = SceneNodeId(pn.id);
                let positions = pool.aliases.get(&id).map_or(&pn.positions, |c| &c.positions);
                let bounds = pool.alias_bounds(id).unwrap_or_else(|| compute_bounds(positions));
                let vcount = positions.len();
                let tcount = pn.indices.len();
                let kind = match pn.kind {
                    ProjectNodeKind::PointCloud if pool.aliases.contains_key(&id) => {
                        store.clouds.insert(id, pool.aliases[&id].clone());
                        SceneNodeKind::PointCloud
                    }
                    ProjectNodeKind::CrossSection if pn.positions.is_empty() => {
                        store.cross_sections.insert(id, pn.cross_section);
                        SceneNodeKind::CrossSection
                    }
                    ProjectNodeKind::PointCloud | ProjectNodeKind::CrossSection => {
                        let cols = pn
                            .colors
                            .into_iter()
                            .map(|c| [c[0], c[1], c[2], 255])
                            .collect();
                        let markers = pn
                            .markers
                            .into_iter()
                            .map(|m| DetectedMarker {
                                image_uv: [0.5, 0.5],
                                position_mm: m.position_mm,
                                normal: m.normal,
                                curvature: [0.0; 3],
                                distance_mm: 0.0,
                                diameter_mm: m.diameter_mm,
                                visible: m.visible,
                            })
                            .collect();
                        store.clouds.insert(
                            id,
                            Arc::new(PointCloudBuffer {
                                positions: pn.positions,
                                normals: pn.normals,
                                colors_rgba: cols,
                                deviation_mm: pn.deviation_mm,
                                quality: pn.quality,
                                selected: Vec::new(),
                                markers,
                                point_spacing_mm: pn.point_spacing_mm,
                                unchanged_prefix_len: 0,
                                revision: loaded_rev,
                            }),
                        );
                        if matches!(pn.kind, ProjectNodeKind::CrossSection) {
                            store.cross_sections.insert(id, pn.cross_section);
                            SceneNodeKind::CrossSection
                        } else {
                            SceneNodeKind::PointCloud
                        }
                    }
                    ProjectNodeKind::Mesh
                    | ProjectNodeKind::CadReference
                    | ProjectNodeKind::FittedPrimitive => {
                        let uvs = if pn.uvs.len() == pn.positions.len() {
                            pn.uvs
                        } else {
                            compute_planar_uvs(&pn.positions)
                        };
                        let cols = pn
                            .colors
                            .into_iter()
                            .map(|c| [c[0], c[1], c[2], 255])
                            .collect();
                        store.meshes.insert(
                            id,
                            Arc::new(MeshBuffer {
                                positions: pn.positions,
                                normals: pn.normals,
                                colors_rgba: cols,
                                uvs,
                                indices: pn.indices,
                                quad_indices: (!pn.quads.is_empty()).then_some(pn.quads),
                                deviation_mm: pn.deviation_mm,
                                revision: loaded_rev,
                            }),
                        );
                        match pn.kind {
                            ProjectNodeKind::Mesh => SceneNodeKind::Mesh,
                            ProjectNodeKind::CadReference => SceneNodeKind::CadReference,
                            _ => SceneNodeKind::FittedPrimitive,
                        }
                    }
                };
                state.scene.push(SceneNode {
                    id,
                    name: pn.name,
                    kind,
                    visible: pn.visible,
                    locked: pn.locked,
                    vertex_count: vcount,
                    triangle_count: tcount,
                    bounds_mm: bounds,
                    transform: pn.transform,
                });
                events.push(BackendEvent::NodeUpdated(id));
            }
            super::metrology::refresh(store, state);
            store.next_id = store.next_id.max(next_node);
            store.merged_sources = reconstruction;
            // Legacy and compact files provide a baseline, never proof of a raw scan.
            store.restore_originals(state, pool.originals);
            store.timelines = timelines;
            store.iterations = iterations;
            store.iteration_base_path = Some(path.clone());
            state.active_node = proj
                .active_node_id
                .map(SceneNodeId)
                .filter(|id| state.scene.iter().any(|n| n.id == *id))
                .or_else(|| state.scene.first().map(|n| n.id));
            state.markers = state
                .active_node
                .and_then(|id| store.clouds.get(&id))
                .map(|c| c.markers.clone())
                .unwrap_or_default();
            state.device.detected_markers = state.markers.len();
            state.device.total_points = state
                .scene
                .iter()
                .filter(|n| n.kind == SceneNodeKind::PointCloud)
                .map(|n| n.vertex_count)
                .sum();
            store.color_keyframes = metadata.color_keyframes;
            store.branch_recipes = branches;
            state.parametric = parametric;
            super::overlap_storage::restore(store, state, maps, true);
            for r in &mut merges { r.revision = store.clouds[&r.target].revision; }
            state.merges = merges;
            super::cuts::restore(store, state, cuts);
            super::parametric_storage::rebind(store, state);
            store.sync_marker_roles(state);
            super::fusion::cancel(store,state);
            store.capture_dependencies = metadata
                .dependencies
                .into_iter()
                .map(|mut dependency| {
                    dependency.path =
                        resolve_dependency(std::path::Path::new(&dependency.path), Some(&path))
                            .to_string_lossy()
                            .to_string();
                    dependency
                })
                .collect();
            state.capture_integrity_report = metadata.integrity_report;
            state.project_path = (!recovery).then(|| path.clone());
            push_log(
                state,
                events,
                LogLevel::Info,
                format!(
                    "Opened project {} ({} nodes)",
                    path.display(),
                    state.scene.len()
                ),
            );
        }
        ProjectCmd::ExportPortable { out, extras } => {
            if state.recording_raw {
                return Err("Stop the raw capture before exporting its immutable files".into());
            }
            // Saving the current scene to staging must never change the user's project path.
            let original_path = state.project_path.clone();
            let dir = unique_staging_directory()?;
            let result = (|| -> Result<(), String> {
                let project_path = dir.join("project.raptor-proj");
                handle_project_cmd(
                    store,
                    state,
                    events,
                    ProjectCmd::SaveProject(project_path.clone()),
                )?;
                let (mut project, mut metadata) = RaptorProject::load_with_metadata(
                    BufReader::new(File::open(&project_path).map_err(|e| e.to_string())?),
                )
                .map_err(|e| e.to_string())?;
                for path in extras {
                    add_dependency(&mut metadata, path, None)?;
                }
                let mut entries = Vec::new();
                let mut replacements =
                    std::collections::HashMap::<std::path::PathBuf, String>::new();
                let mut names =
                    std::collections::HashSet::from(["project.raptor-proj".to_string()]);
                for dep in &mut metadata.dependencies {
                    let source = std::path::PathBuf::from(&dep.path);
                    // Canonical paths deduplicate aliases; no file is silently omitted on error.
                    let canonical = std::fs::canonicalize(&source).map_err(|e| {
                        format!("Missing portable dependency {}: {e}", source.display())
                    })?;
                    if let Some(name) = replacements.get(&canonical) {
                        dep.path = name.clone();
                        continue;
                    }
                    let name = source
                        .file_name()
                        .and_then(|n| n.to_str())
                        .ok_or("Portable dependency filename is not UTF-8")?
                        .to_string();
                    if !names.insert(name.to_ascii_lowercase()) {
                        return Err(format!(
                            "Portable dependency basename collision: {name}; use distinct capture filenames"
                        ));
                    }
                    replacements.insert(canonical, name.clone());
                    entries.push(scan_io::archive::ArchiveFileEntry {
                        kind: dep.kind,
                        name: name.clone(),
                        path: source,
                    });
                    dep.path = name;
                }
                // Iteration provenance must follow relocation too, never the staging or original directory.
                for node in &mut project.nodes {
                    for it in &mut node.iterations {
                        if let Some(raw) = &mut it.source_raw {
                            let key = std::fs::canonicalize(&*raw)
                                .map_err(|e| format!("Missing iteration raw dependency: {e}"))?;
                            *raw = replacements
                                .get(&key)
                                .ok_or("Iteration raw reference was not bundled")?
                                .clone();
                        }
                    }
                }
                let mut writer =
                    BufWriter::new(File::create(&project_path).map_err(|e| e.to_string())?);
                project
                    .save_with_metadata(&mut writer, &metadata)
                    .map_err(|e| e.to_string())?;
                writer.flush().map_err(|e| e.to_string())?;
                drop(writer);
                entries.insert(
                    0,
                    scan_io::archive::ArchiveFileEntry {
                        kind: scan_io::archive::ArchiveEntryKind::Project,
                        name: "project.raptor-proj".into(),
                        path: project_path,
                    },
                );
                scan_io::archive::export_archive_files(&out, &entries)
                    .map_err(|e| format!("Portable export failed: {e}"))?;
                Ok(())
            })();
            state.project_path = original_path;
            let _ = std::fs::remove_dir_all(&dir);
            result?;
            push_log(
                state,
                events,
                LogLevel::Info,
                format!(
                    "Portable archive written with streamed CRC checks: {}",
                    out.display()
                ),
            );
        }

        ProjectCmd::ExportNode { target, format: ExportFormat::StepSolid, path } => {
            let mesh = store.meshes.get(&target).ok_or("STEP benötigt ein Netz")?;
            let mut faces = mesh.indices.clone();
            for &[a,b,c,d] in mesh.quad_indices.as_deref().unwrap_or_default() {
                faces.extend([[a,b,c],[a,c,d]]);
            }
            let volume = scan_geom::solid::validate(&mesh.positions, &faces)?;
            atomic_node_export(&path, |writer| {
                scan_io::step::write_solid(writer, &mesh.positions, &faces)
                    .map_err(|e| format!("STEP: {e}"))
            })?;
            push_log(state, events, LogLevel::Info, format!("STEP Solid · {volume:.3} mm³ · {}", path.display()));
        }
        ProjectCmd::ExportNode {
            target,
            format,
            path,
        } => {
            atomic_node_export(&path, |writer| {
                match format {
                    ExportFormat::StepSolid => unreachable!(),
                    ExportFormat::Ply => {
                        if let Some(cloud) = store.clouds.get(&target) {
                            export::write_cloud(writer, cloud, format)?;
                        } else if let Some(mesh) = store.meshes.get(&target) {
                            let cols: Vec<[u8; 3]> = mesh
                                .colors_rgba
                                .iter()
                                .map(|c| [c[0], c[1], c[2]])
                                .collect();
                            write_ply_points(
                                writer,
                                &mesh.positions,
                                if mesh.normals.len() == mesh.positions.len() {
                                    Some(&mesh.normals)
                                } else {
                                    None
                                },
                                if cols.len() == mesh.positions.len() {
                                    Some(&cols)
                                } else {
                                    None
                                },
                            )
                            .map_err(|e| e.to_string())?;
                        } else {
                            return Err("Node not found for PLY export".into());
                        }
                    }
                    ExportFormat::Stl => {
                        let mesh = store
                            .meshes
                            .get(&target)
                            .ok_or_else(|| "STL export requires a Mesh node".to_string())?;
                        write_stl_binary(writer, &mesh.positions, &mesh.indices)
                            .map_err(|e| e.to_string())?;
                    }
                    ExportFormat::Obj => {
                        let mesh = store
                            .meshes
                            .get(&target)
                            .ok_or_else(|| "OBJ export requires a Mesh node".to_string())?;
                        write_obj_mesh(
                            writer,
                            &mesh.positions,
                            if mesh.normals.len() == mesh.positions.len() {
                                Some(&mesh.normals)
                            } else {
                                None
                            },
                            &mesh.indices,
                        )
                        .map_err(|e| e.to_string())?;
                    }
                    ExportFormat::Glb => {
                        let mesh = store
                            .meshes
                            .get(&target)
                            .ok_or_else(|| "GLB export requires a Mesh node".to_string())?;
                        write_glb_mesh(
                            writer,
                            &mesh.positions,
                            if mesh.normals.len() == mesh.positions.len() {
                                Some(&mesh.normals)
                            } else {
                                None
                            },
                            &mesh.indices,
                        )
                        .map_err(|e| e.to_string())?;
                    }
                    ExportFormat::DxfCrossSection => {
                        if let Some(pts2d) = store.cross_sections.get(&target) {
                            write_dxf_cross_section(writer, pts2d).map_err(|e| e.to_string())?;
                        } else if let Some(cloud) = store.clouds.get(&target) {
                            export::write_cloud(writer, cloud, format)?;
                        } else {
                            return Err("DXF export requires a CrossSection or PointCloud node".into());
                        }
                    }
                    ExportFormat::ThreeMf | ExportFormat::E57 => {
                        return Err(format!("{format:?} export is not yet implemented"));
                    }
                }
                Ok(())
            })?;
            push_log(
                state,
                events,
                LogLevel::Info,
                format!("Exported {format:?} to {}", path.display()),
            );
        }
    }
    Ok(())
}
