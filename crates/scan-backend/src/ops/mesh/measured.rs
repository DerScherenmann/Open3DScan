//! Opt-in offline reconstruction. The source pair is read-only and the result
//! is published only after both source validation and successful extraction.
use super::*;
use crate::ops::derived_fusion::{fuse_from_derived, fuse_spatial_from_derived, raw_reference_for};
use scan_api::{VoxelDisplayCell, VoxelPreview};
use scan_io::project::ProjectIteration;
use std::path::Path;
mod laser;
use laser::Input;
use scan_api::ReplayMethod;
use sha2::{Digest, Sha256};

const SAMPLE_BUDGET: usize = 500_000;
const DISPLAY_PER_LEVEL: usize = 160;

pub(super) fn reconstruct(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    raw: &Path,
    derived: &Path,
    mode: ResolutionMode,
    project_epoch: u64,
    method: ReplayMethod,
) -> Result<(), String> {
    if project_epoch != state.project_epoch {
        return Err("The project changed while selecting the recording".into());
    }
    let raw = std::fs::canonicalize(raw).map_err(|e| format!("Raw recording: {e}"))?;
    let derived = std::fs::canonicalize(derived).map_err(|e| format!("Derived recording: {e}"))?;
    if raw.extension().is_none_or(|e| e != "raptor-raw")
        || raw.with_extension("raptor-derv") != derived
        || !raw.is_file()
        || !derived.is_file()
    {
        return Err(
            "Select a matching .raptor-raw / .raptor-derv pair in the same directory".into(),
        );
    }
    let raw_path = raw
        .to_str()
        .ok_or("Raw recording path is not UTF-8")?
        .to_owned();
    let reference = raw_reference_for(&raw)?;
    let (input, replay_frames) = if method == ReplayMethod::Legacy {
        (None, None)
    } else {
        let (input, counts) = laser::prepare(store, state, &raw, &derived, mode, method)?;
        (Some(input), Some(counts))
    };
    let mut rejected = None;
    let effective_mm;
    let (mesh, label, mut algorithm, cells) = match mode {
        ResolutionMode::Fixed { voxel_mm } => {
            if !(MIN_VOXEL_MM..=MAX_VOXEL_MM).contains(&voxel_mm) {
                return Err("Fixed resolution is outside the supported voxel range".into());
            }
            let legacy;
            let volume = match &input {
                Some(Input::Weighted(branch, _)) => {
                    let (v, r) = branch.fixed()?;
                    rejected = Some(r.rejected);
                    legacy = v;
                    &legacy
                }
                Some(Input::Fixed(v, count, _)) => {
                    rejected = *count;
                    v
                }
                None => {
                    legacy = fuse_from_derived(&derived, mode, &reference)?.volume;
                    &legacy
                }
            };
            let voxel = voxel_mm;
            effective_mm = [voxel; 2];
            (
                volume.extract_mesh(0.0),
                format!("Fix {voxel:.3} mm"),
                format!("fixed:{voxel}"),
                volume
                    .preview_voxel_origins(DISPLAY_PER_LEVEL)
                    .into_iter()
                    .map(|min_mm| VoxelDisplayCell {
                        min_mm,
                        size_mm: voxel,
                        fine: false,
                    })
                    .collect::<Vec<_>>(),
            )
        }
        ResolutionMode::Adaptive { min_mm, max_mm } => {
            let volume = if let Some(Input::Weighted(branch, _)) = &input {
                branch.adaptive(min_mm, SAMPLE_BUDGET)?
            } else {
                fuse_spatial_from_derived(
                    &derived,
                    AdaptiveRange { min_mm, max_mm },
                    &reference,
                    SAMPLE_BUDGET,
                )?
                .volume
            };
            let levels = volume.topology();
            rejected = Some(
                levels
                    .sample_keys()
                    .filter_map(|k| volume.sample(k))
                    .map(|s| u64::from(s.rejected_frames))
                    .sum(),
            );
            let (fine, coarse) = AdaptiveRange { min_mm, max_mm }.two_level_mm()?;
            effective_mm = [
                if levels.fine_leaves == 0 {
                    coarse
                } else {
                    fine
                },
                if levels.coarse_leaves == 0 {
                    fine
                } else {
                    coarse
                },
            ];
            let label = if levels.fine_leaves == 0 {
                format!("Adaptive {coarse:.3} mm")
            } else {
                format!("Adaptive {:.3}/{:.3} mm", effective_mm[0], effective_mm[1])
            };
            (
                volume.extract(1),
                label,
                format!("adaptive:{min_mm}:{max_mm}:{SAMPLE_BUDGET}"),
                levels
                    .preview_leaves(
                        |k| volume.sample(k).is_some_and(|s| s.frames > 0),
                        DISPLAY_PER_LEVEL,
                    )
                    .into_iter()
                    .map(|(p, size)| VoxelDisplayCell {
                        min_mm: p.map(|x| x as f32),
                        size_mm: size as f32,
                        fine: size < f64::from(coarse),
                    })
                    .collect(),
            )
        }
    };
    if mesh.indices.is_empty() {
        return Err("Measured reconstruction produced no supported triangles".into());
    }
    let vcount = mesh.vertices.len();
    let tcount = mesh.indices.len();
    let vcount_disk = u32::try_from(vcount).map_err(|_| "Too many vertices to save")?;
    let tcount_disk = u32::try_from(tcount).map_err(|_| "Too many triangles to save")?;
    let next_iteration = store
        .iteration_seq
        .checked_add(1)
        .ok_or("Iteration ID capacity exhausted")?;
    store
        .next_id
        .checked_add(1)
        .ok_or("Node ID capacity exhausted")?;
    let before = store.capture_snapshot(state, "Measured TSDF replay");
    let tag = match method {
        ReplayMethod::Ray => "Ray",
        ReplayMethod::Surface => "Surface",
        ReplayMethod::Legacy => "Legacy",
        _ => "Huber",
    };
    if let Some(Input::Weighted(_, bytes) | Input::Fixed(_, _, Some(bytes))) = input {
        algorithm = format!("huber:{:x}", Sha256::digest(&bytes));
        store.branch_recipes.push(bytes.into());
    } else if method != ReplayMethod::Legacy {
        algorithm = format!("{tag}:{algorithm}");
    }
    let label = format!("{tag} · {label}");
    let mesh_id = store.alloc_id();
    let bounds_mm = compute_bounds(&mesh.vertices);
    let uvs = compute_planar_uvs(&mesh.vertices);
    let normals = scan_geom::recompute_normals(&mesh.vertices, &mesh.indices);
    store.meshes.insert(
        mesh_id,
        Arc::new(MeshBuffer {
            positions: mesh.vertices,
            normals,
            colors_rgba: vec![[204, 218, 234, 255]; vcount],
            uvs,
            indices: mesh.indices,
            quad_indices: None,
            deviation_mm: None,
            revision: 1,
        }),
    );
    state.scene.push(SceneNode {
        id: mesh_id,
        name: format!("TSDF {} · {label}", mesh_id.0),
        kind: SceneNodeKind::Mesh,
        visible: true,
        locked: false,
        vertex_count: vcount,
        triangle_count: tcount,
        bounds_mm,
        transform: identity_mat4(),
    });
    store.iteration_seq = next_iteration;
    store.iterations.insert(
        mesh_id,
        vec![ProjectIteration {
            id: next_iteration,
            created_us: scan_driver::monotonic_us(),
            algorithm: format!("measured-tsdf/1:{algorithm}"),
            calibration_ref: format!(
                "Derived input; Raw bytes={} CRC32={:08x}",
                reference.size_bytes, reference.crc32
            ),
            source_raw: Some(raw_path),
            goals: [0.0; 8],
            vertex_count: vcount_disk,
            face_count: tcount_disk,
            // Legacy project records require finite fields. This algorithm has
            // no deviation report; these placeholders are not physical metrics.
            deviation_rms_mm: 0.0,
            edge_dihedral_deg: 0.0,
            detail: None,
        }],
    );
    state.active_node = Some(mesh_id);
    state.voxel_preview = Some(VoxelPreview {
        replay_frames,
        method,
        effective_mm,
        rejected,
        project_epoch,
        node: mesh_id,
        cells: cells.into(),
    });
    state.selected_archived_variant = None;
    state.archived_variant_show = None;
    state.selected_archive_detail = None;
    events.push(BackendEvent::NodeCreated(mesh_id));
    store.push_undo(before, state);
    push_log(
        state,
        events,
        LogLevel::Info,
        format!("Measured TSDF: {label}, {tcount} triangles"),
    );
    Ok(())
}
