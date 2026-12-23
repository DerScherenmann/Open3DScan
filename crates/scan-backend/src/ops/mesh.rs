//! Surface reconstruction, hole filling, Taubin smoothing, QEM decimation, and UV generation.
//!
//! Heavy operations (fuse, smooth, decimate) are split into pure compute functions that
//! run on a background job thread with cancellation + progress reporting (see
//! `crate::mesh_job`) and an apply step that mutates the scene. The sync path in
//! [`handle_mesh_cmd`] runs the same compute functions inline, so every backend keeps
//! identical semantics. Hole filling and UV generation stay synchronous (bounded, fast).

use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use std::sync::Arc;

use scan_api::{
    AppStateSnapshot, BackendEvent, DecimateParams, LogLevel, MeshBuffer, MeshCmd, MeshParams,
    PointCloudBuffer, SceneNode, SceneNodeKind, ShadingMode,
};
use scan_slam::{Pose3, TsdfVolume, multiscan};

use super::{SceneStore, compute_bounds, compute_planar_uvs, identity_mat4, push_log};

/// Shared cancellation flag for a running job (`true` = abort).
pub type CancelFlag = Arc<AtomicBool>;
/// 0..=100 percent progress reporter; `255` means indeterminate.
pub type ProgressFlag = Arc<AtomicU8>;

/// No-op flag pair for synchronous callers.
pub fn sync_flags() -> (CancelFlag, ProgressFlag) {
    (
        Arc::new(AtomicBool::new(false)),
        Arc::new(AtomicU8::new(255)),
    )
}

fn cancelled(cancel: &CancelFlag) -> bool {
    cancel.load(Ordering::Relaxed)
}

/// Result of a completed mesh job computation, ready to apply to the scene.
#[derive(Debug)]
pub enum MeshJobOutcome {
    /// New mesh node produced by TSDF fusion. Node id (and therefore the display
    /// name) is assigned when the outcome is applied.
    FuseCreated {
        mesh: MeshBuffer,
        resolution_mm: f32,
        bounds_mm: [[f32; 3]; 2],
        log: String,
    },
    /// Replacement of an existing mesh buffer (smooth / decimate).
    MeshReplaced {
        target: scan_api::SceneNodeId,
        mesh: MeshBuffer,
        log: String,
    },
}

/// Why a job computation stopped: user cancellation vs. real failure.
#[derive(Debug)]
pub enum MeshJobError {
    Cancelled,
    Failed(String),
}

/// TSDF fuse + extract a point cloud into a mesh (cancellable, progress 0..=100).
pub fn fuse_and_mesh_compute(
    cloud: &PointCloudBuffer,
    params: &MeshParams,
    cancel: &CancelFlag,
    progress: &ProgressFlag,
) -> Result<MeshJobOutcome, MeshJobError> {
    if cloud.positions.is_empty() {
        return Err(MeshJobError::Failed(
            "Cannot mesh an empty point cloud".into(),
        ));
    }
    progress.store(2, Ordering::Relaxed);
    let pts64: Vec<[f64; 3]> = cloud
        .positions
        .iter()
        .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
        .collect();
    progress.store(6, Ordering::Relaxed);
    if cancelled(cancel) {
        return Err(MeshJobError::Cancelled);
    }
    let nrms64: Vec<[f64; 3]> = if cloud.normals.len() == cloud.positions.len() {
        cloud
            .normals
            .iter()
            .map(|n| [n[0] as f64, n[1] as f64, n[2] as f64])
            .collect()
    } else {
        progress.store(8, Ordering::Relaxed);
        let nrms = multiscan::estimate_normals(&pts64, (params.resolution_mm * 3.0).max(2.0) as f64);
        progress.store(14, Ordering::Relaxed);
        if cancelled(cancel) {
            return Err(MeshJobError::Cancelled);
        }
        nrms
    };
    let cols: Vec<[u8; 3]> = cloud
        .colors_rgba
        .iter()
        .map(|c| [c[0], c[1], c[2]])
        .collect();

    let voxel_mm = params.resolution_mm.clamp(1.0, 12.0);
    let mut tsdf = TsdfVolume::new(voxel_mm);
    let total = pts64.len().max(1);
    let integrate_color = if cols.len() == pts64.len() {
        Some(cols.as_slice())
    } else {
        None
    };
    let done = tsdf.integrate_points_with_progress(
        &pts64,
        &nrms64,
        integrate_color,
        &Pose3::identity(),
        &mut |idx| {
            progress.store(
                (15.0 + 60.0 * idx as f64 / total as f64) as u8,
                Ordering::Relaxed,
            );
            !cancel.load(Ordering::Relaxed)
        },
    );
    if !done {
        return Err(MeshJobError::Cancelled);
    }
    progress.store(78, Ordering::Relaxed);
    if cancelled(cancel) {
        return Err(MeshJobError::Cancelled);
    }
    let extracted = tsdf.extract_mesh(0.5);
    if extracted.indices.is_empty() {
        return Err(MeshJobError::Failed(format!(
            "TSDF Surface Nets produced 0 triangles at {voxel_mm:.2} mm voxel size — try coarser resolution"
        )));
    }
    progress.store(84, Ordering::Relaxed);
    if cancelled(cancel) {
        return Err(MeshJobError::Cancelled);
    }
    let normals = scan_geom::recompute_normals(&extracted.vertices, &extracted.indices);
    let colors_rgba: Vec<[u8; 4]> = extracted
        .colors
        .into_iter()
        .map(|c| [c[0], c[1], c[2], 255])
        .collect();
    let uvs = compute_planar_uvs(&extracted.vertices);
    let bounds = compute_bounds(&extracted.vertices);
    let vcount = extracted.vertices.len();
    let tcount = extracted.indices.len();
    progress.store(96, Ordering::Relaxed);
    Ok(MeshJobOutcome::FuseCreated {
        mesh: MeshBuffer {
            positions: extracted.vertices,
            normals,
            colors_rgba,
            uvs,
            indices: extracted.indices,
            deviation_mm: None,
            revision: 1,
        },
        resolution_mm: params.resolution_mm,
        bounds_mm: bounds,
        log: format!(
            "Fused TSDF mesh: {vcount} verts, {tcount} tris ({voxel_mm:.2} mm)"
        ),
    })
}

/// Taubin smooth a mesh copy (cancellable between stages).
pub fn smooth_mesh_compute(
    target: scan_api::SceneNodeId,
    mesh: &MeshBuffer,
    iterations: u32,
    lambda: f32,
    cancel: &CancelFlag,
    progress: &ProgressFlag,
) -> Result<MeshJobOutcome, MeshJobError> {
    progress.store(5, Ordering::Relaxed);
    if cancelled(cancel) {
        return Err(MeshJobError::Cancelled);
    }
    let mu = -(lambda + 0.03);
    let mut positions = mesh.positions.clone();
    let indices = mesh.indices.clone();
    scan_geom::taubin_smooth(&mut positions, &indices, iterations, lambda, mu);
    progress.store(75, Ordering::Relaxed);
    if cancelled(cancel) {
        return Err(MeshJobError::Cancelled);
    }
    let normals = scan_geom::recompute_normals(&positions, &indices);
    let mut colors_rgba = mesh.colors_rgba.clone();
    if !colors_rgba.is_empty() && colors_rgba.len() < positions.len() {
        colors_rgba.resize(positions.len(), [204, 218, 234, 255]);
    }
    let mesh = MeshBuffer {
        positions,
        normals,
        colors_rgba,
        uvs: mesh.uvs.clone(),
        indices,
        deviation_mm: mesh.deviation_mm.clone(),
        revision: mesh.revision + 1,
    };
    progress.store(95, Ordering::Relaxed);
    Ok(MeshJobOutcome::MeshReplaced {
        target,
        mesh,
        log: format!(
            "Taubin smoothed mesh ({iterations} iters, λ={lambda:.2})"
        ),
    })
}

/// QEM decimate a mesh copy (cancellable between stages).
pub fn decimate_mesh_compute(
    target: scan_api::SceneNodeId,
    mesh: &MeshBuffer,
    params: &DecimateParams,
    cancel: &CancelFlag,
    progress: &ProgressFlag,
) -> Result<MeshJobOutcome, MeshJobError> {
    progress.store(5, Ordering::Relaxed);
    if cancelled(cancel) {
        return Err(MeshJobError::Cancelled);
    }
    let before = mesh.indices.len();
    let (new_v, new_i) =
        scan_geom::decimate_qem(&mesh.positions, &mesh.indices, params.keep_ratio);
    progress.store(75, Ordering::Relaxed);
    if cancelled(cancel) {
        return Err(MeshJobError::Cancelled);
    }
    let normals = scan_geom::recompute_normals(&new_v, &new_i);
    let uvs = compute_planar_uvs(&new_v);
    let mesh = MeshBuffer {
        positions: new_v,
        normals,
        colors_rgba: Vec::new(),
        uvs,
        indices: new_i,
        deviation_mm: None,
        revision: mesh.revision + 1,
    };
    let tcount = mesh.indices.len();
    progress.store(95, Ordering::Relaxed);
    Ok(MeshJobOutcome::MeshReplaced {
        target,
        mesh,
        log: format!("QEM decimated mesh: {before} -> {tcount} tris"),
    })
}

/// Apply a finished job outcome to the scene (worker thread only).
pub fn apply_mesh_job(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    outcome: MeshJobOutcome,
) {
    match outcome {
        MeshJobOutcome::FuseCreated {
            mesh,
            resolution_mm,
            bounds_mm,
            log,
        } => {
            let mesh_id = store.alloc_id();
            let name = format!("Mesh_{} ({resolution_mm:.2}mm)", mesh_id.0);
            let vcount = mesh.positions.len();
            let tcount = mesh.indices.len();
            store.meshes.insert(mesh_id, Arc::new(mesh));
            state.scene.push(SceneNode {
                id: mesh_id,
                name,
                kind: SceneNodeKind::Mesh,
                visible: true,
                locked: false,
                vertex_count: vcount,
                triangle_count: tcount,
                bounds_mm,
                transform: identity_mat4(),
            });
            state.active_node = Some(mesh_id);
            events.push(BackendEvent::NodeCreated(mesh_id));
            push_log(state, events, LogLevel::Info, log);
        }
        MeshJobOutcome::MeshReplaced { target, mesh, log } => {
            let vcount = mesh.positions.len();
            let tcount = mesh.indices.len();
            store.meshes.insert(target, Arc::new(mesh));
            if let Some(n) = state.scene
                .iter_mut()
                .find(|n| n.id == target)
            {
                n.vertex_count = vcount;
                n.triangle_count = tcount;
            }
            events.push(BackendEvent::NodeUpdated(target));
            push_log(state, events, LogLevel::Info, log);
        }
    }
}

pub fn handle_mesh_cmd(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    cmd: MeshCmd,
) -> Result<(), String> {
    match cmd {
        MeshCmd::FuseAndMesh { source, params } => {
            let Some(cloud) = store.clouds.get(&source).cloned() else {
                return Err("Source node is not a point cloud".into());
            };
            let (cancel, progress) = sync_flags();
            let outcome = fuse_and_mesh_compute(&cloud, &params, &cancel, &progress)
                .map_err(|e| match e {
                    MeshJobError::Cancelled => "Mesh job cancelled".to_string(),
                    MeshJobError::Failed(msg) => msg,
                })?;
            apply_mesh_job(store, state, events, outcome);
        }
        MeshCmd::SmoothMesh {
            target,
            iterations,
            lambda,
        } => {
            let Some(mesh) = store.meshes.get(&target).cloned() else {
                return Err("Target node is not a mesh".into());
            };
            let (cancel, progress) = sync_flags();
            let outcome = smooth_mesh_compute(target, &mesh, iterations, lambda, &cancel, &progress)
                .map_err(|e| match e {
                    MeshJobError::Cancelled => "Mesh job cancelled".to_string(),
                    MeshJobError::Failed(msg) => msg,
                })?;
            apply_mesh_job(store, state, events, outcome);
        }
        MeshCmd::DecimateMesh { target, params } => {
            let Some(mesh) = store.meshes.get(&target).cloned() else {
                return Err("Target node is not a mesh".into());
            };
            let (cancel, progress) = sync_flags();
            let outcome =
                decimate_mesh_compute(target, &mesh, &params, &cancel, &progress).map_err(|e| {
                    match e {
                        MeshJobError::Cancelled => "Mesh job cancelled".to_string(),
                        MeshJobError::Failed(msg) => msg,
                    }
                })?;
            apply_mesh_job(store, state, events, outcome);
        }
        MeshCmd::FillHoles { target, params } => {
            let Some(mesh_arc) = store.meshes.get_mut(&target) else {
                return Err("Target node is not a mesh".into());
            };
            let mesh = Arc::make_mut(mesh_arc);
            let added = scan_geom::fill_holes(
                &mut mesh.positions,
                &mut mesh.indices,
                params.max_perimeter_mm,
            );
            mesh.normals = scan_geom::recompute_normals(&mesh.positions, &mesh.indices);
            if !mesh.colors_rgba.is_empty() && mesh.colors_rgba.len() < mesh.positions.len() {
                mesh.colors_rgba
                    .resize(mesh.positions.len(), [204, 218, 234, 255]);
            }
            mesh.uvs = compute_planar_uvs(&mesh.positions);
            mesh.revision += 1;
            if let Some(n) = state.scene.iter_mut().find(|n| n.id == target) {
                n.vertex_count = mesh.positions.len();
                n.triangle_count = mesh.indices.len();
            }
            events.push(BackendEvent::NodeUpdated(target));
            push_log(
                state,
                events,
                LogLevel::Info,
                format!("Filled boundary holes (+{added} triangles)"),
            );
        }
        MeshCmd::ComputeTexture { target } => {
            let Some(mesh_arc) = store.meshes.get_mut(&target) else {
                return Err("Target node is not a mesh".into());
            };
            let mesh = Arc::make_mut(mesh_arc);
            mesh.uvs = compute_planar_uvs(&mesh.positions);
            mesh.revision += 1;
            state.shading_mode = ShadingMode::Textured;
            events.push(BackendEvent::NodeUpdated(target));
            push_log(
                state,
                events,
                LogLevel::Info,
                "Computed UV coordinates on mesh",
            );
        }
        MeshCmd::CancelJob => {
            return Err("No background job to cancel".into());
        }
    }
    Ok(())
}