//! Non-destructive scan sources. Support stays in fusion coordinates; owners
//! identify the displayed (possibly voxel-averaged) point that controls deletion.
use super::*;
use scan_slam::{TsdfMesh, TsdfVolume};
use std::collections::HashSet;
use std::sync::Mutex;
mod persistence;
pub(crate) use persistence::{decode_sources, encode_sources, freeze_sources};
pub(super) use persistence::{read_original_sources, write_original_sources};

#[derive(Clone)]
pub(crate) struct TsdfSource {
    pub origin: SceneNodeId,
    pub volume: Arc<Mutex<TsdfVolume>>,
    pub pose: Pose3,
    pub support: Vec<[f32; 3]>,
    pub owners: Vec<[f32; 3]>,
    pub original: bool,
    pub smoothing: Option<Smoothing>,
}

/// Immutable per-field history; IDs are historical, not live scene links.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Smoothing {
    pub source: SceneNodeId,
    pub revision: u64,
    pub parent_origin: SceneNodeId,
    pub input_sha256: [u8; 32],
    pub recipe: scan_api::FusionRecipe,
}

pub(crate) fn point_key(p: [f32; 3]) -> [u32; 3] {
    p.map(|x| if x == 0.0 { 0 } else { x.to_bits() })
}
pub(crate) fn voxel_key(p: [f32; 3], voxel: f32) -> [i32; 3] {
    p.map(|v| (f64::from(v) / f64::from(voxel)).floor() as i32)
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum ArchiveInput {
    Original,
    Smoothed,
    Mixed,
}

impl ArchiveInput {
    pub(super) fn classify(fields: &[TsdfSource]) -> Option<Self> {
        if fields.is_empty() || fields.iter().any(|f| !f.original && f.smoothing.is_none()) {
            None
        } else if fields.iter().all(|f| f.original) {
            Some(Self::Original)
        } else if fields.iter().all(|f| f.smoothing.is_some()) {
            Some(Self::Smoothed)
        } else {
            Some(Self::Mixed)
        }
    }

    pub(super) fn algorithm(self) -> &'static str {
        match self {
            Self::Original => "goal-mesh-retained/1",
            Self::Smoothed => "goal-mesh-smoothed/1",
            Self::Mixed => "goal-mesh-retained-smoothed/1",
        }
    }
}

impl SceneStore {
    /// A mixed import or legacy field must not inherit another field's history.
    pub(crate) fn is_smoothed(&self, id: SceneNodeId) -> bool {
        self.merged_sources.get(&id).is_some_and(|fields| {
            ArchiveInput::classify(fields) == Some(ArchiveInput::Smoothed)
        })
    }

    pub(crate) fn sources_for(&self, id: SceneNodeId) -> Vec<TsdfSource> {
        if let Some(sources) = self.merged_sources.get(&id) {
            return sources.as_ref().clone();
        }
        let Some(volume) = self.volumes.get(&id) else {
            return Vec::new();
        };
        let pose = self.volume_poses.get(&id).copied().unwrap_or_default();
        let owners = self
            .clouds
            .get(&id)
            .map(|c| c.positions.clone())
            .unwrap_or_default();
        let support = owners
            .iter()
            .map(|p| {
                pose.inverse()
                    .transform_point(p.map(f64::from))
                    .map(|v| v as f32)
            })
            .collect();
        vec![TsdfSource {
            origin: id,
            volume: volume.clone(),
            pose,
            support,
            owners,
            original: true,
            smoothing: None,
        }]
    }

    pub(crate) fn shared_sources(&self, id: SceneNodeId) -> Arc<Vec<TsdfSource>> {
        self.merged_sources
            .get(&id)
            .cloned()
            .unwrap_or_else(|| Arc::new(self.sources_for(id)))
    }
}

/// A direct binding can distinguish coincident points by index. Merged scans
/// instead map many observations to each voxel-averaged display point.
pub(super) fn subset_bindings(
    sources: &[TsdfSource],
    before: &[[f32; 3]],
    keep: &[usize],
    positions: &[[f32; 3]],
) -> Vec<TsdfSource> {
    let direct = sources.len() == 1 && sources[0].owners == before;
    let keys = (!direct).then(|| {
        positions
            .iter()
            .copied()
            .map(point_key)
            .collect::<HashSet<_>>()
    });
    sources
        .iter()
        .map(|s| {
            let (support, owners) = if let Some(keys) = &keys {
                s.support
                    .iter()
                    .copied()
                    .zip(s.owners.iter().copied())
                    .filter(|(_, owner)| keys.contains(&point_key(*owner)))
                    .unzip()
            } else {
                (
                    keep.iter().map(|&i| s.support[i]).collect(),
                    positions.to_vec(),
                )
            };
            TsdfSource {
                origin: s.origin,
                volume: s.volume.clone(),
                pose: s.pose,
                support,
                owners,
                original: s.original,
                smoothing: s.smoothing,
            }
        })
        .collect()
}

pub(crate) fn sample_sources(sources: &[TsdfSource], p: [f32; 3]) -> Option<f32> {
    // Closest observed surface, never average opposite signs across disjoint scans.
    sources
        .iter()
        .filter_map(|s| {
            s.volume
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .sample_world_signed_mm(s.pose.inverse().transform_point(p.map(f64::from)))
        })
        .min_by(|a, b| a.abs().total_cmp(&b.abs()))
}

pub(crate) fn extract_sources(
    sources: &[TsdfSource],
    goals: &scan_api::MeshGoals,
    topology: scan_slam::MeshTopology,
    method: Option<scan_api::ReconstructionMethod>,
) -> (TsdfMesh, f32) {
    // Lock each original once: nested merges can reference the same Arc twice.
    let mut volumes = Vec::new();
    let mut lookup = HashMap::new();
    for s in sources {
        let key = Arc::as_ptr(&s.volume) as usize;
        if let std::collections::hash_map::Entry::Vacant(slot) = lookup.entry(key) {
            slot.insert(volumes.len());
            volumes.push(&s.volume);
        }
    }
    let guards: Vec<_> = volumes
        .iter()
        .map(|v| v.lock().unwrap_or_else(|e| e.into_inner()))
        .collect();
    let voxel = guards
        .iter()
        .map(|v| v.voxel_size_mm)
        .fold(f32::INFINITY, f32::min);
    let active: Vec<_> = sources.iter().filter(|s| !s.support.is_empty()).collect();
    if active.is_empty() {
        return (TsdfMesh::default(), voxel);
    }
    let masks: Vec<_> = active
        .iter()
        .map(|s| {
            let v = &guards[lookup[&(Arc::as_ptr(&s.volume) as usize)]];
            v.build_edit_mask(&s.support, (v.voxel_size_mm * 1.6).max(0.4))
        })
        .collect();
    let refs: Vec<_> = active
        .iter()
        .zip(&masks)
        .map(|(s, m)| {
            (
                &*guards[lookup[&(Arc::as_ptr(&s.volume) as usize)]],
                s.pose,
                Some(m),
            )
        })
        .collect();
    let recipe = scan_api::derive_mesh_recipe(goals, voxel);
    let method = match method.unwrap_or(recipe.method) {
        scan_api::ReconstructionMethod::SurfaceNets => scan_slam::SurfaceMethod::SurfaceNets,
        scan_api::ReconstructionMethod::DualContouring => scan_slam::SurfaceMethod::DualContouring,
    };
    let options = scan_slam::ExtractOptions {
        min_weight: recipe.min_weight,
        min_obs_frames: recipe.min_obs_frames,
        min_component_faces: 24,
        topology,
        method,
        edit_mask: None,
    };
    let mut out = if refs.len() == 1 {
        // Single source remains exact: no numerical resampling or loss of detail.
        let (volume, pose, mask) = refs[0];
        let mut mesh = volume.extract_mesh_opts(&scan_slam::ExtractOptions {
            edit_mask: mask,
            ..options
        });
        for p in &mut mesh.vertices {
            *p = pose.transform_point(p.map(f64::from)).map(|v| v as f32);
        }
        for n in &mut mesh.normals {
            *n = pose.transform_normal(n.map(f64::from)).map(|v| v as f32);
        }
        mesh
    } else {
        // One derived extraction grid from original signed fields, NOT extracted
        // cloud points or concatenated overlapping sheets. Originals stay intact.
        TsdfVolume::resample_sources(&refs, voxel).extract_mesh_opts(&options)
    };
    weld_coincident(&mut out);
    (out, voxel)
}

pub(super) fn weld_coincident(mesh: &mut TsdfMesh) {
    let mut vertices = HashMap::new();
    let mut remap = Vec::with_capacity(mesh.vertices.len());
    for (i, p) in mesh.vertices.iter().copied().enumerate() {
        let key = p.map(|x| (f64::from(x) * 100_000.0).round() as i64);
        let old = *vertices.entry(key).or_insert(i as u32);
        remap.push(old);
    }
    let mut faces = HashSet::new();
    mesh.indices.retain_mut(|f| {
        *f = f.map(|i| remap[i as usize]);
        let mut key = *f;
        key.sort_unstable();
        key[0] != key[1] && key[1] != key[2] && faces.insert(key)
    });
    let mut quads = HashSet::new();
    mesh.quads.retain_mut(|f| {
        *f = f.map(|i| remap[i as usize]);
        let mut key = *f;
        key.sort_unstable();
        key.windows(2).all(|p| p[0] != p[1]) && quads.insert(key)
    });
    compact_vertices(mesh, &mut remap);
}

pub(super) fn compact_vertices(mesh: &mut TsdfMesh, remap: &mut [u32]) {
    let mut used = vec![false; mesh.vertices.len()];
    for i in mesh
        .indices
        .iter()
        .flatten()
        .chain(mesh.quads.iter().flatten())
    {
        used[*i as usize] = true;
    }
    let mut next = 0;
    for (i, keep) in used.iter().enumerate() {
        remap[i] = next;
        if *keep {
            next += 1;
        }
    }
    fn compact<T>(values: &mut Vec<T>, used: &[bool]) {
        let mut i = 0;
        values.retain(|_| {
            let keep = used[i];
            i += 1;
            keep
        });
    }
    compact(&mut mesh.vertices, &used);
    compact(&mut mesh.normals, &used);
    compact(&mut mesh.colors, &used);
    compact(&mut mesh.quality, &used);
    compact(&mut mesh.stats, &used);
    for f in &mut mesh.indices {
        *f = f.map(|i| remap[i as usize]);
    }
    for f in &mut mesh.quads {
        *f = f.map(|i| remap[i as usize]);
    }
}
