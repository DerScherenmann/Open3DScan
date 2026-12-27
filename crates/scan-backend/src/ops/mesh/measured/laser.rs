//! Explicit v3 opt-in. The external table is evaluated data, never executable code.
use super::*;
use crate::ops::derived_fusion::laser::*;
use scan_api::SceneNodeId;
use sha2::{Digest, Sha256};
use std::{collections::HashMap, io::Read};

type Row = (u32, i64, u32, [f64; 3], f32, u64);
type Table = (String, [u8; 32], [u8; 32], [u8; 32], String, Vec<Row>);
fn lookup(raw: &Path, s: &Source) -> Result<(String, HashMap<ObservationId, Measurement>), String> {
    let path = raw.with_extension("laser-model");
    const LIMIT: u64 = 64 << 20;
    if !path
        .symlink_metadata()
        .is_ok_and(|m| m.is_file() && m.len() <= LIMIT)
    {
        return Err(".laser-model fehlt oder zu groß / missing or oversized .laser-model".into());
    }
    let mut bytes = Vec::new();
    std::fs::File::open(path)
        .and_then(|f| f.take(LIMIT + 1).read_to_end(&mut bytes))
        .map_err(|e| e.to_string())?;
    if bytes.len() as u64 > LIMIT {
        return Err(".laser-model > 64 MiB".into());
    }
    let (version, r, d, c, id, rows): Table =
        serde_json::from_slice(&bytes).map_err(|e| format!(".laser-model: {e}"))?;
    if version != "laser-model/1"
        || r != s.raw_sha256
        || d != s.derived_sha256
        || c != s.calibration_sha256
        || id.trim().is_empty()
        || id.len() > 128
        || id.chars().any(char::is_control)
    {
        return Err(".laser-model: Bindung ungültig / invalid binding".into());
    }
    let mut map = HashMap::new();
    for (ir1_seq, timestamp_us, point_index, normal, sigma_mm, support_group) in rows {
        let key = ObservationId {
            derived_sha256: d,
            ir1_seq,
            timestamp_us,
            point_index,
        };
        if map
            .insert(
                key,
                Measurement {
                    id: key,
                    normal,
                    sigma_mm,
                    support_group,
                },
            )
            .is_some()
        {
            return Err(".laser-model: doppelte ID / duplicate ID".into());
        }
    }
    Ok((id, map))
}

pub(super) enum Input {
    Fixed(TsdfVolume, Option<u64>, Option<Vec<u8>>),
    Weighted(Branch, Vec<u8>),
}
fn counts(run: &LaserResult) -> scan_api::ReplayFrames {
    scan_api::ReplayFrames {
        used: run.frames,
        untracked: run.untracked,
        correlated: run.correlated,
    }
}
pub(super) fn prepare(
    store: &SceneStore,
    state: &AppStateSnapshot,
    raw: &Path,
    derived: &Path,
    mode: ResolutionMode,
    method: ReplayMethod,
) -> Result<(Input, scan_api::ReplayFrames), String> {
    let (voxel, grid) = match mode {
        ResolutionMode::Fixed { voxel_mm } => (voxel_mm, BranchGrid::Fixed),
        ResolutionMode::Adaptive { min_mm, max_mm } => {
            if matches!(method, ReplayMethod::Ray | ReplayMethod::Surface) {
                return Err("Baseline: nur festes Raster / fixed grid only".into());
            }
            (
                AdaptiveRange { min_mm, max_mm }.two_level_mm()?.1,
                BranchGrid::Adaptive {
                    min_mm,
                    budget: SAMPLE_BUDGET,
                },
            )
        }
    };
    let mut replay = LaserReplay::open(raw, derived).map_err(|e| format!("Laser v3: {e}"))?;
    if method == ReplayMethod::Ray {
        let run = replay.fuse(voxel, LaserMode::UniformRay)?;
        let frames = counts(&run);
        return Ok((Input::Fixed(run.volume, None, None), frames));
    }
    let (id, values) = lookup(raw, replay.source())?;
    let evaluate = |o: &Observation| values.get(&o.id).copied();
    let model = CalibrationModel {
        source: replay.source().clone(),
        validation_id: &id,
        evaluate: &evaluate,
    };
    if method == ReplayMethod::Surface {
        let run = replay.fuse(voxel, LaserMode::UniformSurface(&model))?;
        let frames = counts(&run);
        return Ok((
            Input::Fixed(run.volume, Some(run.splats.rejected), None),
            frames,
        ));
    }
    let policy = scan_slam::FusionWeighting {
        mode: scan_slam::WeightingMode::Huber { delta_mm: 0.1 },
        sigma_ref_mm: 0.05,
        sigma_floor_mm2: 0.0001,
    };
    let (mut branch, run) = Branch::load_reported(&mut replay, &model, policy, voxel)?;
    let frames = counts(&run);
    if let ReplayMethod::Restore(owner) = method {
        if state.active_node != Some(owner) || !store.meshes.contains_key(&owner) {
            return Err("Originalergebnis auswählen / Select original result".into());
        }
        let bytes = store
            .branch_recipes
            .iter()
            .find(|r| {
                let binding = format!("measured-tsdf/1:huber:{:x}", Sha256::digest(r));
                store
                    .iterations
                    .get(&owner)
                    .is_some_and(|it| it.iter().any(|i| i.algorithm == binding))
            })
            .ok_or("Kein gebundenes Rezept / No bound recipe")?;
        let (restored, saved) = branch.restore_result(owner, bytes, SAMPLE_BUDGET)?;
        if saved != grid {
            return Err("Abweichendes Raster / Grid mismatch".into());
        }
        branch = restored;
    }
    let bytes = branch.result_recipe(SceneNodeId(store.next_id), grid)?;
    if store.branch_recipes.len() >= 4096
        || 16
            + bytes.len()
            + store
                .branch_recipes
                .iter()
                .map(|b| b.len() + 4)
                .sum::<usize>()
            > scan_io::project::MAX_CYLINDER_BYTES
    {
        return Err("Rezept zu groß / Recipe exceeds archive limit".into());
    }
    // Reuse the validated fixed pass unless a restored mask/pose requires reintegration.
    if method == ReplayMethod::Huber && grid == BranchGrid::Fixed {
        return Ok((
            Input::Fixed(run.volume, Some(run.splats.rejected), Some(bytes)),
            frames,
        ));
    }
    Ok((Input::Weighted(branch, bytes), frames))
}
