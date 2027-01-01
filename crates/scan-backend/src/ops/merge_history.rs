//! Ordered merge dependencies. An output is always newer than its inputs.
use super::*;
use scan_api::{MergeRecipe, ScanSessionState};
use scan_io::project::{ProjectNode, ProjectNodeKind};
use std::collections::HashSet;
const MAGIC: &[u8] = b"RAPTMG01";
type Record = (u64, Vec<u64>, f32, bool, bool);

pub(super) fn append(records: &mut Vec<Arc<[u8]>>, state: &AppStateSnapshot) -> Result<(), String> {
    for r in &state.merges {
        let data: Record = (
            r.target.0,
            r.sources.iter().map(|id| id.0).collect(),
            r.voxel_mm,
            r.stale,
            r.edited,
        );
        let mut bytes = MAGIC.to_vec();
        serde_json::to_writer(&mut bytes, &data).map_err(|e| e.to_string())?;
        records.push(bytes.into());
    }
    Ok(())
}

pub(super) fn take(
    records: &mut Vec<Arc<[u8]>>,
    nodes: &[ProjectNode],
) -> Result<Vec<MergeRecipe>, String> {
    let clouds: HashSet<_> = nodes
        .iter()
        .filter(|n| n.kind == ProjectNodeKind::PointCloud)
        .map(|n| n.id)
        .collect();
    let mut seen = HashSet::new();
    let mut out = vec![];
    for raw in records.iter().filter_map(|b| b.strip_prefix(MAGIC)) {
        let (target, ids, voxel_mm, stale, edited): Record =
            serde_json::from_slice(raw).map_err(|e| e.to_string())?;
        if !clouds.contains(&target)
            || !seen.insert(target)
            || ids.len() < 2
            || ids.windows(2).any(|p| p[0] >= p[1])
            || ids.iter().any(|&v| v >= target)
            || !voxel_mm.is_finite()
            || voxel_mm < 0.05
        {
            return Err("Invalid merge history".into());
        }
        out.push(MergeRecipe {
            target: SceneNodeId(target),
            revision: 0,
            stale: stale || ids.iter().any(|v| !clouds.contains(v)),
            edited,
            sources: ids.into_iter().map(SceneNodeId).collect(),
            voxel_mm,
        });
    }
    records.retain(|b| !b.starts_with(MAGIC));
    out.sort_by_key(|r| r.target.0);
    Ok(out)
}

pub(super) fn invalidate(store: &SceneStore, state: &mut AppStateSnapshot, before: &SceneSnapshot) {
    state
        .merges
        .retain(|r| store.clouds.contains_key(&r.target));
    if state.merges.is_empty() {
        return;
    }
    let roles = |records: &[Arc<[u8]>]| {
        records
            .iter()
            .filter_map(|b| marker_roles::owner(b).map(|id| (id, b.clone())))
            .collect::<HashMap<_, _>>()
    };
    let old_roles = roles(&before.branch_recipes);
    let new_roles = roles(&store.branch_recipes);
    let prior: HashMap<_, _> = before
        .merges
        .iter()
        .map(|r| (r.target, r.revision))
        .collect();
    let mut changed = HashSet::new();
    let mut checked = HashSet::new();
    for r in &state.merges {
        for &id in r.sources.iter().chain([&r.target]) {
            if !checked.insert(id) {
                continue;
            }
            if old_roles.get(&id) != new_roles.get(&id)
                || before
                    .clouds
                    .get(&id)
                    .zip(store.clouds.get(&id))
                    .is_none_or(|(a, b)| {
                        !Arc::ptr_eq(a, b)
                            && (a.positions != b.positions
                                || a.normals != b.normals
                                || a.markers != b.markers
                                || a.colors_rgba != b.colors_rgba
                                || a.quality != b.quality
                                || a.point_spacing_mm != b.point_spacing_mm)
                    })
            {
                changed.insert(id);
            }
        }
    }
    for r in &mut state.merges {
        let rev = store.clouds[&r.target].revision;
        // Merge commits bind the new revision before push_undo. Independent
        // edits still have the prior binding (marker roles need no buffer bump).
        if prior.get(&r.target) == Some(&r.revision) && changed.contains(&r.target) {
            r.edited = true;
        }
        r.revision = rev;
        if r.sources.iter().any(|id| changed.contains(id)) {
            r.stale = true;
            if state
                .rebuild_preview
                .as_ref()
                .is_some_and(|p| p.draft.source == r.target)
            {
                state.rebuild_preview = None;
            }
        }
        if r.stale {
            changed.insert(r.target);
        }
    }
}

pub(super) fn check(
    store: &SceneStore,
    state: &AppStateSnapshot,
    epoch: u64,
    recipe: &MergeRecipe,
    sources: &[(SceneNodeId, u64)],
    voxel: f32,
    variant: bool,
) -> Result<(), String> {
    let available = |id, rev| {
        store
            .clouds
            .get(&id)
            .is_some_and(|c| c.revision == rev && !c.positions.is_empty())
            && state
                .scene
                .iter()
                .any(|n| n.id == id && !n.locked && n.kind == SceneNodeKind::PointCloud)
    };
    if epoch != state.project_epoch
        || !state.merges.contains(recipe)
        || !available(recipe.target, recipe.revision)
        || state.active_job.is_some()
        || state.recording_raw
        || matches!(
            state.device.session_state,
            ScanSessionState::Scanning | ScanSessionState::Paused
        )
        || !(0.05..=scan_api::resolution::MAX_VOXEL_MM).contains(&voxel)
        || !sources
            .iter()
            .map(|p| p.0)
            .eq(recipe.sources.iter().copied())
        || sources.iter().any(|&(id, rev)| {
            !available(id, rev) || state.merges.iter().any(|r| r.target == id && r.stale)
        })
    {
        return Err("Zusammenführung oder Eingabe geändert. Quellen prüfen.".into());
    }
    if !variant {
        if recipe.edited
            || precision::protected(state, recipe.target)
            || recipe.revision == u64::MAX
            || store.timelines.contains_key(&recipe.target)
        {
            return Err("Bearbeitetes Ergebnis: Variante anlegen.".into());
        }
        store.require_editable_result(recipe.target)?;
    }
    Ok(())
}
