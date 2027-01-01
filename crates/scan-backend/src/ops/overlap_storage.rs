//! Quality-copy history in the checksummed project trailer. No geometry duplication.
use super::{AppStateSnapshot, SceneNodeId, SceneStore};
use scan_api::OverlapMap;
use scan_io::project::{ProjectNode, ProjectNodeKind};
use std::{collections::HashSet, sync::Arc};

const MAGIC: &[u8] = b"RAPTQM01";
const LOCAL: &[u8] = b"RAPTQM02";
type Stroke = (bool, f32, Vec<([f32; 3], [f32; 3])>);
type Region = (f32, Vec<Stroke>);
const MAX_SEAM_BYTES: usize = 32 * 1024 * 1024;
type Header = (u64, u64, f32, [usize; 3], bool);

pub(super) fn append(
    records: &mut Vec<Arc<[u8]>>,
    state: &AppStateSnapshot,
    store: &SceneStore,
) -> Result<(), String> {
    for m in &state.overlap_maps {
        if m.epoch != state.project_epoch
            || !store
                .meshes
                .get(&m.node)
                .is_some_and(|mesh| m.matches(m.node, mesh))
        {
            continue;
        }
        let replay = m.replayable
            && store
                .clouds
                .get(&m.source)
                .is_some_and(|c| c.revision == m.source_revision);
        let header: Header = (m.node.0, m.source.0, m.tolerance_mm, m.counts, replay);
        let mut bytes = if m.seam.is_some() { LOCAL } else { MAGIC }.to_vec();
        serde_json::to_writer(&mut bytes, &header).map_err(|e| e.to_string())?;
        bytes.push(b'\n');
        if let Some(rule) = &m.seam {
            if !rule.valid() {
                return Err("Invalid local seam".into());
            }
            let strokes: Vec<_> = rule
                .strokes
                .iter()
                .map(|s| (s.erase, s.radius_mm, &s.samples))
                .collect();
            let start = bytes.len();
            serde_json::to_writer(&mut bytes, &(rule.tolerance_mm, strokes))
                .map_err(|e| e.to_string())?;
            if bytes.len() - start > MAX_SEAM_BYTES {
                return Err("Local seam too large".into());
            }
            bytes.push(b'\n');
        }
        for chunk in m.classes.chunks(4) {
            let mut word = 0;
            for (i, &v) in chunk.iter().enumerate() {
                if v > 3 {
                    return Err("Invalid overlap decision".into());
                }
                word |= v << (2 * i);
            }
            bytes.push(word);
        }
        records.push(bytes.into());
    }
    Ok(())
}

pub(super) fn take(
    records: &mut Vec<Arc<[u8]>>,
    nodes: &[ProjectNode],
) -> Result<Vec<OverlapMap>, String> {
    let mut maps = vec![];
    let mut seen = HashSet::new();
    for record in records.iter() {
        let local = record.starts_with(LOCAL);
        let Some(data) = record.strip_prefix(if local { LOCAL } else { MAGIC }) else {
            continue;
        };
        let split = data
            .iter()
            .take(256)
            .position(|&b| b == b'\n')
            .ok_or("Missing overlap header")?;
        let (id, source, tolerance_mm, counts, replayable): Header =
            serde_json::from_slice(&data[..split]).map_err(|e| e.to_string())?;
        let n = nodes
            .iter()
            .find(|n| n.id == id && n.kind == ProjectNodeKind::Mesh)
            .ok_or("Missing overlap mesh")?
            .positions
            .len();
        let mut packed = &data[split + 1..];
        let seam = if local {
            let end = packed
                .iter()
                .take(MAX_SEAM_BYTES + 1)
                .position(|&b| b == b'\n')
                .ok_or("Missing seam payload")?;
            let (limit, strokes): Region =
                serde_json::from_slice(&packed[..end]).map_err(|e| e.to_string())?;
            let rule = scan_api::SeamRule {
                tolerance_mm: limit,
                strokes: strokes
                    .into_iter()
                    .map(|(erase, radius_mm, samples)| scan_api::PaintStroke {
                        erase,
                        radius_mm,
                        samples,
                    })
                    .collect(),
            };
            if !rule.valid() {
                return Err("Invalid local seam".into());
            }
            packed = &packed[end + 1..];
            Some(Arc::new(rule))
        } else {
            None
        };
        if !seen.insert(id)
            || n == 0
            || id == source
            || !(0.02..=2.).contains(&tolerance_mm)
            || packed.len() != n.div_ceil(4)
            || (n % 4 != 0 && packed[packed.len() - 1] >> (2 * (n % 4)) != 0)
            || (counts[0] == 0 && counts[1] == 0)
        {
            return Err("Invalid overlap record".into());
        }
        maps.push(OverlapMap {
            seam,
            node: SceneNodeId(id),
            source: SceneNodeId(source),
            replayable,
            tolerance_mm,
            counts,
            classes: (0..n)
                .map(|i| (packed[i / 4] >> (2 * (i % 4))) & 3)
                .collect(),
            source_revision: 0,
            revision: 0,
            epoch: 0,
            mesh: Default::default(),
        });
    }
    records.retain(|r| !r.starts_with(MAGIC) && !r.starts_with(LOCAL));
    Ok(maps)
}

// Snapshot capture filters stale buffers. Disk undo may materialize a fresh Arc.
pub(super) fn restore(
    store: &SceneStore,
    state: &mut AppStateSnapshot,
    mut maps: Vec<OverlapMap>,
    loaded: bool,
) {
    maps.retain_mut(|map| {
        let Some(mesh) = store.meshes.get(&map.node) else {
            return false;
        };
        if mesh.positions.len() != map.classes.len() || (!loaded && map.revision != mesh.revision) {
            return false;
        }
        map.mesh = Arc::downgrade(mesh);
        map.revision = mesh.revision;
        map.epoch = state.project_epoch;
        if let Some(cloud) = store.clouds.get(&map.source) {
            if loaded {
                map.source_revision = cloud.revision;
            }
        } else {
            map.replayable = false;
        }
        true
    });
    state.overlap_maps = maps;
}
