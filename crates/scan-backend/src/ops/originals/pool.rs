//! Project-local sharing. Runtime Arc identity, not coincident XYZ values, decides
//! lineage. Disk references name a prior full record and its checked digest.
use super::*;
use scan_io::project::{ProjectNode, ProjectNodeKind};
use sha2::{Digest, Sha256};
use std::collections::HashSet;
use std::io;

const REF: &[u8; 8] = b"SCNREF01";
const SAME: &[u8; 8] = b"SCNSAME1";
type Key = (SceneNodeId, [u8; 32]);

fn invalid() -> io::Error {
    io::Error::other("Invalid shared original reference")
}

#[derive(Default)]
pub(in crate::ops) struct PoolWriter {
    records: HashMap<*const Original, Key>,
    shared: HashSet<*const Original>,
    pub(in crate::ops) aliases: HashSet<SceneNodeId>,
}

impl PoolWriter {
    pub(in crate::ops) fn new(store: &SceneStore) -> Self {
        let mut pool = Self::default();
        let mut seen = HashSet::new();
        for original in store.originals.values() {
            let key = Arc::as_ptr(original);
            if !seen.insert(key) {
                pool.shared.insert(key);
            }
        }
        pool
    }

    pub(in crate::ops) fn encode(
        &mut self,
        store: &SceneStore,
        id: SceneNodeId,
    ) -> io::Result<Vec<u8>> {
        let original = store.originals.get(&id).filter(|o| {
            self.shared.contains(&Arc::as_ptr(o)) || store.original_to_save(id).is_some()
        });
        // Selection and preview detach the working Arc without changing any
        // persisted attributes. Only compare within the same source lineage.
        let same = original.is_some_and(|o| {
            let c = &store.clouds[&id];
            Arc::ptr_eq(&o.cloud, c)
                || (c.positions.len() == o.cloud.positions.len()
                    && c.point_spacing_mm == o.cloud.point_spacing_mm
                    && c.markers == o.cloud.markers
                    && c.positions == o.cloud.positions
                    && c.normals == o.cloud.normals
                    && c.colors_rgba == o.cloud.colors_rgba
                    && c.quality == o.cloud.quality
                    && c.deviation_mm == o.cloud.deviation_mm)
        });
        if same {
            self.aliases.insert(id);
        }
        if let Some(o) = original
            && let Some(&(base, digest)) = self.records.get(&Arc::as_ptr(o))
        {
            // Acquisition is never copied onto a clone. The timeline owner is
            // created before its branches, and scene order is stable.
            if store.timelines.contains_key(&id) {
                return Err(invalid());
            }
            let mut out = REF.to_vec();
            out.resize(40, 0);
            out.extend(id.0.to_le_bytes());
            out.extend(base.0.to_le_bytes());
            out.extend(digest);
            out.push(u8::from(same));
            if let Some(bindings) = store.merged_sources.get(&id) {
                if !Arc::ptr_eq(bindings, &o.sources) {
                    sources::write_original_sources(bindings, &o.sources, &mut out)?;
                }
            } else if !o.sources.is_empty() || store.volumes.contains_key(&id) {
                return Err(invalid());
            }
            let hash = Sha256::digest(&out[40..]);
            out[8..40].copy_from_slice(&hash);
            return Ok(out);
        }
        let sources = store.shared_sources(id);
        let mut data = sources::encode_sources(&sources)?;
        if let Some(log) = store.timelines.get(&id)
            && !data.is_empty()
        {
            data = crate::timeline::pack(&data, &log.lock().unwrap())?;
        }
        if let Some(o) = original {
            data = o.encode(id, &sources, &data, same)?;
            self.records
                .insert(Arc::as_ptr(o), (id, data[8..40].try_into().unwrap()));
        }
        Ok(data)
    }
}

#[derive(Default)]
pub(in crate::ops) struct PoolReader {
    records: HashMap<Key, Arc<Original>>,
    pub(in crate::ops) originals: Originals,
    pub(in crate::ops) aliases: HashMap<SceneNodeId, Arc<PointCloudBuffer>>,
}

impl PoolReader {
    pub(in crate::ops) fn alias_bounds(&self, id: SceneNodeId) -> Option<[[f32; 3]; 2]> {
        self.aliases
            .contains_key(&id)
            .then(|| self.originals[&id].bounds)
    }

    fn register(
        &mut self,
        node: &ProjectNode,
        original: Arc<Original>,
        same: bool,
    ) -> io::Result<()> {
        let id = SceneNodeId(node.id);
        if node.kind != ProjectNodeKind::PointCloud {
            return Err(invalid());
        }
        if same {
            if !node.positions.is_empty()
                || !node.normals.is_empty()
                || !node.colors.is_empty()
                || node.deviation_mm.is_some()
                || node.quality.is_some()
                || !node.markers.is_empty()
            {
                return Err(invalid());
            }
            self.aliases.insert(id, original.cloud.clone());
        }
        self.originals.insert(id, original);
        Ok(())
    }

    pub(in crate::ops) fn define(
        &mut self,
        node: &ProjectNode,
        original: Original,
    ) -> io::Result<()> {
        let digest: [u8; 32] = node.reconstruction[8..40].try_into().unwrap();
        let original = Arc::new(original);
        self.records
            .insert((SceneNodeId(node.id), digest), original.clone());
        self.register(node, original, node.reconstruction.starts_with(SAME))
    }

    pub(in crate::ops) fn resolve(
        &mut self,
        node: &ProjectNode,
    ) -> io::Result<Option<Arc<Vec<TsdfSource>>>> {
        let Some(payload) = node.reconstruction.strip_prefix(REF) else {
            return Ok(None);
        };
        let (checksum, body) = payload.split_first_chunk::<32>().ok_or_else(invalid)?;
        if body.len() < 49
            || Sha256::digest(body)[..] != checksum[..]
            || body[..8] != node.id.to_le_bytes()
            || body[48] > 1
        {
            return Err(invalid());
        }
        let key = (
            SceneNodeId(u64::from_le_bytes(body[8..16].try_into().unwrap())),
            body[16..48].try_into().unwrap(),
        );
        let base = self.records.get(&key).cloned().ok_or_else(invalid)?;
        let bindings = if body.len() == 49 {
            base.sources.clone()
        } else {
            Arc::new(sources::read_original_sources(&body[49..], &base.sources)?)
        };
        self.register(node, base, body[48] == 1)?;
        Ok(Some(bindings))
    }
}
