//! Immutable source frames; edits affect only masks and pose corrections.
use super::{
    CalibrationModel, Digest, FusionWeighting, HashSet, LaserMode, LaserReplay, Sha256, TsdfVolume,
};
use scan_slam::{
    Pose3,
    math::*,
    tsdf::{SplatReport, adaptive_topology::*},
};
use serde_json::{Value, json};
use std::{collections::BTreeMap, sync::Arc};
mod analysis;

#[derive(Clone)]
struct Frame {
    raw: [u8; 32],
    digest: [u8; 32],
    validation: Arc<str>,
    points: Arc<[[f64; 3]]>,
    normals: Arc<[[f64; 3]]>,
    views: Arc<[[f64; 3]]>,
    sigma: Arc<[f32]>,
    pose: Pose3,
    keep: Vec<usize>,
}
#[derive(Clone)]
pub struct Branch {
    data: Vec<Frame>,
    policy: FusionWeighting,
    voxel: f32,
}

fn valid(p: Pose3) -> bool {
    let [a, b, c] = p.r;
    p.t.iter().all(|v| v.is_finite())
        && p.r.iter().all(|&r| (dot(r, r) - 1.).abs() < 1e-8)
        && dot(a, b).abs() < 1e-8
        && norm(sub(c, cross(a, b))) < 1e-8
}
impl Frame {
    fn hits(&self) -> impl Iterator<Item = AdaptiveObservation> + '_ {
        self.keep.iter().map(|&i| AdaptiveObservation {
            position_mm: self.pose.transform_point(self.points[i]),
            unit_normal: self.pose.transform_normal(self.normals[i]),
            sigma_mm: self.sigma[i].into(),
        })
    }
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BranchGrid {
    Fixed,
    Adaptive { min_mm: f32, budget: usize },
}

impl Branch {
    fn grid_header(
        &self,
        owner: scan_api::SceneNodeId,
        grid: BranchGrid,
    ) -> Result<Vec<u8>, String> {
        let (min_bits, budget) = match grid {
            BranchGrid::Fixed => (0, 0),
            BranchGrid::Adaptive { min_mm, budget } => {
                if budget == 0
                    || scan_api::resolution::normalize_voxel_mm(min_mm).effective_mm != min_mm
                    || min_mm > self.voxel / 2.
                {
                    return Err("invalid adaptive settings".into());
                }
                (min_mm.to_bits(), budget)
            }
        };
        serde_json::to_vec(&("laser-result/1", owner.0, min_bits, budget))
            .map_err(|e| e.to_string())
    }
    /// Archive after successful reconstruction, with the immutable result node ID.
    pub fn result_recipe(
        &self,
        owner: scan_api::SceneNodeId,
        grid: BranchGrid,
    ) -> Result<Vec<u8>, String> {
        let mut bytes = self.grid_header(owner, grid)?;
        bytes.push(b'\n');
        bytes.extend(self.recipe());
        Ok(bytes)
    }
    /// Revalidate against freshly evaluated inputs and the local resource limit.
    /// Never allocate the adaptive field on the authority of an archive alone.
    pub fn restore_result(
        &self,
        owner: scan_api::SceneNodeId,
        bytes: &[u8],
        max_budget: usize,
    ) -> Result<(Self, BranchGrid), String> {
        let end = bytes
            .iter()
            .take(128)
            .position(|&b| b == b'\n')
            .ok_or("missing result header")?;
        let header = &bytes[..end];
        let (_, _, bits, budget): (String, u64, u32, usize) =
            serde_json::from_slice(header).map_err(|e| e.to_string())?;
        let grid = if bits == 0 && budget == 0 {
            BranchGrid::Fixed
        } else {
            BranchGrid::Adaptive {
                min_mm: f32::from_bits(bits),
                budget,
            }
        };
        if budget > max_budget || self.grid_header(owner, grid)? != header {
            return Err("incompatible result owner, version or budget".into());
        }
        Ok((self.restore(&bytes[end + 1..])?, grid))
    }
    pub fn load(
        replay: &mut LaserReplay,
        model: &CalibrationModel,
        policy: FusionWeighting,
        voxel: f32,
    ) -> Result<Self, String> {
        Self::load_reported(replay, model, policy, voxel).map(|(branch, _)| branch)
    }

    pub(crate) fn load_reported(
        replay: &mut LaserReplay,
        model: &CalibrationModel,
        policy: FusionWeighting,
        voxel: f32,
    ) -> Result<(Self, super::LaserResult), String> {
        let mut data = vec![];
        let validation: Arc<str> = model.validation_id.into();
        let run = replay.fuse_with_evidence(voxel, LaserMode::Robust(model, policy), |e| {
            let normals = e.surface_normals.ok_or("unmeasured normals")?;
            let sigma = e.sigmas_mm.ok_or("unknown uncertainty")?;
            let mut h = Sha256::new();
            h.update(e.source.raw_sha256);
            h.update(e.source.derived_sha256);
            h.update(e.source.calibration_sha256);
            h.update(e.frame.frame_seq.to_le_bytes());
            h.update(e.group.ok_or("missing group")?.to_le_bytes());
            for (n, s) in normals.iter().zip(sigma) {
                for x in n {
                    h.update(x.to_le_bytes());
                }
                h.update(s.to_le_bytes());
            }
            data.push(Frame {
                raw: e.source.raw_sha256,
                digest: h.finalize().into(),
                validation: validation.clone(),
                points: e.world_mm.into(),
                normals: normals.into(),
                views: e.views.into(),
                sigma: sigma.into(),
                pose: Pose3::identity(),
                keep: (0..sigma.len()).collect(),
            });
            Ok(())
        })?;
        if data.is_empty() {
            return Err("no registered measurements".into());
        }
        Ok((
            Self {
                data,
                policy,
                voxel,
            },
            run,
        ))
    }
    pub fn frames(&self) -> usize {
        self.data.len()
    }
    /// Reject conflicting revisions instead of counting common captures twice.
    pub fn merge(&mut self, other: &Self) -> Result<(), String> {
        if self.policy != other.policy || self.voxel != other.voxel {
            return Err("incompatible recipes".into());
        }
        let mut seen = HashSet::new();
        for f in &other.data {
            if !seen.insert(f.raw) {
                continue;
            }
            let same = |b: &Self| {
                b.data
                    .iter()
                    .filter(|x| x.raw == f.raw)
                    .map(|x| (x.digest, x.validation.clone(), x.pose, x.keep.clone()))
                    .collect::<Vec<_>>()
            };
            let old = same(self);
            if !old.is_empty() && old != same(other) {
                return Err("conflicting shared RAW revision".into());
            }
        }
        let existing: HashSet<_> = self.data.iter().map(|f| f.raw).collect();
        self.data.extend(
            other
                .data
                .iter()
                .filter(|f| !existing.contains(&f.raw))
                .cloned(),
        );
        Ok(())
    }
    pub fn transform(&mut self, pose: Pose3) -> Result<(), String> {
        if !valid(pose) || self.data.iter().any(|f| !valid(pose.compose(&f.pose))) {
            return Err("invalid rigid pose".into());
        }
        for f in &mut self.data {
            f.pose = pose.compose(&f.pose)
        }
        Ok(())
    }
    /// Explicit fixed-grid change. Unlike adaptive refinement, a finer uniform
    /// pitch must be justified in every occupied parent cell. Never clamp it.
    pub fn for_spacing(&self, mm: f32) -> Result<Self, String> {
        if scan_api::resolution::normalize_voxel_mm(mm).effective_mm != mm {
            return Err("invalid fixed spacing".into());
        }
        if mm < self.voxel {
            let mut cells = BTreeMap::<[i64; 3], (usize, usize)>::new();
            for (i, frame) in self.data.iter().enumerate() {
                for hit in frame.hits() {
                    let key = hit
                        .position_mm
                        .map(|v| (v / f64::from(self.voxel)).floor() as i64);
                    let (last, count) = cells.entry(key).or_default();
                    if *last != i + 1 && hit.sigma_mm <= f64::from(mm) * 0.5 {
                        *last = i + 1;
                        *count += 1;
                    }
                }
            }
            if cells.is_empty() || cells.values().any(|&(_, count)| count < 2) {
                return Err("insufficient independent support for finer fixed grid".into());
            }
        }
        let mut branch = self.clone();
        branch.voxel = mm;
        Ok(branch)
    }

    pub fn fixed(&self) -> Result<(TsdfVolume, SplatReport), String> {
        let mut field = TsdfVolume::new(self.voxel);
        let mut report = SplatReport::default();
        for f in &self.data {
            let (p, n): (Vec<_>, Vec<_>) = f.hits().map(|o| (o.position_mm, o.unit_normal)).unzip();
            if p.iter()
                .flatten()
                .any(|v| !v.is_finite() || v.abs() > f64::from(self.voxel) * 99_999_900.)
            {
                return Err("pose outside domain".into());
            }
            let views: Vec<_> = f
                .keep
                .iter()
                .map(|&i| f.pose.transform_normal(f.views[i]))
                .collect();
            let sigmas: Vec<_> = f.keep.iter().map(|&i| f.sigma[i]).collect();
            field
                .integrate_frame_reported(
                    &p,
                    &n,
                    None,
                    Some(&views),
                    Some(&sigmas),
                    2.5,
                    &self.policy,
                    Some(&mut report),
                )
                .map_err(|e| e.to_string())?;
        }
        Ok((field, report))
    }
    /// Two-level conforming grid. Require at least two precise groups in a root;
    /// density alone (including many hits from one stripe) cannot refine it.
    pub fn adaptive(&self, min_mm: f32, budget: usize) -> Result<AdaptiveTsdf, String> {
        if scan_api::resolution::normalize_voxel_mm(min_mm).effective_mm != min_mm
            || min_mm > self.voxel / 2.
        {
            return Err("invalid two-level interval".into());
        }
        let h = f64::from(self.voxel);
        let mut roots = BTreeMap::<[i32; 3], (usize, usize)>::new();
        for (frame, f) in self.data.iter().enumerate() {
            for o in f.hits() {
                if o.position_mm
                    .iter()
                    .any(|v| !v.is_finite() || v.abs() > h * 99_999_900.)
                {
                    return Err("point outside domain".into());
                }
                let key = o.position_mm.map(|v| (v / h).floor() as i32);
                let entry = roots.entry(key).or_default();
                if o.sigma_mm <= h / 4. && entry.0 != frame + 1 {
                    entry.0 = frame + 1;
                    entry.1 += 1;
                }
                for d in -1..=1 {
                    roots
                        .entry(std::array::from_fn(|i| {
                            key[i] + (o.unit_normal[i] * d as f64).round() as i32
                        }))
                        .or_default();
                }
                if roots.len() > budget {
                    return Err("adaptive budget exceeded".into());
                }
            }
        }
        let leaves: Vec<_> = roots.into_iter().map(|(k, (_, n))| (k, n >= 2)).collect();
        let topology = AdaptiveTopology::new(&leaves, h, budget)?;
        let mut field = AdaptiveTsdf::new(
            topology,
            AdaptiveFusionSettings {
                truncation_mm: h * 2.5,
                tangent_radius_mm: h * 1.25,
                sigma_ref_mm: self.policy.sigma_ref_mm.into(),
                variance_floor_mm2: self.policy.sigma_floor_mm2.into(),
                robust: self.policy.mode,
            },
        )?;
        for (i, f) in self.data.iter().enumerate() {
            field.integrate_frame(i as i64, &f.hits().collect::<Vec<_>>())?;
        }
        Ok(field)
    }
    /// Exact pose bits, validated source and evaluation digest, original point membership.
    /// The caller retains RAW, Derived and the validating model separately.
    pub fn recipe(&self) -> Vec<u8> {
        let frames: Vec<_> = self
            .data
            .iter()
            .map(|f| {
                json!([
                    f.digest,
                    &*f.validation,
                    f.pose.r.map(|row| row.map(f64::to_bits)),
                    f.pose.t.map(f64::to_bits),
                    f.keep
                ])
            })
            .collect();
        serde_json::to_vec(&json!([
            "laser-branch/1",
            self.voxel.to_bits(),
            format!("{:?}", self.policy),
            frames
        ]))
        .unwrap()
    }
    pub fn restore(&self, bytes: &[u8]) -> Result<Self, String> {
        let v: Value = serde_json::from_slice(bytes).map_err(|e| e.to_string())?;
        let mut b = self.clone();
        for (i, f) in b.data.iter_mut().enumerate() {
            let row = &v[3][i];
            let r: [[u64; 3]; 3] =
                serde_json::from_value(row[2].clone()).map_err(|_| "rotation")?;
            let t: [u64; 3] = serde_json::from_value(row[3].clone()).map_err(|_| "translation")?;
            f.pose = Pose3 {
                r: r.map(|a| a.map(f64::from_bits)),
                t: t.map(f64::from_bits),
            };
            f.keep = serde_json::from_value(row[4].clone()).map_err(|_| "membership")?;
            if !valid(f.pose)
                || f.keep.windows(2).any(|p| p[0] >= p[1])
                || f.keep.last().is_some_and(|&j| j >= f.points.len())
            {
                return Err("invalid branch edit".into());
            }
        }
        if b.recipe() != bytes {
            return Err("non-canonical or incompatible recipe".into());
        }
        Ok(b)
    }
}
