//! Geometric repeatability is not visibility, pose confidence or calibrated sigma.
use super::*;

#[derive(Clone, Copy, Debug)]
pub struct MarkerQuality {
    pub score: u8,
    pub samples: u32,
    pub position_rms_mm: f64,
    pub spacing_rms_mm: f64,
    pub views: u32,
    pub reprojection_rms_px: Option<f64>,
    pub shape_agreement: Option<f64>,
}

#[derive(Clone, Debug, Default)]
pub(super) struct Evidence {
    samples: u32,
    position_sq: f64,
    spacing_sq: f64,
    directions: Vec<[f64; 3]>,
    stereo: u32,
    pixel_sq: f64,
    shape_sum: f64,
    contradictions: u8,
    first_direction: [f64; 3],
    other_view: u8,
    alternative: Option<[f64; 3]>,
}

impl Evidence {
    fn quality(&self) -> Option<MarkerQuality> {
        if self.samples == 0 {
            return None;
        }
        let n = f64::from(self.samples);
        let pos = (self.position_sq / n).sqrt();
        let spacing = (self.spacing_sq / n).sqrt();
        let views = self.directions.len() as u32;
        let inv = |r: f64| 1.0 / (1.0 + r * r);
        let support = (n / 12.).min(1.0);
        let mut value = 25. * inv(pos / 0.5)
            + 20. * inv(spacing / 0.4)
            + 15. * support
            + 10. * (f64::from(views) / 4.).min(1.);
        let mut available = 70.;
        let reprojection_rms_px =
            (self.stereo > 0).then(|| (self.pixel_sq / f64::from(self.stereo)).sqrt());
        let shape_agreement = (self.stereo > 0).then(|| self.shape_sum / f64::from(self.stereo));
        if let (Some(px), Some(shape)) = (reprojection_rms_px, shape_agreement) {
            value += 20. * inv(px / 0.75) + 10. * shape;
            available += 30.;
        }
        // A single accurate frame is not an established reference.
        let score = (100. * value / available * (0.5 + 0.5 * support))
            .round()
            .clamp(0., 100.) as u8;
        Some(MarkerQuality {
            score,
            samples: self.samples,
            position_rms_mm: pos,
            spacing_rms_mm: spacing,
            views,
            reprojection_rms_px,
            shape_agreement,
        })
    }
}

impl GlobalMarkerMap {
    pub(super) fn isolate_displaced_disk(
        &self,
        obs: &[[f64; 3]],
        pairs: &[(usize, usize)],
        pose: Pose3,
        tol: f64,
    ) -> Option<(Pose3, usize)> {
        let residual = |p: Pose3, (i, j): (usize, usize)| {
            norm(sub(p.transform_point(obs[i]), self.markers_world[j]))
        };
        let mut suspects = pairs
            .iter()
            .enumerate()
            .filter(|&(_, &pair)| residual(pose, pair) > 1.6);
        let (index, &suspect) = suspects.next()?;
        if suspects.next().is_some() || self.obs_counts.get(suspect.1) == Some(&u32::MAX) {
            return None;
        }
        let mut others = pairs.iter().copied().filter(|&pair| pair != suspect);
        let (src, dst): (Vec<_>, Vec<_>) = others
            .clone()
            .map(|(i, j)| (obs[i], self.markers_world[j]))
            .unzip();
        let refined = align_correspondences(&src, &dst)?;
        let d = residual(refined, suspect);
        (d > tol.max(1.6) && d < 3.0 && others.all(|pair| residual(refined, pair) <= tol.min(0.6)))
            .then_some((refined, index))
    }

    pub fn marker_quality(&self, index: usize) -> Option<MarkerQuality> {
        self.evidence.get(index)?.quality()
    }

    /// Temporary reference set, retaining original map indices. Never change trust
    /// in the source map or copy its keyframe archive for a search attempt.
    pub fn recovery_view(&self, count: usize) -> Self {
        let mut view = Self {
            markers_world: self.markers_world.clone(),
            normals_world: self.normals_world.clone(),
            view_dirs_world: self.view_dirs_world.clone(),
            diameters_world: self.diameters_world.clone(),
            obs_counts: self.obs_counts.clone(),
            trust: self.trust.clone(),
            excluded_world: self.excluded_world.clone(),
            growth_disabled: self.growth_disabled,
            references: self.references.clone(),
            ..Self::default()
        };
        let mut candidates: Vec<_> = (0..self.len())
            .filter(|&i| !self.is_reference_candidate(i))
            .filter_map(|i| {
                let q = self.marker_quality(i)?;
                (q.samples >= 5 && q.score >= 55 && self.evidence[i].contradictions == 0)
                    .then_some((i, q.score, q.samples))
            })
            .collect();
        candidates.sort_unstable_by_key(|&(i, q, n)| (std::cmp::Reverse((q, n)), i));
        for (i, _, _) in candidates.into_iter().take(count) {
            view.trust[i] = REFERENCE_MIN_TRUST;
        }
        view
    }

    /// Called only on a tight, accepted local pose. Spacing residuals compare
    /// raw inter-marker distances, independent of the fitted rigid transform.
    pub(super) fn observe_geometry(
        &mut self,
        obs: &[[f64; 3]],
        diameters: Option<&[f64]>,
        pose: &Pose3,
        matched: &[usize],
        tol: f64,
    ) {
        self.evidence.resize_with(self.len(), Evidence::default);
        let mut pairs = self.unique_pairs_typed(obs, diameters, pose, tol, false);
        pairs.retain(|&(_, j)| matched.contains(&j));
        if pairs.len() < 4 {
            return;
        }
        for &(i, j) in &pairs {
            if self.obs_counts[j] == u32::MAX {
                continue;
            }
            let p = self.markers_world[j];
            let r = norm(sub(p, pose.transform_point(obs[i])));
            let spacing = pairs
                .iter()
                .filter(|&&(_, k)| k != j)
                .map(|&(a, k)| {
                    (norm(sub(obs[i], obs[a])) - norm(sub(p, self.markers_world[k]))).powi(2)
                })
                .sum::<f64>()
                / (pairs.len() - 1) as f64;
            if !r.is_finite() || !spacing.is_finite() {
                continue;
            }
            let e = &mut self.evidence[j];
            if e.samples == u32::MAX {
                continue;
            }
            e.samples += 1;
            e.position_sq += r * r;
            e.spacing_sq += spacing;
            e.contradictions = 0;
            e.alternative = None;
            let v = sub(pose.t, p);
            if e.directions.len() < 8 && norm(v) > 1e-6 {
                let v = normalize(v);
                if e.directions.iter().all(|&d| dot(v, d) < 0.984807753) {
                    e.directions.push(v);
                }
            }
            self.frame_pairs.push((i, j));
        }
        // Missing observations alone NEVER disprove a marker. Require a
        // persistent incompatible position within the same physical disk,
        // constrained by six other good correspondences and a matching type.
        let Some(ds) = diameters else { return };
        if pairs.len() < 6
            || pairs
                .iter()
                .any(|&(i, j)| norm(sub(pose.transform_point(obs[i]), self.markers_world[j])) > 0.6)
        {
            return;
        }
        for j in 0..self.len() {
            if self.obs_counts[j] == u32::MAX
                || matched.contains(&j)
                || self.trust[j] >= REFERENCE_MIN_TRUST
            {
                continue;
            }
            let p = self.markers_world[j];
            let mut candidates = obs
                .iter()
                .enumerate()
                .filter(|(i, _)| {
                    ds.get(*i) == self.diameters_world.get(j)
                        && !pairs.iter().any(|&(a, _)| a == *i)
                })
                .map(|(_, x)| pose.transform_point(*x))
                .filter(|&q| {
                    let d = norm(sub(p, q));
                    d > tol.max(1.6) && d < 3.0
                });
            let Some(q) = candidates.next() else { continue };
            if candidates.next().is_some()
                || self
                    .markers_world
                    .iter()
                    .enumerate()
                    .any(|(k, &x)| k != j && norm(sub(q, x)) < 3.)
            {
                continue;
            }
            let e = &mut self.evidence[j];
            let direction = normalize(sub(pose.t, p));
            if !e.alternative.is_some_and(|x| norm(sub(x, q)) < 0.4) {
                e.alternative = Some(q);
                e.contradictions = 0;
                e.first_direction = direction;
                e.other_view = 0;
            }
            if dot(direction, e.first_direction) < 0.995 {
                e.other_view = e.other_view.saturating_add(1);
            }
            e.contradictions = e.contradictions.saturating_add(1);
            if e.contradictions >= 12 && e.other_view >= 3 {
                self.trust[j] = 0.;
            }
        }
    }

    /// One-shot, same observation order as track_local_with_prior. A missing
    /// stereo measurement is unknown; never invent a zero-pixel residual.
    pub fn observe_stereo(&mut self, mut sample: impl FnMut(usize) -> Option<(f64, f64)>) {
        for (i, j) in self.frame_pairs.drain(..) {
            if let Some((px, shape)) = sample(i)
                && (0.0..=1.5).contains(&px)
                && (0.0..=1.0).contains(&shape)
            {
                let e = &mut self.evidence[j];
                e.stereo += 1;
                e.pixel_sq += px * px;
                e.shape_sum += shape;
            }
        }
    }
}
