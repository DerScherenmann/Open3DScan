//! Classify the immutable V2 input once, before normal fitting. No cascading
//! rejection, timeline mutations or post-mesh face filtering.
use super::{AtomicBool, Ordering, Pose3, ReplayRegion, check};
use crate::timeline::Frame;
use scan_api::FusionV2;
use scan_slam::fusion_v2::Neighborhood;

#[derive(Default)]
pub(super) struct Mask {
    skipped: Vec<Vec<bool>>,
    pub isolated: usize,
    pub outliers: usize,
}

impl Mask {
    pub fn rejected(&self, frame: usize, i: usize) -> bool {
        !self.skipped.is_empty() && self.skipped[frame][i]
    }
}

pub(super) fn classify(
    settings: Option<FusionV2>,
    path: &[(usize, &Frame)],
    poses: &[Pose3],
    region: Option<&ReplayRegion>,
    budget: usize,
    stop: &AtomicBool,
) -> Result<Mask, String> {
    let mut mask = Mask::default();
    let Some(v) = settings.filter(|v| v.isolated || v.outliers) else {
        return Ok(mask);
    };
    if path.len() < 2 {
        return Err("Fusion V2 benötigt mindestens zwei Frames".into());
    }
    let limit = "Zu wenig Speicher für V2-Prüfung";
    let bytes = path
        .iter()
        .try_fold(0usize, |n, (_, f)| n.checked_add(f.points.len()))
        .ok_or(limit)?;
    let mut index = Neighborhood::new(budget.checked_sub(bytes).ok_or(limit)?);
    for (&(id, f), pose) in path.iter().zip(poses) {
        check(stop)?;
        for (i, &p) in f.points.iter().enumerate() {
            if i % 4096 == 0 {
                check(stop)?;
            }
            let p = pose.transform_point(p);
            if region.is_none_or(|m| m.contains(p)) {
                index.push(p, id)?;
            }
        }
    }
    index.build(&mut || stop.load(Ordering::Acquire) || crate::worker::job_checkpoint().is_err())?;
    for (&(id, f), pose) in path.iter().zip(poses) {
        check(stop)?;
        let mut row = Vec::new();
        row.try_reserve_exact(f.points.len()).map_err(|_| limit)?;
        for (i, &p) in f.points.iter().enumerate() {
            if i % 256 == 0 {
                check(stop)?;
            }
            let p = pose.transform_point(p);
            let flags = if region.is_some_and(|m| !m.contains(p)) {
                (false, false)
            } else {
                index.classify(p, id)
            };
            let isolated = v.isolated && flags.0;
            let outlier = !isolated && v.outliers && flags.1;
            mask.isolated += usize::from(isolated);
            mask.outliers += usize::from(outlier);
            row.push(isolated || outlier);
        }
        mask.skipped.push(row);
    }
    Ok(mask)
}
