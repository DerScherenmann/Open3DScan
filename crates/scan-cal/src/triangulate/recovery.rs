//! A second assignment pass, not a surface interpolator.
use super::{LaserPlane, ScannerCalibration, TriangulatedLaserPoint, joint};
use std::collections::HashMap;

type Key = (u32, u64);
type Observation<'a> = (&'a LaserPlane, f64, f64, f64);
type Anchor<'a> = (TriangulatedLaserPoint, Option<Observation<'a>>);

#[derive(Clone, Copy)]
pub(super) struct Candidate<'a> {
    pub group: usize,
    pub key: Key,
    pub obs: Observation<'a>,
    pub point: TriangulatedLaserPoint,
}

fn slot(p: &TriangulatedLaserPoint) -> (u8, u32) {
    (p.plane_index, p.row)
}

fn supported(c: &Candidate<'_>, anchors: &[Anchor<'_>], cal: &ScannerCalibration) -> bool {
    let p = c.point;
    let i = anchors.partition_point(|(q, _)| slot(q) < slot(&p));
    if i == 0 || i == anchors.len() {
        return false;
    }
    let (a, Some((_, x0, u0, v0))) = anchors[i - 1] else {
        return false;
    };
    let (b, Some((_, x1, u1, v1))) = anchors[i] else {
        return false;
    };
    // Duplicate rows have no unambiguous local ordering. Never step over them.
    if a.plane_index != p.plane_index
        || b.plane_index != p.plane_index
        || b.row == p.row
        || p.row - a.row > 6
        || b.row - p.row > 6
        || (i >= 2 && slot(&anchors[i - 2].0) == slot(&a))
        || anchors.get(i + 1).is_some_and(|q| slot(&q.0) == slot(&b))
    {
        return false;
    }
    let (plane, x, u, v) = c.obs;
    if !(v0 < v && v < v1 && v1 - v0 <= 12.) {
        return false;
    }
    let t = f64::from(p.row - a.row) / f64::from(b.row - a.row);
    let z0 = a.point_mm[2];
    let dz = b.point_mm[2] - z0;
    let expected = z0 + t * dz;
    // Conservative development limits (px, mm); not manufacturer constants.
    (x - (x0 + t * (x1 - x0))).abs() <= 0.5
        && (u - (u0 + (v - v0) / (v1 - v0) * (u1 - u0))).abs() <= 0.5
        && dz.abs() <= 2.
        && (p.point_mm[2] - expected).abs() <= 0.25
        && joint::secondary_hit(plane, cal, u, v).is_some_and(|q| (q[2] - expected).abs() <= 0.25)
}

pub(super) fn resolve<'a>(
    pending: &[Candidate<'a>],
    anchors: impl Iterator<Item = Anchor<'a>>,
    occupied: &HashMap<Key, usize>,
    cal: &ScannerCalibration,
) -> Vec<Candidate<'a>> {
    let mut anchors: Vec<_> = anchors.collect();
    anchors.sort_unstable_by_key(|a| slot(&a.0));
    let mut proposals = Vec::new();
    let mut primary = HashMap::new();
    let mut secondary = HashMap::new();
    for group in pending.chunk_by(|a, b| a.group == b.group) {
        let mut valid = group.iter().filter(|c| supported(c, &anchors, cal));
        if let Some(c) = valid.next()
            && valid.next().is_none()
            && !occupied.contains_key(&c.key)
        {
            *primary.entry(slot(&c.point)).or_insert(0usize) += 1;
            *secondary.entry(c.key).or_insert(0usize) += 1;
            proposals.push(*c);
        }
    }
    proposals.retain(|c| primary[&slot(&c.point)] == 1 && secondary[&c.key] == 1);
    proposals
}
