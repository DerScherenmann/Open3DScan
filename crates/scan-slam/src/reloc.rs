//! Relocalization state machine for marker-tracked live scanning.
//!
//! When tracking is lost but a persistent marker map exists, the backend runs a
//! "global search → verify → confirm" protocol: a first frame seeds a candidate pose,
//! following frames re-verify it against the map, and only after consecutive consistent
//! confirmations is the pose accepted. This module owns that protocol (hit counting,
//! throttle, and the hand-repositioning continuity limits) so it can be unit-tested
//! without the live backend or a marker map.
//!
//! The heavy solving (marker-map registration) stays in the caller and is injected as
//! closures returning `M: RelocMatch` (in production `MarkerMapMatch`); the caller
//! applies any gravity filtering inside them.

use std::marker::PhantomData;

use crate::math::Pose3;
use crate::tracker::MarkerMapMatch;

/// A relocalization observation that carries the candidate pose it verified.
pub trait RelocMatch {
    fn pose(&self) -> Pose3;
}

impl RelocMatch for MarkerMapMatch {
    fn pose(&self) -> Pose3 {
        self.pose
    }
}

impl RelocMatch for Pose3 {
    fn pose(&self) -> Pose3 {
        *self
    }
}

/// Protocol invariants. Defaults are the validated live-scan behaviour.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RelocTuning {
    /// Consecutive consistent frames required before a pending pose is accepted.
    pub confirm_hits: u32,
    /// Max translation jump (mm) between the pending pose and its re-verification.
    /// Allows natural hand repositioning speed (~30 mm per 20 ms frame) while still
    /// rejecting wrong-marker teleports across the object.
    pub max_dt_mm: f64,
    /// Max rotation jump (degrees) between the pending pose and its re-verification.
    pub max_ang_deg: f64,
    /// Minimum interval (µs) between global 360° searches while no pose is pending.
    pub global_interval_us: i64,
}

impl Default for RelocTuning {
    fn default() -> Self {
        Self {
            confirm_hits: 3,
            max_dt_mm: 30.0,
            max_ang_deg: 15.0,
            global_interval_us: 60_000,
        }
    }
}

/// Relocalization confirmation state. Not `Send`-constrained; the live backend keeps it
/// in its single-threaded scan loop.
#[derive(Debug, Clone)]
pub struct RelocTracker<M: RelocMatch> {
    tuning: RelocTuning,
    pending_pose: Option<Pose3>,
    hits: u32,
    last_global_us: i64,
    _match: PhantomData<M>,
}

impl<M: RelocMatch> RelocTracker<M> {
    pub fn new(tuning: RelocTuning) -> Self {
        Self {
            tuning,
            pending_pose: None,
            hits: 0,
            last_global_us: i64::MIN / 2,
            _match: PhantomData,
        }
    }

    /// Full reset (e.g. after a registration failure): drops the pending protocol and
    /// re-arms the global-search throttle.
    pub fn reset(&mut self) {
        self.pending_pose = None;
        self.hits = 0;
        self.last_global_us = i64::MIN / 2;
    }

    /// Drop a pending candidate but keep the global-search throttle (e.g. session
    /// resume or marker-map hot-load).
    pub fn abort(&mut self) {
        self.pending_pose = None;
        self.hits = 0;
    }

    /// True when the shared global-search throttle allows another search at
    /// `timestamp_us`. The armed-preview path shares this throttle with its own interval.
    pub fn global_search_due(&self, timestamp_us: i64, interval_us: i64) -> bool {
        timestamp_us.saturating_sub(self.last_global_us) >= interval_us
    }

    /// Record that a global search ran at `timestamp_us` (shared throttle bookkeeping).
    pub fn note_global_search(&mut self, timestamp_us: i64) {
        self.last_global_us = timestamp_us;
    }

    /// True while a candidate awaits confirmation (diagnostics).
    pub fn pending(&self) -> bool {
        self.pending_pose.is_some()
    }

    /// Advance the protocol by one frame of stereo marker observations.
    ///
    /// `verify` re-verifies the pending candidate against the marker map and returns the
    /// refined match (apply gravity filtering inside). `global` runs an independent 360°
    /// search (also gravity-filtered by the caller); the tracker throttles it while no
    /// candidate is pending and re-runs it on the final confirmation frame so a bad
    /// first lock cannot be rubber-stamped by local verification.
    ///
    /// Returns `Some(match)` only on the frame where the candidate is finally accepted.
    pub fn step(
        &mut self,
        timestamp_us: i64,
        verify: impl FnOnce(Pose3) -> Option<M>,
        global: impl FnOnce() -> Option<M>,
    ) -> Option<M> {
        if let Some(cand) = self.pending_pose {
            let step = if self.hits >= 2 {
                global()
            } else {
                verify(cand)
            };
            match step.filter(|m| poses_continuous(&cand, &m.pose(), &self.tuning)) {
                Some(m) => {
                    let pose = m.pose();
                    self.pending_pose = Some(pose);
                    self.hits += 1;
                    if self.hits >= self.tuning.confirm_hits {
                        self.pending_pose = None;
                        self.hits = 0;
                        Some(m)
                    } else {
                        None
                    }
                }
                None => {
                    self.pending_pose = None;
                    self.hits = 0;
                    None
                }
            }
        } else {
            if timestamp_us.saturating_sub(self.last_global_us) >= self.tuning.global_interval_us {
                self.last_global_us = timestamp_us;
                if let Some(m) = global() {
                    self.pending_pose = Some(m.pose());
                    self.hits = 1;
                }
            }
            None
        }
    }
}

const SPARSE_RMS_MM: f64 = 0.30;

// Two rigid assignments of the same observations with RMS <= r can differ
// in any edge length by at most 2 sqrt(2 n) r (triangle + Cauchy-Schwarz).
// Search injective assignments, including permutations of the same IDs.
// Reflections may also veto; exhaustion never establishes uniqueness.
fn unique_layout(world: &[[f64; 3]], ids: &[usize], mut budget: usize) -> bool {
    if ids.len() < 5
        || ids.len() > world.len()
        || ids
            .iter()
            .enumerate()
            .any(|(i, &id)| id >= world.len() || ids[..i].contains(&id))
        || world.iter().flatten().any(|x| !x.is_finite())
    {
        return false;
    }
    let tol = 2. * (2. * ids.len() as f64).sqrt() * SPARSE_RMS_MM;
    let dist = |i: usize, j: usize| {
        let a = world[i];
        let b = world[j];
        (a[0] - b[0]).hypot(a[1] - b[1]).hypot(a[2] - b[2])
    };
    let mut assignment = vec![0; ids.len()];
    let mut depth = 0;
    loop {
        let candidate = assignment[depth];
        if candidate == world.len() {
            if depth == 0 {
                return true;
            }
            depth -= 1;
            assignment[depth] += 1;
            continue;
        }
        if budget == 0 {
            return false;
        }
        budget -= 1;
        if assignment[..depth].iter().enumerate().all(|(j, &other)| {
            candidate != other && (dist(candidate, other) - dist(ids[depth], ids[j])).abs() <= tol
        }) {
            if depth + 1 < ids.len() {
                depth += 1;
                assignment[depth] = 0;
                continue;
            }
            if assignment != ids {
                return false;
            }
        }
        assignment[depth] += 1;
    }
}

/// Experimental secondary check. Feed only fresh, independently solved global
/// fits from the same recovery map. Never extrapolate poses into missing frames.
#[derive(Default, Debug, Clone)]
pub struct SparseRecovery {
    last: Option<(i64, Pose3)>,
    common: Vec<usize>,
    hits: u8,
}
impl SparseRecovery {
    pub fn reset(&mut self) {
        *self = Self::default();
    }
    pub fn pending(&self) -> bool {
        self.last.is_some()
    }
    /// Offline only: veto a temporal lock if the same pattern can occur elsewhere.
    pub fn observe_unique(&mut self, us: i64, m: &MarkerMapMatch, world: &[[f64; 3]]) -> bool {
        self.observe(us, m) && unique_layout(world, &m.matched_indices, 250_000)
    }

    pub fn observe(&mut self, us: i64, m: &MarkerMapMatch) -> bool {
        let mut ids = m.matched_indices.clone();
        ids.sort_unstable();
        ids.dedup();
        if ids.len() != m.matched_known
            || ids.len() < 5
            || m.newly_added != 0
            || !(0.0..=SPARSE_RMS_MM).contains(&m.rms_mm)
            || !m
                .pose
                .t
                .iter()
                .chain(m.pose.r.iter().flatten())
                .all(|x| x.is_finite())
        {
            self.reset();
            return false;
        }
        let limits = RelocTuning {
            max_dt_mm: 8.,
            max_ang_deg: 3.,
            ..Default::default()
        };
        if self.last.is_some_and(|(t, p)| {
            (1..=30000).contains(&us.saturating_sub(t)) && poses_continuous(&p, &m.pose, &limits)
        }) {
            self.common.retain(|i| ids.contains(i));
        } else {
            self.reset();
        }
        if self.common.len() < 5 {
            self.common = ids;
            self.hits = 0;
        }
        self.last = Some((us, m.pose));
        self.hits += 1;
        if self.hits == 3 {
            self.reset();
            true
        } else {
            false
        }
    }
}

/// Hand-repositioning continuity constraint between a pending pose and its
/// re-verification: bounded translation jump and rotation jump.
fn poses_continuous(cand: &Pose3, m: &Pose3, tuning: &RelocTuning) -> bool {
    let d_cam = [m.t[0] - cand.t[0], m.t[1] - cand.t[1], m.t[2] - cand.t[2]];
    let dt_cam = (d_cam[0] * d_cam[0] + d_cam[1] * d_cam[1] + d_cam[2] * d_cam[2]).sqrt();
    // Also evaluate displacement at working-distance pivot (275 mm) so rotating a turntable
    // around the scanned object does not trigger a false translation jump from camera lever arm.
    let pivot = [0.0, 0.0, 275.0];
    let p_cand = cand.transform_point(pivot);
    let p_m = m.transform_point(pivot);
    let d_piv = [p_m[0] - p_cand[0], p_m[1] - p_cand[1], p_m[2] - p_cand[2]];
    let dt_piv = (d_piv[0] * d_piv[0] + d_piv[1] * d_piv[1] + d_piv[2] * d_piv[2]).sqrt();
    if dt_cam.min(dt_piv) > tuning.max_dt_mm {
        return false;
    }
    let trace_rel = (0..3)
        .map(|r| m.r[r][0] * cand.r[r][0] + m.r[r][1] * cand.r[r][1] + m.r[r][2] * cand.r[r][2])
        .sum::<f64>();
    let cos_ang = ((trace_rel - 1.0) * 0.5).clamp(-1.0, 1.0);
    cos_ang >= tuning.max_ang_deg.to_radians().cos()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pose(tx: f64) -> Pose3 {
        Pose3 {
            r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            t: [tx, 0.0, 0.0],
        }
    }

    #[test]
    fn sparse_guard_rejects_repeated_and_symmetric_layouts() {
        let ids = [0, 1, 2, 3, 4];
        let mut world = vec![
            [0., 0., 0.],
            [18., 0., 0.],
            [4., 35., 0.],
            [52., 11., 0.],
            [8., 79., 0.],
        ];
        assert!(unique_layout(&world, &ids, 100000));
        assert!(!unique_layout(&world, &ids, 2));
        assert!(!unique_layout(&world, &[0, 1, 2, 3, 5], 100000));
        for [x, y, z] in world.clone() {
            world.push([200. - y, x, z]);
        }
        world[9][0] += 0.1;
        assert!(!unique_layout(&world, &ids, 100000));
        let square = [
            [-20., -20., 0.],
            [20., -20., 0.],
            [20., 20., 0.],
            [-20., 20., 0.],
            [0.; 3],
        ];
        assert!(!unique_layout(&square, &ids, 100000));
    }

    #[test]
    fn sparse_lock_needs_three_independent_consistent_fits() {
        let fit = |x, ids: &[usize]| MarkerMapMatch {
            pose: pose(x),
            matched_known: ids.len(),
            matched_indices: ids.to_vec(),
            newly_added: 0,
            rms_mm: 0.21,
        };
        let mut guard = SparseRecovery::default();
        let ids = [1, 2, 3, 4, 5];
        for (t, x, set) in [
            (0, 0., ids),
            (20000, 1., ids),
            (40000, 50., ids),
            (60000, 51., ids),
            (80000, 52., [6, 7, 8, 9, 10]),
        ] {
            assert!(!guard.observe(t, &fit(x, &set)));
        }
        guard.reset();
        for t in [0, 20000, 100000, 120000] {
            assert!(!guard.observe(t, &fit(0., &ids)));
        }
        assert!(guard.observe(140000, &fit(1., &ids)));
        for t in [160000, 180000, 200000] {
            assert!(!guard.observe(t, &fit(0., &[1, 2, 3, 4, 4])));
        }
    }

    #[test]
    fn accepts_after_configured_confirm_hits() {
        let mut t = RelocTracker::<Pose3>::new(RelocTuning::default());
        // Frame 1: global search seeds the candidate.
        assert!(t.step(1_000, |_| None, || Some(pose(10.0))).is_none());
        assert!(t.pending());
        // Frames 2-3: verification drifts slightly below the continuity limits.
        assert!(t.step(1_000, |_| Some(pose(12.0)), || None).is_none());
        let accepted = t.step(1_000, |_| Some(pose(14.0)), || Some(pose(14.0)));
        assert_eq!(accepted, Some(pose(14.0)));
        assert!(!t.pending());
        // Protocol rearmed: next frame searches globally again.
        assert!(t.step(2_000, |_| None, || Some(pose(20.0))).is_none());
    }

    #[test]
    fn continuity_violation_resets_protocol() {
        let mut t = RelocTracker::<Pose3>::new(RelocTuning::default());
        assert!(t.step(1_000, |_| None, || Some(pose(10.0))).is_none());
        // Teleport beyond max_dt_mm rejects the candidate.
        assert!(t.step(1_000, |_| Some(pose(500.0)), || None).is_none());
        assert!(!t.pending());
    }

    #[test]
    fn rotation_violation_resets_protocol() {
        let mut t = RelocTracker::<Pose3>::new(RelocTuning::default());
        assert!(t.step(1_000, |_| None, || Some(pose(10.0))).is_none());
        // 180° about Z: cos(180°) = -1 < cos(15°).
        let flipped = Pose3 {
            r: [[-1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]],
            t: [10.0, 0.0, 0.0],
        };
        assert!(t.step(1_000, |_| Some(flipped), || None).is_none());
        assert!(!t.pending());
    }

    #[test]
    fn global_search_throttled_until_interval_elapses() {
        let tuning = RelocTuning {
            global_interval_us: 60_000,
            ..RelocTuning::default()
        };
        let mut t = RelocTracker::<Pose3>::new(tuning);
        assert!(t.step(0, |_| None, || Some(pose(1.0))).is_none());
        // Pending clears after a failed verify; immediate re-search must be throttled.
        assert!(t.step(10_000, |_| None, || None).is_none());
        assert!(!t.pending());
        // Before the interval elapses, a global hit would be suppressed — verify by
        // counting invocations past the throttle boundary.
        let mut calls = 0;
        assert!(
            t.step(
                20_000,
                |_| None,
                || {
                    calls += 1;
                    None
                }
            )
            .is_none()
        );
        assert_eq!(calls, 0, "global search must stay throttled at 20 ms");
        assert!(
            t.step(
                80_000,
                |_| None,
                || {
                    calls += 1;
                    None
                }
            )
            .is_none()
        );
        assert_eq!(calls, 1, "global search runs once the interval elapses");
    }

    #[test]
    fn final_confirmation_frame_runs_independent_search() {
        let mut t = RelocTracker::<Pose3>::new(RelocTuning::default());
        assert!(t.step(1_000, |_| None, || Some(pose(10.0))).is_none());
        assert!(t.step(1_000, |_| Some(pose(11.0)), || None).is_none());
        // hits == 2: the independent global closure must run, not the local verify.
        let mut verify_calls = 0;
        let accepted = t.step(
            1_000,
            |_| {
                verify_calls += 1;
                Some(pose(12.0))
            },
            || Some(pose(12.5)),
        );
        assert_eq!(verify_calls, 0);
        assert_eq!(accepted, Some(pose(12.5)));
    }

    #[test]
    fn abort_keeps_throttle_and_reset_rearms_it() {
        let tuning = RelocTuning {
            global_interval_us: 60_000,
            ..RelocTuning::default()
        };
        let mut t = RelocTracker::<Pose3>::new(tuning);
        assert!(t.step(0, |_| None, || Some(pose(1.0))).is_none());
        t.abort();
        assert!(!t.pending());
        let mut calls = 0;
        assert!(
            t.step(
                10_000,
                |_| None,
                || {
                    calls += 1;
                    None
                }
            )
            .is_none()
        );
        assert_eq!(calls, 0, "abort must keep the throttle armed");
        t.reset();
        assert!(
            t.step(
                10_000,
                |_| None,
                || {
                    calls += 1;
                    None
                }
            )
            .is_none()
        );
        assert_eq!(calls, 1, "reset must re-arm the throttle");
    }
}
