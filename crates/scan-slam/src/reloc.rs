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
    let d_piv = [
        p_m[0] - p_cand[0],
        p_m[1] - p_cand[1],
        p_m[2] - p_cand[2],
    ];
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
