//! Per-camera 2D blob track continuity for NIR marker streams.
//!
//! Detection is stateless per frame; this module carries blob identities across frames with a
//! constant-velocity prediction and a speed-scaled assignment gate. The track IDs feed
//! [`scan_cal::board::triangulate_nir_markers_sized_tracked`], which rewards stereo pairs that
//! reproduce the previous frame's pairing — disambiguating adjacent markers under fast motion and
//! re-pairing correctly after brief blinks. Assignments are greedy-unique on predicted distance,
//! deterministic, and never reject a detection: an unassignable blob simply starts a new track.

/// Consecutive missed frames a track survives before expiring. Five frames at ~30 fps covers a
/// typical occlusion or exposure blink without holding stale identities indefinitely.
const TRACK_MAX_MISSED: u32 = 5;
/// Weight of the newest displacement in the per-frame velocity EMA.
const VELOCITY_ALPHA: f64 = 0.5;
/// Base assignment gate in px. Covers centroid jitter plus one frame of moderate hand motion at
/// zero learned velocity; larger jumps simply start a new track (best-effort continuity).
const TRACK_GATE_BASE_PX: f64 = 12.0;
/// Additional gate per px/frame of predicted speed, so fast sweeps stay assignable.
const TRACK_GATE_SPEED_PX: f64 = 4.0;

/// One tracked blob: last observed position, smoothed velocity, and miss counter.
#[derive(Debug, Clone)]
struct Track {
    id: u32,
    u: f64,
    v: f64,
    vu: f64,
    vv: f64,
    missed: u32,
}

/// Stable 2D identities for one camera's blob stream across frames.
#[derive(Debug, Clone, Default)]
pub struct BlobTrackSet {
    next_id: u32,
    tracks: Vec<Track>,
}

impl BlobTrackSet {
    pub fn new() -> Self {
        Self::default()
    }

    /// Number of live tracks (observed this frame or coasting).
    pub fn len(&self) -> usize {
        self.tracks.len()
    }

    pub fn is_empty(&self) -> bool {
        self.tracks.is_empty()
    }

    /// Tracks that saw no detection this frame but are still coasting.
    pub fn coasting(&self) -> usize {
        self.tracks.iter().filter(|t| t.missed > 0).count()
    }

    /// Assign every detection to a predicted track, starting new tracks for the rest.
    ///
    /// Returns one track ID per detection, in input order. Each track predicts forward by its
    /// velocity over the frames elapsed since its last observation; the closest gated
    /// (track, detection) pair claims the detection (greedy unique assignment, deterministic).
    /// An unassignable detection simply starts a new track.
    pub fn update(&mut self, uv: &[(f64, f64)]) -> Vec<u32> {
        // Frames elapsed since each track's last observation, including this frame.
        for t in &mut self.tracks {
            t.missed += 1;
        }

        // Hoist velocity prediction and squared gate per track outside the detection loop.
        let predicted: Vec<(f64, f64, f64)> = self
            .tracks
            .iter()
            .map(|t| {
                let span = f64::from(t.missed);
                let pred_u = t.u + t.vu * span;
                let pred_v = t.v + t.vv * span;
                let speed = (t.vu * t.vu + t.vv * t.vv).sqrt();
                let gate = TRACK_GATE_BASE_PX + TRACK_GATE_SPEED_PX * speed;
                (pred_u, pred_v, gate * gate)
            })
            .collect();

        // Greedy unique assignment on squared distance to the velocity-predicted position.
        let mut pairs: Vec<(f64, usize, usize)> = Vec::new();
        for (di, &(du, dv)) in uv.iter().enumerate() {
            for (ti, &(pred_u, pred_v, gate2)) in predicted.iter().enumerate() {
                let d2 = (pred_u - du).powi(2) + (pred_v - dv).powi(2);
                if d2 <= gate2 {
                    pairs.push((d2, ti, di));
                }
            }
        }
        pairs.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        let mut assigned_track = vec![false; self.tracks.len()];
        let mut assigned_det = vec![false; uv.len()];
        let mut ids = vec![0u32; uv.len()];
        for &(_, ti, di) in &pairs {
            if assigned_track[ti] || assigned_det[di] {
                continue;
            }
            assigned_track[ti] = true;
            assigned_det[di] = true;
            let (du, dv) = uv[di];
            let t = &mut self.tracks[ti];
            // Velocity EMA over the per-frame displacement since the last observation; a track
            // that coasted k frames averages over k+1 frames (missed already includes this one).
            let span = f64::from(t.missed);
            t.vu = (1.0 - VELOCITY_ALPHA) * t.vu + VELOCITY_ALPHA * (du - t.u) / span;
            t.vv = (1.0 - VELOCITY_ALPHA) * t.vv + VELOCITY_ALPHA * (dv - t.v) / span;
            t.u = du;
            t.v = dv;
            t.missed = 0;
            ids[di] = t.id;
        }

        // Expire dead tracks, register new blobs.
        self.tracks.retain(|t| t.missed <= TRACK_MAX_MISSED);
        for (di, &assigned) in assigned_det.iter().enumerate() {
            if !assigned {
                let id = self.next_id;
                self.next_id += 1;
                self.tracks.push(Track {
                    id,
                    u: uv[di].0,
                    v: uv[di].1,
                    vu: 0.0,
                    vv: 0.0,
                    missed: 0,
                });
                ids[di] = id;
            }
        }
        ids
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn static_blob_keeps_one_identity() {
        let mut set = BlobTrackSet::new();
        let frames: Vec<&[(f64, f64)]> =
            vec![&[(100.0, 200.0)], &[(100.2, 199.8)], &[(100.1, 200.0)]];
        let mut out = Vec::new();
        for f in &frames {
            out.push(set.update(f));
        }
        assert_eq!(out, vec![vec![0], vec![0], vec![0]]);
        assert_eq!(set.len(), 1);
    }

    #[test]
    fn moving_blob_keeps_identity_and_learns_velocity() {
        let mut set = BlobTrackSet::new();
        let mut u = 50.0;
        let first = set.update(&[(u, 50.0)])[0];
        for _ in 0..6 {
            u += 3.0;
            assert_eq!(
                set.update(&[(u, 50.0)])[0],
                first,
                "identity lost during constant motion"
            );
        }
        assert!(
            set.tracks[0].vu > 2.0,
            "velocity should converge toward 3 px/frame, got {}",
            set.tracks[0].vu
        );
        assert_eq!(set.len(), 1);
    }

    #[test]
    fn blink_within_coast_limit_reuses_identity() {
        let mut set = BlobTrackSet::new();
        assert_eq!(set.update(&[(80.0, 90.0)]), vec![0]);
        // Three missed frames (within TRACK_MAX_MISSED), blob static.
        for _ in 0..3 {
            set.update(&[]);
        }
        assert_eq!(set.coasting(), 1);
        assert_eq!(
            set.update(&[(80.0, 90.0)]),
            vec![0],
            "coasting track should re-claim"
        );
    }

    #[test]
    fn blink_beyond_coast_limit_starts_new_identity() {
        let mut set = BlobTrackSet::new();
        assert_eq!(set.update(&[(80.0, 90.0)]), vec![0]);
        for _ in 0..=TRACK_MAX_MISSED as usize {
            set.update(&[]);
        }
        assert!(set.is_empty(), "track should expire after the miss limit");
        assert_eq!(
            set.update(&[(80.0, 90.0)]),
            vec![1],
            "reborn blob gets a fresh ID"
        );
    }

    #[test]
    fn fast_sweep_stays_assigned() {
        let mut set = BlobTrackSet::new();
        assert_eq!(set.update(&[(10.0, 10.0)]), vec![0]);
        // 12 px/frame sweep: the gate scales with learned speed, identity must survive.
        for step in 1..=8 {
            let ids = set.update(&[(10.0 + 12.0 * step as f64, 10.0)]);
            assert_eq!(ids, vec![0], "lost identity at sweep step {step}");
        }
    }

    #[test]
    fn gradual_crossing_keeps_identities_apart() {
        let mut set = BlobTrackSet::new();
        assert_eq!(set.update(&[(100.0, 100.0), (140.0, 100.0)]), vec![0, 1]);
        // Two blobs approach and pass each other 5 px/frame; each stays near its own
        // prediction, so identities must not swap.
        for step in 1..=8 {
            let s = step as f64;
            let ids = set.update(&[(100.0 + 5.0 * s, 100.0), (140.0 - 5.0 * s, 100.0)]);
            assert_eq!(ids, vec![0, 1], "identities swapped at step {step}");
        }
    }

    #[test]
    fn teleport_outside_gate_starts_new_track() {
        let mut set = BlobTrackSet::new();
        assert_eq!(set.update(&[(10.0, 10.0)]), vec![0]);
        let ids = set.update(&[(200.0, 200.0)]);
        assert_eq!(
            ids,
            vec![1],
            "detection beyond the gate must not hijack the old track"
        );
        assert_eq!(set.len(), 2, "old track coasts, new track born");
    }
}
