//! Bounded stereo pairing in the shared V4L2 CLOCK_MONOTONIC time domain.
use crate::traits::SessionPacket;
use std::collections::VecDeque;
use std::time::{Duration, Instant};

#[derive(Debug)]
pub struct StereoPair {
    pub ir1: SessionPacket,
    pub ir2: SessionPacket,
}

/// Default 5 ms tolerance is below half a 50 Hz strobe period. Frames are consumed once;
/// delayed arrivals are retained, but mismatched dimensions and stale frames never pair.
pub struct StereoSynchronizer {
    left: VecDeque<SessionPacket>,
    right: VecDeque<SessionPacket>,
    tolerance_us: u64,
    pub discarded: u64,
    discard_window: Option<(Instant, Instant, u64)>,
    /// Full dropped packets are retained only for an explicitly requested offline audit.
    discarded_packets: Option<Vec<SessionPacket>>,
}

impl Default for StereoSynchronizer {
    fn default() -> Self {
        Self::with_tolerance_us(5_000)
    }
}

impl StereoSynchronizer {
    pub fn with_tolerance_us(tolerance_us: u64) -> Self {
        Self {
            left: VecDeque::new(),
            right: VecDeque::new(),
            tolerance_us,
            discarded: 0,
            discard_window: None,
            discarded_packets: None,
        }
    }

    pub fn tolerance_us(&self) -> u64 {
        self.tolerance_us
    }

    /// Construct a synchronizer that losslessly retains discarded packets until drained.
    ///
    /// This is for bounded offline replay work that drains after each push. Live callers
    /// should use [`Self::default`] or [`Self::with_tolerance_us`], which retain only the
    /// discard count and bounded pending pairing queues.
    pub fn with_lossless_audit() -> Self {
        let mut synchronizer = Self::default();
        synchronizer.discarded_packets = Some(Vec::new());
        synchronizer
    }

    /// Return packets pairing has already discarded, without disturbing pending frames.
    /// Returns an empty vector unless this synchronizer was built with
    /// [`Self::with_lossless_audit`].
    pub fn take_discarded_packets(&mut self) -> Vec<SessionPacket> {
        self.discarded_packets
            .as_mut()
            .map(std::mem::take)
            .unwrap_or_default()
    }

    /// Return retained audit packets plus the final unmatched tail. Without explicit
    /// lossless audit, only the bounded pending tail is available; historical drops
    /// retain their count, not their payload. Pairing decisions/counts are unchanged.
    pub fn drain_unpaired(&mut self) -> Vec<SessionPacket> {
        let mut packets = self.take_discarded_packets();
        packets.extend(self.left.drain(..));
        packets.extend(self.right.drain(..));
        packets
    }

    fn record_discarded(&mut self, packet: SessionPacket) {
        self.discarded += 1;
        if let Some(discarded_packets) = &mut self.discarded_packets {
            discarded_packets.push(packet);
        }
    }
}
fn metadata(p: &SessionPacket) -> Option<(i64, u32, u32)> {
    match p {
        SessionPacket::Ir1 {
            timestamp_us,
            width,
            height,
            ..
        }
        | SessionPacket::Ir2 {
            timestamp_us,
            width,
            height,
            ..
        } => Some((*timestamp_us, *width, *height)),
        _ => None,
    }
}
impl StereoSynchronizer {
    /// Use enqueue instants, not camera clocks (which can jump), and never
    /// count time spent waiting for reconstruction as a sync failure.
    pub fn push_timed(&mut self, packet: SessionPacket, queued: Instant) -> Option<StereoPair> {
        let before = self.discarded;
        let pair = self.push(packet);
        if pair.is_none() && self.discarded > before {
            let (_, last, count) = self.discard_window.get_or_insert((queued, queued, 0));
            *last = queued;
            *count += self.discarded - before;
        }
        pair
    }

    pub fn sustained_mismatch(&self, duration: Duration) -> bool {
        self.discard_window.is_some_and(|(first, last, count)| {
            count >= 16 && last.saturating_duration_since(first) >= duration
        })
    }

    pub fn push(&mut self, packet: SessionPacket) -> Option<StereoPair> {
        let queue = match packet {
            SessionPacket::Ir1 { .. } => &mut self.left,
            SessionPacket::Ir2 { .. } => &mut self.right,
            _ => return None,
        };
        let ts = metadata(&packet).unwrap().0;
        let pos = queue
            .iter()
            .position(|p| metadata(p).unwrap().0 > ts)
            .unwrap_or(queue.len());
        queue.insert(pos, packet);
        let overflow = (queue.len() > 8).then(|| queue.pop_front().unwrap());
        if let Some(packet) = overflow {
            self.record_discarded(packet);
        }
        while let (Some(a), Some(b)) = (self.left.front(), self.right.front()) {
            let (ta, wa, ha) = metadata(a).unwrap();
            let (tb, wb, hb) = metadata(b).unwrap();
            if ta.abs_diff(tb) <= self.tolerance_us && (wa, ha) == (wb, hb) {
                self.discard_window = None;
                return Some(StereoPair {
                    ir1: self.left.pop_front().unwrap(),
                    ir2: self.right.pop_front().unwrap(),
                });
            }
            let discarded = if ta <= tb {
                self.left.pop_front().unwrap()
            } else {
                self.right.pop_front().unwrap()
            };
            self.record_discarded(discarded);
        }
        None
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn frame(left: bool, t: i64) -> SessionPacket {
        if left {
            SessionPacket::Ir1 {
                sequence: 0,
                timestamp_us: t,
                width: 2,
                height: 2,
                gray8: vec![0; 4],
                is_laser_frame: true,
            }
        } else {
            SessionPacket::Ir2 {
                sequence: 0,
                timestamp_us: t,
                width: 2,
                height: 2,
                gray8: vec![0; 4],
            }
        }
    }
    #[test]
    fn pairs_delayed_arrivals_once_and_rejects_stale_strobe_phase() {
        let mut s = StereoSynchronizer::default();
        assert!(s.push(frame(true, 100_000)).is_none());
        assert!(s.push(frame(false, 102_000)).is_some());
        assert!(s.push(frame(false, 102_000)).is_none());
        assert!(s.push(frame(true, 120_000)).is_none());
        assert_eq!(s.discarded, 1);
        assert!(s.push(frame(false, 120_500)).is_some());
    }
    #[test]
    fn bounds_unpaired_memory() {
        let mut s = StereoSynchronizer::default();
        for i in 0..100 {
            s.push(frame(true, i * 20_000));
        }
        assert_eq!(s.left.len(), 8);
        assert_eq!(s.discarded, 92);
        assert!(
            s.take_discarded_packets().is_empty(),
            "the default live synchronizer must not retain dropped image payloads"
        );
        assert_eq!(s.drain_unpaired().len(), 8);
    }

    #[test]
    fn lossless_audit_drained_each_push_preserves_dropped_and_tail_identities() {
        let mut s = StereoSynchronizer::with_lossless_audit();
        let mut packets = Vec::new();
        for sequence in 0..10 {
            let mut packet = frame(true, i64::from(sequence) * 20_000);
            if let SessionPacket::Ir1 { sequence: id, .. } = &mut packet {
                *id = sequence;
            }
            assert!(s.push(packet).is_none());
            packets.extend(s.take_discarded_packets());
        }
        packets.extend(s.drain_unpaired());

        assert_eq!(s.discarded, 2);
        assert_eq!(packets.len(), 10);
        let identities: Vec<_> = packets
            .iter()
            .map(|packet| match packet {
                SessionPacket::Ir1 {
                    sequence,
                    timestamp_us,
                    ..
                } => (*sequence, *timestamp_us),
                _ => panic!("audit must contain only submitted IR1 packets"),
            })
            .collect();
        assert_eq!(
            identities,
            (0..10).map(|id| (id, i64::from(id) * 20_000)).collect::<Vec<_>>()
        );
    }
}
