//! Bounded stereo pairing in the shared V4L2 CLOCK_MONOTONIC time domain.
use crate::traits::SessionPacket;
use std::collections::VecDeque;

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
        }
    }

    pub fn tolerance_us(&self) -> u64 {
        self.tolerance_us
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
        if queue.len() > 8 {
            queue.pop_front();
            self.discarded += 1;
        }
        while let (Some(a), Some(b)) = (self.left.front(), self.right.front()) {
            let (ta, wa, ha) = metadata(a).unwrap();
            let (tb, wb, hb) = metadata(b).unwrap();
            if ta.abs_diff(tb) <= self.tolerance_us && (wa, ha) == (wb, hb) {
                return Some(StereoPair {
                    ir1: self.left.pop_front().unwrap(),
                    ir2: self.right.pop_front().unwrap(),
                });
            }
            if ta <= tb {
                self.left.pop_front();
            } else {
                self.right.pop_front();
            }
            self.discarded += 1;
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
    }
}
