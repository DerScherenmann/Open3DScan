//! Replay only recordings explicitly tagged by the seven-line V4L2 driver.
use super::*;
use scan_driver::transport::raptor_ir2::V4lDecoder;
use std::collections::VecDeque;

struct Sample {
    gap: Option<std::ops::Range<usize>>,
    key: (u32, i64),
    pts: Option<u32>,
    low: Option<Vec<u8>>,
}

#[derive(Default)]
pub(super) struct V4lReplay {
    pub(super) recover: bool,
    pub(super) gap: Option<std::ops::Range<usize>>,
    pub(super) right: V4lDecoder,
    samples: [VecDeque<Sample>; 2],
}

impl V4lReplay {
    pub(super) fn decode(
        &mut self,
        rec: &RawRecord,
        flags: u32,
        pts: Option<u32>,
    ) -> Result<Vec<u8>, String> {
        let right = rec.kind == StreamKind::Ir2;
        if flags & 0x40 != 0 || rec.payload.is_empty() {
            if right {
                self.right.discontinuity();
            }
            return Err("rejected V4L2 buffer".into());
        }
        let mut gap = None;
        let (gray, low) = if right {
            (
                self.right
                    .decode(&rec.payload, rec.sequence, rec.timestamp_us, pts)?,
                None,
            )
        } else {
            let (gray, low) =
                scan_driver::rle::extract_gray8_with_low2_from_rle(&rec.payload, 1920, 1200)
                    .or_else(|error| {
                        if !self.recover { return Err(error); }
                        let partial = scan_driver::rle::recover_ir1(&rec.payload).ok_or(error)?;
                        gap = Some(partial.gap);
                        Ok((partial.gray, partial.low))
                    })?;
            (gray, Some(low))
        };
        let q = &mut self.samples[usize::from(right)];
        // StereoSynchronizer holds up to eight pending packets per eye.
        if q.len() >= 9 {
            q.pop_front();
        }
        q.push_back(Sample {
            gap,
            key: (rec.sequence, rec.timestamp_us),
            pts,
            low,
        });
        Ok(gray)
    }

    pub(super) fn take(&mut self, pair: &StereoPair) -> Result<Option<Vec<u8>>, String> {
        let mut sample = |eye: usize, packet: &SessionPacket| {
            let key = match packet {
                SessionPacket::Ir1 {
                    sequence,
                    timestamp_us,
                    ..
                }
                | SessionPacket::Ir2 {
                    sequence,
                    timestamp_us,
                    ..
                } => (*sequence, *timestamp_us),
                _ => return None,
            };
            let queue = &mut self.samples[eye];
            queue.remove(queue.iter().position(|s| s.key == key)?)
        };
        let left = sample(0, &pair.ir1).ok_or("missing IR1 sample")?;
        let right = sample(1, &pair.ir2).ok_or("missing IR2 sample")?;
        if left.pts.zip(right.pts).is_some_and(|(a, b)| a != b) {
            return Ok(None);
        }
        self.gap = left.gap;
        Ok(left.low)
    }
}
