//! Raptor seven-line MJPG at 50 Hz. Keep V4L2 and UVC clocks distinct.
use super::raptor_bulk::ir2::Decoder;

#[derive(Default)]
pub struct V4lDecoder {
    jpeg: Decoder,
    previous: Option<(u32, i64, Option<u32>)>,
}

impl V4lDecoder {
    pub fn reset(&mut self) {
        self.previous = None;
        self.jpeg.reset();
    }

    /// Drop timing and buffered bits after transport loss without losing the restart anchor.
    pub fn discontinuity(&mut self) {
        self.previous = None;
        self.jpeg.discontinuity();
    }

    pub fn pending_blocks(&self) -> usize {
        self.jpeg.pending_blocks()
    }

    /// Call in dequeue order, before stereo pairing. Never infer a device PTS
    /// from kernel time. Either clock may veto a join; missing UVCH is normal.
    pub fn decode(
        &mut self,
        data: &[u8],
        sequence: u32,
        kernel_us: i64,
        uvc_pts: Option<u32>,
    ) -> Result<Vec<u8>, String> {
        if let Some((seq, time, pts)) = self.previous {
            let consecutive = sequence == seq.wrapping_add(1)
                && time > 0
                && (15000..=25000).contains(&kernel_us.saturating_sub(time));
            let disagree = pts
                .zip(uvc_pts)
                .is_some_and(|(a, b)| !(15000..=25000).contains(&b.wrapping_sub(a)));
            if !consecutive || disagree {
                self.discontinuity();
            }
        }
        // V4L2 replay contained both 36,001 and 36,002 complete blocks.
        let result = self.jpeg.decode_at(data, kernel_us as u32, 2);
        if result.is_ok() || self.jpeg.confirming() {
            self.previous = Some((sequence, kernel_us, uvc_pts));
        } else {
            self.previous = None;
        }
        result
    }
}
