//! Live paired receiver. Caller owns exclusive control claims and shutdown.
use super::super::queue::{self, handoff};
use super::{Eye, Pairs};
use nusb::{
    Endpoint,
    transfer::{Bulk, In},
};
use std::{
    io,
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    thread,
    time::{Duration, Instant},
};
#[derive(Default, Debug)]
pub struct Counts {
    pub startup: u64,
    pub faults: u64,
    /// Consecutive malformed payloads between assembled frames count once.
    pub fault_bursts: u64,
    pub first_fault_after: Option<u64>,
    pub last_fault_after: Option<u64>,
    pub frames: u64,
    pub rejected: u64,
    pub dropped: u64,
}
impl Counts {
    fn fault(&mut self) {
        if self.frames == 0 {
            self.startup += 1
        } else {
            self.faults += 1;
            self.first_fault_after.get_or_insert(self.frames);
            if self.last_fault_after.replace(self.frames) != Some(self.frames) {
                self.fault_bursts += 1;
            }
        }
    }
    fn frame(&mut self, valid: bool) {
        self.frames += 1;
        self.rejected += u64::from(!valid);
    }
}
pub struct Image {
    eye: Eye,
    pub sequence: u32,
    pub original: handoff::Frame,
    pub gray: Vec<u8>,
    pub(crate) low2: Option<Vec<u8>>,
}
use crate::{CaptureRecord, SessionPacket};
pub fn records(
    eye: Eye,
    sequence: u32,
    timestamp_us: i64,
    pts: u32,
    data: &[u8],
    rejected: bool,
) -> Vec<CaptureRecord> {
    let kind = match eye {
        Eye::Left => 1,
        Eye::Right => 2,
    };
    let meta = |kind, payload| CaptureRecord {
        kind,
        width: 0,
        height: 0,
        fourcc: 0,
        sequence,
        timestamp_us,
        payload,
    };
    let mut timing = Vec::with_capacity(32);
    timing.extend_from_slice(&[2, kind, 0, 0]);
    timing.extend_from_slice(&sequence.to_le_bytes());
    timing.extend_from_slice(&timestamp_us.to_le_bytes());
    timing.extend_from_slice(&timestamp_us.to_le_bytes());
    timing.extend_from_slice(&0u32.to_le_bytes());
    timing.extend_from_slice(&pts.to_le_bytes());
    let mut batch = vec![
        CaptureRecord {
            width: 1920,
            height: 1200,
            fourcc: crate::v4l2::FOURCC_MJPG,
            ..meta(kind, data.to_vec())
        },
        meta(13, timing),
    ];
    if rejected {
        let mut reason = vec![kind];
        reason.extend_from_slice(&sequence.to_le_bytes());
        reason.extend_from_slice(&1u16.to_le_bytes());
        batch.push(meta(12, reason));
    }
    batch
}
/// Keep together until delivery. This is pair availability time, not exposure.
pub fn packets([left, right]: [Image; 2], is_laser_frame: bool) -> io::Result<[SessionPacket; 2]> {
    if left.original.pts != right.original.pts
        || !matches!((left.eye, right.eye), (Eye::Left, Eye::Right))
    {
        return Err(io::ErrorKind::InvalidData.into());
    }
    let timestamp_us = left.original.receipt_us.max(right.original.receipt_us);
    Ok([
        SessionPacket::Ir1 {
            sequence: left.sequence,
            timestamp_us,
            width: 1920,
            height: 1200,
            gray8: left.gray,
            is_laser_frame,
        },
        SessionPacket::Ir2 {
            sequence: right.sequence,
            timestamp_us,
            width: 1920,
            height: 1200,
            gray8: right.gray,
        },
    ])
}
use super::super::ir2;

fn decode(eye: Eye, data: &[u8], pts: u32, right: &mut ir2::Decoder) -> Result<Vec<u8>, String> {
    match eye {
        Eye::Left => crate::rle::extract_gray8_from_rle(data, 1920, 1200),
        Eye::Right => right.decode(data, pts),
    }
}
fn decode_image(
    eye: Eye,
    data: &[u8],
    pts: u32,
    right: &mut ir2::Decoder,
    precision: bool,
) -> Result<(Vec<u8>, Option<Vec<u8>>), String> {
    if precision && matches!(eye, Eye::Left) {
        return crate::rle::extract_gray8_with_low2_from_rle(data, 1920, 1200)
            .map(|(gray, low)| (gray, Some(low)));
    }
    decode(eye, data, pts, right).map(|gray| (gray, None))
}

fn read_depth(eye: Eye) -> usize {
    match eye {
        Eye::Left => queue::IR1_DEPTH,
        Eye::Right => 32,
    }
}

/// Consume paired images in left/right order. Never block the USB pumps on
/// decoding or downstream work. Returns per-eye counters and unmatched count.
pub fn run(
    endpoints: [Endpoint<Bulk, In>; 2],
    stop: impl Fn() -> bool + Sync,
    deliver: impl FnMut([Image; 2]) -> io::Result<()>,
) -> io::Result<([Counts; 2], u64)> {
    run_observed(endpoints, stop, |_, _, _, _| {}, deliver)
}
/// Observe every assembled original before pairing, including decoder rejects.
/// Observer must not block. Check counts for handoff and framing losses at stop.
pub fn run_observed(
    endpoints: [Endpoint<Bulk, In>; 2],
    stop: impl Fn() -> bool + Sync,
    observe: impl Fn(Eye, u32, &handoff::Frame, Option<&str>) + Sync,
    deliver: impl FnMut([Image; 2]) -> io::Result<()>,
) -> io::Result<([Counts; 2], u64)> {
    let precision = super::super::requested_geometry().is_some();
    run_interlocked(endpoints, stop, observe, deliver, &|| {}, precision)
}

pub(crate) fn run_interlocked(
    endpoints: [Endpoint<Bulk, In>; 2],
    stop: impl Fn() -> bool + Sync,
    observe: impl Fn(Eye, u32, &handoff::Frame, Option<&str>) + Sync,
    mut deliver: impl FnMut([Image; 2]) -> io::Result<()>,
    before_cancel: &(impl Fn() + Sync),
    precision: bool,
) -> io::Result<([Counts; 2], u64)> {
    if endpoints.each_ref().map(|ep| ep.endpoint_address()) != [0x81, 0x82] {
        return Err(io::ErrorKind::InvalidInput.into());
    }
    eprintln!(
        "Raptor USB read depth: IR1={} IR2={}",
        read_depth(Eye::Left),
        read_depth(Eye::Right)
    );
    let cancel = AtomicBool::new(false);
    let stopping = || cancel.load(Ordering::Acquire) || stop();
    thread::scope(|scope| {
        let (send, recv) = mpsc::sync_channel(8);
        // Also stop both pumps on an unwinding callback or spawn failure.
        struct Abort<'a>(&'a AtomicBool);
        impl Drop for Abort<'_> {
            fn drop(&mut self) {
                self.0.store(true, Ordering::Release);
            }
        }
        let _abort = Abort(&cancel);
        let mut workers = Vec::new();
        for (eye, ep) in [Eye::Left, Eye::Right].into_iter().zip(endpoints) {
            let (tx, rx) = handoff::channel();
            let send = send.clone();
            let abort = &cancel;
            let pump = scope.spawn(move || {
                let r = queue::run_interlocked(
                    ep,
                    read_depth(eye),
                    || abort.load(Ordering::Acquire),
                    tx,
                    before_cancel,
                    || !stopping(),
                );
                abort.store(true, Ordering::Release);
                r
            });
            let observe = &observe;
            let decoder = scope.spawn(move || {
                let mut counts = Counts::default();
                let mut max_gap_us = [0_u64; 2];
                // Epoch-local state. Process every IR2 before pairing, even when IR1 failed.
                let mut right = ir2::Decoder::default();
                let mut dropped = 0;
                while let Ok(item) = rx.recv() {
                    let Ok(original) = item else {
                        right.discontinuity();
                        counts.fault();
                        continue;
                    };
                    let now_dropped = original.drops_before;
                    if dropped != now_dropped {
                        right.discontinuity();
                        dropped = now_dropped;
                    }
                    let before = right.pending_blocks();
                    let pixels =
                        decode_image(eye, original.bytes(), original.pts, &mut right, precision);
                    if before != right.pending_blocks() {
                        eprintln!(
                            "IR2 JPEG boundary: PTS={}, buffered blocks {before} -> {}",
                            original.pts,
                            right.pending_blocks()
                        );
                    }
                    let sequence = counts.frames as u32;
                    let bucket = usize::from(pixels.is_err());
                    max_gap_us[bucket] = max_gap_us[bucket].max(original.pump_gap_us);
                    observe(
                        eye,
                        sequence,
                        &original,
                        pixels.as_ref().err().map(String::as_str),
                    );
                    counts.frame(pixels.is_ok());
                    // Keep archiving frames already handed off before Stop, without blocking on preview.
                    if !stopping() && let Ok((gray, low2)) = pixels
                        && send
                            .send(Image {
                                eye,
                                sequence,
                                original,
                                gray,
                                low2,
                            })
                            .is_err()
                    {
                        break;
                    }
                }
                counts.dropped = rx.dropped();
                if matches!(eye, Eye::Left) {
                    eprintln!(
                        "IR1 userspace max intra-frame gap (us): valid={} rejected={} rejects={}/{}",
                        max_gap_us[0], max_gap_us[1], counts.rejected, counts.frames
                    );
                }
                counts
            });
            workers.push((pump, decoder));
        }
        drop(send);
        let mut pairs = Pairs::default();
        let mut result = Ok(());
        let mut last = Instant::now();
        while !stopping() {
            if last.elapsed() > Duration::from_millis(750) {
                result = Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "no decoded IR pair for 750 ms",
                ));
                break;
            }
            let im = match recv.recv_timeout(Duration::from_millis(10)) {
                Ok(x) => x,
                Err(mpsc::RecvTimeoutError::Timeout) => continue,
                Err(_) => break,
            };
            if let Some(pair) = pairs.push(im.eye, im.original.pts, im.original.receipt_us, im) {
                last = Instant::now();
                result = deliver(pair);
                if result.is_err() {
                    break;
                }
            }
        }
        // Keep both USB queues serviced until the control transfer and readback finish.
        before_cancel();
        cancel.store(true, Ordering::Release);
        drop(recv);
        let mut counts = [Counts::default(), Counts::default()];
        for ((pump, decoder), out) in workers.into_iter().zip(&mut counts) {
            result = result.and(
                pump.join()
                    .map_err(|_| io::Error::other("USB worker panicked"))?,
            );
            *out = decoder
                .join()
                .map_err(|_| io::Error::other("decoder panicked"))?;
        }
        result.map(|_| (counts, pairs.discarded()))
    })
}
#[cfg(test)]
mod tests;
