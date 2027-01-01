//! Single producer, separate decoder. Frame storage returns to the pump on drop.
use super::Fault;
use std::{
    io,
    sync::{
        Arc, Weak,
        atomic::{AtomicU64, Ordering},
        mpsc::{self, Receiver, SyncSender, TryRecvError, TrySendError},
    },
};
const SLOTS: usize = 8;
pub struct Frame {
    /// Raw UVC presentation timestamp, not host microseconds.
    pub pts: u32,
    /// Host monotonic timestamp when the pump handled EOF, not exposure time.
    pub receipt_us: i64,
    /// Largest intra-frame interval between userspace completions, not bus timing.
    pub(crate) pump_gap_us: u64,
    /// Producer snapshot: later losses must not reset already queued IR2 frames.
    pub(crate) drops_before: u64,
    data: Vec<u8>,
    recycle: SyncSender<Vec<u8>>,
}
impl Frame {
    pub fn bytes(&self) -> &[u8] {
        &self.data
    }
}
impl Drop for Frame {
    fn drop(&mut self) {
        let _ = self.recycle.try_send(std::mem::take(&mut self.data));
    }
}
pub struct Producer {
    free: Receiver<Vec<u8>>,
    recycle: SyncSender<Vec<u8>>,
    ready: SyncSender<Result<Frame, Fault>>,
    dropped: Weak<AtomicU64>,
}
pub struct Consumer {
    ready: Receiver<Result<Frame, Fault>>,
    dropped: Arc<AtomicU64>,
}
impl Consumer {
    /// Blocking: call on the worker, never on the USB or UI thread.
    pub fn recv(&self) -> Result<Result<Frame, Fault>, mpsc::RecvError> {
        self.ready.recv()
    }
    /// Includes undelivered faults. Nonzero means the recording cannot be complete.
    pub fn dropped(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }
}
pub fn channel() -> (Producer, Consumer) {
    let (recycle, free) = mpsc::sync_channel(SLOTS);
    let (ready, rx) = mpsc::sync_channel(SLOTS);
    let dropped = Arc::new(AtomicU64::new(0));
    for _ in 0..SLOTS {
        recycle
            .try_send(Vec::with_capacity(super::super::MAX_FRAME))
            .unwrap();
    }
    (
        Producer {
            free,
            recycle,
            ready,
            dropped: Arc::downgrade(&dropped),
        },
        Consumer { ready: rx, dropped },
    )
}
pub(super) type Item<'a> = Result<(&'a mut Vec<u8>, u32, i64, u64), Fault>;
impl Producer {
    fn overflow(&self) -> io::Result<()> {
        let count = self.dropped.upgrade().ok_or(io::ErrorKind::BrokenPipe)?;
        count.fetch_add(1, Ordering::Relaxed);
        Ok(())
    }

    pub(super) fn offer(&mut self, item: Item<'_>) -> io::Result<()> {
        let msg = match item {
            Ok((data, pts, receipt_us, pump_gap_us)) => {
                let mut spare = match self.free.try_recv() {
                    Ok(v) => v,
                    Err(TryRecvError::Empty) => return self.overflow(),
                    Err(TryRecvError::Disconnected) => return Err(io::ErrorKind::BrokenPipe.into()),
                };
                spare.clear();
                Ok(Frame {
                    pts,
                    receipt_us,
                    pump_gap_us,
                    drops_before: self
                        .dropped
                        .upgrade()
                        .ok_or(io::ErrorKind::BrokenPipe)?
                        .load(Ordering::Relaxed),
                    data: std::mem::replace(data, spare),
                    recycle: self.recycle.clone(),
                })
            }
            Err(e) => Err(e),
        };
        match self.ready.try_send(msg) {
            Ok(()) => Ok(()),
            Err(TrySendError::Full(_)) => self.overflow(),
            Err(TrySendError::Disconnected(_)) => Err(io::ErrorKind::BrokenPipe.into()),
        }
    }
}
#[cfg(test)]
mod tests;
