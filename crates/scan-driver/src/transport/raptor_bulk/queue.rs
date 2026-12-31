//! Ordered asynchronous IR reads and bulk endpoint stop. No emitter writes.
use super::{Fault, Ir1Assembler};
use nusb::{
    Endpoint,
    transfer::{Buffer, Bulk, Completion, In},
};
use std::{
    io,
    time::{Duration, Instant},
};
pub mod handoff;
pub(super) const SIZE: usize = 12288;
// Cover one maximal IR1 frame plus short EOF without a userspace refill.
// Keep a fixed bound on submitted USB memory and stop/drain work.
pub(super) const IR1_DEPTH: usize = 384;
trait Pipe {
    fn pending_count(&self) -> usize;
    fn now(&self) -> Instant {
        Instant::now()
    }
    fn allocate(&self) -> Buffer;
    fn submit(&mut self, b: Buffer);
    fn wait(&mut self, t: Duration) -> Option<Completion>;
    fn cancel(&mut self);
    fn finish(&mut self) -> io::Result<()>;
}
impl Pipe for Endpoint<Bulk, In> {
    fn pending_count(&self) -> usize {
        self.pending()
    }
    fn allocate(&self) -> Buffer {
        self.allocate(SIZE)
    }
    fn submit(&mut self, b: Buffer) {
        Endpoint::submit(self, b)
    }
    fn wait(&mut self, t: Duration) -> Option<Completion> {
        self.wait_next_complete(t)
    }
    fn cancel(&mut self) {
        self.cancel_all()
    }
    fn finish(&mut self) -> io::Result<()> {
        use nusb::MaybeFuture;
        self.clear_halt().wait().map_err(io::Error::other)
    }
}

/// Own a fresh, already negotiated Raptor 1.5.9 laser IR endpoint on a dedicated thread.
/// Move the matching Consumer to a separate decoder thread before starting.
/// Errors from USB terminate the pump; framing faults are reported and resynchronized.
pub fn run(
    ep: Endpoint<Bulk, In>,
    depth: usize,
    stop: impl Fn() -> bool,
    output: handoff::Producer,
) -> io::Result<()> {
    run_interlocked(ep, depth, stop, output, || {}, || true)
}

pub(super) fn run_interlocked(
    mut ep: Endpoint<Bulk, In>,
    depth: usize,
    stop: impl Fn() -> bool,
    mut output: handoff::Producer,
    before_cancel: impl Fn(),
    recording: impl Fn() -> bool,
) -> io::Result<()> {
    if !matches!(ep.endpoint_address(), 0x81 | 0x82)
        || ep.max_packet_size() != 1024
        || ep.pending() != 0
    {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "expected fresh SuperSpeed IR bulk IN endpoint",
        ));
    }
    pump_interlocked(
        &mut ep,
        depth,
        stop,
        |item| {
            if recording() {
                output.offer(item)
            } else {
                Ok(())
            }
        },
        before_cancel,
    )
}

#[cfg(test)]
fn pump(
    pipe: &mut impl Pipe,
    depth: usize,
    stop: impl Fn() -> bool,
    mut deliver: impl FnMut(Result<&[u8], Fault>),
) -> io::Result<()> {
    pump_to(pipe, depth, stop, |item| {
        deliver(item.map(|(data, _, _, _)| data.as_slice()));
        Ok(())
    })
}

#[cfg(test)]
fn pump_to(
    pipe: &mut impl Pipe,
    depth: usize,
    stop: impl Fn() -> bool,
    deliver: impl FnMut(handoff::Item<'_>) -> io::Result<()>,
) -> io::Result<()> {
    pump_interlocked(pipe, depth, stop, deliver, || {})
}

fn pump_interlocked(
    pipe: &mut impl Pipe,
    depth: usize,
    stop: impl Fn() -> bool,
    mut deliver: impl FnMut(handoff::Item<'_>) -> io::Result<()>,
    before_cancel: impl Fn(),
) -> io::Result<()> {
    // Also interlock early returns and unwinding before the endpoint is dropped.
    struct BeforeCancel<F: Fn()>(F);
    impl<F: Fn()> Drop for BeforeCancel<F> {
        fn drop(&mut self) {
            (self.0)();
        }
    }
    let interlock = BeforeCancel(before_cancel);
    if !matches!(depth, 5 | 16 | 32 | 64 | IR1_DEPTH) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "unsupported IR request depth",
        ));
    }
    if stop() {
        return Ok(());
    }
    let mut frames = Ir1Assembler::default();
    let mut spare = pipe.allocate();
    let initial: Vec<_> = (0..depth).map(|_| pipe.allocate()).collect();
    for b in initial {
        pipe.submit(b);
    }
    let mut last_transfer = pipe.now();
    let mut max_gap = Duration::ZERO;
    let result = loop {
        if stop() {
            break Ok(());
        }
        let Some(done) = pipe.wait(Duration::from_millis(10)) else {
            if stop() {
                break Ok(());
            }
            if pipe.now().duration_since(last_transfer) >= Duration::from_millis(750) {
                break Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "IR USB silent for 750 ms",
                ));
            }
            continue;
        };
        let now = pipe.now();
        let gap = now.saturating_duration_since(last_transfer);
        last_transfer = now;
        if stop() {
            break Ok(());
        }
        if let Err(e) = done.status {
            break Err(e.into());
        }
        if done.actual_len != done.buffer.len() || done.actual_len > SIZE {
            break Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "invalid IR completion length",
            ));
        }
        // Replace the completed request before touching its data, including at EOF.
        spare.clear();
        spare.set_requested_len(SIZE);
        pipe.submit(spare);
        spare = done.buffer;
        // Never count blanking before a frame or carry a prior fault into it.
        if matches!(frames.phase, super::Phase::Reading(..)) {
            max_gap = max_gap.max(gap);
        } else {
            max_gap = Duration::ZERO;
        }
        let item = match frames.push(&spare) {
            Ok(Some(_)) => {
                let pts = u32::from_le_bytes(spare[2..6].try_into().unwrap());
                let receipt = crate::traits::monotonic_us();
                Ok((&mut frames.data, pts, receipt, max_gap.as_micros() as u64))
            }
            Err(e) => {
                max_gap = Duration::ZERO;
                Err(e)
            }
            Ok(None) => continue,
        };
        if let Err(error) = deliver(item) {
            break Err(error);
        }
    };
    drop(interlock);
    pipe.cancel();
    // cancel_all is asynchronous. Never publish late completions or grant
    // a separate one-second timeout to each request in a deep queue.
    let deadline = pipe.now() + Duration::from_secs(1);
    while pipe.pending_count() != 0 {
        let remaining = deadline.saturating_duration_since(pipe.now());
        if remaining.is_zero() || pipe.wait(remaining).is_none() {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "IR USB cancellation not confirmed",
            ));
        }
    }
    // Match uvcvideo bulk STREAMOFF: CLEAR_FEATURE(ENDPOINT_HALT) only
    // after all reads have drained, even if the decoder went away.
    result.and(pipe.finish())
}
#[cfg(test)]
mod tests;
