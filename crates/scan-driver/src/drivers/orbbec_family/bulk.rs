//! Bounded direct stereo handoff. USB and emitter lifetime belong to the caller.
use super::{
    Arc, Instant, Mutex, SessionHealth, SessionPacket, SharedSink, io, mpsc, record_batch,
};
use crate::transport::raptor_bulk::stereo::{Eye, receive};
use nusb::{
    Endpoint,
    transfer::{Bulk, In},
};
use std::cell::RefCell;
use std::sync::atomic::AtomicI64;
const SLOTS: usize = 12;
type Pair = ([SessionPacket; 2], Instant, Option<Vec<u8>>);
pub struct Worker {
    precision: bool,
    live_since_us: Arc<AtomicI64>,
    tx: mpsc::SyncSender<Pair>,
    health: Arc<Mutex<SessionHealth>>,
    recorder: SharedSink,
}
pub struct Packets {
    pub(super) geometry: Option<crate::traits::PrecisionGeometry>,
    live_since_us: Arc<AtomicI64>,
    rx: mpsc::Receiver<Pair>,
    pending: RefCell<Option<(SessionPacket, Instant)>>,
    precision: RefCell<Option<(u32, i64, Vec<u8>)>>,
}
pub fn channel(health: Arc<Mutex<SessionHealth>>, recorder: SharedSink) -> (Worker, Packets) {
    let (tx, rx) = mpsc::sync_channel(SLOTS);
    // Bind decoding and recording to the same selection for the entire session.
    let geometry = crate::transport::raptor_bulk::requested_geometry();
    let live_since_us = Arc::new(AtomicI64::new(i64::MAX));
    (
        Worker {
            precision: geometry.is_some(),
            live_since_us: live_since_us.clone(),
            tx,
            health,
            recorder,
        },
        Packets {
            geometry,
            live_since_us,
            rx,
            pending: Default::default(),
            precision: Default::default(),
        },
    )
}
impl Packets {
    pub(super) fn begin_delivery(&self, now_us: i64) {
        self.live_since_us.store(now_us, Ordering::Release);
    }

    pub(super) fn take_precision(&self, seq: u32, us: i64) -> Option<Vec<u8>> {
        let mut slot = self.precision.borrow_mut();
        if slot.as_ref().is_some_and(|(s, t, _)| (*s, *t) == (seq, us)) {
            slot.take().map(|(_, _, samples)| samples)
        } else {
            None
        }
    }

    pub fn next(&self) -> Option<(SessionPacket, Instant)> {
        if let Some(p) = self.pending.take() {
            return Some(p);
        }
        let ([l, r], t, samples) = self.rx.try_recv().ok()?;
        self.precision.replace(match &l {
            SessionPacket::Ir1 {
                sequence,
                timestamp_us,
                ..
            } => samples.map(|v| (*sequence, *timestamp_us, v)),
            _ => None,
        });
        self.pending.replace(Some((r, t)));
        Some((l, t))
    }
}
impl Worker {
    fn observe(&self, eye: Eye, seq: u32, us: i64, pts: u32, data: &[u8], error: Option<&str>) {
        record_batch(&self.recorder, &self.health, || {
            receive::records(eye, seq, us, pts, data, error.is_some())
        });
        let mut h = self.health.lock().unwrap();
        let i = eye as usize;
        if let Some(e) = error {
            h.rejected_frames += 1;
            h.decode_errors += 1;
            h.last_decode_error = Some(format!(
                "IR{} #{seq}: {e}; pts={pts} receipt_us={us}",
                i + 1
            ));
        } else {
            h.last_decoded_ir_us[i] = us;
        }
    }
    fn offer(&self, packets: [SessionPacket; 2], samples: Option<Vec<u8>>) -> io::Result<()> {
        // Decode and signal readiness during setup, but never queue old preview pairs.
        // Receipt time also covers completions still being decoded at the transition.
        if let SessionPacket::Ir1 { timestamp_us, .. } = &packets[0]
            && *timestamp_us < self.live_since_us.load(Ordering::Acquire)
        {
            self.health.lock().unwrap().startup_pairs += 1;
            return Ok(());
        }
        match self.tx.try_send((packets, Instant::now(), samples)) {
            Ok(()) => Ok(()),
            Err(mpsc::TrySendError::Disconnected(_)) => Err(io::ErrorKind::BrokenPipe.into()),
            Err(mpsc::TrySendError::Full((pair, _, _))) => {
                {
                    let mut h = self.health.lock().unwrap();
                    h.dropped_packets += 2;
                    h.live_queue_dropped_pairs += 1;
                    h.rejected_frames += 2;
                }
                record_batch(&self.recorder, &self.health, || {
                    pair.into_iter()
                        .enumerate()
                        .map(|(i, p)| {
                            let (sequence, timestamp_us) = match p {
                                SessionPacket::Ir1 {
                                    sequence,
                                    timestamp_us,
                                    ..
                                }
                                | SessionPacket::Ir2 {
                                    sequence,
                                    timestamp_us,
                                    ..
                                } => (sequence, timestamp_us),
                                _ => unreachable!(),
                            };
                            let mut payload = vec![i as u8 + 1];
                            payload.extend_from_slice(&sequence.to_le_bytes());
                            payload.extend_from_slice(&3u16.to_le_bytes());
                            super::CaptureRecord {
                                kind: 12,
                                width: 0,
                                height: 0,
                                fourcc: 0,
                                sequence,
                                timestamp_us,
                                payload,
                            }
                        })
                        .collect()
                });
                Ok(())
            }
        }
    }
    /// Ready is sent only after the first validated, PTS-matched pair.
    pub fn run(
        self,
        endpoints: [Endpoint<Bulk, In>; 2],
        stop: impl Fn() -> bool + Sync,
        before_cancel: impl Fn() + Sync,
        laser_mode: bool,
        ready: mpsc::Sender<()>,
    ) -> io::Result<([receive::Counts; 2], u64)> {
        let mut ready = Some(ready);
        let result = receive::run_interlocked(
            endpoints,
            stop,
            |eye, seq, f, e| self.observe(eye, seq, f.receipt_us, f.pts, f.bytes(), e),
            |mut pair| {
                let low = pair[0].low2.take();
                self.offer(receive::packets(pair, laser_mode)?, low)?;
                if let Some(tx) = ready.take() {
                    tx.send(()).map_err(|_| io::ErrorKind::BrokenPipe)?;
                }
                Ok(())
            },
            &before_cancel,
            self.precision,
        );
        let mut h = self.health.lock().unwrap();
        match &result {
            Ok((counts, unmatched)) => {
                h.dropped_packets += unmatched;
                h.unmatched_ir_frames += unmatched;
                for c in counts {
                    h.dropped_packets += c.dropped;
                    h.usb_payload_faults += c.faults;
                    h.usb_handoff_drops += c.dropped;
                    if c.faults > 0 || c.dropped > 0 {
                        h.recording_error.get_or_insert_with(|| {
                            format!(
                                "USB stereo incomplete: {} payload faults, {} handoff drops",
                                c.faults, c.dropped
                            )
                        });
                    }
                }
            }
            Err(e) => {
                h.fatal_error
                    .get_or_insert_with(|| format!("USB stereo: {e}"));
            }
        }
        result
    }
}
use super::{DiscoveredScanner, OrbbecSession, OrbbecXuClient, Ordering, ensure_running};
use crate::transport::raptor_bulk::{control::OffControl, negotiation};
use nusb::{Interface, MaybeFuture};
pub(super) fn requested(
    trial: &str,
    driver: &str,
    fw: (u32, u32, u32),
    mode: (u32, u32, u32),
    seven: bool,
) -> io::Result<bool> {
    if trial != "BULK" {
        return Ok(false);
    }
    if !seven || driver != "creality-raptor" || fw != (1, 5, 9) || mode != (1920, 1200, 50) {
        return Err(io::Error::other(
            "BULK requires Raptor FW 1.5.9 7-line 1920x1200 at 50 Hz",
        ));
    }
    Ok(true)
}
fn gain_bytes(g: u32) -> io::Result<[u8; 2]> {
    if !(1000..=15000).contains(&g) {
        return Err(io::ErrorKind::InvalidInput.into());
    }
    Ok((g as u16).to_le_bytes())
}
#[derive(Default)]
struct ShutdownGate(std::sync::OnceLock<Result<(), String>>);
impl ShutdownGate {
    fn confirmed(&self) -> bool {
        matches!(self.0.get(), Some(Ok(())))
    }

    fn run(&self, off: impl FnOnce() -> io::Result<()>) -> io::Result<()> {
        self.0
            .get_or_init(|| off().map_err(|e| e.to_string()))
            .clone()
            .map_err(io::Error::other)
    }
}
static FAILED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
static REBINDING: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
pub(super) fn initialize_off(client: &OrbbecXuClient<'_>, stage: &str) -> io::Result<()> {
    crate::transport::raptor_bulk::control::initialize_off(
        |prop, value| client.set_int(prop, value),
        |prop| client.get_int(prop),
    ).map_err(|error| {
        FAILED.store(true, Ordering::Release);
        io::Error::other(format!("Emitter shutdown not confirmed ({stage}): {error}; Scanner von der Stromversorgung trennen!"))
    })
}

pub(super) fn check_shutdown() -> io::Result<()> {
    if FAILED.load(Ordering::Acquire) {
        return Err(io::Error::other(
            "Emitter shutdown not confirmed: Scanner von der Stromversorgung trennen; Neustart erforderlich",
        ));
    }
    Ok(())
}
pub(super) fn available() -> io::Result<()> {
    check_shutdown()?;
    if REBINDING.load(Ordering::Acquire) != 0 {
        return Err(io::Error::new(
            io::ErrorKind::WouldBlock,
            "USB driver rebind pending",
        ));
    }
    Ok(())
}
// Open hidraw before UVC detachment. Never replay button edges or IMU packets
// buffered during setup as fresh observations. No recorder is attached yet.
pub(super) fn drain_setup_hid(mut pending: impl FnMut() -> io::Result<bool>) -> io::Result<usize> {
    for n in 0..=256 {
        if !pending()? {
            return Ok(n);
        }
    }
    Err(io::Error::new(
        io::ErrorKind::TimedOut,
        "HID setup backlog did not drain",
    ))
}

fn release_interfaces(video: impl Sized, hid: Option<impl Sized>) {
    let start = Instant::now();
    drop(video);
    let rebind = start.elapsed();
    let close = Instant::now();
    drop(hid);
    eprintln!(
        "Raptor rebind={rebind:?}, retired HID close={:?}",
        close.elapsed()
    );
}

// Last interface drop may synchronously probe uvcvideo for over a minute.
pub(super) fn release(controls: Arc<std::sync::OnceLock<Controls>>) {
    release_async(
        move || {
            // Only housekeeping after synchronous emitter readback. The rebind
            // guard also prevents a new session racing the old sync reset.
            let start = Instant::now();
            if let Some(ctrl) = controls.get().filter(|c| c.shutdown.confirmed()) {
                if let Err(e) = ctrl.client().set_int(super::PROP_LASER_STREAM_SYNC, 0) {
                    eprintln!("Raptor stream sync reset failed: {e}");
                }
            }
            let sync = start.elapsed();
            let hid = controls.get().and_then(|c| {
                c.retired_hid
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .take()
            });
            release_interfaces(controls, hid);
            eprintln!("Raptor cleanup: sync={sync:?}, total={:?}", start.elapsed());
        },
        std::time::Duration::from_millis(250),
    );
}
fn release_async(release: impl FnOnce() + Send + 'static, budget: std::time::Duration) {
    REBINDING.fetch_add(1, Ordering::AcqRel);
    let (done, wait) = mpsc::channel();
    let result = std::thread::Builder::new()
        .name("raptor-rebind".into())
        .spawn(move || {
            release();
            REBINDING.fetch_sub(1, Ordering::AcqRel);
            let _ = done.send(());
        });
    if result.is_err() {
        // Spawn failure already dropped the closure synchronously.
        REBINDING.fetch_sub(1, Ordering::AcqRel);
    } else if !FAILED.load(Ordering::Acquire) {
        let _ = wait.recv_timeout(budget);
    }
}

// Drop VC0 first to preserve V4L2 node order on kernel rebind.
pub(super) struct Controls {
    pub(super) left: OffControl,
    shutdown: ShutdownGate,
    right: Interface,
    pub(super) retired_hid: Mutex<Option<super::HidImu>>,
}
impl Controls {
    pub(super) fn shutdown(&self) -> io::Result<()> {
        self.shutdown.run(|| {
            let start = Instant::now();
            let result = self.left.shutdown();
            eprintln!(
                "Raptor emitter shutdown: {:?}, confirmed={}",
                start.elapsed(),
                result.is_ok()
            );
            if result.is_err() {
                FAILED.store(true, Ordering::Release);
            }
            result
        })
    }
    pub(super) fn client(&self) -> OrbbecXuClient<'_> {
        OrbbecXuClient::from_port(&self.left, 4)
    }
    pub(super) fn gain(&self, g: u32) -> io::Result<()> {
        let bytes = gain_bytes(g)?;
        self.left.gain(&self.right, &bytes)
    }
    pub(super) fn update(
        &self,
        exp: Option<u32>,
        gain: Option<u32>,
        led: Option<u8>,
        white: Option<u8>,
    ) -> io::Result<()> {
        let c = self.client();
        if let Some(us) = exp {
            c.set_int(super::PROP_LASER_EXPOSURE, us as i32)?;
        }
        if let Some(g) = gain {
            self.gain(g)?;
        }
        if let Some(v) = led {
            c.set_int(super::PROP_LED_LEVEL, i32::from(v.min(6)))?;
        }
        if let Some(v) = white {
            if v != 0 {
                return Err(io::ErrorKind::InvalidInput.into());
            }
            c.set_int(super::PROP_WHITE_LED_LEVEL, 0)?;
            c.set_int(super::PROP_IR_LED_ENABLE, 0)?;
        }
        Ok(())
    }
}
struct StopOnExit<'a>(&'a std::sync::atomic::AtomicBool);
impl Drop for StopOnExit<'_> {
    fn drop(&mut self) {
        self.0.store(true, Ordering::Release);
    }
}
impl OrbbecSession {
    pub(super) fn start_bulk(
        &mut self,
        dev: &DiscoveredScanner,
        ready: mpsc::Sender<()>,
        gain: u32,
    ) -> io::Result<()> {
        let _lock = self.emitter_io.lock().unwrap();
        ensure_running(&self.stop)?;
        let info = nusb::list_devices()
            .wait()?
            .find(|i| {
                (
                    u32::from(i.busnum()),
                    u32::from(i.device_address()),
                    i.vendor_id(),
                    i.product_id(),
                ) == (dev.usb.bus_num, dev.usb.dev_num, 0x2bc5, 0x06a8)
            })
            .ok_or(io::ErrorKind::NotFound)?;
        let device = info.open().wait()?;
        for eye in [Eye::Left, Eye::Right] {
            if !device
                .active_configuration()
                .is_ok_and(|cfg| negotiation::supported_eye(cfg, eye))
            {
                return Err(io::ErrorKind::Unsupported.into());
            }
        }
        let right = device
            .detach_and_claim_interface(2)
            .wait()
            .map_err(io::Error::other)?;
        let left = OffControl::claim_exclusive(&device, self.fw)?;
        let controls = Controls {
            left,
            right,
            shutdown: Default::default(),
            retired_hid: Mutex::new(None),
        };
        if controls.client().get_int(62)? != 2 {
            return Err(io::Error::other("Automatic cooling required"));
        }
        self.bulk_control
            .set(controls)
            .map_err(|_| io::ErrorKind::AlreadyExists)?;
        let endpoints = [
            negotiation::prepare(&device, self.fw)?,
            negotiation::prepare_eye(&device, self.fw, Eye::Right)?,
        ];
        if gain > 0 {
            self.bulk_control.get().unwrap().gain(gain)?;
        }
        ensure_running(&self.stop)?;
        let (worker, packets) = channel(self.health.clone(), self.recorder.clone());
        self.bulk_packets = Some(packets);
        let controls = self.bulk_control.clone();
        let emitter_io = self.emitter_io.clone();
        let stop = self.stop.clone();
        self.workers.push(
            std::thread::Builder::new()
                .name("raptor-stereo".into())
                .spawn(move || {
                    let _guard = StopOnExit(&stop);
                    let _ = worker.run(
                        endpoints,
                        || stop.load(Ordering::Acquire),
                        || {
                            stop.store(true, Ordering::Release);
                            let _lock = emitter_io.lock().unwrap_or_else(|e| e.into_inner());
                            // Control worker reports this same cached result to the backend.
                            let _ = controls.get().unwrap().shutdown();
                        },
                        true,
                        ready,
                    );
                })?,
        );
        Ok(())
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn hid_setup_drain_is_bounded_and_propagates_disconnect() {
        let mut pending = [true, true, false, true].into_iter();
        assert_eq!(drain_setup_hid(|| Ok(pending.next().unwrap())).unwrap(), 2);
        assert_eq!(pending.next(), Some(true));
        assert_eq!(
            drain_setup_hid(|| Ok(true)).unwrap_err().kind(),
            io::ErrorKind::TimedOut
        );
        assert_eq!(
            drain_setup_hid(|| Err(io::ErrorKind::UnexpectedEof.into()))
                .unwrap_err()
                .kind(),
            io::ErrorKind::UnexpectedEof
        );
    }
    #[test]
    fn hid_release_happens_after_video_cleanup() {
        struct Trace<'a>(&'a Mutex<Vec<u8>>, u8);
        impl Drop for Trace<'_> {
            fn drop(&mut self) {
                self.0.lock().unwrap().push(self.1);
            }
        }
        let trace = Mutex::new(Vec::new());
        let slot = Mutex::new(None);
        std::thread::scope(|s| {
            s.spawn(|| *slot.lock().unwrap() = Some(Trace(&trace, 2)));
        });
        assert!(trace.lock().unwrap().is_empty());
        release_interfaces(Trace(&trace, 1), slot.into_inner().unwrap());
        assert_eq!(*trace.lock().unwrap(), vec![1, 2]);
    }
    #[test]
    fn shutdown_does_not_wait_for_stuck_kernel_rebind() {
        let (resume, blocked) = mpsc::channel();
        let (complete, released) = mpsc::channel();
        release_async(
            move || {
                blocked
                    .recv_timeout(std::time::Duration::from_secs(5))
                    .unwrap();
                complete.send(()).unwrap();
            },
            std::time::Duration::from_millis(5),
        );
        assert_eq!(available().unwrap_err().kind(), io::ErrorKind::WouldBlock);
        resume.send(()).unwrap();
        released
            .recv_timeout(std::time::Duration::from_secs(1))
            .unwrap();
    }
    #[test]
    fn stream_cleanup_requires_completed_successful_shutdown() {
        let gate = ShutdownGate::default();
        assert!(!gate.confirmed());
        gate.run(|| Err(io::Error::other("failed"))).unwrap_err();
        assert!(!gate.confirmed());
        let good = ShutdownGate::default();
        good.run(|| Ok(())).unwrap();
        assert!(good.confirmed());
    }
    #[test]
    fn shutdown_failure_is_shared_and_never_reported_as_success() {
        let gate = ShutdownGate::default();
        let attempts = std::sync::atomic::AtomicUsize::new(0);
        std::thread::scope(|s| {
            for _ in 0..3 {
                s.spawn(|| {
                    let result = gate.run(|| {
                        attempts.fetch_add(1, Ordering::Relaxed);
                        Err(io::Error::other("readback failed"))
                    });
                    assert_eq!(result.unwrap_err().to_string(), "readback failed");
                });
            }
        });
        assert_eq!(attempts.load(Ordering::Relaxed), 1);
    }
    #[test]
    fn receiver_unwind_requests_independent_emitter_shutdown() {
        let stop = std::sync::atomic::AtomicBool::new(false);
        let _ = std::panic::catch_unwind(|| {
            let _guard = StopOnExit(&stop);
            panic!("receiver failed");
        });
        assert!(stop.load(Ordering::Acquire));
    }

    #[test]
    fn exclusive_transport_is_strictly_opt_in() {
        assert!(requested("BULK", "creality-raptor", (1, 5, 9), (1920, 1200, 50), true).unwrap());
        assert!(!requested("", "creality-raptor", (1, 5, 9), (1920, 1200, 50), true).unwrap());
        assert!(requested("BULK", "creality-raptor", (1, 5, 7), (1920, 1200, 50), true).is_err());
        assert!(
            requested(
                "BULK",
                "creality-raptor",
                (1, 5, 9),
                (1920, 1200, 50),
                false
            )
            .is_err()
        );
        assert!(requested("BULK", "creality-raptor", (1, 5, 9), (1920, 1200, 30), true).is_err());
    }
    #[test]
    fn gain_rejects_out_of_range_before_usb() {
        assert_eq!(gain_bytes(1000).unwrap(), [232, 3]);
        assert!(gain_bytes(999).is_err());
        assert!(gain_bytes(15001).is_err());
    }
    fn pair(sequence: u32) -> [SessionPacket; 2] {
        [
            SessionPacket::Ir1 {
                sequence,
                timestamp_us: 20,
                width: 1,
                height: 1,
                gray8: vec![0],
                is_laser_frame: true,
            },
            SessionPacket::Ir2 {
                sequence: sequence + 10,
                timestamp_us: 20,
                width: 1,
                height: 1,
                gray8: vec![0],
            },
        ]
    }
    #[test]
    fn warmup_cannot_fill_live_queue() {
        let (worker, rx) = channel(Default::default(), Default::default());
        for i in 0..110 {
            worker.offer(pair(i), Some(vec![0])).unwrap();
        }
        assert_eq!(worker.health.lock().unwrap().dropped_packets, 0);
        assert_eq!(worker.health.lock().unwrap().startup_pairs, 110);
        assert!(rx.next().is_none());
        rx.begin_delivery(20);
        worker.offer(pair(110), Some(vec![7])).unwrap();
        rx.next().unwrap();
        assert_eq!(rx.take_precision(110, 20), Some(vec![7]));
        rx.next().unwrap();
        assert!(rx.next().is_none());
    }
    #[test]
    fn precision_follows_only_the_exact_delivered_pair() {
        let (worker, rx) = channel(Default::default(), Default::default());
        rx.begin_delivery(0);
        for i in 0..3 {
            worker.offer(pair(i), Some(vec![i as u8])).unwrap();
        }
        assert!(rx.take_precision(0, 20).is_none());
        for _ in 0..4 {
            rx.next().unwrap();
        }
        assert!(rx.take_precision(0, 20).is_none());
        assert!(rx.take_precision(1, 21).is_none());
        assert_eq!(rx.take_precision(1, 20), Some(vec![1]));
        assert!(rx.take_precision(1, 20).is_none());
        rx.next().unwrap();
        rx.next().unwrap();
        assert_eq!(rx.take_precision(2, 20), Some(vec![2]));
    }
    #[test]
    fn saturation_never_admits_half_a_pair() {
        let (worker, rx) = channel(Default::default(), Default::default());
        rx.begin_delivery(0);
        for i in 0..SLOTS {
            worker.offer(pair(i as u32), None).unwrap();
        }
        worker.offer(pair(99), None).unwrap();
        assert_eq!(worker.health.lock().unwrap().dropped_packets, 2);
        assert_eq!(worker.health.lock().unwrap().live_queue_dropped_pairs, 1);
        for i in 0..SLOTS {
            let (SessionPacket::Ir1 { sequence, .. }, a) = rx.next().unwrap() else {
                panic!()
            };
            let (SessionPacket::Ir2 { sequence: r, .. }, b) = rx.next().unwrap() else {
                panic!()
            };
            assert_eq!((sequence, r, a), (i as u32, i as u32 + 10, b));
        }
        assert!(rx.next().is_none());
        drop(rx);
        assert!(worker.offer(pair(100), None).is_err());
    }
    #[test]
    fn rejects_and_writer_failure_are_distinct() {
        let (worker, _rx) = channel(Default::default(), Default::default());
        *worker.recorder.lock().unwrap() = Some(Box::new(|_| Err(io::Error::other("full"))));
        worker.observe(Eye::Left, 9, 101, 51, &[1], Some("truncated"));
        worker.observe(Eye::Right, 10, 102, 51, &[2], None);
        let h = worker.health.lock().unwrap();
        assert_eq!(
            (h.last_decoded_ir_us, h.decode_errors, h.rejected_frames),
            ([0, 102], 1, 1)
        );
        assert!(h.recording_error.is_some());
        assert!(h.fatal_error.is_none());
    }
}
