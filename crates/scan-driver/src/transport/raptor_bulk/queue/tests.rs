use super::*;
use nusb::transfer::TransferError;
use std::{cell::Cell, collections::VecDeque};
#[derive(Default)]
struct Fake {
    bufs: VecDeque<Buffer>,
    n: usize,
    submitted: usize,
    off: Option<std::rc::Rc<Cell<bool>>>,
    cancelled: bool,
    finished: bool,
    fail: bool,
    silent: bool,
    stuck_cancel: bool,
    clock: Option<Instant>,
}
impl Pipe for Fake {
    fn pending_count(&self) -> usize {
        self.bufs.len()
    }
    fn now(&self) -> Instant {
        self.clock.unwrap_or_else(Instant::now)
    }
    fn allocate(&self) -> Buffer {
        Buffer::new(SIZE)
    }
    fn submit(&mut self, b: Buffer) {
        assert!(b.is_empty());
        assert_eq!(b.requested_len(), SIZE);
        self.submitted += 1;
        self.bufs.push_back(b);
    }
    fn wait(&mut self, timeout: Duration) -> Option<Completion> {
        if (self.silent && !self.cancelled) || (self.cancelled && self.stuck_cancel) {
            self.clock = Some(self.now() + timeout);
            return None;
        }
        let mut buffer = self.bufs.pop_front()?;
        let eof = self.n.is_multiple_of(2);
        if let Some(clock) = self.clock.as_mut().filter(|_| !self.cancelled) {
            // Alternating long inter-frame blank and short in-frame EOF gap.
            *clock += Duration::from_micros(if eof { self.n as u64 } else { 8000 });
        }
        let actual_len = if eof { 16 } else { SIZE };
        let p = buffer.extend_fill(actual_len, 0);
        p[0] = 12;
        p[1] = if eof { 0x8e } else { 0x8c };
        p[1] |= (self.n.div_ceil(2) % 2) as u8;
        self.n += 1;
        Some(Completion {
            buffer,
            actual_len,
            status: if self.fail {
                Err(TransferError::Cancelled)
            } else {
                Ok(())
            },
        })
    }
    fn cancel(&mut self) {
        if let Some(off) = &self.off {
            assert!(off.get());
        }
        self.cancelled = true;
    }
    fn finish(&mut self) -> io::Result<()> {
        assert!(self.cancelled && self.bufs.is_empty());
        assert!(!self.finished);
        self.finished = true;
        Ok(())
    }
}
#[test]
fn shutdown_before_cancel_on_stop_and_usb_error() {
    for fail in [false, true] {
        let off = std::rc::Rc::new(Cell::new(false));
        let mut pipe = Fake {
            fail,
            off: Some(off.clone()),
            ..Default::default()
        };
        let polls = Cell::new(0);
        let result = pump_interlocked(
            &mut pipe,
            32,
            || {
                polls.set(polls.get() + 1);
                polls.get() > 4
            },
            |_| Ok(()),
            || off.set(true),
        );
        assert_eq!(result.is_err(), fail);
        assert!(pipe.finished && off.get());
    }
}
#[test]
fn pump_gap_excludes_blanking_and_resets_after_eof() {
    let mut pipe = Fake {
        clock: Some(Instant::now()),
        ..Default::default()
    };
    let seen = Cell::new(0);
    let (mut tx, rx) = handoff::channel();
    pump_to(
        &mut pipe,
        IR1_DEPTH,
        || seen.get() == 2,
        |item| {
            seen.set(seen.get() + 1);
            tx.offer(item)
        },
    )
    .unwrap();
    drop(tx);
    for gap in [2, 4] {
        let frame = rx.recv().unwrap().unwrap();
        assert_eq!(frame.pump_gap_us, gap);
    }
}
#[test]
fn silent_endpoint_times_out_and_drains() {
    let mut f = Fake {
        silent: true,
        ..Default::default()
    };
    let polls = Cell::new(0);
    let result = pump(
        &mut f,
        16,
        || {
            polls.set(polls.get() + 1);
            polls.get() > 200
        },
        |_| panic!(),
    );
    assert_eq!(result.unwrap_err().kind(), io::ErrorKind::TimedOut);
    assert!(f.cancelled && f.bufs.is_empty());
    assert!(f.finished);
}
#[test]
fn incomplete_cancellation_never_reports_clean_stop() {
    let mut f = Fake {
        stuck_cancel: true,
        ..Default::default()
    };
    let stop = Cell::new(false);
    let result = pump(&mut f, 5, || stop.get(), |_| assert!(!stop.replace(true)));
    assert_eq!(result.unwrap_err().kind(), io::ErrorKind::TimedOut);
    assert!(f.cancelled);
    assert!(!f.finished);
}
#[test]
fn refills_before_delivery_and_cancels_on_stop() {
    for depth in [5, 16, 32, 64, IR1_DEPTH] {
        let mut f = Fake::default();
        let count = Cell::new(0);
        let r = pump(
            &mut f,
            depth,
            || count.get() >= 100,
            |image| {
                assert_eq!(image.unwrap().len(), 12280);
                count.set(count.get() + 1);
            },
        );
        assert!(r.is_ok());
        assert_eq!(count.get(), 100);
        assert_eq!(f.submitted, depth + 201);
        assert!(f.finished);
        assert!(f.cancelled);
        assert!(f.bufs.is_empty());
    }
}
#[test]
fn transfer_failure_never_delivers_partial_data() {
    let mut f = Fake {
        fail: true,
        ..Default::default()
    };
    assert!(pump(&mut f, 5, || false, |_| panic!()).is_err());
    assert!(f.cancelled);
    assert!(f.bufs.is_empty());
}
#[test]
fn bad_depth_does_not_submit() {
    let mut f = Fake::default();
    assert!(pump(&mut f, 65, || false, |_| panic!()).is_err());
    assert_eq!(f.submitted, 0);
}

struct Replay {
    reader: std::io::BufReader<std::fs::File>,
    pool: Fake,
    depth: usize,
    records: usize,
}
impl Pipe for Replay {
    fn pending_count(&self) -> usize {
        self.pool.pending_count()
    }
    fn allocate(&self) -> Buffer {
        Buffer::new(SIZE)
    }
    fn submit(&mut self, b: Buffer) {
        self.pool.submit(b)
    }
    fn wait(&mut self, _: Duration) -> Option<Completion> {
        use std::io::Read;
        if self.pool.cancelled {
            return self.pool.wait(Duration::ZERO);
        }
        assert_eq!(self.pool.bufs.len(), self.depth);
        let mut buffer = self.pool.bufs.pop_front().unwrap();
        let mut header = [0; 80];
        self.reader.read_exact(&mut header).unwrap();
        self.records += 1;
        let word = |i: usize| u32::from_le_bytes(header[i..i + 4].try_into().unwrap()) as usize;
        assert_eq!(&header[24..30], &[67, 3, 129, 2, 2, 0]);
        let actual_len = word(48);
        assert_eq!(actual_len, word(52));
        assert_eq!(word(8), actual_len + 64);
        assert_eq!(word(12), word(8));
        self.reader
            .read_exact(buffer.extend_fill(actual_len, 0))
            .unwrap();
        Some(Completion {
            buffer,
            actual_len,
            status: if word(44) == 0 {
                Ok(())
            } else {
                Err(TransferError::Cancelled)
            },
        })
    }
    fn cancel(&mut self) {
        self.pool.cancel()
    }
    fn finish(&mut self) -> io::Result<()> {
        self.pool.finish()
    }
}
#[test]
#[ignore = "requires private drop-free section 8 IR1_PCAP"]
fn replay_through_all_queue_depths() {
    use std::io::Read;
    let path = std::env::var_os("IR1_PCAP").unwrap();
    for depth in [5, 16, 32, 64, IR1_DEPTH] {
        let mut reader = std::io::BufReader::new(std::fs::File::open(&path).unwrap());
        let mut hdr = [0; 24];
        reader.read_exact(&mut hdr).unwrap();
        assert_eq!(hdr[20], 220);
        let mut r = Replay {
            reader,
            pool: Fake::default(),
            depth,
            records: 0,
        };
        let (mut images, mut faults) = (0, 0);
        let result = pump(
            &mut r,
            depth,
            || false,
            |item| match item {
                Ok(_) => images += 1,
                Err(Fault::Framing) => faults += 1,
                Err(e) => panic!("{e:?}"),
            },
        );
        assert!(result.is_err());
        assert!(r.pool.cancelled);
        assert_eq!(r.pool.submitted, depth + r.records - 1);
        assert_eq!((images, faults), (1162, 2));
    }
}
#[test]
#[ignore = "requires private section 8 IR1_PCAP and IR1_RAW; paced replay"]
fn paced_handoff_preserves_wire_and_decode_failures() {
    use std::io::{BufReader, Read};
    let open =
        |name: &str| BufReader::new(std::fs::File::open(std::env::var_os(name).unwrap()).unwrap());
    let mut reader = open("IR1_PCAP");
    let mut header = [0; 24];
    reader.read_exact(&mut header).unwrap();
    assert_eq!(header[20], 220);
    let mut r = Replay {
        reader,
        pool: Fake::default(),
        depth: IR1_DEPTH,
        records: 0,
    };
    let (mut tx, rx) = handoff::channel();
    let worker = std::thread::spawn(move || {
        let mut raw = open("IR1_RAW");
        let mut magic = [0; 16];
        raw.read_exact(&mut magic).unwrap();
        assert_eq!(&magic[..8], b"RAPTRAW1");
        let mut wire = Vec::new();
        let mut compared = 0;
        let mut rejected = Vec::new();
        let mut seq = 0;
        let mut last = 0;
        while let Ok(item) = rx.recv() {
            if seq == 0 {
                assert!(matches!(item, Err(Fault::Framing)));
                seq = 1;
                continue;
            }
            seq += 1;
            if seq == 1145 {
                assert!(matches!(item, Err(Fault::Framing)));
            } else {
                assert!(item.is_ok());
            }
            if !(8..=1161).contains(&seq) {
                continue;
            }
            loop {
                let mut h = [0; 28];
                raw.read_exact(&mut h).unwrap();
                let word = |i: usize| u32::from_le_bytes(h[i..i + 4].try_into().unwrap());
                let size = word(24) as usize;
                assert!(size <= 32 * 1024 * 1024);
                wire.resize(size + 4, 0);
                raw.read_exact(&mut wire).unwrap();
                wire.truncate(size);
                if h[0] == 1 {
                    assert_eq!(word(12), seq);
                    break;
                }
            }
            if let Ok(frame) = item {
                assert!(frame.bytes() == wire, "mismatch at {seq}");
                assert!(frame.receipt_us >= last);
                last = frame.receipt_us;
                compared += 1;
                if crate::transport::rle::extract_gray8_from_rle(frame.bytes(), 1920, 1200).is_err()
                {
                    rejected.push(seq);
                }
            }
        }
        assert_eq!(rx.dropped(), 0);
        assert_eq!(compared, 1153);
        assert_eq!(
            rejected,
            [
                261, 305, 383, 407, 431, 635, 891, 994, 1044, 1045, 1046, 1047, 1048, 1049, 1107,
                1148
            ]
        );
    });
    // Pace the fixture only; no sleeping or decoding in the real producer.
    let mut next = Instant::now();
    let result = pump_to(
        &mut r,
        IR1_DEPTH,
        || false,
        |item| {
            std::thread::sleep(next.saturating_duration_since(Instant::now()));
            next = Instant::now() + Duration::from_millis(20);
            tx.offer(item)
        },
    );
    drop(tx);
    worker.join().unwrap();
    assert!(result.is_err() && r.pool.cancelled);
}
