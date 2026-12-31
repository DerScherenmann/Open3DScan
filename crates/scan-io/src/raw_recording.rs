//! Deterministic `.raptor-raw` binary recording container for offline replay & testing.
//!
//! File layout (little-endian):
//! - Header: magic `"RAPTRAW1"` + `u32` version + `u32` feature flags.
//!   New writes: version 2 / flags 1 (CRC32 trailers). Legacy reads: version 1 / flags 0.
//! - Sequence of framed records:
//!   - `u8` stream kind (`1=Ir1`, `2=Ir2`, `3=Rgb`, `4=Imu`, `5=CalibBlob`)
//!   - `u8` flags / reserved
//!   - `u16` width (0 for non-image)
//!   - `u16` height (0 for non-image)
//!   - `u16` reserved
//!   - `u32` pixel_fourcc (0 for non-image)
//!   - `u32` sequence
//!   - `i64` timestamp_us
//!   - `u32` payload_len
//!   - `[u8; payload_len]` payload
//!   - Version 2 only: `u32` CRC-32/ISO-HDLC over header + payload.
//!
//! See `docs/protocol/raptor-raw-recording.md` for stream and clock schemas.

use std::io::{self, Read, Write};

pub const RAW_MAGIC: &[u8; 8] = b"RAPTRAW1";
pub const RAW_VERSION: u32 = 2;
/// File header feature bit: every record has a CRC-32/ISO-HDLC trailer.
pub const RAW_FLAG_RECORD_CRC32: u32 = 1;

const CRC32_TABLE: [u32; 256] = {
    let mut table = [0; 256];
    let mut i = 0;
    while i < 256 {
        let mut crc = i as u32;
        let mut bit = 0;
        while bit < 8 {
            crc = (crc >> 1) ^ (0xedb8_8320 & (0u32.wrapping_sub(crc & 1)));
            bit += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
};
fn record_crc32(header: &[u8], payload: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &byte in header.iter().chain(payload) {
        crc = (crc >> 8) ^ CRC32_TABLE[((crc ^ u32::from(byte)) & 255) as usize];
    }
    !crc
}

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StreamKind {
    Ir1 = 1,
    Ir2 = 2,
    Rgb = 3,
    Imu = 4,
    CalibBlob = 5,
    CaptureConfig = 6,
    RecordingEnd = 7,
    ScannerMeta = 8,
    /// Context metadata: an acquisition setting changed mid-recording (T3).
    SettingsChanged = 9,
    /// Session lifecycle events: pause/resume/stop with reason (T4).
    SessionEvent = 10,
    /// A sequence-number discontinuity in one stream, with reason (T4).
    FrameGap = 11,
    /// A frame that was observed but rejected, with reason (T4).
    FrameRejected = 12,
    /// Camera receipt/kernel timing and explicit device-exposure-clock absence.
    CaptureTiming = 13,
}

impl StreamKind {
    pub fn from_u8(v: u8) -> Option<Self> {
        match v {
            1 => Some(Self::Ir1),
            2 => Some(Self::Ir2),
            3 => Some(Self::Rgb),
            4 => Some(Self::Imu),
            5 => Some(Self::CalibBlob),
            6 => Some(Self::CaptureConfig),
            7 => Some(Self::RecordingEnd),
            8 => Some(Self::ScannerMeta),
            9 => Some(Self::SettingsChanged),
            10 => Some(Self::SessionEvent),
            11 => Some(Self::FrameGap),
            12 => Some(Self::FrameRejected),
            13 => Some(Self::CaptureTiming),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RawRecord {
    pub kind: StreamKind,
    pub width: u16,
    pub height: u16,
    pub fourcc: u32,
    pub sequence: u32,
    pub timestamp_us: i64,
    pub payload: Vec<u8>,
}

/// Kind 6 schema 1. Legacy captures contain exactly `[1, mode, marker]`.
/// Capture-first extends this with `RC-CAPTURE-1\n`, one expected-stream mask
/// (IR1=1, IR2=2, RGB=4, HID=8), then original UTF-8 context bytes.
/// `mode`: 0=7-line laser, 1=NIR, 2=binned NIR, 3=cross-line laser.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CaptureConfig {
    pub mode: u8,
    pub marker_tracking: bool,
    /// None means legacy/unspecified, not that no streams are expected.
    pub expected_streams: Option<u8>,
    pub context: Vec<u8>,
}
impl CaptureConfig {
    pub fn decode(payload: &[u8]) -> io::Result<Self> {
        if payload.len() < 3 || payload[0] != 1 || payload[1] > 3 || payload[2] > 1 {
            return Err(io::Error::new(io::ErrorKind::InvalidData, "invalid CaptureConfig schema/mode/tracking"));
        }
        let (expected_streams, context) = if payload.len() == 3 {
            (None, Vec::new())
        } else {
            if payload.len() < 17 || &payload[3..16] != b"RC-CAPTURE-1\n" || payload[16] & !15 != 0 {
                return Err(io::Error::new(io::ErrorKind::InvalidData, "invalid CaptureConfig extension/stream mask"));
            }
            std::str::from_utf8(&payload[17..]).map_err(|_| io::Error::new(io::ErrorKind::InvalidData, "CaptureConfig context is not UTF-8"))?;
            (Some(payload[16]), payload[17..].to_vec())
        };
        Ok(Self { mode: payload[1], marker_tracking: payload[2] != 0, expected_streams, context })
    }
}

/// Kind 13 schema 1: a camera timestamp is supplied by V4L2, never inferred
/// to be a device exposure clock. Device exposure timing is unavailable.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CaptureTiming {
    pub stream: StreamKind,
    pub sequence: u32,
    pub host_receipt_us: i64,
    pub transport_timestamp_us: i64,
    pub transport_flags: u32,
}
impl CaptureTiming {
    pub fn encode(&self) -> Vec<u8> {
        let mut p = vec![1, self.stream as u8, 1, 0];
        p.extend_from_slice(&self.sequence.to_le_bytes());
        p.extend_from_slice(&self.host_receipt_us.to_le_bytes());
        p.extend_from_slice(&self.transport_timestamp_us.to_le_bytes());
        p.extend_from_slice(&self.transport_flags.to_le_bytes());
        p
    }
    pub fn decode(p: &[u8]) -> io::Result<Self> {
        if p.len() != 28 || p[0] != 1 || p[2] != 1 || p[3] != 0 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "invalid CaptureTiming schema/clock flags",
            ));
        }
        let stream = StreamKind::from_u8(p[1])
            .filter(|s| matches!(s, StreamKind::Ir1 | StreamKind::Ir2 | StreamKind::Rgb))
            .ok_or_else(|| {
                io::Error::new(
                    io::ErrorKind::InvalidData,
                    "invalid CaptureTiming camera stream",
                )
            })?;
        Ok(Self {
            stream,
            sequence: u32::from_le_bytes(p[4..8].try_into().unwrap()),
            host_receipt_us: i64::from_le_bytes(p[8..16].try_into().unwrap()),
            transport_timestamp_us: i64::from_le_bytes(p[16..24].try_into().unwrap()),
            transport_flags: u32::from_le_bytes(p[24..28].try_into().unwrap()),
        })
    }
    pub fn to_record(self) -> RawRecord {
        RawRecord {
            kind: StreamKind::CaptureTiming,
            width: 0,
            height: 0,
            fourcc: 0,
            sequence: self.sequence,
            timestamp_us: self.host_receipt_us,
            payload: self.encode(),
        }
    }
}

pub struct RawWriter<W: Write> {
    inner: W,
    failed: bool,
    /// Set once the RecordingEnd marker (Kind 7) is written: the container is
    /// append-only and sealed afterwards (T5 immutability).
    sealed: bool,
}

impl<W: Write> RawWriter<W> {
    pub fn create(mut inner: W) -> io::Result<Self> {
        inner.write_all(RAW_MAGIC)?;
        inner.write_all(&RAW_VERSION.to_le_bytes())?;
        inner.write_all(&RAW_FLAG_RECORD_CRC32.to_le_bytes())?;
        Ok(Self {
            inner,
            failed: false,
            sealed: false,
        })
    }

    pub fn write_record(&mut self, rec: &RawRecord) -> io::Result<()> {
        if self.failed {
            return Err(io::Error::other(
                "raw writer failed; refusing further writes or seal",
            ));
        }
        if self.sealed {
            return Err(io::Error::new(
                io::ErrorKind::WriteZero,
                "raw recording is sealed after RecordingEnd",
            ));
        }
        if rec.payload.len() > 32 * 1024 * 1024 {
            self.failed = true;
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "raw payload exceeds 32 MiB",
            ));
        }
        let mut hdr = [0u8; 28];
        hdr[0] = rec.kind as u8;
        hdr[2..4].copy_from_slice(&rec.width.to_le_bytes());
        hdr[4..6].copy_from_slice(&rec.height.to_le_bytes());
        hdr[8..12].copy_from_slice(&rec.fourcc.to_le_bytes());
        hdr[12..16].copy_from_slice(&rec.sequence.to_le_bytes());
        hdr[16..24].copy_from_slice(&rec.timestamp_us.to_le_bytes());
        hdr[24..28].copy_from_slice(&(rec.payload.len() as u32).to_le_bytes());
        let result = (|| {
            // Detect buffered data failures BEFORE emitting a successful end marker.
            if rec.kind == StreamKind::RecordingEnd {
                self.inner.flush()?;
            }
            self.inner.write_all(&hdr)?;
            self.inner.write_all(&rec.payload)?;
            self.inner
                .write_all(&record_crc32(&hdr, &rec.payload).to_le_bytes())?;
            if rec.kind == StreamKind::RecordingEnd {
                self.inner.flush()?;
            }
            Ok(())
        })();
        if result.is_err() {
            self.failed = true;
        }
        if result.is_ok() && rec.kind == StreamKind::RecordingEnd {
            self.sealed = true;
        }
        result
    }

    /// Write the RecordingEnd marker and seal the container. Every later
    /// `write_record` fails (T5).
    pub fn write_end_record(&mut self, timestamp_us: i64) -> io::Result<()> {
        let end = RawRecord {
            kind: StreamKind::RecordingEnd,
            width: 0,
            height: 0,
            fourcc: 0,
            sequence: 0,
            timestamp_us,
            payload: Vec::new(),
        };
        self.write_record(&end)
    }

    pub fn flush(&mut self) -> io::Result<()> {
        let result = self.inner.flush();
        if result.is_err() {
            self.failed = true;
        }
        result
    }
}

pub struct RawReader<R: Read> {
    inner: R,
    record_crc32: bool,
    /// True once the RecordingEnd marker was seen: trailing data is an error,
    /// never silently ignored (T5).
    ended: bool,
}

impl<R: Read> RawReader<R> {
    pub fn open(mut inner: R) -> io::Result<Self> {
        let mut hdr = [0u8; 16];
        inner.read_exact(&mut hdr)?;
        if &hdr[0..8] != RAW_MAGIC {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "invalid .raptor-raw magic",
            ));
        }
        let version = u32::from_le_bytes([hdr[8], hdr[9], hdr[10], hdr[11]]);
        if version != 1 && version != RAW_VERSION {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("unsupported .raptor-raw version {version}"),
            ));
        }
        let flags = u32::from_le_bytes(hdr[12..16].try_into().unwrap());
        if (version == 1 && flags != 0) || (version == 2 && flags != RAW_FLAG_RECORD_CRC32) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "unsupported raw feature flags",
            ));
        }
        Ok(Self {
            inner,
            ended: false,
            record_crc32: flags & RAW_FLAG_RECORD_CRC32 != 0,
        })
    }

    /// False for legacy files; their payload integrity cannot be established.
    pub fn integrity_protected(&self) -> bool {
        self.record_crc32
    }

    /// Alias for integrity reporters: legacy v1 is never checksum verified.
    pub fn checksummed(&self) -> bool {
        self.record_crc32
    }

    pub fn next_record(&mut self) -> io::Result<Option<RawRecord>> {
        if self.ended {
            // Clean EOF directly after the end marker is valid; trailing bytes are not.
            let mut probe = [0u8; 1];
            return match self.inner.read(&mut probe)? {
                0 => Ok(None),
                _ => Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "trailing data after RecordingEnd — container is sealed",
                )),
            };
        }
        let mut hdr = [0u8; 28];
        // EOF is valid only between records, never inside a header.
        match self.inner.read(&mut hdr[..1])? {
            0 => return Ok(None),
            _ => self.inner.read_exact(&mut hdr[1..])?,
        }
        let kind = StreamKind::from_u8(hdr[0]).ok_or_else(|| {
            io::Error::new(
                io::ErrorKind::InvalidData,
                format!("unknown kind {}", hdr[0]),
            )
        })?;
        let width = u16::from_le_bytes([hdr[2], hdr[3]]);
        let height = u16::from_le_bytes([hdr[4], hdr[5]]);
        let fourcc = u32::from_le_bytes([hdr[8], hdr[9], hdr[10], hdr[11]]);
        let sequence = u32::from_le_bytes([hdr[12], hdr[13], hdr[14], hdr[15]]);
        let timestamp_us = i64::from_le_bytes([
            hdr[16], hdr[17], hdr[18], hdr[19], hdr[20], hdr[21], hdr[22], hdr[23],
        ]);
        let payload_len = u32::from_le_bytes([hdr[24], hdr[25], hdr[26], hdr[27]]) as usize;
        if payload_len > 32 * 1024 * 1024 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "raw payload exceeds 32 MiB",
            ));
        }
        let mut payload = vec![0u8; payload_len];
        self.inner.read_exact(&mut payload)?;
        if self.record_crc32 {
            let mut trailer = [0; 4];
            self.inner.read_exact(&mut trailer)?;
            if u32::from_le_bytes(trailer) != record_crc32(&hdr, &payload) {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "raw record CRC32 mismatch",
                ));
            }
        }
        if kind == StreamKind::RecordingEnd {
            self.ended = true;
        }

        Ok(Some(RawRecord {
            kind,
            width,
            height,
            fourcc,
            sequence,
            timestamp_us,
            payload,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    #[test]
    fn capture_config_decoder_accepts_legacy_and_backend_extended_schema() {
        let legacy = CaptureConfig::decode(&[1, 2, 0]).unwrap();
        assert_eq!(legacy.mode, 2);
        assert!(!legacy.marker_tracking);
        assert_eq!(legacy.expected_streams, None);
        assert!(legacy.context.is_empty());
        let mut payload = vec![1, 3, 1];
        payload.extend_from_slice(b"RC-CAPTURE-1\n");
        payload.push(15);
        payload.extend_from_slice(b"\nsettings=actual\n");
        let extended = CaptureConfig::decode(&payload).unwrap();
        assert_eq!(extended.mode, 3);
        assert!(extended.marker_tracking);
        assert_eq!(extended.expected_streams, Some(15));
        assert_eq!(extended.context, b"\nsettings=actual\n");
        for invalid in [vec![], vec![1, 4, 0], vec![1, 0, 2], vec![2, 0, 0], payload[..16].to_vec(), [vec![1, 0, 0], b"garbage".to_vec()].concat()] {
            assert!(CaptureConfig::decode(&invalid).is_err());
        }
        payload[16] = 128;
        assert!(CaptureConfig::decode(&payload).is_err());
    }

    #[test]
    fn raw_recording_roundtrip() {
        let mut buf = Vec::new();
        let rec1 = RawRecord {
            kind: StreamKind::Ir1,
            width: 1280,
            height: 800,
            fourcc: u32::from_le_bytes(*b"GREY"),
            sequence: 7,
            timestamp_us: 123_456_789,
            payload: vec![1, 2, 3, 4, 5],
        };
        let rec2 = RawRecord {
            kind: StreamKind::Imu,
            width: 0,
            height: 0,
            fourcc: 0,
            sequence: 8,
            timestamp_us: 123_457_789,
            payload: vec![0xAA; 248],
        };

        {
            let mut w = RawWriter::create(&mut buf).unwrap();
            w.write_record(&rec1).unwrap();
            w.write_record(&rec2).unwrap();
            w.flush().unwrap();
        }

        let mut r = RawReader::open(Cursor::new(buf)).unwrap();
        assert_eq!(r.next_record().unwrap(), Some(rec1));
        assert_eq!(r.next_record().unwrap(), Some(rec2));
        assert_eq!(r.next_record().unwrap(), None);
    }
}

/// Disk writes run outside capture threads. Queue overflow is an error, never a silent gap.
#[derive(Clone)]
pub struct RawRecordSink {
    tx: std::sync::mpsc::SyncSender<RawRecord>,
    error: std::sync::Arc<std::sync::Mutex<Option<String>>>,
}
impl RawRecordSink {
    /// Latched producer overflow or asynchronous disk-write failure.
    pub fn failure(&self) -> Option<String> {
        self.error.lock().unwrap().clone()
    }

    /// Invalidate completion after an acquisition/control failure. Preserve the
    /// first cause, so subsequent secondary errors cannot erase the diagnosis.
    pub fn fail(&self, reason: impl Into<String>) {
        self.error
            .lock()
            .unwrap()
            .get_or_insert_with(|| reason.into());
    }

    pub fn submit(&self, record: RawRecord) -> io::Result<()> {
        if record.kind == StreamKind::RecordingEnd {
            self.fail("RecordingEnd is reserved for successful recorder finalization");
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "producer cannot seal raw recording",
            ));
        }
        if let Some(e) = self.error.lock().unwrap().as_ref() {
            return Err(io::Error::other(e.clone()));
        }
        self.tx.try_send(record).map_err(|e| {
            let message = format!("raw recorder queue: {e}");
            *self.error.lock().unwrap() = Some(message.clone());
            io::Error::other(message)
        })
    }
}

pub struct RawRecorder {
    sink: Option<RawRecordSink>,
    worker: Option<std::thread::JoinHandle<io::Result<()>>>,
    complete: std::sync::Arc<std::sync::atomic::AtomicBool>,
    end_timestamp_us: std::sync::Arc<std::sync::atomic::AtomicI64>,
}
impl RawRecorder {
    /// Never overwrite a previous recording.
    pub fn create(path: &std::path::Path) -> io::Result<Self> {
        let file = std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)?;
        Self::with_writer(std::io::BufWriter::new(file), 32)
    }

    /// Bounded asynchronous transport writer, also permitting deterministic I/O
    /// fault injection. Full queues are terminal errors, never silent loss.
    pub fn with_writer<W: Write + Send + 'static>(inner: W, capacity: usize) -> io::Result<Self> {
        if capacity == 0 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "raw queue capacity must be positive",
            ));
        }
        let mut writer = RawWriter::create(inner)?;
        writer.flush()?;
        let (tx, rx) = std::sync::mpsc::sync_channel::<RawRecord>(capacity);
        let error = std::sync::Arc::new(std::sync::Mutex::new(None::<String>));
        let worker_error = error.clone();
        let complete = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let worker_complete = complete.clone();
        let end_timestamp_us = std::sync::Arc::new(std::sync::atomic::AtomicI64::new(0));
        let worker_end_timestamp = end_timestamp_us.clone();
        let worker = std::thread::spawn(move || {
            let result = (|| {
                for rec in rx {
                    writer.write_record(&rec)?;
                }
                if let Some(e) = worker_error.lock().unwrap().as_ref() {
                    return Err(io::Error::other(e.clone()));
                }
                if worker_complete.load(std::sync::atomic::Ordering::Acquire) {
                    writer.write_end_record(worker_end_timestamp.load(std::sync::atomic::Ordering::Acquire))
                } else {
                    writer.flush()
                }
            })();
            if let Err(e) = &result {
                *worker_error.lock().unwrap() = Some(format!("{e}"));
            }
            result
        });
        Ok(Self {
            sink: Some(RawRecordSink { tx, error }),
            worker: Some(worker),
            complete,
            end_timestamp_us,
        })
    }
    pub fn sink(&self) -> RawRecordSink {
        self.sink.as_ref().unwrap().clone()
    }
    /// Legacy finalization without a measured end clock (timestamp 0 = unavailable).
    /// Live acquisition must use `finish_at` with its measured host timestamp.
    pub fn finish(self) -> io::Result<()> {
        self.finish_at(0)
    }
    /// All externally cloned sinks must be dropped before finishing. The caller
    /// supplies a measured host-monotonic finalization timestamp, not device time.
    pub fn finish_at(mut self, timestamp_us: i64) -> io::Result<()> {
        self.end_timestamp_us.store(timestamp_us, std::sync::atomic::Ordering::Release);
        self.complete
            .store(true, std::sync::atomic::Ordering::Release);
        self.sink.take();
        self.worker
            .take()
            .unwrap()
            .join()
            .map_err(|_| io::Error::other("raw writer panicked"))?
    }
}

#[cfg(test)]
mod corruption_tests {
    use super::*;
    #[test]
    fn camera_timing_explicitly_lacks_device_exposure_clock() {
        let timing = CaptureTiming {
            stream: StreamKind::Ir1,
            sequence: 91,
            host_receipt_us: 4_125,
            transport_timestamp_us: 4_000,
            transport_flags: 0x2040,
        };
        let payload = timing.encode();
        assert_eq!(&payload[..4], &[1, 1, 1, 0]);
        assert_eq!(CaptureTiming::decode(&payload).unwrap(), timing);
        let mut bytes = Vec::new();
        let mut writer = RawWriter::create(&mut bytes).unwrap();
        writer.write_record(&timing.to_record()).unwrap();
        let mut reader = RawReader::open(bytes.as_slice()).unwrap();
        let record = reader.next_record().unwrap().unwrap();
        assert_eq!(record.kind, StreamKind::CaptureTiming);
        assert_eq!(CaptureTiming::decode(&record.payload).unwrap(), timing);
        let mut fabricated = payload;
        fabricated[2] |= 2;
        assert!(CaptureTiming::decode(&fabricated).is_err());
    }
    struct FailOnce {
        bytes: Vec<u8>,
        fail_next: bool,
    }
    impl Write for FailOnce {
        fn write(&mut self, data: &[u8]) -> io::Result<usize> {
            if self.fail_next {
                self.fail_next = false;
                return Err(io::Error::other("disk full"));
            }
            self.bytes.extend_from_slice(data);
            Ok(data.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }
    #[test]
    fn write_failure_is_terminal_and_cannot_be_sealed() {
        let mut writer = RawWriter::create(FailOnce {
            bytes: Vec::new(),
            fail_next: false,
        })
        .unwrap();
        writer.inner.fail_next = true;
        assert!(
            writer
                .write_record(
                    &SettingsEvent {
                        field: SettingsField::Gain,
                        value: SettingsValue::U32(2)
                    }
                    .to_record(1)
                )
                .is_err()
        );
        assert!(writer.write_end_record(2).is_err());
        assert_eq!(writer.inner.bytes.len(), 16);
    }
    #[test]
    fn direct_end_record_seals_writer_too() {
        let mut writer = RawWriter::create(Vec::new()).unwrap();
        let end = RawRecord {
            kind: StreamKind::RecordingEnd,
            width: 0,
            height: 0,
            fourcc: 0,
            sequence: 0,
            timestamp_us: 0,
            payload: vec![],
        };
        writer.write_record(&end).unwrap();
        assert!(writer.write_record(&end).is_err());
    }
    #[test]
    fn legacy_unprotected_v1_is_readable_but_new_writes_are_v2() {
        let mut data = b"RAPTRAW1".to_vec();
        data.extend_from_slice(&1u32.to_le_bytes());
        data.extend_from_slice(&0u32.to_le_bytes());
        let mut header = [0; 28];
        header[0] = StreamKind::Imu as u8;
        header[24..28].copy_from_slice(&3u32.to_le_bytes());
        data.extend_from_slice(&header);
        data.extend_from_slice(&[1, 2, 3]);
        let mut reader = RawReader::open(data.as_slice()).unwrap();
        assert!(!reader.integrity_protected());
        assert_eq!(reader.next_record().unwrap().unwrap().payload, [1, 2, 3]);
        assert!(reader.next_record().unwrap().is_none());
        let mut new = Vec::new();
        RawWriter::create(&mut new).unwrap();
        assert_eq!(u32::from_le_bytes(new[8..12].try_into().unwrap()), 2);
        assert!(
            RawReader::open(new.as_slice())
                .unwrap()
                .integrity_protected()
        );
        assert_eq!(record_crc32(b"123456789", &[]), 0xcbf4_3926);
    }
    #[test]
    fn payload_and_record_header_corruption_are_detected() {
        for offset in [16 + 12, 16 + 28] {
            let mut data = Vec::new();
            let mut writer = RawWriter::create(&mut data).unwrap();
            writer
                .write_record(&RawRecord {
                    kind: StreamKind::Ir1,
                    width: 1920,
                    height: 1200,
                    fourcc: u32::from_le_bytes(*b"MJPG"),
                    sequence: 42,
                    timestamp_us: 12345,
                    payload: vec![0x4d, 0x4a, 0x50, 0x47],
                })
                .unwrap();
            data[offset] ^= 0x01;
            let mut reader = RawReader::open(data.as_slice()).unwrap();
            assert_eq!(
                reader.next_record().unwrap_err().kind(),
                io::ErrorKind::InvalidData
            );
        }
    }
    #[test]
    fn truncated_header_is_not_clean_eof() {
        let mut data = Vec::new();
        RawWriter::create(&mut data).unwrap();
        data.push(1);
        let mut reader = RawReader::open(data.as_slice()).unwrap();
        assert_eq!(
            reader.next_record().unwrap_err().kind(),
            io::ErrorKind::UnexpectedEof
        );
    }
}

#[cfg(test)]
mod recorder_tests {
    use super::*;
    #[test]
    fn producer_cannot_forge_a_successful_async_end_marker() {
        let output = SharedOutput(Default::default());
        let recorder = RawRecorder::with_writer(output.clone(), 4).unwrap();
        let sink = recorder.sink();
        let mut record = sample();
        record.kind = StreamKind::RecordingEnd;
        assert!(sink.submit(record).is_err());
        drop(sink);
        assert!(recorder.finish().is_err());
        assert_eq!(output.0.lock().unwrap().len(), 16);
    }
    #[test]
    fn acquisition_failure_can_invalidate_async_completion() {
        let output = SharedOutput(Default::default());
        let recorder = RawRecorder::with_writer(output.clone(), 4).unwrap();
        let sink = recorder.sink();
        sink.submit(sample()).unwrap();
        sink.fail("camera disconnected");
        assert!(sink.failure().unwrap().contains("camera disconnected"));
        drop(sink);
        assert!(recorder.finish().is_err());
        let bytes = output.0.lock().unwrap();
        let summary = summarize(RawReader::open(bytes.as_slice()).unwrap()).unwrap();
        assert!(!summary.complete);
    }
    #[derive(Clone)]
    struct SharedOutput(std::sync::Arc<std::sync::Mutex<Vec<u8>>>);
    impl Write for SharedOutput {
        fn write(&mut self, data: &[u8]) -> io::Result<usize> {
            self.0.lock().unwrap().extend_from_slice(data);
            Ok(data.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }
    struct GatedOutput {
        output: SharedOutput,
        entered: std::sync::mpsc::Sender<()>,
        release: std::sync::mpsc::Receiver<()>,
        gated: bool,
        fail: bool,
    }
    impl Write for GatedOutput {
        fn write(&mut self, data: &[u8]) -> io::Result<usize> {
            if self.output.0.lock().unwrap().len() >= 16 && !self.gated {
                self.gated = true;
                self.entered.send(()).unwrap();
                self.release.recv().unwrap();
                if self.fail {
                    return Err(io::Error::other("injected disk full"));
                }
            }
            self.output.write(data)
        }
        fn flush(&mut self) -> io::Result<()> {
            self.output.flush()
        }
    }
    fn sample() -> RawRecord {
        RawRecord {
            kind: StreamKind::Imu,
            width: 0,
            height: 0,
            fourcc: 0,
            sequence: 1,
            timestamp_us: 2,
            payload: vec![3; 248],
        }
    }
    #[test]
    fn async_overflow_or_disk_failure_never_writes_success_end() {
        for disk_failure in [false, true] {
            let output = SharedOutput(Default::default());
            let (entered_tx, entered_rx) = std::sync::mpsc::channel();
            let (release_tx, release_rx) = std::sync::mpsc::channel();
            let recorder = RawRecorder::with_writer(
                GatedOutput {
                    output: output.clone(),
                    entered: entered_tx,
                    release: release_rx,
                    gated: false,
                    fail: disk_failure,
                },
                1,
            )
            .unwrap();
            let sink = recorder.sink();
            sink.submit(sample()).unwrap();
            entered_rx
                .recv_timeout(std::time::Duration::from_secs(2))
                .unwrap();
            if !disk_failure {
                sink.submit(sample()).unwrap();
                assert!(sink.submit(sample()).is_err());
                assert!(sink.failure().is_some());
            }
            release_tx.send(()).unwrap();
            drop(sink);
            assert!(recorder.finish().is_err());
            let bytes = output.0.lock().unwrap();
            let mut reader = RawReader::open(bytes.as_slice()).unwrap();
            while let Some(record) = reader.next_record().unwrap() {
                assert_ne!(record.kind, StreamKind::RecordingEnd);
            }
        }
    }
    #[test]
    fn recorder_flushes_complete_file_and_never_overwrites() {
        let path =
            std::env::temp_dir().join(format!("raptor-recorder-test-{}.raw", std::process::id()));
        let recorder = RawRecorder::create(&path).unwrap();
        assert!(RawRecorder::create(&path).is_err());
        let sink = recorder.sink();
        sink.submit(RawRecord {
            kind: StreamKind::Imu,
            width: 0,
            height: 0,
            fourcc: 0,
            sequence: 1,
            timestamp_us: 2,
            payload: vec![3],
        })
        .unwrap();
        drop(sink);
        recorder.finish_at(123_456).unwrap();
        let mut reader = RawReader::open(std::fs::File::open(&path).unwrap()).unwrap();
        assert_eq!(reader.next_record().unwrap().unwrap().payload, vec![3]);
        let end = reader.next_record().unwrap().unwrap();
        assert_eq!(end.kind, StreamKind::RecordingEnd);
        assert_eq!(end.timestamp_us, 123_456, "completion timestamp must be supplied, never fabricated as zero");
        assert!(reader.next_record().unwrap().is_none());
        std::fs::remove_file(path).unwrap();
    }
    #[test]
    fn overflowing_queue_remains_an_error_even_after_it_is_drained() {
        let (tx, rx) = std::sync::mpsc::sync_channel(1);
        let sink = RawRecordSink {
            tx,
            error: std::sync::Arc::new(std::sync::Mutex::new(None)),
        };
        let record = RawRecord {
            kind: StreamKind::Imu,
            width: 0,
            height: 0,
            fourcc: 0,
            sequence: 1,
            timestamp_us: 2,
            payload: vec![3],
        };
        sink.submit(record.clone()).unwrap();
        assert!(sink.submit(record.clone()).is_err());
        rx.recv().unwrap();
        assert!(sink.submit(record).is_err());
    }
}

// ---------------------------------------------------------------------------
// T3/T4: typed context & synchronization records (Kinds 9–12).
// ---------------------------------------------------------------------------

/// A capture setting that changed mid-recording (`SettingsChanged`, Kind 9).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingsField {
    ExposureUs,
    Gain,
    AutoExposure,
    LaserEnabled,
    LaserPower,
    LedLevel,
    WhiteLedLevel,
    ScanMode,
    TrackingMode,
    FusionRamMb,
    PruneNoiseVoxels,
    /// Device-specific or future field identified by its numeric id.
    Other(u16),
}

impl SettingsField {
    fn to_id(self) -> u16 {
        match self {
            Self::ExposureUs => 1,
            Self::Gain => 2,
            Self::AutoExposure => 3,
            Self::LaserEnabled => 4,
            Self::LaserPower => 5,
            Self::LedLevel => 6,
            Self::WhiteLedLevel => 7,
            Self::ScanMode => 8,
            Self::TrackingMode => 9,
            Self::FusionRamMb => 10,
            Self::PruneNoiseVoxels => 11,
            Self::Other(id) => id,
        }
    }

    fn from_id(id: u16) -> Self {
        match id {
            1 => Self::ExposureUs,
            2 => Self::Gain,
            3 => Self::AutoExposure,
            4 => Self::LaserEnabled,
            5 => Self::LaserPower,
            6 => Self::LedLevel,
            7 => Self::WhiteLedLevel,
            8 => Self::ScanMode,
            9 => Self::TrackingMode,
            10 => Self::FusionRamMb,
            11 => Self::PruneNoiseVoxels,
            other => Self::Other(other),
        }
    }
}

/// The new value of a changed setting.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SettingsValue {
    U32(u32),
    F32(f32),
    Bool(bool),
}

impl SettingsValue {
    fn kind_tag(&self) -> u8 {
        match self {
            Self::U32(_) => 0,
            Self::F32(_) => 1,
            Self::Bool(_) => 2,
        }
    }

    fn to_raw_u32(&self) -> u32 {
        match self {
            Self::U32(v) => *v,
            Self::F32(v) => v.to_bits(),
            Self::Bool(v) => u32::from(*v),
        }
    }

    fn from_raw(kind_tag: u8, raw: u32) -> io::Result<Self> {
        match kind_tag {
            0 => Ok(Self::U32(raw)),
            1 => Ok(Self::F32(f32::from_bits(raw))),
            2 => Ok(Self::Bool(raw != 0)),
            _ => Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "invalid settings value tag",
            )),
        }
    }
}

/// `SettingsChanged` payload (Kind 9): field id + typed new value.
/// The record header timestamp carries the change time.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SettingsEvent {
    pub field: SettingsField,
    pub value: SettingsValue,
}

impl SettingsEvent {
    pub fn encode(&self) -> Vec<u8> {
        let mut p = Vec::with_capacity(7);
        p.extend_from_slice(&self.field.to_id().to_le_bytes());
        p.push(self.value.kind_tag());
        p.extend_from_slice(&self.value.to_raw_u32().to_le_bytes());
        p
    }

    pub fn decode(payload: &[u8]) -> io::Result<Self> {
        if payload.len() != 7 {
            return Err(invalid_payload("SettingsChanged", 7));
        }
        let field = SettingsField::from_id(u16::from_le_bytes([payload[0], payload[1]]));
        let value = SettingsValue::from_raw(
            payload[2],
            u32::from_le_bytes([payload[3], payload[4], payload[5], payload[6]]),
        )?;
        Ok(Self { field, value })
    }

    pub fn to_record(&self, timestamp_us: i64) -> RawRecord {
        RawRecord {
            kind: StreamKind::SettingsChanged,
            width: 0,
            height: 0,
            fourcc: 0,
            sequence: 0,
            timestamp_us,
            payload: self.encode(),
        }
    }
}

fn invalid_payload(name: &str, expected: usize) -> io::Error {
    io::Error::new(
        io::ErrorKind::InvalidData,
        format!("invalid {name} payload (expected {expected} bytes)"),
    )
}

/// Session lifecycle phase (`SessionEvent`, Kind 10).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SessionPhase {
    Pause,
    Resume,
    Stop,
}

impl SessionPhase {
    fn to_id(self) -> u8 {
        match self {
            Self::Pause => 0,
            Self::Resume => 1,
            Self::Stop => 2,
        }
    }

    fn from_id(id: u8) -> io::Result<Self> {
        match id {
            0 => Ok(Self::Pause),
            1 => Ok(Self::Resume),
            2 => Ok(Self::Stop),
            _ => Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "invalid session phase",
            )),
        }
    }
}

/// Why a session phase change happened.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SessionReason {
    UserRequest,
    VolumeFull,
    TrackingLost,
    QueueOverflow,
    Error,
    Other(u16),
}

impl SessionReason {
    fn to_id(self) -> u16 {
        match self {
            Self::UserRequest => 0,
            Self::VolumeFull => 1,
            Self::TrackingLost => 2,
            Self::QueueOverflow => 3,
            Self::Error => 4,
            Self::Other(id) => id,
        }
    }

    fn from_id(id: u16) -> Self {
        match id {
            0 => Self::UserRequest,
            1 => Self::VolumeFull,
            2 => Self::TrackingLost,
            3 => Self::QueueOverflow,
            4 => Self::Error,
            other => Self::Other(other),
        }
    }
}

/// `SessionEvent` payload (Kind 10): pause/resume/stop + reason.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SessionEventRecord {
    pub phase: SessionPhase,
    pub reason: SessionReason,
}

impl SessionEventRecord {
    pub fn encode(&self) -> Vec<u8> {
        vec![
            self.phase.to_id(),
            self.reason.to_id() as u8,
            (self.reason.to_id() >> 8) as u8,
        ]
    }

    pub fn decode(payload: &[u8]) -> io::Result<Self> {
        if payload.len() != 3 {
            return Err(invalid_payload("SessionEvent", 3));
        }
        Ok(Self {
            phase: SessionPhase::from_id(payload[0])?,
            reason: SessionReason::from_id(u16::from_le_bytes([payload[1], payload[2]])),
        })
    }

    pub fn to_record(&self, timestamp_us: i64) -> RawRecord {
        RawRecord {
            kind: StreamKind::SessionEvent,
            width: 0,
            height: 0,
            fourcc: 0,
            sequence: 0,
            timestamp_us,
            payload: self.encode(),
        }
    }
}

/// Why a sequence-number discontinuity occurred (`FrameGap`, Kind 11).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GapReason {
    /// The device sequence jumped forward (dropped at USB/driver level).
    SeqDiscontinuity,
    /// Recording paused and resumed; sequences continue on the device clock.
    RecordingPause,
    Other(u16),
}

impl GapReason {
    fn to_id(self) -> u16 {
        match self {
            Self::SeqDiscontinuity => 0,
            Self::RecordingPause => 1,
            Self::Other(id) => id,
        }
    }

    fn from_id(id: u16) -> Self {
        match id {
            0 => Self::SeqDiscontinuity,
            1 => Self::RecordingPause,
            other => Self::Other(other),
        }
    }
}

/// `FrameGap` payload (Kind 11): the stream's last seen sequence before the gap,
/// the first sequence after it, and the reason. Frame count lost = next − last − 1.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FrameGapRecord {
    pub stream: StreamKind,
    pub last_seq: u32,
    pub next_seq: u32,
    pub reason: GapReason,
}

impl FrameGapRecord {
    pub fn encode(&self) -> Vec<u8> {
        let mut p = Vec::with_capacity(11);
        p.push(self.stream as u8);
        p.extend_from_slice(&self.last_seq.to_le_bytes());
        p.extend_from_slice(&self.next_seq.to_le_bytes());
        p.extend_from_slice(&self.reason.to_id().to_le_bytes());
        p
    }

    pub fn decode(payload: &[u8]) -> io::Result<Self> {
        if payload.len() != 11 {
            return Err(invalid_payload("FrameGap", 11));
        }
        let stream = StreamKind::from_u8(payload[0]).ok_or_else(|| {
            io::Error::new(io::ErrorKind::InvalidData, "invalid FrameGap stream kind")
        })?;
        Ok(Self {
            stream,
            last_seq: u32::from_le_bytes([payload[1], payload[2], payload[3], payload[4]]),
            next_seq: u32::from_le_bytes([payload[5], payload[6], payload[7], payload[8]]),
            reason: GapReason::from_id(u16::from_le_bytes([payload[9], payload[10]])),
        })
    }

    pub fn to_record(&self, timestamp_us: i64) -> RawRecord {
        RawRecord {
            kind: StreamKind::FrameGap,
            width: 0,
            height: 0,
            fourcc: 0,
            sequence: 0,
            timestamp_us,
            payload: self.encode(),
        }
    }

    pub fn frames_lost(&self) -> u32 {
        self.next_seq.wrapping_sub(self.last_seq).saturating_sub(1)
    }
}

/// Why an observed frame was rejected for processing (`FrameRejected`, Kind 12).
/// Its original transport payload may still be retained in the raw stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RejectReason {
    DecodeError,
    PartialFrame,
    Oversized,
    Other(u16),
}

impl RejectReason {
    fn to_id(self) -> u16 {
        match self {
            Self::DecodeError => 0,
            Self::PartialFrame => 1,
            Self::Oversized => 2,
            Self::Other(id) => id,
        }
    }

    fn from_id(id: u16) -> Self {
        match id {
            0 => Self::DecodeError,
            1 => Self::PartialFrame,
            2 => Self::Oversized,
            other => Self::Other(other),
        }
    }
}

/// `FrameRejected` payload (Kind 12): stream + rejected sequence + reason.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FrameRejectedRecord {
    pub stream: StreamKind,
    pub sequence: u32,
    pub reason: RejectReason,
}

impl FrameRejectedRecord {
    pub fn encode(&self) -> Vec<u8> {
        let mut p = Vec::with_capacity(7);
        p.push(self.stream as u8);
        p.extend_from_slice(&self.sequence.to_le_bytes());
        p.extend_from_slice(&self.reason.to_id().to_le_bytes());
        p
    }

    pub fn decode(payload: &[u8]) -> io::Result<Self> {
        if payload.len() != 7 {
            return Err(invalid_payload("FrameRejected", 7));
        }
        let stream = StreamKind::from_u8(payload[0]).ok_or_else(|| {
            io::Error::new(
                io::ErrorKind::InvalidData,
                "invalid FrameRejected stream kind",
            )
        })?;
        Ok(Self {
            stream,
            sequence: u32::from_le_bytes([payload[1], payload[2], payload[3], payload[4]]),
            reason: RejectReason::from_id(u16::from_le_bytes([payload[5], payload[6]])),
        })
    }

    pub fn to_record(&self, timestamp_us: i64) -> RawRecord {
        RawRecord {
            kind: StreamKind::FrameRejected,
            width: 0,
            height: 0,
            fourcc: 0,
            sequence: 0,
            timestamp_us,
            payload: self.encode(),
        }
    }
}

/// Per-stream sequence tracking for detecting recording gaps (T4). Feed every
/// submitted frame observation through [`Self::observe`]; submit the returned
/// gap record BEFORE the new frame so the gap lands at its chronological place.
///
/// Out-of-order and duplicate observations are ignored (no gap emitted): V4L2
/// sequence numbers are monotonic per stream in the observed driver behaviour.
#[derive(Debug, Default)]
pub struct GapTracker {
    last: std::collections::HashMap<u8, u32>,
}

impl GapTracker {
    pub fn new() -> Self {
        Self::default()
    }

    /// Record that `sequence` arrived in `stream`. Returns a gap description when
    /// the sequence jumped forward from the previously seen one.
    pub fn observe(&mut self, stream: StreamKind, sequence: u32) -> Option<FrameGapRecord> {
        let key = stream as u8;
        let gap = match self.last.get(&key) {
            Some(&last)
                if sequence.wrapping_sub(last) > 1 && sequence.wrapping_sub(last) < 0x8000_0000 =>
            {
                Some(FrameGapRecord {
                    stream,
                    last_seq: last,
                    next_seq: sequence,
                    reason: GapReason::SeqDiscontinuity,
                })
            }
            _ => None,
        };
        let prev = self.last.get(&key).copied();
        if prev.is_none_or(|p| {
            let distance = sequence.wrapping_sub(p);
            distance != 0 && distance < 0x8000_0000
        }) {
            self.last.insert(key, sequence);
        }
        gap
    }

    /// Mark a deliberate recording pause (sequence continuity breaks by design).
    pub fn pause_boundary(&mut self, stream: StreamKind) {
        self.last.remove(&(stream as u8));
    }
}

/// Result of scanning a `.raptor-raw` container for completeness and stream stats.
#[derive(Debug, Clone, Default)]
pub struct RawSummary {
    /// True when the RecordingEnd marker (Kind 7) was seen before EOF.
    pub complete: bool,
    /// Per-kind record counts (index = kind value; 0 unused).
    pub counts: [usize; 14],
    pub total_records: usize,
    pub first_timestamp_us: Option<i64>,
    pub last_timestamp_us: Option<i64>,
    pub settings_events: usize,
    pub session_events: usize,
    pub frame_gaps: usize,
    pub frames_rejected: usize,
}

/// Read a container to EOF and summarize it. Incomplete recordings (missing
/// Kind 7) are reported as `complete == false`, never silently repaired (T10).
pub fn summarize<R: Read>(reader: RawReader<R>) -> io::Result<RawSummary> {
    let mut reader = reader;
    let mut s = RawSummary::default();
    while let Some(rec) = reader.next_record()? {
        let kind = rec.kind as usize;
        if kind < s.counts.len() {
            s.counts[kind] += 1;
        }
        s.total_records += 1;
        s.first_timestamp_us.get_or_insert(rec.timestamp_us);
        s.last_timestamp_us = Some(rec.timestamp_us);
        match rec.kind {
            StreamKind::RecordingEnd => s.complete = true,
            StreamKind::SettingsChanged => s.settings_events += 1,
            StreamKind::SessionEvent => s.session_events += 1,
            StreamKind::FrameGap => s.frame_gaps += 1,
            StreamKind::FrameRejected => s.frames_rejected += 1,
            _ => {}
        }
    }
    Ok(s)
}

#[cfg(test)]
mod context_tests {
    use super::*;
    use std::io::Cursor;

    #[test]
    fn sequence_wrap_keeps_gap_tracking_correct() {
        let mut tracker = GapTracker::new();
        assert!(tracker.observe(StreamKind::Ir1, u32::MAX - 1).is_none());
        assert!(tracker.observe(StreamKind::Ir1, u32::MAX).is_none());
        assert!(tracker.observe(StreamKind::Ir1, 0).is_none());
        let gap = tracker.observe(StreamKind::Ir1, 2).unwrap();
        assert_eq!(gap.last_seq, 0);
        assert_eq!(gap.frames_lost(), 1);
        assert!(tracker.observe(StreamKind::Ir1, u32::MAX).is_none());
        assert!(tracker.observe(StreamKind::Ir1, 3).is_none());
    }

    #[test]
    fn t3_t4_typed_records_roundtrip() {
        let settings = SettingsEvent {
            field: SettingsField::ExposureUs,
            value: SettingsValue::U32(1200),
        };
        let session = SessionEventRecord {
            phase: SessionPhase::Pause,
            reason: SessionReason::UserRequest,
        };
        let gap = FrameGapRecord {
            stream: StreamKind::Ir1,
            last_seq: 41,
            next_seq: 45,
            reason: GapReason::SeqDiscontinuity,
        };
        let rejected = FrameRejectedRecord {
            stream: StreamKind::Ir2,
            sequence: 12,
            reason: RejectReason::DecodeError,
        };
        assert_eq!(SettingsEvent::decode(&settings.encode()).unwrap(), settings);
        assert_eq!(
            SessionEventRecord::decode(&session.encode()).unwrap(),
            session
        );
        assert_eq!(FrameGapRecord::decode(&gap.encode()).unwrap(), gap);
        assert_eq!(gap.frames_lost(), 3);
        assert_eq!(
            FrameRejectedRecord::decode(&rejected.encode()).unwrap(),
            rejected
        );

        // Full container roundtrip through the new kinds.
        let mut buf = Vec::new();
        {
            let mut w = RawWriter::create(&mut buf).unwrap();
            w.write_record(&settings.to_record(100)).unwrap();
            w.write_record(&session.to_record(101)).unwrap();
            w.write_record(&gap.to_record(102)).unwrap();
            w.write_record(&rejected.to_record(103)).unwrap();
            w.write_end_record(104).unwrap();
        }
        let mut r = RawReader::open(Cursor::new(&buf)).unwrap();
        let s1 = r.next_record().unwrap().unwrap();
        assert_eq!(SettingsEvent::decode(&s1.payload).unwrap(), settings);
        assert_eq!(s1.timestamp_us, 100);
        let s2 = r.next_record().unwrap().unwrap();
        assert_eq!(SessionEventRecord::decode(&s2.payload).unwrap(), session);
        let s3 = r.next_record().unwrap().unwrap();
        assert_eq!(FrameGapRecord::decode(&s3.payload).unwrap(), gap);
        let s4 = r.next_record().unwrap().unwrap();
        assert_eq!(FrameRejectedRecord::decode(&s4.payload).unwrap(), rejected);
        assert_eq!(
            r.next_record().unwrap().unwrap().kind,
            StreamKind::RecordingEnd
        );
        assert_eq!(r.next_record().unwrap(), None);

        let summary = summarize(RawReader::open(Cursor::new(&buf)).unwrap()).unwrap();
        assert!(summary.complete);
        assert_eq!(summary.total_records, 5);
        assert_eq!(summary.settings_events, 1);
        assert_eq!(summary.session_events, 1);
        assert_eq!(summary.frame_gaps, 1);
        assert_eq!(summary.frames_rejected, 1);
        assert_eq!(summary.first_timestamp_us, Some(100));
        assert_eq!(summary.last_timestamp_us, Some(104));
    }

    #[test]
    fn t5_writer_rejects_writes_after_end_and_reader_rejects_trailing_data() {
        let mut buf = Vec::new();
        let mut w = RawWriter::create(&mut buf).unwrap();
        w.write_end_record(0).unwrap();
        let err = w
            .write_record(&RawRecord {
                kind: StreamKind::Ir1,
                width: 0,
                height: 0,
                fourcc: 0,
                sequence: 1,
                timestamp_us: 1,
                payload: vec![1],
            })
            .unwrap_err();
        assert_eq!(err.kind(), io::ErrorKind::WriteZero);

        // Manually append data after the end marker to simulate a broken writer.
        let mut broken = buf.clone();
        broken.extend_from_slice(&[
            StreamKind::Ir1 as u8,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
        ]);
        let mut r = RawReader::open(Cursor::new(&broken)).unwrap();
        assert!(r.next_record().is_ok()); // the end marker itself
        let err = r.next_record().unwrap_err();
        assert_eq!(err.kind(), io::ErrorKind::InvalidData);
        assert!(err.to_string().contains("sealed"));
    }

    #[test]
    fn t5_incomplete_recording_without_end_is_reported_not_repaired() {
        let mut buf = Vec::new();
        let mut w = RawWriter::create(&mut buf).unwrap();
        w.write_record(&RawRecord {
            kind: StreamKind::Imu,
            width: 0,
            height: 0,
            fourcc: 0,
            sequence: 1,
            timestamp_us: 5,
            payload: vec![1],
        })
        .unwrap();
        w.flush().unwrap();
        let summary = summarize(RawReader::open(Cursor::new(&buf)).unwrap()).unwrap();
        assert!(!summary.complete);
        assert_eq!(summary.total_records, 1);
    }

    #[test]
    fn gap_tracker_detects_discontinuities_and_ignores_reordering() {
        let mut tracker = GapTracker::new();
        assert!(tracker.observe(StreamKind::Ir1, 10).is_none());
        assert!(tracker.observe(StreamKind::Ir1, 11).is_none());
        let gap = tracker.observe(StreamKind::Ir1, 15).unwrap();
        assert_eq!(gap.last_seq, 11);
        assert_eq!(gap.next_seq, 15);
        assert_eq!(gap.frames_lost(), 3);
        // Duplicates / older sequences never emit gaps.
        assert!(tracker.observe(StreamKind::Ir1, 15).is_none());
        assert!(tracker.observe(StreamKind::Ir1, 12).is_none());
        // Streams are tracked independently.
        assert!(tracker.observe(StreamKind::Ir2, 300).is_none());
        // After a deliberate pause boundary the counter restarts without a gap.
        tracker.pause_boundary(StreamKind::Ir1);
        assert!(tracker.observe(StreamKind::Ir1, 900).is_none());
    }

    #[test]
    fn gap_reason_pause_is_distinguishable() {
        let gap = FrameGapRecord {
            stream: StreamKind::Rgb,
            last_seq: 3,
            next_seq: 90,
            reason: GapReason::RecordingPause,
        };
        let decoded = FrameGapRecord::decode(&gap.encode()).unwrap();
        assert_eq!(decoded.reason, GapReason::RecordingPause);
    }
}

#[cfg(test)]
mod t13_replay_tests {
    use super::*;
    use std::io::Cursor;

    /// Kind-for-kind deterministic replay (T13): a recording containing every
    /// stream kind replays with identical, fully decodable records every time.
    #[test]
    fn t13_replay_all_kinds_is_deterministic_and_fully_decodable() {
        let settings = SettingsEvent {
            field: SettingsField::Gain,
            value: SettingsValue::U32(1500),
        };
        let session = SessionEventRecord {
            phase: SessionPhase::Pause,
            reason: SessionReason::UserRequest,
        };
        let gap = FrameGapRecord {
            stream: StreamKind::Ir1,
            last_seq: 10,
            next_seq: 14,
            reason: GapReason::SeqDiscontinuity,
        };
        let rejected = FrameRejectedRecord {
            stream: StreamKind::Rgb,
            sequence: 99,
            reason: RejectReason::DecodeError,
        };
        let mut buf = Vec::new();
        {
            let mut w = RawWriter::create(&mut buf).unwrap();
            for rec in [
                RawRecord {
                    kind: StreamKind::Ir1,
                    width: 1280,
                    height: 800,
                    fourcc: u32::from_le_bytes(*b"MJPG"),
                    sequence: 10,
                    timestamp_us: 1_000,
                    payload: vec![9; 32],
                },
                RawRecord {
                    kind: StreamKind::Ir2,
                    width: 1280,
                    height: 800,
                    fourcc: u32::from_le_bytes(*b"MJPG"),
                    sequence: 11,
                    timestamp_us: 1_020,
                    payload: vec![8; 32],
                },
                RawRecord {
                    kind: StreamKind::Rgb,
                    width: 1280,
                    height: 800,
                    fourcc: u32::from_le_bytes(*b"YUYV"),
                    sequence: 12,
                    timestamp_us: 1_040,
                    payload: vec![7; 64],
                },
                RawRecord {
                    kind: StreamKind::Imu,
                    width: 0,
                    height: 0,
                    fourcc: u32::from_le_bytes(*b"HID1"),
                    sequence: 13,
                    timestamp_us: 1_050,
                    payload: vec![0x01, 0x07, 24, 0, 0, 0, 0, 0],
                },
                RawRecord {
                    kind: StreamKind::CalibBlob,
                    width: 0,
                    height: 0,
                    fourcc: 0,
                    sequence: 4026,
                    timestamp_us: 0,
                    payload: vec![5; 16],
                },
                RawRecord {
                    kind: StreamKind::CaptureConfig,
                    width: 0,
                    height: 0,
                    fourcc: 0,
                    sequence: 0,
                    timestamp_us: 0,
                    payload: vec![1, 0, 1],
                },
                RawRecord {
                    kind: StreamKind::ScannerMeta,
                    width: 0,
                    height: 0,
                    fourcc: 0,
                    sequence: 0,
                    timestamp_us: 0,
                    payload: b"meta".to_vec(),
                },
                settings.to_record(2_000),
                session.to_record(2_100),
                gap.to_record(2_200),
                rejected.to_record(2_300),
            ] {
                w.write_record(&rec).unwrap();
            }
            w.write_end_record(9_999).unwrap();
        }

        // Replay #1: collect + decode every typed payload.
        let replay = |buf: &[u8]| -> Vec<RawRecord> {
            let mut r = RawReader::open(Cursor::new(buf)).unwrap();
            let mut out = Vec::new();
            while let Some(rec) = r.next_record().unwrap() {
                out.push(rec);
            }
            out
        };
        let first = replay(&buf);
        // Replay #2 must be bit-identical (deterministic replay).
        let second = replay(&buf);
        assert_eq!(first, second);
        assert_eq!(first.len(), 12);
        assert_eq!(first.last().unwrap().kind, StreamKind::RecordingEnd);
        assert_eq!(first.last().unwrap().timestamp_us, 9_999);
        // Typed records decode from the replayed stream.
        assert_eq!(SettingsEvent::decode(&first[7].payload).unwrap(), settings);
        assert_eq!(
            SessionEventRecord::decode(&first[8].payload).unwrap(),
            session
        );
        assert_eq!(FrameGapRecord::decode(&first[9].payload).unwrap(), gap);
        assert_eq!(
            FrameRejectedRecord::decode(&first[10].payload).unwrap(),
            rejected
        );
        let summary = summarize(RawReader::open(Cursor::new(&buf)).unwrap()).unwrap();
        assert!(summary.complete);
        assert_eq!(summary.total_records, 12);
        assert_eq!(summary.counts[StreamKind::Ir1 as usize], 1);
        assert_eq!(summary.counts[StreamKind::Imu as usize], 1);
        assert_eq!(summary.settings_events, 1);
        assert_eq!(summary.session_events, 1);
        assert_eq!(summary.frame_gaps, 1);
        assert_eq!(summary.frames_rejected, 1);
    }
}
