//! Deterministic `.raptor-raw` binary recording container for offline replay & testing.
//!
//! File layout (little-endian):
//! - Header: 8-byte magic `"RAPTRAW1"` + `u32` version (`1`) + `u32` reserved (`0`)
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

use std::io::{self, Read, Write};

pub const RAW_MAGIC: &[u8; 8] = b"RAPTRAW1";
pub const RAW_VERSION: u32 = 1;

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

pub struct RawWriter<W: Write> {
    inner: W,
}

impl<W: Write> RawWriter<W> {
    pub fn create(mut inner: W) -> io::Result<Self> {
        inner.write_all(RAW_MAGIC)?;
        inner.write_all(&RAW_VERSION.to_le_bytes())?;
        inner.write_all(&0u32.to_le_bytes())?;
        Ok(Self { inner })
    }

    pub fn write_record(&mut self, rec: &RawRecord) -> io::Result<()> {
        let mut hdr = [0u8; 28];
        hdr[0] = rec.kind as u8;
        hdr[2..4].copy_from_slice(&rec.width.to_le_bytes());
        hdr[4..6].copy_from_slice(&rec.height.to_le_bytes());
        hdr[8..12].copy_from_slice(&rec.fourcc.to_le_bytes());
        hdr[12..16].copy_from_slice(&rec.sequence.to_le_bytes());
        hdr[16..24].copy_from_slice(&rec.timestamp_us.to_le_bytes());
        hdr[24..28].copy_from_slice(&(rec.payload.len() as u32).to_le_bytes());
        self.inner.write_all(&hdr)?;
        self.inner.write_all(&rec.payload)
    }

    pub fn flush(&mut self) -> io::Result<()> {
        self.inner.flush()
    }
}

pub struct RawReader<R: Read> {
    inner: R,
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
        if version != RAW_VERSION {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("unsupported .raptor-raw version {version}"),
            ));
        }
        Ok(Self { inner })
    }

    pub fn next_record(&mut self) -> io::Result<Option<RawRecord>> {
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
    pub fn submit(&self, record: RawRecord) -> io::Result<()> {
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
}
impl RawRecorder {
    /// Never overwrite a previous recording.
    pub fn create(path: &std::path::Path) -> io::Result<Self> {
        let file = std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)?;
        let mut writer = RawWriter::create(std::io::BufWriter::new(file))?;
        let (tx, rx) = std::sync::mpsc::sync_channel::<RawRecord>(32);
        let error = std::sync::Arc::new(std::sync::Mutex::new(None::<String>));
        let worker_error = error.clone();
        let complete = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let worker_complete = complete.clone();
        let worker = std::thread::spawn(move || {
            let result = (|| {
                for rec in rx {
                    writer.write_record(&rec)?;
                }
                if let Some(e) = worker_error.lock().unwrap().as_ref() {
                    return Err(io::Error::other(e.clone()));
                }
                if worker_complete.load(std::sync::atomic::Ordering::Acquire) {
                    writer.write_record(&RawRecord {
                        kind: StreamKind::RecordingEnd,
                        width: 0,
                        height: 0,
                        fourcc: 0,
                        sequence: 0,
                        timestamp_us: 0,
                        payload: Vec::new(),
                    })?;
                }
                writer.flush()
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
        })
    }
    pub fn sink(&self) -> RawRecordSink {
        self.sink.as_ref().unwrap().clone()
    }
    /// All externally cloned sinks must be dropped before finishing.
    pub fn finish(mut self) -> io::Result<()> {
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
        recorder.finish().unwrap();
        let mut reader = RawReader::open(std::fs::File::open(&path).unwrap()).unwrap();
        assert_eq!(reader.next_record().unwrap().unwrap().payload, vec![3]);
        assert_eq!(
            reader.next_record().unwrap().unwrap().kind,
            StreamKind::RecordingEnd
        );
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
