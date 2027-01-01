use super::{RawRecord, RawWriter, StreamKind};
use std::collections::VecDeque;
use std::io::{self, Write};
use std::path::Path;
use std::sync::{Arc, Condvar, Mutex};
use std::time::Instant;

const DEFAULT_BYTES: usize = 512 * 1024 * 1024;
const MAX_RECORDS: usize = 4096;

struct Batch {
    records: Vec<RawRecord>,
    bytes: usize,
}

#[derive(Default)]
struct State {
    pending: VecDeque<Batch>,
    queued: usize,
    peak_records: usize,
    bytes: usize,
    peak_bytes: usize,
    started: Option<Instant>,
    stopped: Option<Instant>,
    written: u64,
    error: Option<String>,
    closed: bool,
    end: Option<i64>,
}

struct Queue {
    state: Mutex<State>,
    ready: Condvar,
    capacity: usize,
    budget: usize,
}

/// The lock protects admission and accounting only, never CRC or disk I/O.
#[derive(Clone)]
pub struct RawRecordSink(Arc<Queue>);

impl RawRecordSink {
    fn new(capacity: usize, budget: usize) -> Self {
        Self(Arc::new(Queue {
            state: Mutex::default(),
            ready: Condvar::new(),
            capacity,
            budget,
        }))
    }

    pub fn failure(&self) -> Option<String> {
        self.0.state.lock().unwrap().error.clone()
    }

    /// Invalidate completion, preserving the first diagnosis.
    pub fn fail(&self, reason: impl Into<String>) {
        let reason = reason.into();
        self.0.state.lock().unwrap().error.get_or_insert(reason);
    }

    pub fn submit(&self, record: RawRecord) -> io::Result<()> {
        self.submit_batch(vec![record])
    }

    /// Admit all records together without waiting for space. The writer emits
    /// separate, adjacent CRC-protected records (not a disk transaction).
    pub fn submit_batch(&self, records: Vec<RawRecord>) -> io::Result<()> {
        let mut bytes = records.capacity() * std::mem::size_of::<RawRecord>();
        for record in &records {
            if record.kind == StreamKind::RecordingEnd {
                self.fail("RecordingEnd is reserved for successful recorder finalization");
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    "producer cannot seal raw recording",
                ));
            }
            bytes = bytes.saturating_add(record.payload.capacity());
        }
        let mut state = self.0.state.lock().unwrap();
        if let Some(e) = &state.error {
            return Err(io::Error::other(e.clone()));
        }
        if state.closed {
            return Err(io::Error::new(
                io::ErrorKind::BrokenPipe,
                "raw recorder closed",
            ));
        }
        if records.is_empty() {
            return Ok(());
        }
        if records.len() > self.0.capacity - state.queued || bytes > self.0.budget - state.bytes {
            let message = format!("raw recorder queue full: {} + {} / {} records, {} + {} / {} bytes; archive incomplete", state.queued, records.len(), self.0.capacity, state.bytes, bytes, self.0.budget);
            state.error = Some(message.clone());
            return Err(io::Error::other(message));
        }
        state.started.get_or_insert_with(Instant::now);
        state.queued += records.len();
        state.peak_records = state.peak_records.max(state.queued);
        state.bytes += bytes;
        state.peak_bytes = state.peak_bytes.max(state.bytes);
        state.pending.push_back(Batch { records, bytes });
        drop(state);
        self.0.ready.notify_one();
        Ok(())
    }

    fn take_batch(&self) -> Option<Batch> {
        let state = self.0.state.lock().unwrap();
        let mut state = self
            .0
            .ready
            .wait_while(state, |s| s.pending.is_empty() && !s.closed)
            .unwrap();
        let batch = state.pending.pop_front()?;
        // Legacy capacity counts waiting records. Keep memory charged until
        // the worker has released the entire batch, even during a disk stall.
        state.queued -= batch.records.len();
        Some(batch)
    }

    /// Current and peak batch allocation bytes (record and payload capacities,
    /// including the in-flight batch), budget, and session-average writer MB/s.
    /// Queue metadata is bounded separately by the record limit.
    pub fn queue_stats(&self) -> (usize, usize, usize, f32) {
        let s = self.0.state.lock().unwrap();
        // Session average from first admission, including stalls. Count framed
        // records accepted by Write, not filesystem durability or a sync rate.
        let seconds = s.started.map_or(0.0, |start| {
            s.stopped
                .unwrap_or_else(Instant::now)
                .duration_since(start)
                .as_secs_f64()
        });
        let rate = if seconds > 0.0 {
            (s.written as f64 / seconds / 1e6) as f32
        } else {
            0.0
        };
        (s.bytes, s.peak_bytes, self.0.budget, rate)
    }

    /// Current, peak and maximum waiting records (excluding the worker batch).
    pub fn queue_records(&self) -> (usize, usize, usize) {
        let s = self.0.state.lock().unwrap();
        (s.queued, s.peak_records, self.0.capacity)
    }

    fn close(&self, end: Option<i64>) {
        let mut s = self.0.state.lock().unwrap();
        s.closed = true;
        s.end = end;
        drop(s);
        self.0.ready.notify_one();
    }

    fn drain<W: Write>(&self, writer: &mut RawWriter<W>) -> io::Result<()> {
        while let Some(batch) = self.take_batch() {
            let mut written = 0;
            for record in batch.records {
                writer.write_record(&record)?;
                written += 28 + record.payload.len() as u64 + 4;
            }
            let mut s = self.0.state.lock().unwrap();
            s.bytes -= batch.bytes;
            s.written += written;
        }
        writer.flush()?;
        let s = self.0.state.lock().unwrap();
        if let Some(error) = &s.error {
            return Err(io::Error::other(error.clone()));
        }
        let end = s.end;
        drop(s);
        if let Some(timestamp) = end {
            writer.write_end_record(timestamp)?;
        }
        Ok(())
    }
}

pub struct RawRecorder {
    sink: RawRecordSink,
    worker: Option<std::thread::JoinHandle<io::Result<()>>>,
}

impl RawRecorder {
    /// Default: 512 MiB for batches and up to 4096 waiting records.
    pub fn create(path: &Path) -> io::Result<Self> {
        Self::create_buffered(path, DEFAULT_BYTES)
    }

    /// Create a new archive without overwriting an existing file or preallocating the budget.
    pub fn create_buffered(path: &Path, budget_bytes: usize) -> io::Result<Self> {
        if budget_bytes == 0 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "raw byte budget must be positive",
            ));
        }
        let file = std::fs::File::create_new(path)?;
        Self::start(io::BufWriter::new(file), MAX_RECORDS, budget_bytes)
    }

    /// Capacity is measured in waiting records, not batches.
    pub fn with_writer<W: Write + Send + 'static>(inner: W, capacity: usize) -> io::Result<Self> {
        Self::start(inner, capacity, DEFAULT_BYTES)
    }

    fn start<W: Write + Send + 'static>(
        inner: W,
        capacity: usize,
        budget: usize,
    ) -> io::Result<Self> {
        if capacity == 0 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "raw queue capacity must be positive",
            ));
        }
        let mut writer = RawWriter::create(inner)?;
        writer.flush()?;
        let sink = RawRecordSink::new(capacity, budget);
        let consumer = sink.clone();
        let worker = std::thread::Builder::new()
            .name("raw-writer".into())
            .spawn(move || {
                let result = consumer.drain(&mut writer);
                let mut s = consumer.0.state.lock().unwrap();
                s.stopped = Some(Instant::now());
                if let Err(error) = &result {
                    s.error.get_or_insert_with(|| error.to_string());
                    s.queued = 0;
                    s.bytes = 0;
                    let discarded = std::mem::take(&mut s.pending);
                    drop(s);
                    drop(discarded);
                }
                result
            })?;
        Ok(Self {
            sink,
            worker: Some(worker),
        })
    }

    pub fn sink(&self) -> RawRecordSink {
        self.sink.clone()
    }

    /// Legacy timestamp 0 means unavailable.
    pub fn finish(self) -> io::Result<()> {
        self.finish_at(0)
    }

    /// Close admission, drain and seal with a host-monotonic timestamp.
    pub fn finish_at(mut self, timestamp_us: i64) -> io::Result<()> {
        self.sink.close(Some(timestamp_us));
        self.worker
            .take()
            .unwrap()
            .join()
            .map_err(|_| io::Error::other("raw writer panicked"))?
    }
}

impl Drop for RawRecorder {
    fn drop(&mut self) {
        if self.worker.is_some() {
            self.sink.close(None);
        }
    }
}
