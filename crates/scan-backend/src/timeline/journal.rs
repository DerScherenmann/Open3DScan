//! One self-contained append stream per mutable timeline. Only immutable frame
//! handles cross the bounded queue. No filesystem operations on capture threads.
use super::*;
use scan_slam::ssd;
use sha2::{Digest, Sha256};
use std::{
    fs::File,
    path::{Path, PathBuf},
    sync::{
        OnceLock,
        atomic::{AtomicU64, Ordering},
        mpsc,
    },
    time::{Duration, Instant, SystemTime},
};

const SIGNATURE: &[u8; 8] = b"O3DTLOG1";
// Header + zero or more 56-byte fill footprints, no measurement frame.
const SURFACE: &[u8; 8] = b"O3DTSRF1";
const MAX_RECORD: usize = 56_000_000; // 1M colored laser samples + 65535 markers
const INTERVAL: Duration = Duration::from_secs(1);
const QUEUE: usize = 16;
const QUOTA_WARNING: &str = "Timeline journal: SSD quota exhausted";

#[derive(Default)]
pub(super) struct Journal {
    writer: Option<mpsc::SyncSender<Record>>,
    thread: Option<std::thread::JoinHandle<Option<PathBuf>>>,
    queued: usize,
    quota_blocked: bool,
    error: Arc<OnceLock<String>>,
}

// A cloned revision may diverge immediately. Its first write starts a fresh
// stream, including all original frames (even the inactive branches).
impl Clone for Journal {
    fn clone(&self) -> Self {
        Self::default()
    }
}

struct Record {
    header: Header,
    frame: Option<Arc<Frame>>,
    holes: Option<Arc<[MarkerHole]>>,
    quota: ssd::Reservation,
    ack: Option<mpsc::Sender<PathBuf>>,
}

// Exact encoded size: signature, length, project header, frame, SHA-256.
fn size(frame: Option<&Frame>) -> usize {
    8 + 4
        + 81
        + 32
        + frame.map_or(0, |f| {
            21 + 48 * f.points.len()
                + 56 * f.markers.len()
                + f.colors.as_ref().map_or(0, |c| 3 * c.len())
                + f.laser.as_ref().map_or(0, |d| {
                    97 + 8 * usize::from(d.marker_rms_mm.is_some()) + d.ids.len()
                })
        })
}

impl Timeline {
    pub fn journal_error(&self) -> Option<String> {
        self.journal
            .error
            .get()
            .cloned()
            .or_else(|| self.journal.quota_blocked.then(|| QUOTA_WARNING.to_owned()))
    }

    /// On idle ticks, only advance an already-started journal. Never seed
    /// untouched snapshots or wait for the writer to make room.
    pub(crate) fn retry_journal(&mut self) {
        if self.journal.writer.is_some() && self.journal.queued < self.frames.len() {
            let _ = self.enqueue(false);
        }
    }

    /// Stop is a barrier: even an unsuccessful flush (e.g. quota) can
    /// leave a recoverable prefix. Close its writer before any retirement;
    /// the next branch must never append to an unlinked file.
    pub(crate) fn finish_journal(&mut self) -> (Option<PathBuf>, Result<(), String>) {
        let result = self.checkpoint().map(|_| ());
        let journal = std::mem::take(&mut self.journal);
        drop(journal.writer);
        let path = match journal.thread.map(|thread| thread.join()) {
            Some(Ok(path)) => path,
            Some(Err(_)) => return (None, Err("Timeline journal writer panicked".into())),
            None => None,
        };
        (path, result)
    }

    pub fn checkpoint(&mut self) -> Result<Option<PathBuf>, String> {
        self.enqueue(true)
    }

    pub(super) fn enqueue(&mut self, flush: bool) -> Result<Option<PathBuf>, String> {
        if self.frames.is_empty() {
            return Ok(None);
        }
        if let Some(e) = self.journal.error.get() {
            return Err(e.clone());
        }
        let header = Header::from(&*self);
        let j = &mut self.journal;
        let fail = |msg: &str| j.error.get_or_init(|| msg.to_owned()).clone();
        if j.writer.is_none() {
            let Some(dir) = ssd::workspace() else {
                return Ok(None);
            };
            let (tx, rx) = mpsc::sync_channel(QUEUE);
            let error = j.error.clone();
            let thread = std::thread::Builder::new()
                .name("timeline-journal".into())
                .spawn(move || {
                    let mut created = None;
                    if let Err(e) = write_stream(&dir, &rx, &mut created) {
                        let _ = error.set(format!("Timeline journal: {e}"));
                    }
                    created
                })
                .map_err(|e| fail(&e.to_string()))?;
            j.thread = Some(thread);
            j.writer = Some(tx);
        }
        let tx = j.writer.as_ref().unwrap();
        let stopped = || fail("Timeline journal writer stopped");
        let mut reserve = |bytes: usize| {
            let reservation = ssd::reserve(bytes as u64);
            j.quota_blocked = reservation.is_none();
            reservation.ok_or_else(|| QUOTA_WARNING.to_owned())
        };
        // Retry from the first unsent frame. Limit capture work even if a
        // fast writer drains the queue while we seed a resumed timeline.
        let end = if flush {
            header.count
        } else {
            header.count.min(j.queued + QUEUE)
        };
        while j.queued < end {
            let f = &self.frames[j.queued];
            let count = j.queued + 1;
            let record = Record {
                header: Header {
                    count,
                    cursor: count,
                    ..header
                },
                frame: Some(f.clone()),
                holes: None,
                quota: reserve(size(Some(f)))?,
                ack: None,
            };
            if flush {
                tx.send(record).map_err(|_| stopped())?;
            } else {
                match tx.try_send(record) {
                    Ok(()) => (),
                    Err(mpsc::TrySendError::Full(_)) => return Ok(None),
                    Err(mpsc::TrySendError::Disconnected(_)) => return Err(stopped()),
                }
            }
            j.queued = count;
        }
        if !flush {
            return Ok(None);
        }
        let (ack, done) = mpsc::channel();
        tx.send(Record {
            header,
            frame: None,
            holes: self.final_holes.clone(),
            quota: reserve(size(None) + 56 * self.final_holes.as_ref().map_or(0, |h| h.len()))?,
            ack: Some(ack),
        })
        .map_err(|_| stopped())?;
        done.recv().map(Some).map_err(|_| stopped())
    }

    pub fn recover(path: &Path) -> Result<Self, String> {
        let mut options = File::options();
        options.read(true);
        #[cfg(target_os = "linux")]
        {
            use std::os::unix::fs::OpenOptionsExt;
            options.custom_flags(libc::O_NONBLOCK | libc::O_NOFOLLOW);
        }
        let file = options.open(path).map_err(|e| e.to_string())?;
        let budget = scan_api::memory::MemoryReading::read()
            .map(|m| m.available_mib.saturating_mul(1 << 20) / 3)
            .unwrap_or(512 << 20);
        read_stream(file, budget).map_err(|e| e.to_string())
    }
}

fn write_stream(
    dir: &Path,
    rx: &mpsc::Receiver<Record>,
    created: &mut Option<PathBuf>,
) -> io::Result<()> {
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let now = SystemTime::now()
        .duration_since(SystemTime::UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    let path = dir.join(format!(
        "timeline-{now}-{}-{}.o3dt",
        std::process::id(),
        NEXT.fetch_add(1, Ordering::Relaxed)
    ));
    let Ok(mut r) = rx.recv() else {
        return Ok(());
    };
    let mut file = File::create_new(&path)?;
    *created = Some(path.clone());
    #[cfg(unix)]
    File::open(dir)?.sync_all()?;
    let mut last = Instant::now();
    let mut buf = Vec::new();
    loop {
        buf.clear();
        let len = size(r.frame.as_deref()) + 56 * r.holes.as_ref().map_or(0, |h| h.len());
        if len > MAX_RECORD
            || r.header.count > MAX_FRAMES
            || r.header.cursor == 0
            || r.header.cursor > r.header.count
            || !(0.02..=2.).contains(&r.header.voxel)
            || !(0.5..=8.).contains(&r.header.trunc)
        {
            return Err(bad());
        }
        buf.extend_from_slice(if r.holes.is_some() { SURFACE } else { SIGNATURE });
        buf.extend_from_slice(&(len as u32).to_le_bytes());
        r.header.write(&mut buf)?;
        if let Some(f) = &r.frame {
            // Match project reader invariants before committing any bytes.
            let invalid = |v: &f64| !v.is_finite() || v.abs() > 1e6;
            if f.points.is_empty()
                || f.parent >= r.header.count
                || (r.header.count > 1 && f.parent == 0)
                || f.points.iter().chain(&f.rays).flatten().any(invalid)
                || f.markers.iter().any(|m| {
                    !(0.5..=20.).contains(&m.inner_diameter_mm)
                        || m.center_mm.iter().chain(&m.normal).any(invalid)
                })
            {
                return Err(bad());
            }
            write_frame(&mut buf, f, true)?;
        }
        if let Some(holes) = &r.holes {
            if holes.iter().any(|m| {
                !(0.5..=20.).contains(&m.inner_diameter_mm)
                    || m.center_mm.iter().chain(&m.normal).any(|v| !v.is_finite() || v.abs() > 1e6)
            }) {
                return Err(bad());
            }
            write_holes(&mut buf, holes)?;
        }
        buf.extend_from_slice(&Sha256::digest(&buf));
        if buf.len() != len {
            return Err(bad());
        }
        r.quota.persist(); // even a partial write occupies durable storage
        file.write_all(&buf)?;
        drop(r.frame);
        if r.ack.is_some() || last.elapsed() >= INTERVAL {
            file.sync_all()?;
            if let Some(ack) = r.ack {
                buf = Vec::new();
                let _ = ack.send(path.clone());
            }
        } else {
            match rx.recv_timeout(INTERVAL.saturating_sub(last.elapsed())) {
                Ok(next) => {
                    r = next;
                    continue;
                }
                Err(mpsc::RecvTimeoutError::Disconnected) => return file.sync_all(),
                Err(mpsc::RecvTimeoutError::Timeout) => file.sync_data()?,
            }
        }
        last = Instant::now();
        // A clean stream can sleep indefinitely until the next append.
        let Ok(next) = rx.recv() else {
            return Ok(());
        };
        r = next;
    }
}

pub(super) fn read_stream(file: File, mut budget: u64) -> io::Result<Timeline> {
    let metadata = file.metadata()?;
    if !metadata.is_file() {
        return Err(bad());
    }
    let mut remaining = metadata.len();
    let mut input = io::BufReader::new(file);
    let mut buf = Vec::new();
    let mut result = None;
    while remaining >= 12 {
        let prefix = bytes::<12>(&mut input)?;
        let len = u32::from_le_bytes(prefix[8..].try_into().unwrap()) as usize;
        let surface = prefix.starts_with(SURFACE);
        if !(surface || prefix.starts_with(SIGNATURE)) || !(size(None)..=MAX_RECORD).contains(&len) {
            return Err(bad());
        }
        // A crash can leave an incomplete final write. Never skip forward
        // to later records: parent indices must address a verified prefix.
        if remaining < len as u64 {
            break;
        }
        remaining -= len as u64;
        // The payload is uncompressed. Allow for Vec growth plus fixed frame,
        // laser, Arc and small-vector overhead. Charge scratch only at its
        // high-water mark; header-only checkpoints retain no new frame.
        let decoded = if len == size(None) { 0 } else { 2 * len + 1024 };
        let growth = len.saturating_sub(buf.capacity());
        let exhausted = || {
            io::Error::new(
                io::ErrorKind::OutOfMemory,
                "Speicherbudget für Wiederherstellung überschritten",
            )
        };
        budget = budget
            .checked_sub((decoded + growth) as u64)
            .ok_or_else(exhausted)?;
        buf.try_reserve_exact(len.saturating_sub(buf.len()))
            .map_err(|_| exhausted())?;
        buf.resize(len, 0);
        buf[..12].copy_from_slice(&prefix);
        input.read_exact(&mut buf[12..])?;
        let (payload, digest) = buf.split_at(len - 32);
        if &Sha256::digest(payload)[..] != digest {
            if remaining == 0 {
                break;
            }
            return Err(bad());
        }
        let mut data = &payload[12..];
        let h = Header::read(&mut data)?;
        let t = result.get_or_insert_with(|| Timeline::new(h.voxel, h.trunc, h.binding, h.noise));
        if (h.voxel, h.trunc, h.binding, h.noise) != (t.voxel, t.trunc, t.binding, t.noise)
            || h.count == 0
        {
            return Err(bad());
        }
        t.final_holes = None;
        if surface {
            let count = data.len() / 56;
            t.final_holes = Some(read_holes(&mut data, count)?.into());
        } else if !data.is_empty() {
            t.frames
                .push(Arc::new(read_frame(&mut data, t.frames.len(), true)?));
        }
        if !data.is_empty() || h.count != t.frames.len() {
            return Err(bad());
        }
        t.geometry = h.geometry;
        t.cursor = h.cursor;
    }
    result.ok_or_else(bad)
}
