//! Disposable native-layout cache, unrelated to the portable snapshot format.
use super::{Arc, CHUNK_VOXELS, TsdfVolume, Voxel};
use crate::ssd;
use std::{
    io::{self, Write},
    path::PathBuf,
    sync::{
        OnceLock,
        mpsc::{SyncSender, sync_channel},
    },
};

type Block = [Voxel; CHUNK_VOXELS];
const BLOCK_BYTES: usize = size_of::<Block>();
// Sum of field sizes; changing the layout must never introduce implicit padding.
const _: () = assert!(size_of::<Voxel>() == 6 * 4 + 2 * 4 + 2 + 1 + 1);
const BATCH: usize = 256;

struct Mapping {
    bytes: memmap2::Mmap,
    // Drop after munmap, the last reference to the anonymous file.
    _quota: ssd::Reservation,
}

enum Payload {
    Ram(Arc<Block>),
    Disk(Arc<Mapping>, usize),
}

struct Pending {
    // Weak<Block> would keep the entire inline voxel allocation alive.
    source: std::sync::Weak<Arc<Block>>,
    ready: OnceLock<Payload>,
}
impl Pending {
    // Never stall integration or extraction behind filesystem I/O. If a reader
    // wins publication, retain RAM for this block and retry it on a later pass.
    fn read(&self) -> &Payload {
        self.ready.get_or_init(|| {
            Payload::Ram(
                self.source
                    .upgrade()
                    .expect("Entry holds data until publication")
                    .as_ref()
                    .clone(),
            )
        })
    }
}

#[derive(Clone)]
enum Storage {
    Hot(Arc<Block>),
    Submitted(Arc<Pending>),
}

#[derive(Clone)]
pub(super) struct Chunk {
    storage: Storage,
    last_write: u32,
}

impl Chunk {
    pub(super) fn new(data: Block) -> Self {
        Self {
            storage: Storage::Hot(Arc::new(data)),
            last_write: 0,
        }
    }
    pub(super) fn empty() -> Self {
        Self::new([Voxel::default(); CHUNK_VOXELS])
    }

    pub(super) fn write(&mut self, frame: u32) -> &mut Block {
        self.last_write = frame;
        if let Storage::Submitted(cell) = &self.storage {
            self.storage = Storage::Hot(match cell.read() {
                Payload::Ram(data) => data.clone(),
                Payload::Disk(..) => Arc::new(**self),
            });
        }
        let Storage::Hot(data) = &mut self.storage else {
            unreachable!()
        };
        Arc::make_mut(data)
    }

    #[cfg(test)]
    pub(super) fn retains_inline_allocation(&self) -> bool {
        matches!(&self.storage, Storage::Hot(data) if Arc::weak_count(data)!=0)
    }

    #[cfg(test)]
    pub(super) fn is_mapped(&self) -> bool {
        matches!(&self.storage,Storage::Submitted(cell) if matches!(cell.ready.wait(),Payload::Disk(..)))
    }
}

impl std::ops::Deref for Chunk {
    type Target = Block;
    fn deref(&self) -> &Block {
        match &self.storage {
            Storage::Hot(data) => data,
            Storage::Submitted(cell) => match cell.read() {
                Payload::Ram(data) => data,
                Payload::Disk(map, index) => {
                    let start = index * BLOCK_BYTES;
                    let bytes = &map.bytes[start..start + BLOCK_BYTES];
                    // SAFETY: map_batch checks alignment and writes only complete native
                    // Blocks (including valid bool bytes). No file handle survives publication.
                    unsafe { &*bytes.as_ptr().cast::<Block>() }
                }
            },
        }
    }
}
impl AsRef<Block> for Chunk {
    fn as_ref(&self) -> &Block {
        self
    }
}

struct Entry {
    #[allow(clippy::redundant_allocation)] // Weak points at the handle, not the inline block.
    data: Arc<Arc<Block>>,
    result: Arc<Pending>,
}
// Even a disconnected queue or unwinding writer must wake readers with the original data.
impl Drop for Entry {
    fn drop(&mut self) {
        if self.result.ready.get().is_none() {
            let _ = self
                .result
                .ready
                .set(Payload::Ram(self.data.as_ref().clone()));
        }
    }
}
struct Batch {
    entries: Vec<Entry>,
    dir: PathBuf,
    quota: ssd::Reservation,
}

#[cfg(target_os = "linux")]
fn map_batch(dir: &std::path::Path, entries: &[Entry]) -> io::Result<memmap2::Mmap> {
    use std::os::unix::fs::OpenOptionsExt;
    // Anonymous from creation, not linkable even by the writer; no named-file fallback.
    let mut file = std::fs::OpenOptions::new()
        .read(true)
        .write(true)
        .custom_flags(libc::O_TMPFILE | libc::O_EXCL)
        .mode(0o000)
        .open(dir)?;
    for entry in entries {
        // SAFETY: repr(C), no padding (asserted above), immutable initialized array.
        let bytes =
            unsafe { std::slice::from_raw_parts(entry.data.as_ptr().cast::<u8>(), BLOCK_BYTES) };
        file.write_all(bytes)?;
    }
    file.sync_data()?;
    // SAFETY: only this function has the anonymous file and writing is finished.
    let map = unsafe { memmap2::Mmap::map(&file)? };
    if map.len() != entries.len() * BLOCK_BYTES || !map.as_ptr().cast::<Block>().is_aligned() {
        return Err(io::Error::other("invalid cold block mapping"));
    }
    Ok(map)
}
#[cfg(not(target_os = "linux"))]
fn map_batch(_: &std::path::Path, _: &[Entry]) -> io::Result<memmap2::Mmap> {
    Err(io::ErrorKind::Unsupported.into())
}

fn writer() -> Option<&'static SyncSender<Batch>> {
    static QUEUE: OnceLock<Option<SyncSender<Batch>>> = OnceLock::new();
    QUEUE
        .get_or_init(|| {
            let (tx, rx) = sync_channel::<Batch>(8);
            std::thread::Builder::new()
                .name("tsdf-spill".into())
                .spawn(move || {
                    for Batch {
                        entries,
                        dir,
                        quota,
                    } in rx
                    {
                        if let Ok(bytes) = map_batch(&dir, &entries) {
                            let map = Arc::new(Mapping {
                                bytes,
                                _quota: quota,
                            });
                            for (i, entry) in entries.into_iter().enumerate() {
                                let _ = entry.result.ready.set(Payload::Disk(map.clone(), i));
                            }
                        }
                    }
                })
                .ok()?;
            Some(tx)
        })
        .as_ref()
}

#[cfg(test)]
#[test]
fn cold_blocks_full_queue_and_inflight_writes_stay_in_ram() {
    let (tx, rx) = sync_channel(1);
    let dir = std::env::temp_dir();
    let _guard = ssd::test_workspace(&dir, 2 * BLOCK_BYTES as u64);
    let mut v = TsdfVolume::new(1.0);
    v.integrate_samples(&[[0., 0., 0., 0.25]]);
    let mut other = v.clone();
    v.submit(0, dir.clone(), &tx);
    other.submit(0, dir, &tx);
    assert!(!other.chunks[&[0; 3]].is_mapped());
    assert!(ssd::reserve(BLOCK_BYTES as u64).is_some());
    // The writer has not even received its job: neither reads nor edits may wait.
    v.integrate_samples(&[[0., 0., 0., -0.25]]);
    assert_eq!(v.chunks[&[0; 3]][0].weight, 2.0);
    assert_eq!(other.chunks[&[0; 3]][0].weight, 1.0);
    drop(rx);
    assert!(ssd::reserve(2 * BLOCK_BYTES as u64).is_some());
}

impl TsdfVolume {
    /// Best-effort asynchronous spill for a retained, inactive volume.
    pub fn spill_cold(&mut self) {
        self.enqueue_cold(0)
    }

    pub(super) fn spill_idle(&mut self) {
        // Scan metadata every eighth frame, never fault in voxels to determine age.
        if self.chunks.len() > 1024 && self.frame_counter.is_multiple_of(8) {
            self.enqueue_cold(8)
        }
    }

    fn enqueue_cold(&mut self, age: u32) {
        let Some(dir) = ssd::workspace() else { return };
        let Some(tx) = writer() else { return };
        self.submit(age, dir, tx);
    }

    fn submit(&mut self, age: u32, dir: PathBuf, tx: &SyncSender<Batch>) {
        let frame = self.frame_counter;
        let mut candidates = self.chunks.values_mut().filter(|c| {
            frame.wrapping_sub(c.last_write) >= age
                && match &c.storage {
                    Storage::Hot(_) => true,
                    Storage::Submitted(cell) => matches!(cell.ready.get(), Some(Payload::Ram(_))),
                }
        });
        loop {
            let chunks: Vec<_> = candidates.by_ref().take(BATCH).collect();
            if chunks.is_empty() {
                break;
            }
            let Some(quota) = ssd::reserve((chunks.len() * BLOCK_BYTES) as u64) else {
                break;
            };
            let entries = chunks
                .into_iter()
                .map(|chunk| {
                    let data = match &chunk.storage {
                        Storage::Hot(data) => data.clone(),
                        Storage::Submitted(cell) => match cell.ready.get() {
                            Some(Payload::Ram(data)) => data.clone(),
                            _ => unreachable!(),
                        },
                    };
                    let data = Arc::new(data);
                    let result = Arc::new(Pending {
                        source: Arc::downgrade(&data),
                        ready: OnceLock::new(),
                    });
                    chunk.storage = Storage::Submitted(result.clone());
                    Entry { data, result }
                })
                .collect();
            if tx
                .try_send(Batch {
                    entries,
                    dir: dir.clone(),
                    quota,
                })
                .is_err()
            {
                break;
            }
        }
    }
}
