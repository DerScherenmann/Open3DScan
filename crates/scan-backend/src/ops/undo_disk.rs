//! Disposable, process-private history. Only vectors go to disk: their lengths,
//! optionality and scalar metadata stay in the decoder, never trusted to the file.
use super::*;
use scan_slam::ssd;
use sha2::{Digest, Sha256};
use std::{
    fs::File,
    io::{self, BufReader, BufWriter, Read, Seek, Write},
    path::PathBuf,
    sync::{Mutex, Weak},
    thread,
    time::{Duration, Instant},
};

const MIN_BYTES: u64 = 4 << 20;

type Reader = BufReader<Checked>;
type Writer = BufWriter<Checked>;
struct Checked(File, Sha256);
impl Write for Checked {
    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        let n = self.0.write(data)?;
        self.1.update(&data[..n]);
        Ok(n)
    }
    fn flush(&mut self) -> io::Result<()> {
        self.0.flush()
    }
}
impl Read for Checked {
    fn read(&mut self, data: &mut [u8]) -> io::Result<usize> {
        let n = self.0.read(data)?;
        self.1.update(&data[..n]);
        Ok(n)
    }
}

// Native endian is intentional; files never cross processes or architectures.
trait Item: Sized {
    const SIZE: u64;
    fn put(&self, w: &mut Writer) -> io::Result<()>;
    fn get(r: &mut Reader) -> io::Result<Self>;
}
macro_rules! number {
    ($t:ty) => {
        impl Item for $t {
            const SIZE: u64 = size_of::<Self>() as u64;
            fn put(&self, w: &mut Writer) -> io::Result<()> {
                w.write_all(&self.to_ne_bytes())
            }
            fn get(r: &mut Reader) -> io::Result<Self> {
                let mut b = [0; size_of::<Self>()];
                r.read_exact(&mut b)?;
                Ok(Self::from_ne_bytes(b))
            }
        }
    };
}
number!(f32);
number!(u32);
number!(u8);
impl Item for bool {
    const SIZE: u64 = 1;
    fn put(&self, w: &mut Writer) -> io::Result<()> {
        u8::from(*self).put(w)
    }
    fn get(r: &mut Reader) -> io::Result<Self> {
        Ok(u8::get(r)? != 0)
    }
}
impl<T: Item + Default + Copy, const N: usize> Item for [T; N] {
    const SIZE: u64 = N as u64 * T::SIZE;
    fn put(&self, w: &mut Writer) -> io::Result<()> {
        for v in self {
            v.put(w)?;
        }
        Ok(())
    }
    fn get(r: &mut Reader) -> io::Result<Self> {
        let mut a = [T::default(); N];
        for v in &mut a {
            *v = T::get(r)?;
        }
        Ok(a)
    }
}
impl Item for DetectedMarker {
    const SIZE: u64 = 13 * 4 + 1;
    fn put(&self, w: &mut Writer) -> io::Result<()> {
        self.image_uv.put(w)?;
        self.position_mm.put(w)?;
        self.normal.put(w)?;
        self.curvature.put(w)?;
        self.distance_mm.put(w)?;
        self.diameter_mm.put(w)?;
        self.visible.put(w)
    }
    fn get(r: &mut Reader) -> io::Result<Self> {
        Ok(Self {
            image_uv: Item::get(r)?,
            position_mm: Item::get(r)?,
            normal: Item::get(r)?,
            curvature: Item::get(r)?,
            distance_mm: Item::get(r)?,
            diameter_mm: Item::get(r)?,
            visible: Item::get(r)?,
        })
    }
}
fn bytes<T: Item>(a: &[T]) -> u64 {
    a.len() as u64 * T::SIZE
}
fn load<T: Item>(r: &mut Reader, n: usize) -> io::Result<Vec<T>> {
    let mut a = Vec::new();
    a.try_reserve_exact(n).map_err(io::Error::other)?;
    for _ in 0..n {
        a.push(T::get(r)?);
    }
    Ok(a)
}
type Decode<T> = Box<dyn Fn(&mut Reader) -> io::Result<T> + Send + Sync>;
trait Geometry: Sized + Send + Sync + 'static {
    fn bytes(&self) -> u64;
    fn save(&self, w: &mut Writer) -> io::Result<Decode<Self>>;
    fn hot(s: &SceneSnapshot) -> &HashMap<SceneNodeId, Arc<Self>>;
    fn split(
        s: &mut SceneSnapshot,
    ) -> (
        &mut HashMap<SceneNodeId, Arc<Self>>,
        &mut HashMap<SceneNodeId, Arc<Cold<Self>>>,
    );
}
// Keep field order, quota, and restore logic together. A new field makes
// the exhaustive struct literal fail to compile until it is accounted for.
macro_rules! geometry {
    ($ty:ty, $map:ident, [$($v:ident),*], [$($opt:ident),*], [$($scalar:ident),*]) => {
        impl Geometry for $ty {
            fn bytes(&self) -> u64 {
                0 $(+ bytes(&self.$v))* $(+ self.$opt.as_deref().map_or(0, bytes))*
            }
            fn save(&self, w: &mut Writer) -> io::Result<Decode<Self>> {
                $(
                    for x in &self.$v { x.put(w)?; }
                    let $v = self.$v.len();
                )*
                $(
                    if let Some(a) = &self.$opt { for x in a { x.put(w)?; } }
                    let $opt = self.$opt.as_ref().map(Vec::len);
                )*
                $(let $scalar = self.$scalar;)*
                Ok(Box::new(move |r| Ok(Self {
                    $($v: load(r, $v)?,)*
                    $($opt: $opt.map(|n| load(r, n)).transpose()?,)*
                    $($scalar,)*
                })))
            }
            fn hot(s: &SceneSnapshot) -> &HashMap<SceneNodeId, Arc<Self>> {
                &s.$map
            }
            fn split(s: &mut SceneSnapshot) -> (
                &mut HashMap<SceneNodeId, Arc<Self>>,
                &mut HashMap<SceneNodeId, Arc<Cold<Self>>>,
            ) {
                (&mut s.$map, &mut s.cold.$map)
            }
        }
    };
}
geometry!(
    PointCloudBuffer,
    clouds,
    [positions, normals, colors_rgba, selected, markers],
    [deviation_mm, quality],
    [point_spacing_mm, unchanged_prefix_len, revision]
);
geometry!(
    MeshBuffer,
    meshes,
    [positions, normals, colors_rgba, uvs, indices],
    [quad_indices, deviation_mm],
    [revision]
);

#[cfg(target_os = "linux")]
fn anonymous_file(dir: &std::path::Path) -> io::Result<File> {
    use std::os::unix::fs::OpenOptionsExt;
    // Never create a directory entry, even briefly: a crash bypasses Drop.
    File::options()
        .read(true)
        .write(true)
        .custom_flags(libc::O_TMPFILE | libc::O_EXCL)
        .mode(0o000)
        .open(dir)
}
#[cfg(not(target_os = "linux"))]
fn anonymous_file(_: &std::path::Path) -> io::Result<File> {
    Err(io::ErrorKind::Unsupported.into())
}
struct Cold<T> {
    file: File,
    _quota: ssd::Reservation,
    bytes: u64,
    digest: [u8; 32],
    decode: Decode<T>,
    resident: Mutex<Weak<T>>,
}
impl<T> Cold<T> {
    fn read(&self) -> io::Result<Arc<T>> {
        let mut resident = self
            .resident
            .lock()
            .map_err(|_| io::Error::other("undo cache poisoned"))?;
        if let Some(a) = resident.upgrade() {
            return Ok(a);
        }
        // Clones share a cursor. Hold the resident lock through rewind and decode.
        let mut f = self.file.try_clone()?;
        f.rewind()?;
        if f.metadata()?.len() != self.bytes {
            return Err(io::Error::other("undo size mismatch"));
        }
        let mut r = BufReader::with_capacity(128 << 10, Checked(f, Sha256::new()));
        let a = Arc::new((self.decode)(&mut r)?);
        if <[u8; 32]>::from(r.into_inner().1.finalize()) != self.digest {
            return Err(io::Error::other("undo checksum mismatch"));
        }
        *resident = Arc::downgrade(&a);
        Ok(a)
    }
}
#[derive(Clone, Default)]
pub(super) struct Assets {
    clouds: HashMap<SceneNodeId, Arc<Cold<PointCloudBuffer>>>,
    meshes: HashMap<SceneNodeId, Arc<Cold<MeshBuffer>>>,
}

// Only cold entries need IO. Stage both maps before changing even one stack.
pub(super) fn pop(stack: &mut Vec<SceneSnapshot>) -> io::Result<Option<SceneSnapshot>> {
    let Some(s) = stack.last() else {
        return Ok(None);
    };
    fn stage<T>(
        cold: &HashMap<SceneNodeId, Arc<Cold<T>>>,
    ) -> io::Result<Vec<(SceneNodeId, Arc<T>)>> {
        cold.iter().map(|(&id, a)| Ok((id, a.read()?))).collect()
    }
    let clouds = stage(&s.cold.clouds)?;
    let meshes = stage(&s.cold.meshes)?;
    let mut snap = stack.pop().unwrap();
    snap.clouds.extend(clouds);
    snap.meshes.extend(meshes);
    Ok(Some(snap))
}

type Publish = Box<dyn FnOnce(&mut SceneStore) + Send + Sync>;
#[derive(Default)]
pub(super) struct Worker {
    job: Option<thread::JoinHandle<io::Result<Publish>>>,
    retry: Option<Instant>,
}
fn older(stack: &[SceneSnapshot]) -> &[SceneSnapshot] {
    &stack[..stack.len().saturating_sub(1)]
}

fn write_asset<T: Geometry>(
    dir: PathBuf,
    quota: ssd::Reservation,
    asset: Arc<T>,
) -> io::Result<Publish> {
    let f = anonymous_file(&dir)?;
    let mut w = BufWriter::with_capacity(128 << 10, Checked(f, Sha256::new()));
    let decode = asset.save(&mut w)?;
    let Checked(f, hash) = w.into_inner().map_err(|e| e.into_error())?;
    f.sync_data()?;
    let bytes = asset.bytes();
    if f.metadata()?.len() != bytes {
        return Err(io::Error::other("incomplete undo write"));
    }
    let cold = Arc::new(Cold {
        file: f,
        _quota: quota,
        bytes,
        digest: hash.finalize().into(),
        decode,
        resident: Mutex::default(),
    });
    Ok(Box::new(move |store| {
        // History may have moved, been cleared or branched while writing.
        if store.references(&asset) + 1 != Arc::strong_count(&asset) {
            return;
        }
        for stack in [&mut store.undo_stack, &mut store.redo_stack] {
            let n = older(stack).len();
            for s in &mut stack[..n] {
                let (hot, disk) = T::split(s);
                hot.retain(|&id, a| {
                    if !Arc::ptr_eq(a, &asset) {
                        return true;
                    }
                    disk.insert(id, cold.clone());
                    false
                });
            }
        }
    }))
}
impl SceneStore {
    fn older_history(&self) -> impl Iterator<Item = &SceneSnapshot> {
        older(&self.undo_stack)
            .iter()
            .chain(older(&self.redo_stack))
    }
    fn references<T: Geometry>(&self, a: &Arc<T>) -> usize {
        self.older_history()
            .flat_map(|s| T::hot(s).values())
            .filter(|b| Arc::ptr_eq(a, b))
            .count()
    }
    // One writer per store, no queue. Only history-exclusive Arcs save RAM;
    // exclude live scene assets, originals, both hot tips and outside readers.
    fn schedule<T: Geometry>(
        &self,
        dir: &std::path::Path,
    ) -> Option<thread::JoinHandle<io::Result<Publish>>> {
        let mut counts = HashMap::new();
        for a in self.older_history().flat_map(|s| T::hot(s).values()) {
            let bytes = a.bytes();
            if bytes < MIN_BYTES {
                continue;
            }
            let n = counts.entry(Arc::as_ptr(a)).or_insert(0usize);
            *n += 1;
            if *n != Arc::strong_count(a) {
                continue;
            }
            let Some(quota) = ssd::reserve(bytes) else {
                continue;
            };
            let dir = dir.to_owned();
            let a = a.clone();
            return thread::Builder::new()
                .name("undo-disk".into())
                .spawn(move || write_asset(dir, quota, a))
                .ok();
        }
        None
    }
    pub(crate) fn poll_undo_disk(&mut self) {
        if self
            .undo_disk
            .job
            .as_ref()
            .is_some_and(|j| !j.is_finished())
        {
            return;
        }
        if let Some(job) = self.undo_disk.job.take() {
            match job.join() {
                Ok(Ok(publish)) => publish(self),
                _ => self.undo_disk.retry = Some(Instant::now() + Duration::from_secs(10)),
            }
        }
        if self.undo_disk.retry.is_some_and(|t| Instant::now() < t) {
            return;
        }
        let Some(dir) = ssd::workspace() else { return };
        self.undo_disk.job = self
            .schedule::<PointCloudBuffer>(&dir)
            .or_else(|| self.schedule::<MeshBuffer>(&dir));
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        fs,
        time::{Duration, Instant},
    };
    fn drain(s: &mut SceneStore) {
        let start = Instant::now();
        while s.undo_disk.job.is_some() {
            s.poll_undo_disk();
            assert!(start.elapsed() < Duration::from_secs(5));
            thread::sleep(Duration::from_millis(2));
        }
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn corrupt_redo_is_atomic_and_retryable() {
        use std::os::unix::fs::FileExt;
        let dir = std::env::temp_dir().join(format!("redo-failure-{}", std::process::id()));
        fs::create_dir(&dir).unwrap();
        let _guard = ssd::test_workspace(&dir, 16 << 20);
        let mut s = SceneStore::default();
        let mut state = AppStateSnapshot::default();
        let mut events = vec![];
        let id = SceneNodeId(5);
        s.push_undo(s.capture_snapshot(&state, "one"), &mut state);
        state.active_node = Some(id);
        s.clouds.insert(id, Arc::new(PointCloudBuffer::default()));
        s.push_undo(s.capture_snapshot(&state, "two"), &mut state);
        s.clouds.insert(
            id,
            Arc::new(PointCloudBuffer {
                positions: vec![[1.; 3]; 400000],
                revision: 12,
                ..Default::default()
            }),
        );
        s.meshes.insert(
            id,
            Arc::new(MeshBuffer {
                positions: vec![[2.; 3]; 400000],
                revision: 13,
                ..Default::default()
            }),
        );
        assert!(s.undo(&mut state, &mut events));
        assert!(s.undo(&mut state, &mut events));
        drain(&mut s);
        let file = &s.redo_stack[0].cold.meshes[&id].file;
        let mut original = [0];
        file.read_exact_at(&mut original, 0).unwrap();
        file.write_all_at(&[!original[0]], 0).unwrap();
        assert!(s.redo(&mut state, &mut events));
        let live = s.clouds[&id].clone();
        events.clear();
        assert!(!s.redo(&mut state, &mut events));
        assert!(Arc::ptr_eq(&live, &s.clouds[&id]) && s.meshes.is_empty());
        assert_eq!((s.undo_stack.len(), s.redo_stack.len()), (1, 1));
        assert!(state.can_undo && state.can_redo);
        assert!(
            !events
                .iter()
                .any(|e| matches!(e, BackendEvent::NodeUpdated(_)))
        );
        s.redo_stack[0].cold.meshes[&id]
            .file
            .write_all_at(&original, 0)
            .unwrap();
        assert!(s.redo(&mut state, &mut events));
        assert_eq!((s.clouds[&id].revision, s.meshes[&id].revision), (12, 13));
        assert!(ssd::reserve(16 << 20).is_some());
        fs::remove_dir(dir).unwrap();
    }

    #[test]
    fn quota_and_failed_writes_leave_undo_resident() {
        let missing = std::env::temp_dir().join(format!("undo-missing-{}", std::process::id()));
        let mut s = SceneStore::default();
        let mut state = AppStateSnapshot::default();
        let id = SceneNodeId(5);
        let _guard = ssd::test_workspace(&missing, 1);
        s.clouds.insert(
            id,
            Arc::new(PointCloudBuffer {
                positions: vec![[1.; 3]; 400000],
                revision: 12,
                ..Default::default()
            }),
        );
        s.push_undo(s.capture_snapshot(&state, "one"), &mut state);
        s.clouds.clear();
        s.push_undo(s.capture_snapshot(&state, "two"), &mut state);
        assert!(s.undo_disk.job.is_none());
        let _guard = ssd::test_workspace(&missing, 16 << 20);
        s.poll_undo_disk();
        assert!(s.undo_disk.job.is_some());
        drain(&mut s);
        assert!(ssd::reserve(16 << 20).is_some());
        assert!(s.undo(&mut state, &mut vec![]));
        assert!(s.undo(&mut state, &mut vec![]));
        assert_eq!(s.clouds[&id].revision, 12);
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn undo_disk_shared_history_roundtrip() {
        let dir = std::env::temp_dir().join(format!("undo-roundtrip-{}", std::process::id()));
        fs::create_dir(&dir).unwrap();
        let _guard = scan_slam::ssd::test_workspace(&dir, 64 << 20);
        let mut s = SceneStore::default();
        let mut state = AppStateSnapshot::default();
        let mut events = vec![];
        let id = SceneNodeId(1);
        let marker = DetectedMarker {
            image_uv: [0.5; 2],
            position_mm: [1.; 3],
            normal: [2.; 3],
            curvature: [3.; 3],
            distance_mm: 4.,
            diameter_mm: 6.,
            visible: true,
        };
        let cloud = Arc::new(PointCloudBuffer {
            positions: vec![[1., -0., f32::from_bits(0x7fc00123)]; 400000],
            normals: vec![[3.; 3]],
            colors_rgba: vec![[4; 4]],
            deviation_mm: Some(vec![]),
            quality: Some(vec![0.7]),
            selected: vec![true, false],
            markers: vec![marker],
            point_spacing_mm: 0.4,
            unchanged_prefix_len: 33,
            revision: 99,
        });
        let mesh = Arc::new(MeshBuffer {
            positions: vec![[2.; 3]; 400000],
            normals: vec![[5.; 3]],
            colors_rgba: vec![[6; 4]],
            uvs: vec![[7.; 2]],
            indices: vec![[8; 3]],
            quad_indices: Some(vec![[9; 4]]),
            deviation_mm: Some(vec![10.]),
            revision: 88,
        });
        let weak = (Arc::downgrade(&cloud), Arc::downgrade(&mesh));
        s.clouds.insert(id, cloud);
        s.meshes.insert(id, mesh);
        s.push_undo(s.capture_snapshot(&state, "one"), &mut state);
        let second = s.capture_snapshot(&state, "two");
        s.clouds.clear();
        s.meshes.clear();
        s.push_undo(second, &mut state);
        s.poll_undo_disk();
        assert_eq!(fs::read_dir(&dir).unwrap().count(), 0);
        s.push_undo(s.capture_snapshot(&state, "three"), &mut state);
        let start = Instant::now();
        while weak.0.upgrade().is_some() || weak.1.upgrade().is_some() {
            s.poll_undo_disk();
            assert!(
                start.elapsed() < Duration::from_secs(5),
                "older geometry still resident"
            );
            std::thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(fs::read_dir(&dir).unwrap().count(), 0);
        assert!(s.undo(&mut state, &mut events));
        assert!(s.undo(&mut state, &mut events));
        let a = s.clouds[&id].clone();
        let b = s.meshes[&id].clone();
        assert_eq!(a.positions.len(), 400000);
        assert_eq!(
            a.positions[399999].map(f32::to_bits),
            [1f32.to_bits(), (-0f32).to_bits(), 0x7fc00123]
        );
        assert_eq!(a.normals, [[3.; 3]]);
        assert_eq!(a.colors_rgba, [[4; 4]]);
        assert_eq!(a.deviation_mm, Some(vec![]));
        assert_eq!(a.quality, Some(vec![0.7]));
        assert_eq!(a.selected, [true, false]);
        assert_eq!(a.markers, [marker]);
        assert_eq!(
            (a.point_spacing_mm, a.unchanged_prefix_len, a.revision),
            (0.4, 33, 99)
        );
        assert_eq!(b.positions.len(), 400000);
        assert_eq!(b.positions[399999], [2.; 3]);
        assert_eq!(b.normals, [[5.; 3]]);
        assert_eq!(b.colors_rgba, [[6; 4]]);
        assert_eq!(b.uvs, [[7.; 2]]);
        assert_eq!(b.indices, [[8; 3]]);
        assert_eq!(b.quad_indices, Some(vec![[9; 4]]));
        assert_eq!(b.deviation_mm, Some(vec![10.]));
        assert_eq!(b.revision, 88);
        assert!(s.undo(&mut state, &mut events));
        assert!(Arc::ptr_eq(&a, &s.clouds[&id]) && Arc::ptr_eq(&b, &s.meshes[&id]));
        s.clear_history(&mut state);
        fs::remove_dir(dir).unwrap();
    }
}
