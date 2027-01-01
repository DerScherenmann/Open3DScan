//! Shared accounting for Studio's disposable caches and durable recovery records.
use std::{
    cell::RefCell,
    path::{Path, PathBuf},
    sync::{
        Arc, Mutex, OnceLock,
        atomic::{AtomicU64, Ordering},
    },
};
#[derive(Debug)]
struct Pool {
    path: PathBuf,
    used: AtomicU64,
    persisted: AtomicU64,
    ceiling: AtomicU64,
    reclaim: Mutex<()>,
}
impl Pool {
    fn refresh(&self, mib: Option<u64>, read_free: impl FnOnce() -> u64) {
        // Skip this tick rather than sample released blocks while their old
        // persisted charge is still visible. Capture never takes this lock.
        let Ok(_guard) = self.reclaim.try_lock() else {
            return;
        };
        // Snapshot before statvfs: a concurrent write may reduce headroom,
        // but must never be credited against an earlier free-space sample.
        let persisted = self.persisted.load(Ordering::Acquire);
        let free = read_free();
        let credited = persisted.min(self.persisted.load(Ordering::Acquire));
        self.ceiling
            .store(ceiling(mib, credited, free), Ordering::Relaxed);
    }
}
static GLOBAL: OnceLock<Arc<Pool>> = OnceLock::new();
static READ_ONLY: OnceLock<(PathBuf, u64)> = OnceLock::new();

/// Logical bytes charged to this workspace, not physical filesystem allocation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Usage {
    pub used: u64,
    pub available: u64,
    pub temporary: u64,
    pub recovery: u64,
    pub writable: bool,
}

/// Lock-free settings snapshot; in-flight writes count as temporary reservations.
pub fn usage() -> Option<Usage> {
    if let Some(p) = pool() {
        let used = p.used.load(Ordering::Acquire);
        let recovery = p.persisted.load(Ordering::Acquire).min(used);
        Some(Usage {
            used,
            available: p.ceiling.load(Ordering::Relaxed).saturating_sub(used),
            temporary: used - recovery,
            recovery,
            writable: true,
        })
    } else {
        let used = READ_ONLY.get()?.1;
        Some(Usage {
            used,
            available: 0,
            temporary: 0,
            recovery: used,
            writable: false,
        })
    }
}

/// Exclude free-space refresh from unlink through successful quota release.
pub fn reclaim_persisted(
    bytes: u64,
    unlink: impl FnOnce() -> std::io::Result<()>,
) -> std::io::Result<()> {
    let Some(p) = pool() else { return unlink() };
    let _guard = p
        .reclaim
        .lock()
        .map_err(|_| std::io::Error::other("SSD reclaim lock poisoned"))?;
    unlink()?;
    release_persisted(bytes);
    Ok(())
}

// Never consume an anonymous cache reservation, even on an accounting mismatch.
fn release_persisted(bytes: u64) {
    let Some(p) = pool() else { return };
    if p.persisted
        .try_update(Ordering::AcqRel, Ordering::Acquire, |n| {
            n.checked_sub(bytes)
        })
        .is_ok()
    {
        p.used.fetch_sub(bytes, Ordering::Release);
    }
}
thread_local! {static LOCAL:RefCell<Option<Arc<Pool>>>=const{RefCell::new(None)};}
fn pool() -> Option<Arc<Pool>> {
    LOCAL
        .with(|p| p.borrow().clone())
        .or_else(|| GLOBAL.get().cloned())
}
#[derive(Debug)]
pub struct Reservation(Arc<Pool>, u64);
impl Reservation {
    pub fn persist(mut self) {
        self.0.persisted.fetch_add(self.1, Ordering::Release);
        self.1 = 0;
    }
}
impl Drop for Reservation {
    fn drop(&mut self) {
        self.0.used.fetch_sub(self.1, Ordering::Relaxed);
    }
}
pub fn workspace() -> Option<PathBuf> {
    Some(pool()?.path.clone())
}
pub fn recovery_directory() -> Option<PathBuf> {
    workspace().or_else(|| READ_ONLY.get().map(|(dir, _)| dir.clone()))
}
pub fn reserve(bytes: u64) -> Option<Reservation> {
    let p = pool()?;
    p.used
        .try_update(Ordering::Relaxed, Ordering::Relaxed, |n| {
            n.checked_add(bytes)
                .filter(|&next| next <= p.ceiling.load(Ordering::Relaxed))
        })
        .ok()?;
    Some(Reservation(p, bytes))
}
/// Carry the originating quota into an asynchronous job, including isolated tests.
pub fn scoped_job<T>(job: impl FnOnce() -> T + Send) -> impl FnOnce() -> T + Send {
    let shared = pool();
    move || {
        let _guard = TestGuard(LOCAL.with(|p| p.replace(shared)), Default::default());
        job()
    }
}
#[doc(hidden)]
pub struct TestGuard(Option<Arc<Pool>>, std::marker::PhantomData<std::rc::Rc<()>>);
impl Drop for TestGuard {
    fn drop(&mut self) {
        LOCAL.with(|p| p.replace(self.0.take()));
    }
}
#[doc(hidden)]
pub fn test_workspace(path: &Path, limit: u64) -> TestGuard {
    TestGuard(
        LOCAL.with(|p| {
            p.replace(Some(Arc::new(Pool {
                path: path.to_owned(),
                used: AtomicU64::new(0),
                persisted: AtomicU64::new(0),
                ceiling: AtomicU64::new(limit),
                reclaim: Mutex::new(()),
            })))
        }),
        Default::default(),
    )
}

fn ceiling(mib: Option<u64>, persisted: u64, free: u64) -> u64 {
    // Pending and disposable reservations consume headroom until released.
    mib.map_or(u64::MAX, |m| m.saturating_mul(1 << 20))
        .min(persisted.saturating_add(free.saturating_sub(8 << 30)))
}
#[test]
fn ssd_storage_modes() {
    const G: u64 = 1 << 30;
    assert_eq!(ceiling(None, 3 * G, 50 * G), 45 * G);
    assert_eq!(ceiling(Some(16 * 1024), 3 * G, 50 * G), 16 * G);
    assert_eq!(ceiling(Some(16 * 1024), 3 * G, 10 * G), 5 * G);
    assert_eq!(ceiling(Some(0), 0, 100 * G), 0);
    assert_eq!(ceiling(None, 0, 7 * G), 0);
    assert_eq!(ceiling(Some(1024), 2 * G, 100 * G), G);
}
/// Opt in at native worker startup, not in CLI tools or library clients.
pub fn initialize() -> std::io::Result<()> {
    initialize_with_limit(Some(16384))
}
/// None: automatic, Some(0): disabled, other values: maximum MiB.
#[cfg(target_os = "linux")]
pub fn initialize_with_limit(configured: Option<u64>) -> std::io::Result<()> {
    use std::os::unix::fs::{DirBuilderExt, MetadataExt};
    use std::{env, fs, io};
    if GLOBAL.get().is_some() || READ_ONLY.get().is_some() {
        return Ok(());
    }
    let mib = env::var("OPEN3DSCAN_SSD_MIB")
        .ok()
        .and_then(|v| v.parse::<u64>().ok())
        .or(configured);
    let path = env::var_os("OPEN3DSCAN_SSD_DIR")
        .map(PathBuf::from)
        .or_else(|| {
            env::var_os("XDG_STATE_HOME")
                .map(PathBuf::from)
                .or_else(|| env::var_os("HOME").map(|h| PathBuf::from(h).join(".local/state")))
                .map(|root| root.join("open3dscan/recovery"))
        })
        .filter(|p| p.is_absolute())
        .ok_or_else(|| io::Error::other("Missing absolute SSD path"))?;
    if mib == Some(0) {
        if !path.try_exists()? {
            return Ok(());
        }
    } else {
        fs::DirBuilder::new()
            .recursive(true)
            .mode(0o700)
            .create(&path)?;
    }
    let meta = path.symlink_metadata()?;
    // SAFETY: geteuid has no arguments or preconditions.
    if !meta.is_dir() || meta.mode() & 0o077 != 0 || meta.uid() != unsafe { libc::geteuid() } {
        return Err(io::Error::other("SSD directory must be private (0700)"));
    }
    let mut used = 0u64;
    for item in fs::read_dir(&path)? {
        let entry = item?;
        if entry.file_type()?.is_file() {
            used = used.saturating_add(entry.metadata()?.len());
        }
    }
    if mib == Some(0) {
        let _ = READ_ONLY.set((path, used));
        return Ok(());
    }
    let limit = ceiling(mib, used, free_bytes(&path)?);
    // Keep recovery files discoverable even when there is no room for more writes.
    let pool = Arc::new(Pool {
        path,
        used: AtomicU64::new(used),
        persisted: AtomicU64::new(used),
        ceiling: AtomicU64::new(limit),
        reclaim: Mutex::new(()),
    });
    // Never call statvfs from a capture thread. Keep the configured cap even
    // when other applications free space while Studio is running.
    let watch = Arc::downgrade(&pool);
    std::thread::Builder::new()
        .name("ssd-space".into())
        .spawn(move || {
            loop {
                std::thread::sleep(std::time::Duration::from_secs(1));
                let Some(pool) = watch.upgrade() else { break };
                pool.refresh(mib, || free_bytes(&pool.path).unwrap_or(0));
            }
        })?;
    let _ = GLOBAL.set(pool);
    if limit <= used {
        return Err(io::Error::other("SSD recovery quota exhausted"));
    }
    Ok(())
}
#[cfg(target_os = "linux")]
pub fn free_bytes(path: &Path) -> std::io::Result<u64> {
    use std::{io, os::unix::ffi::OsStrExt};
    let name = std::ffi::CString::new(path.as_os_str().as_bytes())?;
    let mut stat = std::mem::MaybeUninit::uninit();
    // SAFETY: name is NUL terminated, stat is writable and read only on success.
    if unsafe { libc::statvfs(name.as_ptr(), stat.as_mut_ptr()) } != 0 {
        return Err(io::Error::last_os_error());
    }
    // SAFETY: statvfs returned success.
    let stat = unsafe { stat.assume_init() };
    #[allow(clippy::unnecessary_cast)] // statvfs field widths depend on the target.
    let free = (stat.f_bavail as u64).saturating_mul(stat.f_frsize as u64);
    Ok(free)
}
#[cfg(not(target_os = "linux"))]
pub fn initialize_with_limit(_: Option<u64>) -> std::io::Result<()> {
    Ok(())
}
#[test]
#[cfg(target_os = "linux")]
fn ssd_read_only_mode() {
    if std::env::var_os("O3D_READONLY_CHILD").is_some() {
        initialize().unwrap();
        assert!(recovery_directory().is_some());
        assert!(workspace().is_none());
        assert!(reserve(1).is_none());
        let u = usage().unwrap();
        assert_eq!(
            (u.used, u.recovery, u.available, u.writable),
            (3, 3, 0, false)
        );
        return;
    }
    use std::os::unix::fs::DirBuilderExt;
    let path = std::env::temp_dir().join(format!("ssd-read-{}", std::process::id()));
    std::fs::DirBuilder::new()
        .mode(0o700)
        .create(&path)
        .unwrap();
    std::fs::write(path.join("existing.o3dt"), b"abc").unwrap();
    let status = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "ssd::ssd_read_only_mode"])
        .env("O3D_READONLY_CHILD", "1")
        .env("OPEN3DSCAN_SSD_DIR", &path)
        .env("OPEN3DSCAN_SSD_MIB", "0")
        .status()
        .unwrap();
    std::fs::remove_file(path.join("existing.o3dt")).unwrap();
    std::fs::remove_dir(path).unwrap();
    assert!(status.success());
}
#[test]
fn repeated_refresh_does_not_regrant_unwritten_reservations() {
    let _guard = test_workspace(Path::new("."), 100);
    let pool = pool().unwrap();
    let pending = reserve(80).unwrap();
    for _ in 0..3 {
        pool.refresh(None, || (8 << 30) + 100);
        assert!(reserve(21).is_none());
        assert!(reserve(20).is_some());
    }
    drop(pending);
    reserve(60).unwrap().persist();
    pool.refresh(None, || (8 << 30) + 40);
    assert!(reserve(40).is_some());
    assert!(reserve(41).is_none());
}
#[test]
fn cleanup_during_free_space_refresh_cannot_grant_space_twice() {
    let _guard = test_workspace(Path::new("."), 100);
    reserve(80).unwrap().persist();
    let p = pool().unwrap();
    p.refresh(None, || {
        std::thread::spawn(scoped_job(|| release_persisted(80)))
            .join()
            .unwrap();
        (8 << 30) + 100
    });
    assert_eq!(usage().unwrap().available, 100);
    assert!(reserve(101).is_none());
}
#[test]
fn refresh_between_unlink_and_release_cannot_double_credit() {
    let path = std::env::temp_dir().join(format!("ssd-unlink-{}", std::process::id()));
    let _guard = test_workspace(std::env::temp_dir().as_path(), 100);
    std::fs::File::create_new(&path)
        .unwrap()
        .set_len(80)
        .unwrap();
    reserve(80).unwrap().persist();
    let p = pool().unwrap();
    reclaim_persisted(80, || {
        std::fs::remove_file(&path)?;
        p.refresh(None, || (8 << 30) + 100);
        Ok(())
    })
    .unwrap();
    assert_eq!(usage().unwrap().available, 100);
    assert!(reserve(101).is_none());
    reserve(80).unwrap().persist();
    assert!(reclaim_persisted(80, || std::fs::remove_file(&path)).is_err());
    assert_eq!(usage().unwrap().available, 20);
}
#[test]
fn cleanup_reclaims_only_durable_quota() {
    let _guard = test_workspace(Path::new("."), 100);
    let temp = reserve(30).unwrap();
    reserve(65).unwrap().persist();
    release_persisted(40);
    let u = usage().unwrap();
    assert_eq!(
        (u.used, u.temporary, u.recovery, u.available),
        (55, 30, 25, 45)
    );
    assert!(u.writable);
    assert!(reserve(46).is_none());
    assert!(reserve(45).is_some());
    release_persisted(25);
    drop(temp);
    assert!(reserve(100).is_some());
}
#[test]
fn ssd_quota() {
    let dir = std::env::temp_dir().join(format!("ssd-quota-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let _guard = test_workspace(&dir, 100);
    let a = reserve(80).unwrap();
    assert!(reserve(21).is_none());
    drop(a);
    reserve(90).unwrap().persist();
    assert!(reserve(11).is_none());
    std::fs::remove_dir(dir).unwrap();
}
