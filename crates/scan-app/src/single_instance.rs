//! Process-lifetime desktop instance lock. Never unlink the lock file: doing so
//! would let concurrent launches lock different inodes at the same path.

use std::fs::{File, OpenOptions, TryLockError};
use std::io;
use std::path::Path;

pub struct InstanceGuard {
    _file: File,
}

impl Drop for InstanceGuard {
    fn drop(&mut self) {
        // Explicit unlock also releases a briefly inherited descriptor during
        // another thread's fork/exec, instead of waiting for that child to exec.
        let _ = self._file.unlock();
    }
}

impl InstanceGuard {
    pub fn acquire() -> io::Result<Option<Self>> {
        let base = std::env::var_os("XDG_RUNTIME_DIR")
            .filter(|value| !value.is_empty())
            .map(std::path::PathBuf::from)
            .or_else(|| {
                std::env::var_os("HOME")
                    .filter(|value| !value.is_empty())
                    .map(|home| std::path::PathBuf::from(home).join(".local/share"))
            })
            .ok_or_else(|| io::Error::other("Weder XDG_RUNTIME_DIR noch HOME ist gesetzt"))?;
        let directory = base.join("open3dscan");
        std::fs::create_dir_all(&directory)?;
        Self::acquire_at(&directory.join("instance.lock"))
    }

    fn acquire_at(path: &Path) -> io::Result<Option<Self>> {
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .open(path)?;
        match file.try_lock() {
            Ok(()) => Ok(Some(Self { _file: file })),
            Err(TryLockError::WouldBlock) => Ok(None),
            Err(TryLockError::Error(error)) => Err(error),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn second_instance_is_rejected_until_first_exits() {
        let path = std::env::temp_dir().join(format!("open3dscan-instance-test-{}.lock", std::process::id()));
        let first = InstanceGuard::acquire_at(&path).unwrap().unwrap();
        assert!(InstanceGuard::acquire_at(&path).unwrap().is_none());
        drop(first);
        let restarted = InstanceGuard::acquire_at(&path).unwrap().unwrap();
        drop(restarted);
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn lock_errors_are_not_reported_as_another_instance() {
        assert!(InstanceGuard::acquire_at(Path::new(".")).is_err());
    }

    #[test]
    fn lock_is_released_after_a_process_is_killed() {
        let path = std::env::temp_dir().join(format!("open3dscan-process-test-{}.lock", std::process::id()));
        let ready = path.with_extension("ready");
        let mut child = std::process::Command::new(std::env::current_exe().unwrap())
            .args(["--exact", "single_instance::tests::lock_holder_child"])
            .env("OPEN3DSCAN_TEST_LOCK", &path)
            .spawn()
            .unwrap();
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(10);
        while !ready.exists() && std::time::Instant::now() < deadline {
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        let child_ready = ready.exists();
        let blocked = child_ready && InstanceGuard::acquire_at(&path).unwrap().is_none();
        child.kill().unwrap();
        child.wait().unwrap();
        assert!(child_ready, "child did not acquire the lock");
        assert!(blocked, "another process must be excluded");
        let restarted = InstanceGuard::acquire_at(&path).unwrap().unwrap();
        drop(restarted);
        std::fs::remove_file(path).unwrap();
        std::fs::remove_file(ready).unwrap();
    }

    #[test]
    fn lock_holder_child() {
        let Some(path) = std::env::var_os("OPEN3DSCAN_TEST_LOCK") else {
            return;
        };
        let path = std::path::PathBuf::from(path);
        let _guard = InstanceGuard::acquire_at(&path).unwrap().unwrap();
        std::fs::write(path.with_extension("ready"), b"ready").unwrap();
        std::thread::sleep(std::time::Duration::from_secs(30));
    }
}
