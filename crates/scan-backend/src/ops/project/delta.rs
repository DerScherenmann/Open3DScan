//! Single writer per checkpoint. Immutable blocks and the manifest live directly
//! in the private SSD directory so startup accounting sees all durable bytes.
use scan_slam::ssd;
use sha2::{Digest, Sha256};
use std::{
    fs::{self, File, OpenOptions},
    io::{self, Read, Write},
    path::{Path, PathBuf},
};

const BLOCK: usize = 1 << 20;
// Bound metadata even for a sparse or malicious input (256 GiB logical).
const MAX_BLOCKS: usize = 1 << 18;
const MAGIC: &[u8; 8] = b"O3DDEL01";
const HEADER: usize = 16;
const HASH: usize = 32;

fn invalid() -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, "invalid recovery checkpoint")
}
fn reserve(n: u64) -> io::Result<ssd::Reservation> {
    ssd::reserve(n).ok_or_else(|| io::Error::other("SSD recovery quota exhausted"))
}
fn block_path(path: &Path, hash: &[u8]) -> PathBuf {
    use std::fmt::Write as _;
    let mut name = String::with_capacity(2 * HASH);
    for b in hash {
        write!(name, "{b:02x}").unwrap();
    }
    path.with_added_extension(name)
}

fn directory(path: &Path) -> io::Result<&Path> {
    let parent = path.parent().ok_or_else(invalid)?;
    let mut current = PathBuf::new();
    for component in parent.components() {
        current.push(component);
        if !current.symlink_metadata()?.is_dir() {
            return Err(invalid());
        }
    }
    Ok(parent)
}

fn existing(path: &Path) -> io::Result<Option<File>> {
    match path.symlink_metadata() {
        Ok(m) if m.is_file() => {}
        Ok(_) => return Err(invalid()),
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
        Err(e) => return Err(e),
    }
    let mut options = OpenOptions::new();
    options.read(true);
    #[cfg(target_os = "linux")]
    {
        use std::os::unix::fs::OpenOptionsExt;
        options.custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK);
    }
    let file = options.open(path)?;
    if !file.metadata()?.is_file() {
        return Err(invalid());
    }
    Ok(Some(file))
}

fn publish(tmp: &Path, dest: &Path, bytes: &[u8]) -> io::Result<()> {
    // Never truncate an abandoned file (which might even be a hard link).
    match fs::remove_file(tmp) {
        Err(e) if e.kind() != io::ErrorKind::NotFound => return Err(e),
        _ => {}
    }
    let mut file = File::create_new(tmp)?;
    let result = (|| {
        file.write_all(bytes)?;
        file.sync_all()?;
        fs::rename(tmp, dest)
    })();
    if result.is_err() {
        let _ = fs::remove_file(tmp);
    }
    result
}

struct Encoder<'a> {
    path: &'a Path,
    tmp: PathBuf,
    buf: Vec<u8>,
    manifest: Vec<u8>,
    size: u64,
    new: Vec<(usize, ssd::Reservation)>,
}
impl Drop for Encoder<'_> {
    fn drop(&mut self) {
        for (offset, quota) in self.new.drain(..) {
            if fs::remove_file(block_path(self.path, &self.manifest[offset..offset + HASH]))
                .is_err()
            {
                quota.persist();
            }
        }
    }
}
impl Encoder<'_> {
    fn emit(&mut self) -> io::Result<()> {
        if self.buf.is_empty() {
            return Ok(());
        }
        let hash = Sha256::digest(&self.buf);
        let dest = block_path(self.path, &hash);
        if let Some(mut file) = existing(&dest)? {
            if file.metadata()?.len() != self.buf.len() as u64 {
                return Err(invalid());
            }
            // Compare without allocating a second block; don't commit a reference to corrupt data.
            let mut scratch = [0; 8192];
            for part in self.buf.chunks(scratch.len()) {
                file.read_exact(&mut scratch[..part.len()])?;
                if part != &scratch[..part.len()] {
                    return Err(invalid());
                }
            }
        } else {
            let quota = reserve(self.buf.len() as u64)?;
            publish(&self.tmp, &dest, &self.buf)?;
            self.new.push((self.manifest.len(), quota));
        }
        self.manifest.extend_from_slice(&hash);
        self.buf.clear();
        Ok(())
    }
}
impl Write for Encoder<'_> {
    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        if data.is_empty() {
            return Ok(0);
        }
        if self.buf.len() == BLOCK {
            self.emit()?;
        }
        if self.manifest.len() >= HEADER + MAX_BLOCKS * HASH {
            return Err(invalid());
        }
        let n = data.len().min(BLOCK - self.buf.len());
        self.buf.extend_from_slice(&data[..n]);
        self.size += n as u64;
        Ok(n)
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    } // Only finish seals the tail.
}

pub(super) fn save(
    path: &Path,
    encode: impl FnOnce(&mut dyn Write) -> io::Result<()>,
) -> io::Result<()> {
    commit(path, encode, File::sync_all)
}
fn commit(
    path: &Path,
    encode: impl FnOnce(&mut dyn Write) -> io::Result<()>,
    sync: impl FnOnce(&File) -> io::Result<()>,
) -> io::Result<()> {
    let dir = File::open(directory(path)?)?;
    let previous = existing(path)?;
    let old = previous
        .as_ref()
        .map(File::metadata)
        .transpose()?
        .map_or(0, |m| m.len());
    let mut out = Encoder {
        path,
        tmp: path.with_added_extension("pending"),
        buf: Vec::with_capacity(BLOCK),
        manifest: vec![0; HEADER],
        size: 0,
        new: Vec::new(),
    };
    encode(&mut out)?;
    out.emit()?;
    out.manifest[..8].copy_from_slice(MAGIC);
    out.manifest[8..HEADER].copy_from_slice(&out.size.to_le_bytes());
    out.manifest
        .extend_from_slice(&Sha256::digest(&out.manifest));
    let length = out.manifest.len() as u64;
    let growth = reserve(length.saturating_sub(old))?;
    let temporary = reserve(length.min(old))?;
    // Keep an inexpensive rollback link until the replacement is durable.
    let backup = path.with_added_extension("rollback");
    if previous.is_some() {
        match fs::remove_file(&backup) {
            Err(e) if e.kind() != io::ErrorKind::NotFound => return Err(e),
            _ => {}
        }
        fs::hard_link(path, &backup)?;
    }
    // Block names must survive before publishing any references.
    if let Err(e) = dir
        .sync_all()
        .and_then(|_| publish(&out.tmp, path, &out.manifest))
    {
        if previous.is_some() {
            let _ = fs::remove_file(&backup);
        }
        return Err(e);
    }
    let result = sync(&dir);
    if result.is_err() {
        let rollback = if previous.is_some() {
            fs::rename(&backup, path)
        } else {
            fs::remove_file(path)
        };
        if rollback.and_then(|_| dir.sync_all()).is_ok() {
            return result;
        }
        // An unconfirmed rollback can leave both manifests and their blocks live.
        temporary.persist();
    } else if previous.is_some() && fs::remove_file(&backup).is_err() {
        temporary.persist();
    }
    growth.persist();
    for (_, quota) in out.new.drain(..) {
        quota.persist();
    }
    result
}

struct Decoder {
    path: PathBuf,
    manifest: Vec<u8>,
    remaining: u64,
    offset: usize,
    buf: Vec<u8>,
    pos: usize,
}
impl Read for Decoder {
    fn read(&mut self, dst: &mut [u8]) -> io::Result<usize> {
        if dst.is_empty() || self.remaining == 0 {
            return Ok(0);
        }
        if self.pos == self.buf.len() {
            let hash = &self.manifest[self.offset..self.offset + HASH];
            let mut file = existing(&block_path(&self.path, hash))?.ok_or_else(invalid)?;
            let n = self.remaining.min(BLOCK as u64);
            if file.metadata()?.len() != n {
                return Err(invalid());
            }
            self.buf.resize(n as usize, 0);
            self.pos = self.buf.len(); // Failed reads must not expose unverified bytes on retry.
            file.read_exact(&mut self.buf)?;
            if &Sha256::digest(&self.buf)[..] != hash {
                return Err(invalid());
            }
            self.offset += HASH;
            self.pos = 0;
        }
        let n = dst.len().min(self.buf.len() - self.pos);
        dst[..n].copy_from_slice(&self.buf[self.pos..self.pos + n]);
        self.pos += n;
        self.remaining -= n as u64;
        Ok(n)
    }
}

pub(super) fn open(path: &Path) -> io::Result<impl Read> {
    directory(path)?;
    let mut file = existing(path)?.ok_or_else(|| io::Error::from(io::ErrorKind::NotFound))?;
    let mut header = [0; HEADER];
    file.read_exact(&mut header)?;
    let remaining = u64::from_le_bytes(header[8..].try_into().unwrap());
    let count = remaining.div_ceil(BLOCK as u64);
    if &header[..8] != MAGIC || count > MAX_BLOCKS as u64 {
        return Err(invalid());
    }
    let len = HEADER + count as usize * HASH;
    if file.metadata()?.len() != (len + HASH) as u64 {
        return Err(invalid());
    }
    let mut manifest = header.to_vec();
    manifest.resize(len + HASH, 0);
    file.read_exact(&mut manifest[HEADER..])?;
    if Sha256::digest(&manifest[..len])[..] != manifest[len..] {
        return Err(invalid());
    }
    Ok(Decoder {
        path: path.to_owned(),
        manifest,
        remaining,
        offset: HEADER,
        buf: Vec::new(),
        pos: 0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;
    fn workspace(limit: u64, test: impl FnOnce(&Path)) {
        let dir = std::env::temp_dir().join(format!(
            "delta-{}-{:?}",
            std::process::id(),
            std::thread::current().id()
        ));
        fs::create_dir(&dir).unwrap();
        let _guard = scan_slam::ssd::test_workspace(&dir, limit);
        test(&dir.join("recovery.o3dp"));
        fs::remove_dir_all(dir).unwrap();
    }
    fn restore(p: &Path) -> io::Result<Vec<u8>> {
        let mut bytes = Vec::new();
        open(p)?.read_to_end(&mut bytes)?;
        Ok(bytes)
    }
    #[test]
    fn failed_commit_sync_restores_previous() {
        workspace(4096, |p| {
            save(p, |w| w.write_all(b"previous")).unwrap();
            assert!(
                commit(
                    p,
                    |w| w.write_all(b"replacement"),
                    |_| Err(io::Error::other("sync failed"))
                )
                .is_err()
            );
            assert_eq!(restore(p).unwrap(), b"previous");
            assert_eq!(fs::read_dir(p.parent().unwrap()).unwrap().count(), 2);
        });
    }
    #[test]
    fn failed_sync_and_rollback_charge_both_manifests() {
        let old = b"previous";
        let new = b"replacement";
        let limit = 2 * (HEADER + 2 * HASH) + old.len() + new.len();
        workspace(limit as u64, |p| {
            save(p, |w| w.write_all(old)).unwrap();
            let previous = fs::read(p).unwrap();
            let retained = p.with_added_extension("retained");
            let err = commit(
                p,
                |w| w.write_all(new),
                |_| {
                    // Make the rollback rename fail without freeing the old inode.
                    fs::rename(p.with_added_extension("rollback"), &retained).unwrap();
                    Err(io::Error::other("sync failed"))
                },
            )
            .unwrap_err();
            assert_eq!(err.to_string(), "sync failed");
            assert_eq!(fs::read(retained).unwrap(), previous);
            assert_eq!(restore(p).unwrap(), new);
            assert!(ssd::reserve(1).is_none());
        });
    }
    #[test]
    fn incremental_roundtrip() {
        workspace(2 * 1024 * 1024 + 1024, |p| {
            let mut data = vec![3; 3 * 1024 * 1024 + 5];
            save(p, |w| {
                for chunk in data.chunks(1001) {
                    w.write_all(chunk)?;
                    w.flush()?;
                }
                Ok(())
            })
            .unwrap();
            assert_eq!(restore(p).unwrap(), data);
            data[1024 * 1024 + 1] = 5;
            save(p, |w| w.write_all(&data)).unwrap();
            assert_eq!(restore(p).unwrap(), data);
            assert_eq!(fs::read_dir(p.parent().unwrap()).unwrap().count(), 4);
        });
    }

    #[test]
    fn interruption_and_quota_preserve_previous() {
        workspace(BLOCK as u64 + 256, |p| {
            save(p, |w| w.write_all(b"previous")).unwrap();
            fs::write(p.with_added_extension("pending"), b"torn").unwrap();
            assert_eq!(restore(p).unwrap(), b"previous");
            let block = vec![42; BLOCK];
            assert!(
                save(p, |w| {
                    w.write_all(&block)?;
                    w.write_all(b"tail")?;
                    Err(io::Error::other("cancel"))
                })
                .is_err()
            );
            assert!(
                save(p, |w| {
                    w.write_all(&block)?;
                    w.write_all(&[1; 256])
                })
                .is_err()
            );
            assert_eq!(restore(p).unwrap(), b"previous");
            assert_eq!(fs::read_dir(p.parent().unwrap()).unwrap().count(), 2);
            let snapshot = open(p).unwrap();
            save(p, |w| w.write_all(&block)).unwrap();
            assert_eq!(io::read_to_string(snapshot).unwrap(), "previous");
            assert_eq!(restore(p).unwrap(), block);
        });
    }
    #[test]
    fn rejects_damaged_manifest_and_blocks() {
        workspace(4096, |p| {
            save(p, |_| Ok(())).unwrap();
            assert!(restore(p).unwrap().is_empty());
            save(p, |w| w.write_all(b"data")).unwrap();
            let mut manifest = fs::read(p).unwrap();
            manifest[HEADER] ^= 1;
            fs::write(p, &manifest).unwrap();
            assert!(open(p).is_err());
            manifest[HEADER] ^= 1;
            fs::write(p, &manifest[..manifest.len() - 1]).unwrap();
            assert!(open(p).is_err());
            fs::write(p, manifest).unwrap();
            let block = block_path(p, &Sha256::digest(b"data"));
            for bad in ["dat", "wrong", "DATA"] {
                fs::write(&block, bad).unwrap();
                let mut reader = open(p).unwrap();
                for _ in 0..2 {
                    assert!(reader.read(&mut [0; 8]).is_err());
                }
                assert!(save(p, |w| w.write_all(b"data")).is_err());
            }
        });
    }
    #[cfg(target_os = "linux")]
    #[test]
    fn existing_opens_nonblocking_without_following_links() {
        use std::os::fd::AsRawFd;
        workspace(4096, |p| {
            fs::write(p, b"data").unwrap();
            let file = existing(p).unwrap().unwrap();
            // SAFETY: file owns the live descriptor; F_GETFL takes no extra argument.
            let flags = unsafe { libc::fcntl(file.as_raw_fd(), libc::F_GETFL) };
            assert_ne!(flags, -1);
            assert_ne!(flags & libc::O_NONBLOCK, 0);
            assert_ne!(flags & libc::O_NOFOLLOW, 0);
            assert!(existing(p.parent().unwrap()).is_err());
        });
    }
    #[cfg(unix)]
    #[test]
    fn refuses_symlinks() {
        use std::os::unix::fs::symlink;
        workspace(4096, |p| {
            save(p, |w| w.write_all(b"data")).unwrap();
            let alias = p.with_extension("alias");
            symlink(p.parent().unwrap(), &alias).unwrap();
            let indirect = alias.join(p.file_name().unwrap());
            assert!(open(&indirect).is_err());
            assert!(save(&indirect, |_| Ok(())).is_err());
            for file in [block_path(p, &Sha256::digest(b"data")), p.to_owned()] {
                let real = file.with_added_extension("real");
                fs::rename(&file, &real).unwrap();
                symlink(&real, &file).unwrap();
                assert!(restore(p).is_err());
                assert!(save(p, |w| w.write_all(b"data")).is_err());
                fs::rename(real, file).unwrap();
            }
        });
    }
}
