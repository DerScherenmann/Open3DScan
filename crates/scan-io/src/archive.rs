//! Portable project archive (`RAPTARC1`, T11).
//!
//! Bundles a saved `.raptor-proj` together with all required `.raptor-raw`
//! recordings and `.raptor-derv` derived-data side files into ONE relocatable
//! file with per-entry CRC32 integrity checks. Import verifies every checksum;
//! corruption is an error, never silently skipped. Exports are written
//! atomically (temp file + rename), so an interrupted export never leaves a
//! truncated archive under the target name.
//!
//! Layout (little-endian):
//! - Header: 8-byte magic `RAPTARC1` + `u32` version (`1`) + `u32` entry count
//! - Entries: `u8` kind (`1=Project`, `2=RawRecording`, `3=Derived`, `4=Other`),
//!   `u16` name length + name (UTF-8, relative, no directories), `u64` payload
//!   size, `u32` payload CRC32, payload bytes.

use std::collections::HashSet;
use std::fs::{File, OpenOptions};
use std::io::{self, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

pub const ARCHIVE_MAGIC: &[u8; 8] = b"RAPTARC1";
pub const ARCHIVE_VERSION: u32 = 1;
const MAX_ENTRIES: usize = 4096;
const MAX_NAME_LEN: usize = 512;
const BUFFER_SIZE: usize = 64 * 1024;
static NEXT_TEMP: AtomicU64 = AtomicU64::new(0);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum ArchiveEntryKind {
    Project = 1,
    RawRecording = 2,
    Derived = 3,
    Other = 4,
}
impl ArchiveEntryKind {
    fn from_u8(v: u8) -> io::Result<Self> {
        match v {
            1 => Ok(Self::Project),
            2 => Ok(Self::RawRecording),
            3 => Ok(Self::Derived),
            4 => Ok(Self::Other),
            _ => Err(invalid("unknown archive entry kind")),
        }
    }
}
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ArchiveEntry {
    pub kind: ArchiveEntryKind,
    pub name: String,
    pub data: Vec<u8>,
}
/// A source file streamed into an archive; payload memory is bounded to 64 KiB.
#[derive(Debug, Clone)]
pub struct ArchiveFileEntry {
    pub kind: ArchiveEntryKind,
    pub name: String,
    pub path: PathBuf,
}
#[derive(Debug, Clone)]
pub struct ExtractedEntry {
    pub kind: ArchiveEntryKind,
    pub name: String,
    pub size: u64,
}
fn invalid(message: impl Into<String>) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message.into())
}
fn validate_name(name: &str) -> io::Result<()> {
    if name.is_empty()
        || name.len() > MAX_NAME_LEN
        || matches!(name, "." | "..")
        || name
            .chars()
            .any(|c| c.is_control() || matches!(c, '/' | '\\' | ':'))
    {
        return Err(invalid("invalid archive entry name"));
    }
    Ok(())
}
fn names<'a>(entries: impl Iterator<Item = &'a str>) -> io::Result<usize> {
    let mut seen = HashSet::new();
    for name in entries {
        validate_name(name)?;
        if !seen.insert(name.to_ascii_lowercase()) {
            return Err(invalid("duplicate archive entry name"));
        }
    }
    if seen.len() > MAX_ENTRIES {
        return Err(invalid("too many archive entries"));
    }
    Ok(seen.len())
}
fn sibling(path: &Path) -> PathBuf {
    let mut p = path.as_os_str().to_os_string();
    p.push(format!(
        ".partial-{}-{}",
        std::process::id(),
        NEXT_TEMP.fetch_add(1, Ordering::Relaxed)
    ));
    p.into()
}
// Standard IEEE CRC32, shared wire representation with the original archive.
const fn crc_table() -> [u32; 256] {
    let mut table = [0; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = i as u32;
        let mut j = 0;
        while j < 8 {
            c = if c & 1 != 0 {
                0xedb88320 ^ (c >> 1)
            } else {
                c >> 1
            };
            j += 1;
        }
        table[i] = c;
        i += 1;
    }
    table
}
const CRC_TABLE: [u32; 256] = crc_table();
fn copy_crc(r: &mut impl Read, w: &mut impl Write, size: u64) -> io::Result<u32> {
    let mut remaining = size;
    let mut crc = !0u32;
    let mut buf = [0; BUFFER_SIZE];
    while remaining != 0 {
        let n = remaining.min(buf.len() as u64) as usize;
        r.read_exact(&mut buf[..n])?;
        for &b in &buf[..n] {
            crc = CRC_TABLE[((crc ^ b as u32) & 255) as usize] ^ (crc >> 8);
        }
        w.write_all(&buf[..n])?;
        remaining -= n as u64;
    }
    Ok(!crc)
}
fn header(w: &mut impl Write, count: usize) -> io::Result<()> {
    w.write_all(ARCHIVE_MAGIC)?;
    w.write_all(&ARCHIVE_VERSION.to_le_bytes())?;
    w.write_all(&(count as u32).to_le_bytes())
}
fn write_entry(
    w: &mut (impl Write + Seek),
    kind: ArchiveEntryKind,
    name: &str,
    r: &mut impl Read,
    size: u64,
) -> io::Result<()> {
    w.write_all(&[kind as u8])?;
    w.write_all(&(name.len() as u16).to_le_bytes())?;
    w.write_all(name.as_bytes())?;
    w.write_all(&size.to_le_bytes())?;
    let crc_offset = w.stream_position()?;
    w.write_all(&0u32.to_le_bytes())?;
    let crc = copy_crc(r, w, size)?;
    let mut probe = [0];
    if r.read(&mut probe)? != 0 {
        return Err(invalid("source changed while exporting"));
    }
    let end = w.stream_position()?;
    w.seek(SeekFrom::Start(crc_offset))?;
    w.write_all(&crc.to_le_bytes())?;
    w.seek(SeekFrom::Start(end))?;
    Ok(())
}
fn atomic_archive(
    path: &Path,
    write: impl FnOnce(&mut io::BufWriter<File>) -> io::Result<()>,
) -> io::Result<()> {
    if path.exists() {
        return Err(io::Error::new(
            io::ErrorKind::AlreadyExists,
            "archive exists; choose a new filename",
        ));
    }
    let tmp = sibling(path);
    let result = (|| {
        let mut w = io::BufWriter::new(OpenOptions::new().write(true).create_new(true).open(&tmp)?);
        write(&mut w)?;
        w.flush()?;
        w.get_ref().sync_all()?;
        drop(w);
        // Unlike rename this publishes atomically without replacing an existing target.
        std::fs::hard_link(&tmp, path)?;
        Ok(())
    })();
    let _ = std::fs::remove_file(tmp);
    result
}
/// Small in-memory compatibility helper. Prefer `export_archive_files` for captures.
pub fn export_archive(path: &Path, entries: &[ArchiveEntry]) -> io::Result<()> {
    names(entries.iter().map(|e| e.name.as_str()))?;
    atomic_archive(path, |w| {
        header(w, entries.len())?;
        for e in entries {
            write_entry(
                w,
                e.kind,
                &e.name,
                &mut e.data.as_slice(),
                e.data.len() as u64,
            )?;
        }
        Ok(())
    })
}
/// Stream immutable file payloads, with no total-size or 8 GiB entry ceiling.
pub fn export_archive_files(path: &Path, entries: &[ArchiveFileEntry]) -> io::Result<()> {
    names(entries.iter().map(|e| e.name.as_str()))?;
    atomic_archive(path, |w| {
        header(w, entries.len())?;
        for e in entries {
            let mut r = File::open(&e.path)?;
            let before = r.metadata()?;
            if !before.is_file() {
                return Err(invalid("archive source is not a regular file"));
            }
            write_entry(w, e.kind, &e.name, &mut r, before.len())?;
            let after = r.metadata()?;
            if after.len() != before.len() || after.modified()? != before.modified()? {
                return Err(invalid("source changed while exporting"));
            }
        }
        Ok(())
    })
}
fn read_u32(r: &mut impl Read) -> io::Result<u32> {
    let mut b = [0; 4];
    r.read_exact(&mut b)?;
    Ok(u32::from_le_bytes(b))
}
fn read_archive(
    path: &Path,
    mut payload: impl FnMut(
        &ExtractedEntry,
        &mut io::Take<&mut io::BufReader<File>>,
        u32,
    ) -> io::Result<()>,
) -> io::Result<Vec<ExtractedEntry>> {
    let mut r = io::BufReader::new(File::open(path)?);
    let mut magic = [0; 8];
    r.read_exact(&mut magic)?;
    if &magic != ARCHIVE_MAGIC {
        return Err(invalid("invalid archive magic"));
    }
    if read_u32(&mut r)? != ARCHIVE_VERSION {
        return Err(invalid("unsupported archive version"));
    }
    let count = read_u32(&mut r)? as usize;
    if count > MAX_ENTRIES {
        return Err(invalid("too many archive entries"));
    }
    let mut entries = Vec::new();
    let mut seen = HashSet::new();
    for _ in 0..count {
        let mut h = [0; 3];
        r.read_exact(&mut h)?;
        let kind = ArchiveEntryKind::from_u8(h[0])?;
        let len = u16::from_le_bytes([h[1], h[2]]) as usize;
        if len > MAX_NAME_LEN {
            return Err(invalid("archive entry name too long"));
        }
        let mut b = vec![0; len];
        r.read_exact(&mut b)?;
        let name = String::from_utf8(b).map_err(|_| invalid("archive name not UTF-8"))?;
        validate_name(&name)?;
        if !seen.insert(name.to_ascii_lowercase()) {
            return Err(invalid("duplicate archive entry name"));
        }
        let mut b = [0; 8];
        r.read_exact(&mut b)?;
        let size = u64::from_le_bytes(b);
        let crc = read_u32(&mut r)?;
        let e = ExtractedEntry { kind, name, size };
        let mut limited = (&mut r).take(size);
        payload(&e, &mut limited, crc)?;
        if limited.limit() != 0 {
            return Err(invalid("incomplete archive payload"));
        }
        entries.push(e);
    }
    let mut b = [0];
    if r.read(&mut b)? != 0 {
        return Err(invalid("trailing bytes after archive entry count"));
    }
    Ok(entries)
}
fn checked_copy(
    r: &mut impl Read,
    w: &mut impl Write,
    e: &ExtractedEntry,
    expected: u32,
) -> io::Result<()> {
    if copy_crc(r, w, e.size)? != expected {
        return Err(invalid(format!("archive entry '{}' CRC mismatch", e.name)));
    }
    Ok(())
}
/// Compatibility reader, intentionally limited to small payloads. Captures use extraction.
pub fn import_archive(path: &Path) -> io::Result<Vec<ArchiveEntry>> {
    let mut out = Vec::new();
    let mut total = 0u64;
    read_archive(path, |e, r, crc| {
        total = total
            .checked_add(e.size)
            .ok_or_else(|| invalid("archive too large"))?;
        if total > 256 * 1024 * 1024 {
            return Err(invalid("in-memory archive limit; use extract_archive"));
        }
        let mut data = Vec::new();
        checked_copy(r, &mut data, e, crc)?;
        out.push(ArchiveEntry {
            kind: e.kind,
            name: e.name.clone(),
            data,
        });
        Ok(())
    })?;
    Ok(out)
}
/// Verify sequentially in bounded memory, including names, counts and all CRCs.
pub fn verify_archive(path: &Path) -> io::Result<(usize, u64)> {
    let entries = read_archive(path, |e, r, crc| checked_copy(r, &mut io::sink(), e, crc))?;
    let total = entries.iter().try_fold(0u64, |sum, e| {
        sum.checked_add(e.size)
            .ok_or_else(|| invalid("archive size overflow"))
    })?;
    Ok((entries.len(), total))
}
/// Extract only into a NEW destination. CRC/truncation failure removes all partial data.
/// Entry names are single safe components; symlinks and existing files are never followed.
pub fn extract_archive(path: &Path, destination: &Path) -> io::Result<Vec<ExtractedEntry>> {
    std::fs::create_dir(destination)?;
    let result = read_archive(path, |e, r, crc| {
        let mut w = io::BufWriter::new(
            OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(destination.join(&e.name))?,
        );
        checked_copy(r, &mut w, e, crc)?;
        w.flush()?;
        w.get_ref().sync_all()
    });
    if result.is_err() {
        let _ = std::fs::remove_dir_all(destination);
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tmp(name: &str) -> std::path::PathBuf {
        let dir = std::env::temp_dir().join(format!("raptor-arc-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        dir.join(name)
    }

    fn untrusted_archive(names: &[&str], size: u64) -> Vec<u8> {
        let mut bytes = Vec::new();
        header(&mut bytes, names.len()).unwrap();
        for name in names {
            bytes.push(ArchiveEntryKind::Other as u8);
            bytes.extend_from_slice(&(name.len() as u16).to_le_bytes());
            bytes.extend_from_slice(name.as_bytes());
            bytes.extend_from_slice(&size.to_le_bytes());
            bytes.extend_from_slice(&0u32.to_le_bytes());
        }
        bytes
    }

    #[test]
    fn untrusted_names_duplicates_counts_and_huge_truncated_entries_are_rejected() {
        let path = tmp("untrusted.arc");
        let destination = tmp("untrusted-out");
        let _ = std::fs::remove_dir_all(&destination);
        for name in [
            "",
            ".",
            "..",
            "../escape",
            "/absolute",
            "a/b",
            "a\\b",
            "C:escape",
            "nul\0name",
        ] {
            std::fs::write(&path, untrusted_archive(&[name], 0)).unwrap();
            assert!(verify_archive(&path).is_err(), "accepted {name:?}");
            assert!(import_archive(&path).is_err(), "accepted {name:?}");
            assert!(
                extract_archive(&path, &destination).is_err(),
                "accepted {name:?}"
            );
            assert!(!destination.exists());
        }
        std::fs::write(&path, untrusted_archive(&["same", "SAME"], 0)).unwrap();
        assert!(
            verify_archive(&path)
                .unwrap_err()
                .to_string()
                .contains("duplicate")
        );
        let mut count = untrusted_archive(&[], 0);
        count[12..16].copy_from_slice(&4097u32.to_le_bytes());
        std::fs::write(&path, count).unwrap();
        assert!(verify_archive(&path).is_err());
        // A 9-GiB declared size is parsed as u64 and streamed, NOT allocated or rejected at 8 GiB.
        std::fs::write(
            &path,
            untrusted_archive(&["huge.raw"], 9 * 1024 * 1024 * 1024),
        )
        .unwrap();
        assert_eq!(
            verify_archive(&path).unwrap_err().kind(),
            io::ErrorKind::UnexpectedEof
        );
        assert_eq!(
            extract_archive(&path, &destination).unwrap_err().kind(),
            io::ErrorKind::UnexpectedEof
        );
        assert!(!destination.exists());
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn interrupted_export_never_publishes_target_or_clobbers_stale_temp() {
        let path = tmp("interrupted.arc");
        let _ = std::fs::remove_file(&path);
        let stale = path.with_extension("arc.tmp");
        std::fs::write(&stale, b"old interrupted operation").unwrap();
        let valid = tmp("valid.bin");
        std::fs::write(&valid, [1, 2, 3]).unwrap();
        let entries = [
            ArchiveFileEntry {
                kind: ArchiveEntryKind::Other,
                name: "valid.bin".into(),
                path: valid,
            },
            ArchiveFileEntry {
                kind: ArchiveEntryKind::Other,
                name: "missing.bin".into(),
                path: tmp("nonexistent-source"),
            },
        ];
        assert!(export_archive_files(&path, &entries).is_err());
        assert!(!path.exists());
        assert_eq!(std::fs::read(&stale).unwrap(), b"old interrupted operation");
        std::fs::remove_file(stale).unwrap();
    }

    #[test]
    fn corrupt_and_truncated_extraction_removes_partial_output() {
        let path = tmp("extract-corrupt.arc");
        let _ = std::fs::remove_file(&path);
        let entries = [ArchiveEntry {
            kind: ArchiveEntryKind::Other,
            name: "payload".into(),
            data: vec![7; 120_000],
        }];
        export_archive(&path, &entries).unwrap();
        let original = std::fs::read(&path).unwrap();
        let mut corrupt = original.clone();
        *corrupt.last_mut().unwrap() ^= 1;
        let destination = tmp("corrupt-out");
        let _ = std::fs::remove_dir_all(&destination);
        std::fs::write(&path, &corrupt).unwrap();
        assert!(
            extract_archive(&path, &destination)
                .unwrap_err()
                .to_string()
                .contains("CRC mismatch")
        );
        assert!(!destination.exists());
        std::fs::write(&path, &original[..original.len() - 1]).unwrap();
        assert!(extract_archive(&path, &destination).is_err());
        assert!(!destination.exists());
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn streaming_files_roundtrip_without_overwrite() {
        let source = tmp("stream-source");
        std::fs::write(&source, vec![19u8; 200_000]).unwrap();
        let archive = tmp("stream-files.arc");
        let _ = std::fs::remove_file(&archive);
        let dest = tmp("stream-extracted");
        let _ = std::fs::remove_dir_all(&dest);
        let entries = [ArchiveFileEntry {
            kind: ArchiveEntryKind::RawRecording,
            name: "raw.bin".into(),
            path: source.clone(),
        }];
        export_archive_files(&archive, &entries).unwrap();
        assert_eq!(verify_archive(&archive).unwrap(), (1, 200_000));
        assert!(export_archive_files(&archive, &entries).is_err());
        let extracted = extract_archive(&archive, &dest).unwrap();
        assert_eq!(extracted.len(), 1);
        assert_eq!(
            std::fs::read(dest.join("raw.bin")).unwrap(),
            std::fs::read(&source).unwrap()
        );
        assert!(extract_archive(&archive, &dest).is_err());
        std::fs::remove_file(archive).unwrap();
        std::fs::remove_dir_all(dest).unwrap();
    }

    #[test]
    fn t11_roundtrip_with_kinds_and_integrity() {
        let entries = vec![
            ArchiveEntry {
                kind: ArchiveEntryKind::Project,
                name: "scan.raptor-proj".into(),
                data: b"RAPTPRJ1-fake-project".to_vec(),
            },
            ArchiveEntry {
                kind: ArchiveEntryKind::RawRecording,
                name: "scan_01.raptor-raw".into(),
                data: (0..4096).map(|i| (i * 31 % 251) as u8).collect(),
            },
            ArchiveEntry {
                kind: ArchiveEntryKind::Derived,
                name: "scan_01.raptor-derv".into(),
                data: (0..512).map(|i| (i * 7) as u8).collect(),
            },
        ];
        let path = tmp("roundtrip.raptor-archive");
        export_archive(&path, &entries).unwrap();
        assert!(!path.with_extension("archive.tmp").exists(), "no tmp file");
        let back = import_archive(&path).unwrap();
        assert_eq!(back, entries);
        let (count, total) = verify_archive(&path).unwrap();
        assert_eq!(count, 3);
        assert_eq!(
            total,
            entries.iter().map(|e| e.data.len() as u64).sum::<u64>()
        );
        std::fs::remove_file(&path).unwrap();
    }

    #[test]
    fn t11_bitflip_in_payload_is_detected() {
        let entries = vec![ArchiveEntry {
            kind: ArchiveEntryKind::RawRecording,
            name: "x.raptor-raw".into(),
            data: vec![7u8; 1024],
        }];
        let path = tmp("bitflip.raptor-archive");
        export_archive(&path, &entries).unwrap();
        // Corrupt one payload byte deep inside the file (header is
        // 8+4+4 = 16 bytes; entry head is 1+2+10+8+4 = 25 bytes).
        let mut data = std::fs::read(&path).unwrap();
        let idx = 16 + 25 + 500;
        data[idx] ^= 0x40;
        std::fs::write(&path, data).unwrap();
        let err = import_archive(&path).unwrap_err();
        assert_eq!(err.kind(), io::ErrorKind::InvalidData);
        assert!(err.to_string().contains("CRC mismatch"));
        assert!(verify_archive(&path).is_err());
        std::fs::remove_file(&path).unwrap();
    }

    #[test]
    fn t11_wrong_magic_and_trailing_bytes_rejected() {
        let path = tmp("magic.raptor-archive");
        std::fs::write(&path, b"NOTARC01....").unwrap();
        assert!(import_archive(&path).is_err());
        std::fs::remove_file(&path).unwrap();

        let entries = vec![ArchiveEntry {
            kind: ArchiveEntryKind::Other,
            name: "nfo.txt".into(),
            data: b"hello".to_vec(),
        }];
        export_archive(&path, &entries).unwrap();
        let mut data = std::fs::read(&path).unwrap();
        data.push(0); // trailing byte
        std::fs::write(&path, data).unwrap();
        let err = import_archive(&path).unwrap_err();
        assert!(err.to_string().contains("trailing"));
        std::fs::remove_file(&path).unwrap();
    }
}
