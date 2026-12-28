//! Only managed recovery files in the writable, private workspace are eligible.
use super::delta;
use scan_slam::ssd;
use sha2::{Digest, Sha256};
use std::{
    collections::HashMap,
    fs::{self, File},
    io::{self, Read},
    path::{Path, PathBuf},
};

fn managed(path: &Path) -> bool {
    let Some(name) = path.file_name().and_then(|s| s.to_str()) else {
        return false;
    };
    let mut fields = name.split('-');
    let (Some(kind), Some(a), Some(b), Some(rest), None) = (
        fields.next(),
        fields.next(),
        fields.next(),
        fields.next(),
        fields.next(),
    ) else {
        return false;
    };
    let Some((c, ext)) = rest.split_once('.') else {
        return false;
    };
    let pid = |s: &str| s.parse::<u32>().is_ok_and(|n| n != 0 && n.to_string() == s);
    let counter = |s: &str| s.parse::<u64>().is_ok_and(|n| n.to_string() == s);
    let time = |s: &str| s.parse::<u128>().is_ok_and(|n| n.to_string() == s);
    match (kind, ext) {
        ("project", "o3dp") => pid(a) && counter(b) && time(c),
        ("timeline", "o3dt") => time(a) && pid(b) && counter(c),
        _ => false,
    }
}

fn workspace() -> io::Result<(PathBuf, File)> {
    let root =
        ssd::workspace().ok_or_else(|| io::Error::other("No writable recovery workspace"))?;
    delta::directory(&root.join("check"))?;
    let dir = File::open(&root)?;
    dir.try_lock().map_err(io::Error::from)?;
    Ok((root, dir))
}

fn remove(path: &Path) -> io::Result<u64> {
    let meta = path.symlink_metadata()?;
    if !meta.is_file() {
        return Err(io::Error::other("Not a regular recovery file"));
    }
    ssd::reclaim_persisted(meta.len(), || fs::remove_file(path))?;
    Ok(meta.len())
}

fn verified_block(project: &Path, path: &Path) -> io::Result<bool> {
    let Some(file) = delta::existing(path)? else {
        return Ok(false);
    };
    if !(1..=delta::BLOCK as u64).contains(&file.metadata()?.len()) {
        return Ok(false);
    }
    let mut digest = Sha256::new();
    io::copy(&mut file.take(delta::BLOCK as u64 + 1), &mut digest)?;
    Ok(delta::block_path(project, &digest.finalize()) == path)
}

fn live(project: &Path, dir: &File) -> io::Result<std::collections::HashSet<PathBuf>> {
    // Either temporary name can hold a crash-time manifest with other references.
    for suffix in ["pending", "rollback"] {
        if delta::existing(&project.with_added_extension(suffix))?.is_some() {
            return Err(io::Error::other("Unfinished recovery transaction"));
        }
    }
    delta::live_blocks(project, dir)
}

// Unlike recovery (which can salvage an intact prefix), retirement requires
// every O3DTLOG1 record including its tail to be complete and checksummed.
// Stream the envelope rather than reconstructing an entire scan in memory.
fn verify_journal(mut file: File) -> io::Result<()> {
    const HEADER_ONLY: u64 = 12 + 81 + 32;
    let invalid = || io::Error::other("Invalid timeline journal");
    let mut remaining = file.metadata()?.len();
    let mut first = true;
    loop {
        let mut prefix = [0; 12];
        file.read_exact(&mut prefix)?;
        let len = u32::from_le_bytes(prefix[8..].try_into().unwrap()) as u64;
        if !prefix.starts_with(b"O3DTLOG1")
            || !(HEADER_ONLY..=56_000_000).contains(&len)
            || (first && len == HEADER_ONLY)
            || len > remaining
        {
            return Err(invalid());
        }
        let mut digest = Sha256::new();
        digest.update(prefix);
        io::copy(&mut file.by_ref().take(len - 12 - 32), &mut digest)?;
        let mut expected = [0; 32];
        file.read_exact(&mut expected)?;
        if digest.finalize()[..] != expected {
            return Err(invalid());
        }
        remaining -= len;
        if remaining == 0 {
            return Ok(());
        }
        first = false;
    }
}

fn retire(path: &Path) -> io::Result<u64> {
    let (root, dir) = workspace()?;
    if path.parent() != Some(&root) || !managed(path) {
        return Err(io::Error::other("Not a managed recovery path"));
    }
    let Some(file) = delta::existing(path)? else {
        return Ok(0);
    };
    if path.extension().is_some_and(|s| s == "o3dt") {
        verify_journal(file)?;
        return remove(path);
    }
    drop(file);
    let mut blocks = live(path, &dir)?;
    for entry in fs::read_dir(root)? {
        let candidate = entry?.path();
        if candidate.with_extension("") == path
            && !blocks.contains(&candidate)
            && candidate.extension().is_some_and(|s| s.len() == 64)
            && verified_block(path, &candidate).unwrap_or(false)
        {
            blocks.insert(candidate);
        }
    }
    // Never leave a published manifest pointing to deleted blocks on a crash.
    let mut bytes = remove(path)?;
    dir.sync_all()?;
    for block in blocks {
        bytes += remove(&block)?;
    }
    Ok(bytes)
}

/// The caller must own the retired checkpoint and have stopped its writer.
pub(crate) fn retire_recovery(path: &Path) -> Result<u64, String> {
    retire(path).map_err(|e| e.to_string())
}

fn collect() -> io::Result<u64> {
    let (root, dir) = workspace()?;
    let mut groups = HashMap::<PathBuf, Vec<PathBuf>>::new();
    for entry in fs::read_dir(root)? {
        let path = entry?.path();
        let project = path.with_extension("");
        if project.extension().is_some_and(|s| s == "o3dp")
            && managed(&project)
            && path.extension().is_some_and(|s| s.len() == 64)
        {
            groups.entry(project).or_default().push(path);
        }
    }
    let mut bytes = 0;
    for (project, blocks) in groups {
        let Ok(current) = live(&project, &dir) else {
            continue;
        };
        for path in blocks {
            if !current.contains(&path) && verified_block(&project, &path).unwrap_or(false) {
                bytes += remove(&path)?;
            }
        }
    }
    Ok(bytes)
}

/// Reclaim only superseded blocks. Never retire a checkpoint or journal here.
pub fn clean_unused_recovery() -> Result<u64, String> {
    collect().map_err(|e| e.to_string())
}
