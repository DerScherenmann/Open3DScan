//! Immutable per-device snapshots. Only `active` is replaced; no legacy driver fallback.
use super::{SavedCalibrationOverride, valid_label};
use std::{
    fs,
    io::{self, Read, Write},
    path::{Path, PathBuf},
    time::{SystemTime, UNIX_EPOCH},
};

fn encode(s: &str) -> String {
    s.as_bytes().iter().map(|b| format!("{b:02x}")).collect()
}

fn directory(driver: &str, scanner: &str) -> Result<PathBuf, String> {
    if !valid_label(driver) || !valid_label(scanner) {
        return Err("Missing driver or scanner ID".into());
    }
    if scanner.starts_with("usb:") {
        let serial = scanner.splitn(4, ':').nth(3).unwrap_or_default();
        if !valid_label(serial) || (serial.starts_with("bus") && serial.contains(":dev")) {
            return Err("CBR1 requires a stable scanner serial number".into());
        }
    }
    let root = std::env::var_os("XDG_CONFIG_HOME")
        .map(PathBuf::from)
        .filter(|p| p.is_absolute())
        .map(|p| p.join("open3dscan/calibrations"))
        .or_else(super::default_calibration_dir)
        .ok_or("No calibration config directory")?;
    Ok(root.join("cbr1").join(encode(driver)).join(encode(scanner)))
}

fn check_id(id: &str) -> Result<(), String> {
    if id.len() != 16
        || !id
            .bytes()
            .all(|b| b.is_ascii_hexdigit() && !b.is_ascii_uppercase())
    {
        return Err("Invalid CBR1 version ID".into());
    }
    Ok(())
}
fn read_version(
    dir: &Path,
    driver: &str,
    scanner: &str,
    id: &str,
) -> Result<SavedCalibrationOverride, String> {
    check_id(id)?;
    let raw = read_cal_file(&dir.join(format!("{id}.cal")))?;
    decode_version(&raw, driver, scanner, id)
}

fn decode_version(
    raw: &str,
    driver: &str,
    scanner: &str,
    id: &str,
) -> Result<SavedCalibrationOverride, String> {
    let text = raw
        .strip_prefix(&format!("# CBR1 {id} {}\n", encode(scanner)))
        .ok_or("CBR1 scanner or version mismatch")?;
    let ov = SavedCalibrationOverride::from_text(text)?;
    if ov.driver_id != driver {
        return Err("CBR1 driver mismatch".into());
    }
    Ok(ov)
}

fn read_cal_file(path: &Path) -> Result<String, String> {
    const LIMIT: u64 = 64 * 1024;
    let error = |e| format!("{}: {e}", path.display());
    let meta = fs::metadata(path).map_err(error)?;
    if !meta.is_file() || meta.len() > LIMIT {
        return Err("Expected a regular CBR1 file (at most 64 KiB)".into());
    }
    let mut raw = String::new();
    fs::File::open(path)
        .map_err(error)?
        .take(LIMIT + 1)
        .read_to_string(&mut raw)
        .map_err(error)?;
    if raw.len() as u64 > LIMIT {
        return Err("CBR1 file exceeds 64 KiB".into());
    }
    Ok(raw)
}

/// Copy a validated, scanner-bound snapshot without overwriting an existing file.
pub fn export_version(driver: &str, scanner: &str, id: &str, path: &Path) -> Result<(), String> {
    check_id(id)?;
    let raw = read_cal_file(&directory(driver, scanner)?.join(format!("{id}.cal")))?;
    decode_version(&raw, driver, scanner, id)?;
    // FAT/exFAT USB media do not support the store's hard-link publication.
    let mut out = fs::File::create_new(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let result = out.write_all(raw.as_bytes()).and_then(|_| out.sync_all());
    drop(out);
    if let Err(e) = result {
        let _ = fs::remove_file(path);
        return Err(format!("{}: {e}", path.display()));
    }
    Ok(())
}

/// Restore the same snapshot ID for the same scanner. Never change its active pointer.
pub fn import_version(driver: &str, scanner: &str, path: &Path) -> Result<String, String> {
    let dir = directory(driver, scanner)?;
    let raw = read_cal_file(path)?;
    let id = raw
        .strip_prefix("# CBR1 ")
        .and_then(|s| s.split_once(' '))
        .map(|(id, _)| id)
        .ok_or("Not a versioned CBR1 calibration file")?;
    check_id(id)?;
    decode_version(&raw, driver, scanner, id)?;
    let dest = dir.join(format!("{id}.cal"));
    match publish(&dest, &raw, false) {
        Ok(()) => Ok(id.into()),
        Err(e) if e.kind() == io::ErrorKind::AlreadyExists => {
            if read_cal_file(&dest)? == raw {
                Ok(id.into())
            } else {
                Err("CBR1 version ID already exists with different content".into())
            }
        }
        Err(e) => Err(e.to_string()),
    }
}
fn active(dir: &Path) -> Result<Option<String>, String> {
    match fs::read_to_string(dir.join("active")) {
        Ok(id) if id == "factory" => Ok(None),
        Ok(id) => {
            check_id(&id)?;
            Ok(Some(id))
        }
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(e.to_string()),
    }
}
/// Read the pointer once and validate its exact snapshot before applying it.
pub fn selected_override(
    driver: &str,
    scanner: &str,
) -> Result<Option<(String, SavedCalibrationOverride)>, String> {
    let dir = directory(driver, scanner)?;
    let Some(id) = active(&dir)? else {
        return Ok(None);
    };
    let mut ov = read_version(&dir, driver, scanner, &id)?;
    ov.active = true;
    Ok(Some((id, ov)))
}
pub fn selected_version(driver: &str, scanner: &str) -> Result<Option<String>, String> {
    Ok(selected_override(driver, scanner)?.map(|(id, _)| id))
}
/// Newest first. `active` reflects the pointer, not a stale field in a snapshot.
pub fn list_versions(
    driver: &str,
    scanner: &str,
) -> Result<Vec<(String, SavedCalibrationOverride)>, String> {
    let dir = directory(driver, scanner)?;
    let selected = active(&dir)?;
    let entries = match fs::read_dir(&dir) {
        Ok(it) => it,
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(vec![]),
        Err(e) => return Err(e.to_string()),
    };
    let mut out = vec![];
    for entry in entries {
        let name = entry.map_err(|e| e.to_string())?.file_name();
        let Some(id) = name.to_str().and_then(|n| n.strip_suffix(".cal")) else {
            continue;
        };
        let mut ov = read_version(&dir, driver, scanner, id)?;
        ov.active = selected.as_deref() == Some(id);
        out.push((id.to_owned(), ov));
    }
    out.sort_unstable_by(|a, b| b.0.cmp(&a.0));
    Ok(out)
}

// A private temporary inode avoids sharing a writer across threads/processes.
fn publish(path: &Path, data: &str, replace: bool) -> io::Result<()> {
    use std::sync::atomic::{AtomicU64, Ordering};
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let dir = path.parent().unwrap();
    fs::create_dir_all(dir)?;
    let (tmp, mut file) = loop {
        let tmp = dir.join(format!(
            ".tmp-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        match fs::File::create_new(&tmp) {
            Ok(f) => break (tmp, f),
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(e),
        }
    };
    let result = (|| {
        file.write_all(data.as_bytes())?;
        file.sync_all()?;
        if replace {
            fs::rename(&tmp, path)
        } else {
            fs::hard_link(&tmp, path)
        }
    })();
    if !replace || result.is_err() {
        let _ = fs::remove_file(tmp);
    }
    result
}
/// `None` selects factory even if the old pointer is corrupt.
pub fn select_version(driver: &str, scanner: &str, id: Option<&str>) -> Result<(), String> {
    let dir = directory(driver, scanner)?;
    if let Some(id) = id {
        read_version(&dir, driver, scanner, id)?;
    }
    publish(&dir.join("active"), id.unwrap_or("factory"), true).map_err(|e| e.to_string())
}
/// Publish without replacement, then atomically switch this scanner's selection.
pub fn save_version(scanner: &str, ov: &SavedCalibrationOverride) -> Result<PathBuf, String> {
    ov.validate()?;
    let dir = directory(&ov.driver_id, scanner)?;
    let text = ov.to_text();
    SavedCalibrationOverride::from_text(&text)?;
    let mut stamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(|e| e.to_string())?
        .as_nanos();
    loop {
        let id = format!("{stamp:016x}");
        check_id(&id)?;
        let path = dir.join(format!("{id}.cal"));
        let data = format!("# CBR1 {id} {}\n{text}", encode(scanner));
        match publish(&path, &data, false) {
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists => stamp += 1,
            Err(e) => return Err(e.to_string()),
            Ok(()) => {
                select_version(&ov.driver_id, scanner, Some(&id))?;
                return Ok(path);
            }
        }
    }
}
