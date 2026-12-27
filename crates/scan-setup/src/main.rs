//! Polkit entry point: no arguments, stdin, caller paths or configurable commands.
use std::{fs, io::{self, Write}, os::unix::fs::{MetadataExt, OpenOptionsExt, PermissionsExt}, path::Path, process::{Command, ExitCode}};

const NAME: &str = "70-open3dscan-raptor.rules";
const LEGACY: &str = "99-creality-raptor.rules";
const OLD: &str = include_str!("previous-rule.txt");
const RULE: &str = include_str!("../../../tools/udev/70-open3dscan-raptor.rules");

fn known(path: &Path, content: &str) -> io::Result<bool> {
    let m = match fs::symlink_metadata(path) {
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(false),
        other => other?,
    };
    if !m.is_file() || m.nlink() != 1 || m.mode() & 0o022 != 0
        || m.uid() != unsafe { libc::geteuid() } || m.len() != content.len() as u64
        || fs::read(path)? != content.as_bytes()
    {
        return Err(io::Error::new(io::ErrorKind::AlreadyExists, "foreign or unsafe rule"));
    }
    Ok(true)
}

fn install(dir: &Path) -> io::Result<()> {
    let legacy = dir.join(LEGACY);
    let migrate = known(&legacy, OLD)?;
    let target = dir.join(NAME);
    if !known(&target, RULE)? {
        let tmp = dir.join(format!(".open3dscan-{}.tmp", std::process::id()));
        let mut file = fs::OpenOptions::new().create_new(true).write(true).mode(0o600).open(&tmp)?;
        let publish = (|| {
            file.write_all(RULE.as_bytes())?;
            file.set_permissions(fs::Permissions::from_mode(0o644))?;
            file.sync_all()?;
            // Same filesystem, atomic publication that cannot replace another rule.
            fs::hard_link(&tmp, &target)
        })();
        fs::remove_file(tmp)?;
        publish?;
    }
    if !known(&target, RULE)? { return Err(io::Error::other("rule not installed")); }
    if migrate { fs::remove_file(legacy)?; }
    fs::File::open(dir)?.sync_all()
}

fn main() -> ExitCode {
    if std::env::args_os().count() != 1 || unsafe { libc::geteuid() } != 0 {
        return ExitCode::from(2);
    }
    let dir = Path::new("/etc/udev/rules.d");
    for parent in dir.ancestors() {
        if !fs::symlink_metadata(parent).is_ok_and(|m| m.is_dir() && m.uid() == 0 && m.mode() & 0o022 == 0) {
            return ExitCode::from(3);
        }
    }
    if let Err(e) = install(dir) {
        return ExitCode::from(if e.kind() == io::ErrorKind::AlreadyExists { 4 } else { 3 });
    }
    let Some(udevadm) = ["/usr/bin/udevadm", "/usr/sbin/udevadm", "/sbin/udevadm"]
        .into_iter().find(|p| Path::new(p).is_file()) else { return ExitCode::from(5) };
    // Reload only. Never retrigger unrelated devices or reset active scanners.
    if Command::new(udevadm).env_clear().current_dir("/").args(["control", "--reload-rules"])
        .status().is_ok_and(|s| s.success()) { ExitCode::SUCCESS } else { ExitCode::from(5) }
}

#[cfg(test)]
mod tests;
