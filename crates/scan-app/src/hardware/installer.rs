use std::{fs, os::unix::fs::MetadataExt, path::Path, process::{Command, Stdio}};

const HELPER: &str = "/usr/libexec/open3dscan-setup";
const POLICY: &str = "/usr/share/polkit-1/actions/org.open3dscan.setup.policy";
const PKEXEC: &str = "/usr/bin/pkexec";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Outcome {
    Recheck, Cancelled, Denied, Conflict, ReloadFailed, Failed,
    #[cfg(bundled_setup)]
    PackageOpened,
    #[cfg(bundled_setup)]
    Reboot,
}

pub(super) fn result_code(code: Option<i32>) -> Outcome {
    match code {
        Some(0) => Outcome::Recheck,
        Some(4) => Outcome::Conflict,
        Some(5) => Outcome::ReloadFailed,
        Some(126) => Outcome::Cancelled,
        Some(127) => Outcome::Denied,
        _ => Outcome::Failed,
    }
}

// Never use PATH, the working directory or a helper beside a portable executable.
fn trusted(path: &str, executable: bool) -> bool {
    let file = Path::new(path);
    file.ancestors().all(|p| fs::symlink_metadata(p).is_ok_and(|m| {
        m.uid() == 0 && m.mode() & 0o022 == 0 && if p == file {
            m.is_file() && (!executable || m.mode() & 0o111 != 0)
        } else { m.is_dir() }
    }))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Action { Install, Package, Atomic, RebootRequired, StatusUnknown, Missing, NoPolkit, Container }

pub(super) fn platform_action() -> Action {
    if ["/run/.containerenv", "/.dockerenv", "/.flatpak-info", "/run/systemd/container"].iter().any(|p| Path::new(p).exists()) {
        return Action::Container;
    }
    if trusted(HELPER,true) && trusted(POLICY,false) {
        return if trusted(PKEXEC,true) { Action::Install } else { Action::NoPolkit };
    }
    if Path::new("/run/ostree-booted").exists() && trusted("/usr/bin/rpm-ostree",true) {return Action::Atomic;}
    if cfg!(bundled_setup) {
        if trusted("/usr/bin/xdg-open",true) {return Action::Package;}
    }
    Action::Missing
}

// Only the next deployment counts. A rollback containing our package must
// not prevent a new installation. Exit 77 specifically means pending boot.
pub(super) fn deployment_action(code: Option<i32>, stdout: &[u8]) -> Action {
    match code {
        Some(0) => Action::Atomic,
        Some(77) => {
            let Ok(packages) = serde_json::from_slice::<Vec<String>>(stdout) else {
                return Action::StatusUnknown;
            };
            if packages.iter().any(|nevra| nevra.rsplitn(3, '-').nth(2) == Some("open3dscan-setup")) {
                Action::RebootRequired
            } else {
                Action::Atomic
            }
        }
        _ => Action::StatusUnknown,
    }
}

pub(super) fn action() -> Action {
    let platform = platform_action();
    if platform != Action::Atomic { return platform; }
    let Ok(output) = Command::new("/usr/bin/rpm-ostree")
        .args(["status", "--pending-exit-77", "--jsonpath=$.deployments[0].requested-local-packages[*]"])
        .stdin(Stdio::null()).output() else { return Action::StatusUnknown };
    match deployment_action(output.status.code(), &output.stdout) {
        Action::Atomic if !cfg!(bundled_setup) => Action::Missing,
        next => next,
    }
}

pub(super) fn run(request: Action) -> Outcome {
    if request != action() { return Outcome::Failed; }
    match request {
        Action::Install => {
            let code = Command::new(PKEXEC).args(["--disable-internal-agent", HELPER])
                .stdin(Stdio::null()).current_dir("/").status().ok().and_then(|s|s.code());
            result_code(code)
        }
        #[cfg(bundled_setup)]
        Action::Package | Action::Atomic => open_package(request).unwrap_or(Outcome::Failed),
        _ => Outcome::Failed,
    }
}

#[cfg(bundled_setup)]
fn open_package(request: Action) -> std::io::Result<Outcome> {
    use std::{io::Write, os::unix::fs::{DirBuilderExt, OpenOptionsExt}};
    // Both packages are compiled into the release. Package management runs as
    // the desktop user and handles its own authorization, never under pkexec.
    let atomic = request == Action::Atomic;
    let (name, bytes): (&str, &[u8]) = if !atomic && Path::new("/etc/debian_version").is_file() {
        ("open3dscan-setup.deb",include_bytes!(concat!(env!("ODS_PACKAGE_DIR"),"/setup.deb")))
    } else {
        ("open3dscan-setup.rpm",include_bytes!(concat!(env!("ODS_PACKAGE_DIR"),"/setup.rpm")))
    };
    let uid = unsafe { libc::getuid() };
    let runtime = std::path::PathBuf::from(format!("/run/user/{uid}"));
    let m = fs::symlink_metadata(&runtime)?;
    if !m.is_dir() || m.uid()!=uid || m.mode() & 0o077 != 0 {return Ok(Outcome::Failed);}
    let dir = runtime.join(format!("open3dscan-{}-{}",std::process::id(),std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap_or_default().as_nanos()));
    fs::DirBuilder::new().mode(0o700).create(&dir)?;
    let path = dir.join(name);
    let mut file = fs::OpenOptions::new().mode(0o600).create_new(true).write(true).open(&path)?;
    file.write_all(bytes)?;
    file.sync_all()?;
    drop(file);
    if atomic {
        let status = Command::new("/usr/bin/rpm-ostree").args(["install","--idempotent","-y"]).arg(&path).stdin(Stdio::null()).status();
        let _ = fs::remove_file(path);
        let _ = fs::remove_dir(dir);
        if !status?.success() {return Ok(Outcome::Failed);}
        return Ok(match action() {
            Action::RebootRequired => Outcome::Reboot,
            Action::Install => Outcome::PackageOpened,
            _ => Outcome::Failed,
        });
    }
    // The graphical package manager may open asynchronously. Keep its file
    // in the private runtime directory until logout, not a shared /tmp path.
    let status = Command::new("/usr/bin/xdg-open").arg(path).stdin(Stdio::null()).status()?;
    Ok(if status.success() { Outcome::PackageOpened } else { Outcome::Failed })
}
