use scan_driver::usb::{UsbDeviceInfo, enumerate_usb_matching};
use std::{ffi::CString, fs, io, os::unix::{ffi::OsStrExt,fs::FileTypeExt},path::{Path,PathBuf}};

#[derive(Debug,PartialEq,Eq)]
pub(super) enum Access { Ok, Denied, Missing, Unknown }

pub(super) fn access(path: &Path, write: bool) -> Access {
    // Test the same rights as the driver, including ACLs and supplementary groups.
    // Opening a V4L2 or hidraw device just to check permissions can wake it up.
    let error = match fs::symlink_metadata(path) {
        Ok(m) if m.file_type().is_char_device() => {
            let Ok(name) = CString::new(path.as_os_str().as_bytes()) else {return Access::Unknown};
            let mode = if write { libc::R_OK | libc::W_OK } else { libc::R_OK };
            if unsafe { libc::access(name.as_ptr(), mode) } == 0 {return Access::Ok;}
            io::Error::last_os_error()
        }
        Ok(_) => return Access::Unknown,
        Err(e) => e,
    };
    match error.kind() {
        io::ErrorKind::PermissionDenied => Access::Denied,
        io::ErrorKind::NotFound => Access::Missing,
        _ => Access::Unknown,
    }
}

#[derive(Debug)]
pub(super) struct Node {
    pub name: &'static str,
    pub path: Option<PathBuf>,
    pub status: Access,
}
#[derive(Debug)]
pub(super) struct Report {
    pub port: String,
    pub nodes: Vec<Node>,
    pub control: String,
    pub runtime: String,
    pub delay: String,
}

pub(super) fn power_ok(control: &str, runtime: &str) -> bool {
    control == "on" && matches!(runtime, "active" | "unsupported")
}
impl Report {
    pub fn ready(&self) -> bool {
        self.nodes.iter().all(|n| n.status == Access::Ok) && power_ok(&self.control, &self.runtime)
    }
}

pub(super) fn inspect(d: &UsbDeviceInfo) -> Option<Report> {
    if (d.vid,d.pid) != (0x2bc5,0x06a8) {return None;}
    let mut nodes = Vec::new();
    let mut check = |name, path: Option<PathBuf>, write| {
        let status = path.as_deref().map_or(Access::Missing, |p| access(p,write));
        nodes.push(Node {name,path,status});
    };
    check("USB", (d.bus_num > 0 && d.dev_num > 0).then(|| PathBuf::from(format!("/dev/bus/usb/{:03}/{:03}",d.bus_num,d.dev_num))), true);
    for (name,interfaces) in [("Video IR1",[0,1]),("Video IR2",[2,3]),("Video RGB",[4,5])] {
        check(name,interfaces.into_iter().find_map(|i| d.video_for_interface(i)).map(|n| n.dev_path.clone()),true);
    }
    check("HIDRAW",d.hid_for_interface(6).map(|h|h.dev_path.clone()),false);
    let read = |key| fs::read_to_string(d.sysfs_dir.join("power").join(key)).map(|s|s.trim().to_owned()).unwrap_or_else(|_|"?".into());
    Some(Report {port:d.sysfs_dir.file_name().unwrap_or_default().to_string_lossy().into_owned(),nodes,
        control:read("control"),runtime:read("runtime_status"),delay:read("autosuspend_delay_ms")})
}

pub(super) fn scan() -> io::Result<Vec<Report>> {
    if !Path::new("/sys/bus/usb/devices").is_dir() {
        return Err(io::Error::other("/sys/bus/usb/devices"));
    }
    Ok(enumerate_usb_matching(|vid, pid| (vid, pid) == (0x2bc5, 0x06a8))?.iter().filter_map(inspect).collect())
}
