//! Generic Linux sysfs USB device enumeration for multi-scanner discovery.
//!
//! Discovers connected USB devices along with their child `/dev/video*` capture nodes
//! (index 0 only, excluding metadata nodes) and `/dev/hidraw*` nodes without hardcoding
//! any vendor or product IDs.

use std::fs;
use std::io;
use std::path::{Path, PathBuf};

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UsbVideoNode {
    pub interface_num: u8,
    pub dev_path: PathBuf,
    pub name: String,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UsbHidNode {
    pub interface_num: u8,
    pub dev_path: PathBuf,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UsbDeviceInfo {
    pub vid: u16,
    pub pid: u16,
    pub bus_num: u32,
    pub dev_num: u32,
    pub speed_mbps: String,
    pub manufacturer: String,
    pub product: String,
    pub serial: Option<String>,
    pub sysfs_dir: PathBuf,
    pub video_nodes: Vec<UsbVideoNode>,
    pub hid_nodes: Vec<UsbHidNode>,
}

impl UsbDeviceInfo {
    /// Stable identifier for this USB device instance.
    pub fn stable_id(&self) -> String {
        if let Some(serial) = &self.serial
            && !serial.is_empty()
        {
            return format!("usb:{:04x}:{:04x}:{}", self.vid, self.pid, serial);
        }
        format!(
            "usb:{:04x}:{:04x}:bus{:03}:dev{:03}",
            self.vid, self.pid, self.bus_num, self.dev_num
        )
    }

    pub fn video_for_interface(&self, interface_num: u8) -> Option<&UsbVideoNode> {
        self.video_nodes
            .iter()
            .find(|v| v.interface_num == interface_num)
    }

    pub fn hid_for_interface(&self, interface_num: u8) -> Option<&UsbHidNode> {
        self.hid_nodes
            .iter()
            .find(|h| h.interface_num == interface_num)
    }
}

fn read_trimmed(path: &Path) -> Option<String> {
    fs::read_to_string(path).ok().map(|s| s.trim().to_string())
}

fn parse_hex_u16(path: &Path) -> Option<u16> {
    u16::from_str_radix(&read_trimmed(path)?, 16).ok()
}

/// Enumerate all USB devices exposed under `/sys/bus/usb/devices` that have valid VID/PID.
pub fn enumerate_usb_devices() -> io::Result<Vec<UsbDeviceInfo>> {
    enumerate_usb_matching(|_, _| true)
}

/// Avoid blocking on string descriptors of unrelated devices during hotplug.
pub fn enumerate_usb_matching(accept: impl Fn(u16, u16) -> bool) -> io::Result<Vec<UsbDeviceInfo>> {
    enumerate_matching_at(Path::new("/sys/bus/usb/devices"), accept)
}

pub(crate) fn enumerate_matching_at(
    usb_root: &Path,
    accept: impl Fn(u16, u16) -> bool,
) -> io::Result<Vec<UsbDeviceInfo>> {
    let mut found = Vec::new();
    if !usb_root.exists() {
        return Ok(found);
    }

    for entry in fs::read_dir(usb_root)? {
        let entry = entry?;
        let dir = entry.path();
        let Some(vid) = parse_hex_u16(&dir.join("idVendor")) else {
            continue;
        };
        let Some(pid) = parse_hex_u16(&dir.join("idProduct")) else {
            continue;
        };

        if !accept(vid, pid) {
            continue;
        }
        let bus_num = read_trimmed(&dir.join("busnum"))
            .and_then(|s| s.parse::<u32>().ok())
            .unwrap_or(0);
        let dev_num = read_trimmed(&dir.join("devnum"))
            .and_then(|s| s.parse::<u32>().ok())
            .unwrap_or(0);
        let speed_mbps = read_trimmed(&dir.join("speed")).unwrap_or_else(|| "unknown".into());
        let manufacturer = read_trimmed(&dir.join("manufacturer")).unwrap_or_default();
        let product = read_trimmed(&dir.join("product")).unwrap_or_default();
        let serial = read_trimmed(&dir.join("serial")).filter(|s| !s.is_empty());

        let dev_prefix = dir
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("")
            .to_string();

        let mut video_nodes = Vec::new();
        let mut hid_nodes = Vec::new();

        if let Ok(children) = fs::read_dir(&dir) {
            for child in children.flatten() {
                let cpath = child.path();
                let cname = child.file_name();
                let cname_str = cname.to_string_lossy();
                if !cname_str.starts_with(&format!("{dev_prefix}:")) {
                    continue;
                }
                let Some(iface_num) = parse_hex_u16(&cpath.join("bInterfaceNumber")) else {
                    continue;
                };
                let iface_num = iface_num as u8;

                // Video4Linux capture node (index == 0 is capture, index == 1 is metadata)
                let v4l_dir = cpath.join("video4linux");
                if v4l_dir.is_dir()
                    && let Ok(vnodes) = fs::read_dir(&v4l_dir)
                {
                    for vn in vnodes.flatten() {
                        let vpath = vn.path();
                        let index = read_trimmed(&vpath.join("index"))
                            .and_then(|s| s.parse::<u32>().ok())
                            .unwrap_or(99);
                        if index != 0 {
                            continue;
                        }
                        let node_name = vn.file_name().to_string_lossy().to_string();
                        let name = read_trimmed(&vpath.join("name")).unwrap_or_default();
                        video_nodes.push(UsbVideoNode {
                            interface_num: iface_num,
                            dev_path: PathBuf::from("/dev").join(node_name),
                            name,
                        });
                    }
                }

                // HIDRAW node under this interface
                if let Some(hr) = find_hidraw_under(&cpath) {
                    hid_nodes.push(UsbHidNode {
                        interface_num: iface_num,
                        dev_path: hr,
                    });
                }
            }
        }

        video_nodes.sort_by_key(|v| v.interface_num);
        hid_nodes.sort_by_key(|h| h.interface_num);

        found.push(UsbDeviceInfo {
            vid,
            pid,
            bus_num,
            dev_num,
            speed_mbps,
            manufacturer,
            product,
            serial,
            sysfs_dir: dir,
            video_nodes,
            hid_nodes,
        });
    }

    found.sort_by_key(|d| (d.bus_num, d.dev_num));
    Ok(found)
}

fn find_hidraw_under(iface_dir: &Path) -> Option<PathBuf> {
    for entry in fs::read_dir(iface_dir).ok()?.flatten() {
        let hidraw_dir = entry.path().join("hidraw");
        if hidraw_dir.is_dir()
            && let Ok(nodes) = fs::read_dir(&hidraw_dir)
        {
            for n in nodes.flatten() {
                let name = n.file_name().to_string_lossy().to_string();
                if name.starts_with("hidraw") {
                    return Some(PathBuf::from("/dev").join(name));
                }
            }
        }
    }
    None
}
