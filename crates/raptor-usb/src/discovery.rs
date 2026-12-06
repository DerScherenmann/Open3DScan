//! Sysfs-based auto-discovery of the Creality CR-Scan Raptor (`2bc5:06a8`).
//!
//! Maps the connected scanner's USB interfaces to their exact Linux `/dev/video*`
//! capture nodes (IR1, IR2, RGB) and `/dev/hidraw*` IMU node without hardcoding indices.

use std::fs;
use std::io;
use std::path::{Path, PathBuf};

use crate::{RAPTOR_PID, RAPTOR_VID};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CameraRole {
    /// Interface 0/1: Stereo IR Camera 1 + Primary Orbbec Control XU (Unit 4).
    Ir1,
    /// Interface 2/3: Stereo IR Camera 2 + ORBB XU #1 (Unit 8).
    Ir2,
    /// Interface 4/5: RGB Texture Camera + ORBB XU #2 (Unit 12).
    Rgb,
}

impl CameraRole {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Ir1 => "ir1",
            Self::Ir2 => "ir2",
            Self::Rgb => "rgb",
        }
    }

    pub fn xu_unit_id(self) -> u8 {
        match self {
            Self::Ir1 => 4,
            Self::Ir2 => 8,
            Self::Rgb => 12,
        }
    }
}

#[derive(Debug, Clone)]
pub struct CameraNode {
    pub role: CameraRole,
    pub dev_path: PathBuf,
    pub interface_num: u8,
    pub name: String,
}

#[derive(Debug, Clone)]
pub struct RaptorDevice {
    pub usb_sysfs_dir: PathBuf,
    pub bus_num: u32,
    pub dev_num: u32,
    pub speed_mbps: String,
    pub manufacturer: String,
    pub product: String,
    pub cameras: Vec<CameraNode>,
    pub hidraw_path: Option<PathBuf>,
}

impl RaptorDevice {
    pub fn camera(&self, role: CameraRole) -> Option<&CameraNode> {
        self.cameras.iter().find(|c| c.role == role)
    }
}

fn read_trimmed(path: &Path) -> Option<String> {
    fs::read_to_string(path).ok().map(|s| s.trim().to_string())
}

fn parse_hex_u16(path: &Path) -> Option<u16> {
    u16::from_str_radix(&read_trimmed(path)?, 16).ok()
}

/// Discover all connected Creality CR-Scan Raptor scanners via `/sys/bus/usb/devices`.
pub fn discover() -> io::Result<Vec<RaptorDevice>> {
    let mut found = Vec::new();
    let usb_root = Path::new("/sys/bus/usb/devices");
    if !usb_root.exists() {
        return Ok(found);
    }

    for entry in fs::read_dir(usb_root)? {
        let entry = entry?;
        let dir = entry.path();
        let vid = match parse_hex_u16(&dir.join("idVendor")) {
            Some(v) => v,
            None => continue,
        };
        let pid = match parse_hex_u16(&dir.join("idProduct")) {
            Some(p) => p,
            None => continue,
        };
        if vid != RAPTOR_VID || pid != RAPTOR_PID {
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

        let dev_prefix = dir
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("")
            .to_string();

        let mut cameras = Vec::new();
        let mut hidraw_path = None;

        // Enumerate child interface directories like `<bus>-<port>:1.<iface>`
        if let Ok(children) = fs::read_dir(&dir) {
            for child in children.flatten() {
                let cpath = child.path();
                let cname = child.file_name();
                let cname_str = cname.to_string_lossy();
                if !cname_str.starts_with(&format!("{dev_prefix}:")) {
                    continue;
                }
                let iface_num = match parse_hex_u16(&cpath.join("bInterfaceNumber")) {
                    Some(n) => n as u8,
                    None => continue,
                };

                // Check for video4linux capture node (index == 0 is capture, index == 1 is metadata)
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
                        let role = match iface_num {
                            0 | 1 => CameraRole::Ir1,
                            2 | 3 => CameraRole::Ir2,
                            4 | 5 => CameraRole::Rgb,
                            _ => continue,
                        };
                        let node_name = vn.file_name().to_string_lossy().to_string();
                        let name = read_trimmed(&vpath.join("name")).unwrap_or_default();
                        cameras.push(CameraNode {
                            role,
                            dev_path: PathBuf::from("/dev").join(node_name),
                            interface_num: iface_num,
                            name,
                        });
                    }
                }

                // Check for HIDRAW node under Interface 6 (IMU / buttons)
                if iface_num == 6
                    && let Some(hr) = find_hidraw_under(&cpath)
                {
                    hidraw_path = Some(hr);
                }
            }
        }

        cameras.sort_by_key(|c| c.interface_num);

        found.push(RaptorDevice {
            usb_sysfs_dir: dir,
            bus_num,
            dev_num,
            speed_mbps,
            manufacturer,
            product,
            cameras,
            hidraw_path,
        });
    }

    Ok(found)
}

fn find_hidraw_under(iface_dir: &Path) -> Option<PathBuf> {
    // Sysfs layout: <iface>/0003:2BC5:06A8.XXXX/hidraw/hidrawN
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
