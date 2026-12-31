//! Standalone UVC webcams only. Never open a scanner node as a webcam:
//! Raptor RGB belongs to a guarded scanner session with its own illumination policy.
use crate::{
    ScannerRegistry, usb,
    v4l2::{CapturedFrame, FOURCC_MJPG, FOURCC_YUYV, V4l2Camera},
};
use std::{
    io,
    path::PathBuf,
    sync::atomic::{AtomicBool, Ordering},
    time::Instant,
};

#[derive(Clone, PartialEq, Eq)]
pub struct Webcam {
    name: String,
    node: PathBuf,
    usb_id: (u16, u16, u32, u32),
}

// Fail closed for unknown hardware. Logitech, Chicony, Sunplus, Realtek,
// Microdia, Bison, Quanta, IMC and Apple integrated USB cameras.
fn webcam_vendor(vid: u16) -> bool {
    matches!(
        vid,
        0x046d | 0x04f2 | 0x1bcf | 0x0bda | 0x0c45 | 0x5986 | 0x0408 | 0x13d3 | 0x05ac
    )
}
fn eligible(vid: u16, name: &str) -> bool {
    let name = name.to_ascii_lowercase();
    webcam_vendor(vid)
        && ["webcam", "camera", "facetime", "web cam"]
            .iter()
            .any(|key| name.contains(key))
        && ![
            "raptor",
            "scan",
            "orbbec",
            "creality",
            "depth",
            "infrared",
            "ir camera",
            "ir cam",
            "(ir)",
        ]
        .iter()
        .any(|key| name.contains(key))
}

pub fn list() -> io::Result<Vec<Webcam>> {
    let registry = ScannerRegistry::with_builtin_drivers();
    let devices = usb::enumerate_usb_matching(|vid, pid| {
        webcam_vendor(vid)
            && !registry
                .drivers()
                .iter()
                .any(|driver| driver.accepts_usb_id(vid, pid))
    })?;
    let mut cameras = Vec::new();
    for dev in devices {
        for node in dev.video_nodes {
            if eligible(dev.vid, &format!("{} {}", dev.product, node.name)) {
                cameras.push(Webcam {
                    name: if node.name.is_empty() {
                        dev.product.clone()
                    } else {
                        node.name
                    },
                    node: node.dev_path,
                    usb_id: (dev.vid, dev.pid, dev.bus_num, dev.dev_num),
                });
            }
        }
    }
    Ok(cameras)
}
impl Webcam {
    pub fn label(&self) -> String {
        format!("{} ({})", self.name, self.node.display())
    }
    pub fn read_until(
        &self,
        stop: &AtomicBool,
        deadline: Instant,
        mut accept: impl FnMut(&CapturedFrame) -> bool,
    ) -> io::Result<()> {
        let check = || {
            if stop.load(Ordering::Relaxed) || Instant::now() >= deadline {
                return Err(io::ErrorKind::TimedOut.into());
            }
            if !list()?.contains(self) {
                return Err(io::ErrorKind::NotFound.into());
            }
            Ok::<_, io::Error>(())
        };
        check()?;
        let camera = V4l2Camera::open_streaming(&self.node)?;
        // A /dev/videoN can be reused between enumeration and open. Check the
        // selected USB address again before any format change or STREAMON.
        check()?;
        let format = camera
            .set_format(1280, 720, FOURCC_MJPG)
            .or_else(|_| camera.set_format(1280, 720, FOURCC_YUYV))?;
        if !matches!(format.pixelformat, FOURCC_MJPG | FOURCC_YUYV)
            || format.width > 1920
            || format.height > 1200
        {
            return Err(io::ErrorKind::Unsupported.into());
        }
        camera.stream_recycling(stop, |frame| {
            if Instant::now() >= deadline || accept(frame) {
                stop.store(true, Ordering::Relaxed);
            }
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn only_known_webcam_sources() {
        assert!(eligible(0x046d, "HD Pro Webcam C920"));
        assert!(eligible(0x04f2, "Integrated Camera"));
        assert!(!eligible(crate::RAPTOR_VID, "USB Camera"));
        assert!(!eligible(0xffff, "USB Webcam"));
        assert!(!eligible(0x046d, "IR Camera"));
        assert!(!eligible(0x046d, "Raptor RGB Camera"));
    }
}
