//! Linux UVC Extension Unit (`UVCIOC_CTRL_QUERY`) interface for Orbbec/Raptor controls.
//!
//! Uses standard `uvcvideo` ioctls on the open `/dev/video*` descriptor so the kernel
//! video driver stays attached and non-root users can query/control XU properties.

use std::fs::{File, OpenOptions};
use std::io;
use std::os::fd::AsRawFd;
use std::path::Path;

/// `_IOWR('u', 0x21, struct uvc_xu_control_query)` on x86_64 Linux.
const UVCIOC_CTRL_QUERY: libc_ulong = 0xc010_7521;

#[allow(non_camel_case_types)]
type libc_ulong = u64;

// UVC 1.1 video class-specific request codes (linux/usb/video.h)
pub const UVC_SET_CUR: u8 = 0x01;
pub const UVC_GET_CUR: u8 = 0x81;
pub const UVC_GET_MIN: u8 = 0x82;
pub const UVC_GET_MAX: u8 = 0x83;
pub const UVC_GET_RES: u8 = 0x84;
pub const UVC_GET_LEN: u8 = 0x85;
pub const UVC_GET_INFO: u8 = 0x86;
pub const UVC_GET_DEF: u8 = 0x87;

#[repr(C)]
struct UvcXuControlQuery {
    unit: u8,
    selector: u8,
    query: u8,
    size: u16,
    data: *mut u8,
}

unsafe extern "C" {
    fn ioctl(fd: i32, request: libc_ulong, ...) -> i32;
}

/// Decoded UVC `GET_INFO` capability bitmask.
#[derive(Debug, Clone, Copy)]
pub struct XuControlInfo {
    pub raw: u8,
}

impl XuControlInfo {
    pub fn supports_get(self) -> bool {
        (self.raw & 0x01) != 0
    }
    pub fn supports_set(self) -> bool {
        (self.raw & 0x02) != 0
    }
    pub fn auto_update(self) -> bool {
        (self.raw & 0x08) != 0
    }
    pub fn async_ctrl(self) -> bool {
        (self.raw & 0x10) != 0
    }
}

#[derive(Debug, Clone)]
pub struct XuSelectorProbe {
    pub unit: u8,
    pub selector: u8,
    pub info: XuControlInfo,
    pub length: u16,
    pub cur_sample: Option<Vec<u8>>,
}

pub struct XuHandle {
    file: File,
}

impl XuHandle {
    /// Linux sysfs `dev` format, from fstat on the open FD, not the mutable path.
    pub(crate) fn device_number(&self) -> io::Result<String> {
        use std::os::unix::fs::{FileTypeExt, MetadataExt};
        let metadata = self.file.metadata()?;
        if !metadata.file_type().is_char_device() {
            return Err(io::Error::other("Expected a video character device"));
        }
        let dev = metadata.rdev();
        // Linux dev_t: low 8 minor bits, 12 major bits, remaining minor/major bits.
        let major = ((dev >> 8) & 0xfff) | ((dev >> 32) & 0xffff_f000);
        let minor = (dev & 0xff) | ((dev >> 12) & 0xffff_ff00);
        Ok(format!("{major}:{minor}"))
    }

    pub fn open(video_dev: &Path) -> io::Result<Self> {
        let file = OpenOptions::new().read(true).write(true).open(video_dev)?;
        Ok(Self { file })
    }

    fn query_raw(&self, unit: u8, selector: u8, query: u8, buf: &mut [u8]) -> io::Result<()> {
        let mut req = UvcXuControlQuery {
            unit,
            selector,
            query,
            size: buf.len() as u16,
            data: buf.as_mut_ptr(),
        };
        let ret = unsafe { ioctl(self.file.as_raw_fd(), UVCIOC_CTRL_QUERY, &mut req) };
        if ret < 0 {
            Err(io::Error::last_os_error())
        } else {
            Ok(())
        }
    }

    /// Read-only: query control capability flags (`UVC_GET_INFO`).
    pub fn get_info(&self, unit: u8, selector: u8) -> io::Result<XuControlInfo> {
        let mut buf = [0u8; 1];
        self.query_raw(unit, selector, UVC_GET_INFO, &mut buf)?;
        Ok(XuControlInfo { raw: buf[0] })
    }

    /// Read-only: query control payload byte length (`UVC_GET_LEN`).
    pub fn get_len(&self, unit: u8, selector: u8) -> io::Result<u16> {
        let mut buf = [0u8; 2];
        self.query_raw(unit, selector, UVC_GET_LEN, &mut buf)?;
        Ok(u16::from_le_bytes(buf))
    }

    /// Read-only: read current control value (`UVC_GET_CUR`).
    pub fn get_cur(&self, unit: u8, selector: u8, len: u16) -> io::Result<Vec<u8>> {
        let mut buf = vec![0u8; len as usize];
        self.query_raw(unit, selector, UVC_GET_CUR, &mut buf)?;
        Ok(buf)
    }

    /// Write control payload (`UVC_SET_CUR`). Use only for documented, non-destructive commands.
    pub fn set_cur(&self, unit: u8, selector: u8, data: &[u8]) -> io::Result<()> {
        let mut buf = data.to_vec();
        self.query_raw(unit, selector, UVC_SET_CUR, &mut buf)
    }

    /// Read-only survey of selectors `1..=max_selector` on an Extension Unit.
    pub fn probe_unit(
        &self,
        unit: u8,
        max_selector: u8,
        read_cur_values: bool,
    ) -> Vec<XuSelectorProbe> {
        let mut results = Vec::new();
        for sel in 1..=max_selector {
            let Ok(info) = self.get_info(unit, sel) else {
                continue;
            };
            let length = self.get_len(unit, sel).unwrap_or(0);
            let cur_sample =
                if read_cur_values && info.supports_get() && length > 0 && length <= 1024 {
                    self.get_cur(unit, sel, length).ok()
                } else {
                    None
                };
            results.push(XuSelectorProbe {
                unit,
                selector: sel,
                info,
                length,
                cur_sample,
            });
        }
        results
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::size_of;

    #[test]
    fn uvc_xu_struct_matches_linux_x86_64_abi() {
        assert_eq!(size_of::<UvcXuControlQuery>(), 16);
    }
}
