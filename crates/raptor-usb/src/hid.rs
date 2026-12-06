//! Linux `hidraw` interface for the CR-Scan Raptor Interface 6 (IMU & hardware buttons).

use std::fs::{File, OpenOptions};
use std::io::{self, Read};
use std::os::fd::AsRawFd;
use std::path::Path;

const HIDIOCGRDESCSIZE: u64 = 0x8004_4801;
const HIDIOCGRDESC: u64 = 0x9004_4802;
const HID_MAX_DESCRIPTOR_SIZE: usize = 4096;

#[repr(C)]
struct HidrawReportDescriptor {
    size: u32,
    value: [u8; HID_MAX_DESCRIPTOR_SIZE],
}

unsafe extern "C" {
    fn ioctl(fd: i32, request: u64, ...) -> i32;
}

pub struct HidImu {
    file: File,
}

impl HidImu {
    pub fn open(hidraw_path: &Path) -> io::Result<Self> {
        let file = OpenOptions::new().read(true).write(true).open(hidraw_path)?;
        Ok(Self { file })
    }

    pub fn open_readonly(hidraw_path: &Path) -> io::Result<Self> {
        let file = OpenOptions::new().read(true).open(hidraw_path)?;
        Ok(Self { file })
    }

    /// Read the raw USB HID Report Descriptor bytes.
    pub fn report_descriptor(&self) -> io::Result<Vec<u8>> {
        let mut size: i32 = 0;
        let ret = unsafe { ioctl(self.file.as_raw_fd(), HIDIOCGRDESCSIZE, &mut size) };
        if ret < 0 {
            return Err(io::Error::last_os_error());
        }
        let mut desc = HidrawReportDescriptor {
            size: size as u32,
            value: [0u8; HID_MAX_DESCRIPTOR_SIZE],
        };
        let ret = unsafe { ioctl(self.file.as_raw_fd(), HIDIOCGRDESC, &mut desc) };
        if ret < 0 {
            return Err(io::Error::last_os_error());
        }
        let n = (desc.size as usize).min(HID_MAX_DESCRIPTOR_SIZE);
        Ok(desc.value[..n].to_vec())
    }

    /// Read one raw HID input report (up to 256 bytes; Raptor EP 0x85 max packet = 248 B).
    pub fn read_packet(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        self.file.read(buf)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::size_of;

    #[test]
    fn hidraw_descriptor_struct_matches_abi() {
        assert_eq!(size_of::<HidrawReportDescriptor>(), 4100);
    }
}
