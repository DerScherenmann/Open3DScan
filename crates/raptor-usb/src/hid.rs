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

/// Parsed IMU sample from an Orbbec/Raptor HID interrupt packet.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ImuSample {
    /// Device timestamp in microseconds.
    pub timestamp_us: u64,
    /// Linear acceleration in m/s² (`[ax, ay, az]`).
    pub accel_mps2: [f32; 3],
    /// Angular velocity in rad/s (`[gx, gy, gz]`).
    pub gyro_rads: [f32; 3],
    /// Sensor die temperature in °C.
    pub temperature_c: f32,
}

impl ImuSample {
    /// Best-effort decode of a raw 248-byte Orbbec HID IMU packet.
    ///
    /// Returns `None` if the packet is shorter than 36 bytes or all zeros.
    pub fn decode_raw(pkt: &[u8]) -> Option<Self> {
        if pkt.len() < 36 || pkt.iter().all(|&b| b == 0) {
            return None;
        }
        let ts = u64::from_le_bytes([
            pkt[4], pkt[5], pkt[6], pkt[7], pkt[8], pkt[9], pkt[10], pkt[11],
        ]);
        let f = |off: usize| -> f32 {
            f32::from_le_bytes([pkt[off], pkt[off + 1], pkt[off + 2], pkt[off + 3]])
        };
        Some(Self {
            timestamp_us: ts,
            accel_mps2: [f(12), f(16), f(20)],
            gyro_rads: [f(24), f(28), f(32)],
            temperature_c: if pkt.len() >= 40 { f(36) } else { 0.0 },
        })
    }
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
