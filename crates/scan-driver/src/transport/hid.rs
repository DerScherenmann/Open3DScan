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

#[repr(C)]
struct PollFd {
    fd: i32,
    events: i16,
    revents: i16,
}

const POLLIN: i16 = 0x0001;

unsafe extern "C" {
    fn ioctl(fd: i32, request: u64, ...) -> i32;
    fn poll(fds: *mut PollFd, nfds: u64, timeout: i32) -> i32;
}

/// Physical buttons on the back of the CR-Scan Raptor (HID report `0x02`, magic `0x4321`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RaptorButton {
    /// Center Start / Pause button (code `1`).
    StartPause,
    /// Brightness / exposure `-` button (code `2`).
    BrightnessDown,
    /// Brightness / exposure `+` button (code `3`).
    BrightnessUp,
    /// Viewport Zoom `+` button (code `4`).
    ZoomIn,
    /// Viewport Zoom `-` button (code `5`).
    ZoomOut,
}

/// Decoded hardware button press event from `/dev/hidraw*` (`pkt[0] == 0x02`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ButtonEvent {
    pub button: RaptorButton,
    pub sequence: u32,
    pub action: u16,
}

impl ButtonEvent {
    /// Decode a 248-byte HID report `0x02` button event packet.
    ///
    /// Verified layout (little-endian):
    /// - `pkt[0] == 0x02`
    /// - `pkt[8..12] == 0x00004321`
    /// - `pkt[12..16]`: monotonic sequence counter (`u32`)
    /// - `pkt[16..18]`: button code (`1=StartPause, 2=BrightnessDown, 3=BrightnessUp, 4=ZoomIn, 5=ZoomOut`)
    /// - `pkt[18..20]`: action (`1=press`)
    pub fn decode_raw(pkt: &[u8]) -> Option<Self> {
        if pkt.len() < 20 || pkt[0] != 0x02 {
            return None;
        }
        let magic = u32::from_le_bytes([pkt[8], pkt[9], pkt[10], pkt[11]]);
        if magic != 0x0000_4321 {
            return None;
        }
        let sequence = u32::from_le_bytes([pkt[12], pkt[13], pkt[14], pkt[15]]);
        let code = u16::from_le_bytes([pkt[16], pkt[17]]);
        let action = u16::from_le_bytes([pkt[18], pkt[19]]);
        let button = match code {
            1 => RaptorButton::StartPause,
            2 => RaptorButton::BrightnessDown,
            3 => RaptorButton::BrightnessUp,
            4 => RaptorButton::ZoomIn,
            5 => RaptorButton::ZoomOut,
            _ => return None,
        };
        Some(Self {
            button,
            sequence,
            action,
        })
    }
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
    /// Decode all batched IMU samples from a verified CR-Scan Raptor HID report `0x01`
    /// (`[0x01, 0x07, sample_size=24, count, 0, 0, 0, 0, <samples...>]`).
    ///
    /// Verified 24-byte sample layout (little-endian, 200 Hz, ±4g 16-bit accel):
    /// - `off + 0..2`: `u16` sample index
    /// - `off + 2..8`: `i16[3]` linear acceleration (`8192 LSB = 1g = 9.80665 m/s²`)
    /// - `off + 8..14`: `i16[3]` angular velocity (0 on accel-only firmware, `16.4 LSB/(°/s)`)
    /// - `off + 14..16`: `i16` die temperature (`25.0 + raw / 132.48` °C)
    /// - `off + 16..24`: `u64` device timestamp in microseconds
    pub fn decode_batch(pkt: &[u8]) -> Vec<Self> {
        if pkt.len() < 32 || pkt[0] != 0x01 {
            return Vec::new();
        }
        let sample_size = pkt[2] as usize;
        let count = pkt[3] as usize;
        if sample_size < 24 || count == 0 {
            return Vec::new();
        }
        const ACCEL_SCALE: f32 = 9.80665 / 8192.0;
        const GYRO_SCALE: f32 = (std::f32::consts::PI / 180.0) / 16.4;

        let available = (pkt.len() - 8) / sample_size;
        let mut out = Vec::with_capacity(count.min(available));
        for idx in 0..count.min(available) {
            let off = 8 + idx * sample_size;
            if off + 24 > pkt.len() {
                break;
            }
            let r16 = |o: usize| -> i16 { i16::from_le_bytes([pkt[o], pkt[o + 1]]) };
            let ax = f32::from(r16(off + 2)) * ACCEL_SCALE;
            let ay = f32::from(r16(off + 4)) * ACCEL_SCALE;
            let az = f32::from(r16(off + 6)) * ACCEL_SCALE;
            let gx = f32::from(r16(off + 8)) * GYRO_SCALE;
            let gy = f32::from(r16(off + 10)) * GYRO_SCALE;
            let gz = f32::from(r16(off + 12)) * GYRO_SCALE;
            let temp_c = 25.0 + f32::from(r16(off + 14)) / 132.48;
            let ts = u64::from_le_bytes([
                pkt[off + 16],
                pkt[off + 17],
                pkt[off + 18],
                pkt[off + 19],
                pkt[off + 20],
                pkt[off + 21],
                pkt[off + 22],
                pkt[off + 23],
            ]);
            out.push(Self {
                timestamp_us: ts,
                accel_mps2: [ax, ay, az],
                gyro_rads: [gx, gy, gz],
                temperature_c: temp_c,
            });
        }
        out
    }

    /// Decode the latest IMU sample from a raw CR-Scan Raptor HID report `0x01`.
    pub fn decode_raw(pkt: &[u8]) -> Option<Self> {
        Self::decode_batch(pkt).into_iter().last()
    }
}

pub struct HidImu {
    file: File,
}

impl HidImu {
    pub fn open(hidraw_path: &Path) -> io::Result<Self> {
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .open(hidraw_path)?;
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

    /// Poll for a HID input report up to `timeout_ms` ms before reading.
    /// Returns `Ok(None)` on timeout so worker threads can exit promptly on shutdown.
    pub fn read_packet_timeout(
        &mut self,
        buf: &mut [u8],
        timeout_ms: i32,
    ) -> io::Result<Option<usize>> {
        let mut pfd = PollFd {
            fd: self.file.as_raw_fd(),
            events: POLLIN,
            revents: 0,
        };
        let ret = unsafe { poll(&mut pfd, 1, timeout_ms) };
        if ret < 0 {
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::Interrupted {
                return Ok(None);
            }
            return Err(err);
        }
        if ret == 0 {
            return Ok(None);
        }
        match self.file.read(buf)? {
            0 => Err(io::Error::new(
                io::ErrorKind::UnexpectedEof,
                "HID transport disconnected (EOF)",
            )),
            n => Ok(Some(n)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::size_of;

    #[test]
    fn hid_eof_is_a_visible_transport_failure_not_an_empty_report() {
        let mut hid = HidImu::open_readonly(Path::new("/dev/null")).unwrap();
        assert_eq!(
            hid.read_packet_timeout(&mut [0; 256], 1)
                .unwrap_err()
                .kind(),
            io::ErrorKind::UnexpectedEof
        );
    }

    #[test]
    fn maximum_248_byte_report_decodes_every_sample_not_only_eight() {
        let mut packet = vec![0; 248];
        packet[..4].copy_from_slice(&[1, 7, 24, 10]);
        for index in 0..10 {
            let offset = 8 + index * 24;
            packet[offset..offset + 2].copy_from_slice(&(index as u16).to_le_bytes());
            packet[offset + 16..offset + 24]
                .copy_from_slice(&(1_000_000 + index as u64 * 5_000).to_le_bytes());
        }
        let samples = ImuSample::decode_batch(&packet);
        assert_eq!(samples.len(), 10);
        for (index, sample) in samples.iter().enumerate() {
            assert_eq!(sample.timestamp_us, 1_000_000 + index as u64 * 5_000);
        }
    }

    #[test]
    fn hidraw_descriptor_struct_matches_abi() {
        assert_eq!(size_of::<HidrawReportDescriptor>(), 4100);
    }

    #[test]
    fn decodes_all_five_raptor_buttons() {
        let cases: [([u8; 24], RaptorButton, u32); 5] = [
            (
                [
                    0x02, 0x00, 0x10, 0x01, 0x00, 0x00, 0x00, 0x00, 0x21, 0x43, 0x00, 0x00, 0x07,
                    0x00, 0x00, 0x00, 0x01, 0x00, 0x01, 0x00, 0x1e, 0xcd, 0x42, 0x0b,
                ],
                RaptorButton::StartPause,
                7,
            ),
            (
                [
                    0x02, 0x00, 0x10, 0x01, 0x00, 0x00, 0x00, 0x00, 0x21, 0x43, 0x00, 0x00, 0x08,
                    0x00, 0x00, 0x00, 0x04, 0x00, 0x01, 0x00, 0x80, 0x2f, 0xbc, 0xe5,
                ],
                RaptorButton::ZoomIn,
                8,
            ),
            (
                [
                    0x02, 0x00, 0x10, 0x01, 0x00, 0x00, 0x00, 0x00, 0x21, 0x43, 0x00, 0x00, 0x09,
                    0x00, 0x00, 0x00, 0x05, 0x00, 0x01, 0x00, 0x7b, 0x48, 0xaa, 0x91,
                ],
                RaptorButton::ZoomOut,
                9,
            ),
            (
                [
                    0x02, 0x00, 0x10, 0x01, 0x00, 0x00, 0x00, 0x00, 0x21, 0x43, 0x00, 0x00, 0x0a,
                    0x00, 0x00, 0x00, 0x03, 0x00, 0x01, 0x00, 0x44, 0x10, 0x4e, 0x3a,
                ],
                RaptorButton::BrightnessUp,
                10,
            ),
            (
                [
                    0x02, 0x00, 0x10, 0x01, 0x00, 0x00, 0x00, 0x00, 0x21, 0x43, 0x00, 0x00, 0x0b,
                    0x00, 0x00, 0x00, 0x02, 0x00, 0x01, 0x00, 0xbf, 0x77, 0x58, 0x4e,
                ],
                RaptorButton::BrightnessDown,
                11,
            ),
        ];
        for (pkt, expected_btn, expected_seq) in cases {
            let ev = ButtonEvent::decode_raw(&pkt).expect("button packet decoded");
            assert_eq!(ev.button, expected_btn);
            assert_eq!(ev.sequence, expected_seq);
            assert_eq!(ev.action, 1);
        }
    }

    #[test]
    fn decodes_real_raptor_imu_packet() {
        // Real captured HID report 0x01 (200 Hz, 2x 24-byte samples, 5 ms apart)
        let pkt: [u8; 56] = [
            0x01, 0x07, 0x18, 0x02, 0x00, 0x00, 0x00, 0x00, // header
            0x00, 0x00, 0xc0, 0xef, 0xfb, 0xf7, 0xdf, 0xe5, // sample 0: idx + accel
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x38, 0x05, // gyro + temp
            0xa8, 0x09, 0xdf, 0x36, 0x00, 0x00, 0x00, 0x00, // ts0
            0x01, 0x00, 0x03, 0xf0, 0x03, 0xf8, 0x0d, 0xe6, // sample 1: idx + accel
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3a, 0x05, // gyro + temp
            0x27, 0x1d, 0xdf, 0x36, 0x00, 0x00, 0x00, 0x00, // ts1
        ];
        let samples = ImuSample::decode_batch(&pkt);
        assert_eq!(samples.len(), 2);
        let a = samples[0].accel_mps2;
        let g = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
        assert!((g - 9.81).abs() < 0.3, "expected ~1g, got {g}");
        assert!(samples[0].temperature_c > 30.0 && samples[0].temperature_c < 45.0);
        assert_eq!(samples[1].timestamp_us - samples[0].timestamp_us, 4991);
    }
}
