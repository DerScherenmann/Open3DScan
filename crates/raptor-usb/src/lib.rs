//! USB / UVC / V4L2 / HID driver and protocol layer for the Creality CR-Scan Raptor.
//!
//! Targets Linux natively with zero external dependencies for Phase 1 hardware recon and
//! capture: uses sysfs for device discovery, `UVCIOC_CTRL_QUERY` for Orbbec Extension Unit
//! control, V4L2 mmap for zero-copy camera frames, and `hidraw` for the 1 kHz IMU/buttons.

pub mod discovery;
pub mod hid;
pub mod orbbec_xu;
pub mod rle;
pub mod session;
pub mod texture;
pub mod v4l2;
pub mod xu;

/// Orbbec 3D Technology International, Inc. USB Vendor ID.
pub const RAPTOR_VID: u16 = 0x2bc5;
/// Creality CR-Scan Raptor USB Product ID.
pub const RAPTOR_PID: u16 = 0x06a8;
