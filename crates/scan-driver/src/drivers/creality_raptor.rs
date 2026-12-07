//! Verified Creality CR-Scan Raptor (`2bc5:06a8`) scanner driver profile.

use scan_api::{ScanMode, ScannerCapabilities, TrackingMode};

use crate::drivers::orbbec_family::{ModeSpec, OrbbecFamilyDriver, OrbbecScannerSpec};
use crate::traits::ScannerComputeOverrides;
use crate::transport::orbbec_xu::{ORBBEC_XU_UNIT, WorkMode};

/// Orbbec 3D Technology International, Inc. USB Vendor ID.
pub const RAPTOR_VID: u16 = 0x2bc5;
/// Creality CR-Scan Raptor USB Product ID.
pub const RAPTOR_PID: u16 = 0x06a8;

static RAPTOR_PIDS: &[u16] = &[RAPTOR_PID];

static RAPTOR_MODES: &[ModeSpec] = &[
    ModeSpec {
        scan_mode: ScanMode::BlueLaser7Line,
        work_mode: WorkMode::LaserLines,
        width: 1920,
        height: 1200,
        // Streams hardware-compressed MJPG (16-bit RLE on IR1, JPEG on IR2) at 50 fps,
        // matching CrealityScan and avoiding the MX6600 uncompressed GREY DMA tearing.
        fps: 50,
    },
    ModeSpec {
        scan_mode: ScanMode::NirStructuredLight,
        work_mode: WorkMode::ChipScaleSpeckle,
        width: 1280,
        height: 800,
        fps: 30,
    },
    ModeSpec {
        scan_mode: ScanMode::NirBinned,
        work_mode: WorkMode::SensorBinnedSpeckle,
        width: 960,
        height: 600,
        fps: 50,
    },
];

pub fn raptor_spec() -> OrbbecScannerSpec {
    OrbbecScannerSpec {
        driver_id: "creality-raptor",
        display_name: "CR-Scan Raptor",
        vid: RAPTOR_VID,
        pids: RAPTOR_PIDS,
        verified: true,
        xu_unit_id: ORBBEC_XU_UNIT,
        ir1_ifaces: &[0, 1],
        ir2_ifaces: &[2, 3],
        rgb_ifaces: &[4, 5],
        hid_interface: Some(6),
        laser_flash_addr: 0x0020_0000,
        laser_flash_len: 16_384,
        mode_switch_settle_ms: 360,
        modes: RAPTOR_MODES,
        capabilities: ScannerCapabilities {
            supported_modes: vec![
                ScanMode::BlueLaser7Line,
                ScanMode::NirStructuredLight,
                ScanMode::NirBinned,
            ],
            supported_tracking: vec![
                TrackingMode::Marker,
                TrackingMode::Geometry,
                TrackingMode::Texture,
            ],
            has_imu: true,
            has_rgb: true,
            has_physical_buttons: true,
            laser_power_supported: false,
            exposure_range_us: (100, 12000),
            gain_range: (1000, 15000),
            working_distance_mm: [150.0, 400.0],
            distance_bar_range_mm: [100.0, 500.0],
            optical_to_front_mm: 23.0,
        },
        default_overrides: ScannerComputeOverrides::default(),
    }
}

pub fn raptor_driver() -> OrbbecFamilyDriver {
    OrbbecFamilyDriver::new(raptor_spec())
}
