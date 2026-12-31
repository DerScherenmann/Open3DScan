//! Verified Creality CR-Scan Raptor (1st generation, `2bc5:06a8`) scanner driver profile.
//!
//! Parameters are loaded from the shared static profile table (`profiles/orbbec_scanners.toml`)
//! so all Orbbec / Creality scanners share a single declarative source of truth.

use crate::drivers::orbbec_family::{OrbbecFamilyDriver, OrbbecScannerSpec};
use crate::profiles::load_builtin_orbbec_specs;

/// Orbbec 3D Technology International, Inc. USB Vendor ID.
pub const RAPTOR_VID: u16 = 0x2bc5;
/// Creality CR-Scan Raptor (1st generation) USB Product ID.
pub const RAPTOR_PID: u16 = 0x06a8;

pub fn raptor_spec() -> OrbbecScannerSpec {
    load_builtin_orbbec_specs()
        .into_iter()
        .find(|spec| spec.driver_id == "creality-raptor")
        .expect("creality-raptor profile must exist in profiles/orbbec_scanners.toml")
}

pub fn raptor_driver() -> OrbbecFamilyDriver {
    OrbbecFamilyDriver::new(raptor_spec())
}

/// Read before arming, never on a frame thread. Preserve all three original
/// payloads alongside the effective ACTCAL01 snapshot for reproducible replay.
pub fn temperature_snapshot(
    dev: &crate::DiscoveredScanner,
    base: &scan_cal::ScannerCalibration,
    records: &mut Vec<(u32, Vec<u8>)>,
) -> Result<scan_cal::ScannerCalibration, String> {
    use crate::{CameraRole, orbbec_xu::OrbbecXuClient, xu::XuHandle};
    use scan_cal::raptor_temperature::{BACKUP, CURRENT, USER, snapshot};

    if (dev.usb.vid, dev.usb.pid) != (RAPTOR_VID, RAPTOR_PID)
        || !dev.info.verified
        || dev.info.driver_id != "creality-raptor"
        || OrbbecXuClient::parse_fw_version(&dev.firmware_version) != (1, 5, 9)
    {
        return Err("Temperature experiment requires Raptor Gen 1 FW 1.5.9".into());
    }
    let node = dev.camera(CameraRole::Ir1).ok_or("Missing Raptor IR1")?;
    let xu = XuHandle::open(&node.dev_path).map_err(|e| e.to_string())?;
    let client = OrbbecXuClient::with_unit(&xu, node.xu_unit_id);
    let user = client.read_flash(USER, 8192).map_err(|e| e.to_string())?;
    let backup = client.read_flash(BACKUP, 8192).map_err(|e| e.to_string())?;
    let sample = client.get_struct_ext(CURRENT).map_err(|e| e.to_string())?;
    let out = snapshot(base, &user, &backup, &sample)?;
    records.extend([(USER, user), (BACKUP, backup), (CURRENT, sample)]);
    Ok(out)
}
