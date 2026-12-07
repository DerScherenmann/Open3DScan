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
