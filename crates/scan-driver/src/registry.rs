//! Multi-scanner driver registry & USB discovery coordinator.

use std::io;
use std::path::Path;

use crate::drivers;
use crate::profiles::{load_builtin_orbbec_specs, load_orbbec_profiles_from_path};
use crate::traits::{DiscoveredScanner, ScannerDriver};
use crate::transport::usb::{UsbDeviceInfo, enumerate_usb_devices};

pub struct ScannerRegistry {
    drivers: Vec<Box<dyn ScannerDriver>>,
}

impl Default for ScannerRegistry {
    fn default() -> Self {
        Self::with_builtin_drivers()
    }
}

impl ScannerRegistry {
    pub fn empty() -> Self {
        Self {
            drivers: Vec::new(),
        }
    }

    pub fn with_builtin_drivers() -> Self {
        let mut reg = Self::empty();
        for spec in load_builtin_orbbec_specs() {
            reg.register(Box::new(drivers::orbbec_family::OrbbecFamilyDriver::new(
                spec,
            )));
        }
        reg
    }

    /// Build a scanner registry from an external Orbbec profiles TOML file.
    pub fn from_orbbec_profiles_path(path: &Path) -> Result<Self, String> {
        let mut reg = Self::empty();
        for spec in load_orbbec_profiles_from_path(path)? {
            reg.register(Box::new(drivers::orbbec_family::OrbbecFamilyDriver::new(
                spec,
            )));
        }
        Ok(reg)
    }

    pub fn register(&mut self, driver: Box<dyn ScannerDriver>) {
        self.drivers.push(driver);
    }

    pub fn drivers(&self) -> &[Box<dyn ScannerDriver>] {
        &self.drivers
    }

    pub fn driver_for(&self, driver_id: &str) -> Option<&dyn ScannerDriver> {
        self.drivers
            .iter()
            .find(|d| d.driver_id() == driver_id)
            .map(|d| d.as_ref())
    }

    /// Match an arbitrary list of USB descriptors against registered drivers.
    pub fn discover_from_usb(&self, usb_devices: &[UsbDeviceInfo]) -> Vec<DiscoveredScanner> {
        let mut found = Vec::new();
        for usb in usb_devices {
            if let Some(driver) = self.drivers.iter().find(|d| d.matches(usb))
                && let Ok(scanned) = driver.probe(usb)
            {
                found.push(scanned);
            }
        }
        found
    }

    /// Discover all connected scanners recognized by registered drivers via Linux sysfs.
    pub fn discover_all(&self) -> io::Result<Vec<DiscoveredScanner>> {
        let usb = enumerate_usb_devices()?;
        Ok(self.discover_from_usb(&usb))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drivers::creality_raptor::{RAPTOR_PID, RAPTOR_VID};
    use std::path::PathBuf;

    fn fake_usb(vid: u16, pid: u16, bus: u32, dev: u32, product: &str) -> UsbDeviceInfo {
        UsbDeviceInfo {
            vid,
            pid,
            bus_num: bus,
            dev_num: dev,
            speed_mbps: "5000".into(),
            manufacturer: "Orbbec".into(),
            product: product.into(),
            serial: None,
            sysfs_dir: PathBuf::from("/sys/bus/usb/devices/fake"),
            video_nodes: Vec::new(),
            hid_nodes: Vec::new(),
        }
    }

    #[test]
    fn registry_matches_raptor_and_ignores_unknown_usb() {
        let reg = ScannerRegistry::with_builtin_drivers();
        let usb = vec![
            fake_usb(0x1234, 0x5678, 1, 2, "Random Webcam"),
            fake_usb(RAPTOR_VID, RAPTOR_PID, 3, 4, "CR-Scan Raptor"),
        ];
        let found = reg.discover_from_usb(&usb);
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].info.driver_id, "creality-raptor");
        assert!(found[0].info.verified);
        assert_eq!(found[0].info.id.0, "usb:2bc5:06a8:bus003:dev004");
        assert!(reg.driver_for("creality-raptor").is_some());
    }

    #[test]
    fn registry_discovers_unverified_sibling_scanners_from_static_profiles() {
        let reg = ScannerRegistry::with_builtin_drivers();
        let usb = vec![
            fake_usb(RAPTOR_VID, 0x0c03, 1, 2, "CR-Scan Raptor Pro"),
            fake_usb(RAPTOR_VID, 0x06da, 1, 3, "CR-Scan Otter"),
            fake_usb(RAPTOR_VID, 0x069c, 1, 4, "CR-Scan Ferret"),
            fake_usb(RAPTOR_VID, 0x0c06, 1, 5, "Sermoon S1"),
        ];
        let found = reg.discover_from_usb(&usb);
        assert_eq!(found.len(), 4);
        let ids: Vec<&str> = found.iter().map(|s| s.info.driver_id.as_str()).collect();
        assert_eq!(
            ids,
            vec![
                "creality-raptor-pro",
                "creality-otter",
                "creality-ferret",
                "creality-sermoon-s1",
            ]
        );
        assert!(found.iter().all(|s| !s.info.verified));
    }
}
