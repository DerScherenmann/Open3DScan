//! Multi-scanner driver registry & USB discovery coordinator.

use std::io;
use std::path::Path;

use crate::drivers;
use crate::profiles::{load_builtin_orbbec_specs, load_orbbec_profiles_from_path};
use crate::traits::{DiscoveredScanner, ScannerDriver};
use crate::transport::usb::{UsbDeviceInfo, enumerate_matching_at};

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

    fn usb_candidates(&self, root: &Path) -> io::Result<Vec<UsbDeviceInfo>> {
        enumerate_matching_at(root, |vid, pid| {
            self.drivers.iter().any(|d| d.accepts_usb_id(vid, pid))
        })
    }

    /// Passive hotplug discovery, including interface changes while udev settles.
    pub fn list_attached(&self) -> io::Result<Vec<DiscoveredScanner>> {
        Ok(self.usb_candidates(Path::new("/sys/bus/usb/devices"))?.iter().filter_map(|usb| {
            self.drivers.iter().find(|d| d.matches(usb)).map(|d| d.describe(usb))
        }).collect())
    }

    /// Probe connected scanners, including active device version queries.
    pub fn discover_all(&self) -> io::Result<Vec<DiscoveredScanner>> {
        let usb = self.usb_candidates(Path::new("/sys/bus/usb/devices"))?;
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
    fn usb_prefilter_skips_unrelated_devices_before_descriptor_reads() {
        let reg = ScannerRegistry::with_builtin_drivers();
        let root = std::env::temp_dir().join(format!("usb-filter-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        for (port, vid, pid) in [("usb1", "1d6b", "0002"), ("6-4", "2bc5", "06a8"), ("1-2", "2bc5", "ffff")] {
            let dir = root.join(port);
            std::fs::create_dir(&dir).unwrap();
            std::fs::write(dir.join("idVendor"), vid).unwrap();
            std::fs::write(dir.join("idProduct"), pid).unwrap();
        }
        let devices = reg.usb_candidates(&root).unwrap();
        std::fs::remove_dir_all(&root).unwrap();
        assert_eq!(devices.len(), 1);
        assert_eq!((devices[0].vid, devices[0].pid), (RAPTOR_VID, RAPTOR_PID));
    }

    #[test]
    fn passive_presence_maps_interfaces_without_requesting_versions() {
        use crate::usb::{UsbHidNode, UsbVideoNode};
        let reg = ScannerRegistry::with_builtin_drivers();
        let mut usb = fake_usb(RAPTOR_VID, RAPTOR_PID, 3, 4, "CR-Scan Raptor");
        usb.video_nodes.push(UsbVideoNode {
            interface_num: 0, dev_path: "/missing/ir1".into(), name: "IR1".into(),
        });
        usb.hid_nodes.push(UsbHidNode { interface_num: 6, dev_path: "/missing/hid".into() });
        let dev = reg.driver_for("creality-raptor").unwrap().describe(&usb);
        assert_eq!(dev.camera(crate::CameraRole::Ir1).unwrap().dev_path, usb.video_nodes[0].dev_path);
        assert_eq!(dev.hidraw_path.as_ref(), Some(&usb.hid_nodes[0].dev_path));
        assert_eq!(dev.firmware_version, "—");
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
