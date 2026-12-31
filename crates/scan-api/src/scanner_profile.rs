//! Per-scanner acquisition preferences; session and emitter state are never persisted.
use crate::{
    ButtonMappingConfig, DeviceStatus, DiscoveredScannerInfo, ScanMode, ScannerButtonAction,
    TrackingMode,
};
use std::{
    env, fs,
    io::{self, Write},
    path::{Path, PathBuf},
    sync::atomic::{AtomicU64, Ordering},
};

fn config_home() -> Result<PathBuf, String> {
    env::var_os("XDG_CONFIG_HOME")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
        .or_else(|| {
            env::var_os("HOME")
                .filter(|v| !v.is_empty())
                .map(|v| PathBuf::from(v).join(".config"))
        })
        .ok_or_else(|| "No scanner configuration directory".to_owned())
}

fn profile_path(root: &Path, info: &DiscoveredScannerInfo) -> PathBuf {
    // Encode both UTF-8 byte strings losslessly; '-' never occurs in hex.
    fn hex(s: &str) -> String {
        use std::fmt::Write;
        let mut out = String::new();
        for byte in s.bytes() {
            write!(out, "{byte:02x}").unwrap();
        }
        out
    }
    let name = format!("{}-{}", hex(&info.driver_id), hex(&info.id.0));
    let mut path = root.join("creality-raptor-reverse/scanners");
    // Split unusually long IDs on ASCII boundaries, never truncate or hash them.
    let mut rest = name.as_str();
    while rest.len() > 240 {
        let (part, tail) = rest.split_at(240);
        path.push(part);
        rest = tail;
    }
    path.join(format!("{rest}.ini"))
}

fn atomic_write(path: &Path, data: &str) -> io::Result<()> {
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let dir = path.parent().unwrap();
    fs::create_dir_all(dir)?;
    loop {
        let tmp = dir.join(format!(
            ".profile-{}-{}.tmp",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        let mut file = match fs::File::create_new(&tmp) {
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists => continue,
            result => result?,
        };
        let result = file
            .write_all(data.as_bytes())
            .and_then(|_| file.sync_all())
            .and_then(|_| fs::rename(&tmp, path));
        if result.is_err() {
            let _ = fs::remove_file(tmp);
        }
        return result;
    }
}

const MODES: [(&str, ScanMode); 4] = [
    ("blue7", ScanMode::BlueLaser7Line),
    ("cross", ScanMode::BlueLaserCrossLines),
    ("nir", ScanMode::NirStructuredLight),
    ("binned", ScanMode::NirBinned),
];
const TRACKING: [(&str, TrackingMode); 3] = [
    ("marker", TrackingMode::Marker),
    ("geometry", TrackingMode::Geometry),
    ("texture", TrackingMode::Texture),
];

fn key<T: PartialEq>(values: &[(&'static str, T)], v: T) -> &'static str {
    values.iter().find(|(_, value)| *value == v).unwrap().0
}

fn fields(text: &str) -> impl Iterator<Item = (&str, &str)> {
    text.lines()
        .filter_map(|line| line.split_once('='))
        .map(|(k, v)| (k.trim(), v.trim()))
}

fn set_button(b: &mut ButtonMappingConfig, k: &str, v: &str) -> Option<()> {
    let action = || ScannerButtonAction::from_key(v);
    match k {
        "center_short" => b.center_short = action()?,
        "center_long" => b.center_long = action()?,
        "brightness_up" => b.brightness_up = action()?,
        "brightness_down" => b.brightness_down = action()?,
        "zoom_in" => b.zoom_in = action()?,
        "zoom_out" => b.zoom_out = action()?,
        "exposure_step_us" => b.exposure_step_us = v.parse().ok()?,
        "center_double_press_stop" => b.center_double_press_stop = v.parse().ok()?,
        "double_press_ms" => b.double_press_ms = v.parse().ok()?,
        _ => {}
    }
    Some(())
}

#[derive(Clone, Debug, PartialEq)]
pub struct ScannerProfile {
    pub mode: ScanMode,
    pub tracking: TrackingMode,
    pub auto_exposure: bool,
    pub exposure_us: u32,
    pub gain: u32,
    pub buttons: ButtonMappingConfig,
}

impl ScannerProfile {
    pub fn from_device(d: &DeviceStatus) -> Self {
        Self {
            mode: d.scan_mode,
            tracking: d.tracking_mode,
            auto_exposure: d.auto_exposure,
            exposure_us: d.exposure_us,
            gain: d.gain,
            buttons: d.button_config,
        }
    }

    /// Import the old global bindings only before this scanner has its own file.
    pub fn defaults(info: &DiscoveredScannerInfo) -> Self {
        let mut p = Self::from_device(&DeviceStatus::default());
        if info.capabilities.has_physical_buttons
            && let Ok(root) = config_home()
            && matches!(profile_path(&root, info).try_exists(), Ok(false))
            && let Ok(text) = fs::read_to_string(root.join("open3dscan/button_config.ini"))
        {
            for (k, v) in fields(&text) {
                let _ = set_button(&mut p.buttons, k, v);
            }
        }
        p.validated(info)
    }

    pub fn validated(&self, info: &DiscoveredScannerInfo) -> Self {
        let c = &info.capabilities;
        let mut p = self.clone();
        if !c.supported_modes.contains(&p.mode) {
            p.mode = c
                .supported_modes
                .first()
                .copied()
                .unwrap_or(ScanMode::BlueLaser7Line);
        }
        if !c.supported_tracking.contains(&p.tracking) {
            p.tracking = c
                .supported_tracking
                .first()
                .copied()
                .unwrap_or(TrackingMode::Marker);
        }
        let bound = |v: u32, (lo, hi): (u32, u32)| v.clamp(lo, hi.max(lo));
        p.exposure_us = bound(p.exposure_us, c.exposure_range_us);
        p.gain = bound(p.gain, c.gain_range);
        if c.has_physical_buttons {
            p.buttons.exposure_step_us = p.buttons.exposure_step_us.clamp(50, 1000);
            p.buttons.double_press_ms = p.buttons.double_press_ms.clamp(250, 1000);
        } else {
            p.buttons = ButtonMappingConfig::default();
        }
        p
    }

    pub fn load(info: &DiscoveredScannerInfo) -> Result<Option<Self>, String> {
        let path = profile_path(&config_home()?, info);
        let text = match fs::read_to_string(&path) {
            Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
            Err(e) => return Err(format!("{}: {e}", path.display())),
            Ok(text) => text,
        };
        let p = Self::decode(&text)
            .ok_or_else(|| format!("Invalid scanner profile: {}", path.display()))?;
        Ok(Some(p.validated(info)))
    }

    fn decode(text: &str) -> Option<Self> {
        let get = |name: &str| fields(text).find(|(k, _)| *k == name).map(|(_, v)| v);
        let mode = get("mode")?;
        let tracking = get("tracking")?;
        let mut buttons = ButtonMappingConfig::default();
        for (k, v) in fields(text) {
            set_button(&mut buttons, k, v)?;
        }
        Some(Self {
            mode: MODES.into_iter().find(|(k, _)| *k == mode)?.1,
            tracking: TRACKING.into_iter().find(|(k, _)| *k == tracking)?.1,
            auto_exposure: get("auto_exposure")?.parse().ok()?,
            exposure_us: get("exposure_us")?.parse().ok()?,
            gain: get("gain")?.parse().ok()?,
            buttons,
        })
    }

    pub fn save(&self, info: &DiscoveredScannerInfo) -> Result<(), String> {
        let path = profile_path(&config_home()?, info);
        let p = self.validated(info);
        let b = p.buttons;
        let data = format!(
            "mode={}\ntracking={}\nauto_exposure={}\nexposure_us={}\ngain={}\n\
            center_short={}\ncenter_long={}\nbrightness_up={}\nbrightness_down={}\n\
            zoom_in={}\nzoom_out={}\nexposure_step_us={}\ncenter_double_press_stop={}\ndouble_press_ms={}\n",
            key(&MODES, p.mode),
            key(&TRACKING, p.tracking),
            p.auto_exposure,
            p.exposure_us,
            p.gain,
            b.center_short.as_key(),
            b.center_long.as_key(),
            b.brightness_up.as_key(),
            b.brightness_down.as_key(),
            b.zoom_in.as_key(),
            b.zoom_out.as_key(),
            b.exposure_step_us,
            b.center_double_press_stop,
            b.double_press_ms
        );
        atomic_write(&path, &data).map_err(|e| format!("{}: {e}", path.display()))
    }

    pub fn apply(&self, d: &mut DeviceStatus) {
        d.scan_mode = self.mode;
        d.capabilities.apply_mode_distance_bounds(self.mode);
        if matches!(
            self.mode,
            ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines
        ) {
            d.color_mapping = false;
            d.white_led_level = 0;
        }
        d.tracking_mode = self.tracking;
        if self.mode != ScanMode::BlueLaser7Line || self.tracking != TrackingMode::Marker {
            d.hybrid_tracking = false;
        }
        d.auto_exposure = self.auto_exposure;
        d.exposure_us = self.exposure_us;
        d.gain = self.gain;
        d.button_config = self.buttons;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn isolated_storage() {
        // Set XDG only for a child test process, never for parallel tests.
        let root = std::env::temp_dir().join(format!("scan-profile-{}", std::process::id()));
        if std::env::var_os("SCAN_PROFILE_CHILD").is_none() {
            std::fs::create_dir(&root).unwrap();
            let status = std::process::Command::new(std::env::current_exe().unwrap())
                .args(["--exact", "scanner_profile::tests::isolated_storage"])
                .env("SCAN_PROFILE_CHILD", std::process::id().to_string())
                .env("XDG_CONFIG_HOME", &root)
                .env("HOME", &root)
                .status()
                .unwrap();
            std::fs::remove_dir_all(root).unwrap();
            assert!(status.success());
            return;
        }
        let parent: u32 = env::var("SCAN_PROFILE_CHILD").unwrap().parse().unwrap();
        let root = env::temp_dir().join(format!("scan-profile-{parent}"));
        assert_eq!(config_home().unwrap(), root);
        let i = info();
        std::fs::create_dir(root.join("open3dscan")).unwrap();
        fs::write(
            root.join("open3dscan/button_config.ini"),
            "# bindings\nzoom_in = gain_up\ncenter_long = unknown\n\
             exposure_step_us = 2\ndouble_press_ms = 3000\ncenter_double_press_stop = true",
        )
        .unwrap();
        let b = ScannerProfile::defaults(&i).buttons;
        assert_eq!(b.zoom_in, ScannerButtonAction::GainUp);
        assert_eq!(b.center_long, ScannerButtonAction::StopScan);
        assert_eq!((b.exposure_step_us, b.double_press_ms), (50, 1000));
        assert!(b.center_double_press_stop);
        assert_eq!(ScannerProfile::load(&i).unwrap(), None);
        let mut p = ScannerProfile::from_device(&DeviceStatus::default());
        p.mode = ScanMode::NirBinned;
        p.tracking = TrackingMode::Texture;
        p.auto_exposure = false;
        p.buttons.center_long = crate::ScannerButtonAction::ToggleDetail;
        p.save(&i).unwrap();
        assert_eq!(
            ScannerProfile::defaults(&i).buttons,
            ButtonMappingConfig::default()
        );
        let dir = root.join("creality-raptor-reverse/scanners");
        let path = dir.read_dir().unwrap().next().unwrap().unwrap().path();
        let old = std::fs::read(&path).unwrap();
        std::fs::hard_link(&path, root.join("old")).unwrap();
        p.gain = 5000;
        p.save(&i).unwrap();
        assert_eq!(std::fs::read(root.join("old")).unwrap(), old);
        assert_eq!(ScannerProfile::load(&i).unwrap(), Some(p));
        let mut other = i.clone();
        other.id.0 = "../../a/b".into();
        assert_eq!(ScannerProfile::load(&other).unwrap(), None);
        other = i.clone();
        other.driver_id = "..:driver".into();
        assert_eq!(ScannerProfile::load(&other).unwrap(), None);
        assert_eq!(dir.read_dir().unwrap().count(), 1);
        let mut long = i.clone();
        long.id.0 = "../very-long-id".repeat(30);
        let profile = ScannerProfile::defaults(&long);
        profile.save(&long).unwrap();
        assert_eq!(ScannerProfile::load(&long).unwrap(), Some(profile));
        std::fs::write(path, "invalid").unwrap();
        assert!(ScannerProfile::load(&i).is_err());
    }

    fn info() -> DiscoveredScannerInfo {
        DiscoveredScannerInfo {
            id: crate::ScannerId("../../a:b".into()),
            driver_id: "../driver".into(),
            product_name: String::new(),
            usb_speed_mbps: String::new(),
            verified: false,
            capabilities: Default::default(),
        }
    }
    #[test]
    fn validates_against_driver() {
        let mut i = info();
        let c = &mut i.capabilities;
        c.supported_modes = vec![ScanMode::NirBinned];
        c.supported_tracking = vec![TrackingMode::Texture];
        c.exposure_range_us = (200, 700);
        c.gain_range = (2500, 3000);
        c.has_physical_buttons = false;
        let mut p = ScannerProfile::from_device(&DeviceStatus::default());
        p.buttons.center_double_press_stop = true;
        let v = p.validated(&i);
        assert_eq!(
            (v.mode, v.tracking),
            (ScanMode::NirBinned, TrackingMode::Texture)
        );
        assert_eq!((v.exposure_us, v.gain), (700, 2500));
        assert_eq!(v.buttons, ButtonMappingConfig::default());
    }

    #[test]
    fn apply_restores_preferences_not_laser_or_session() {
        let source = DeviceStatus {
            scan_mode: ScanMode::BlueLaserCrossLines,
            tracking_mode: TrackingMode::Geometry,
            auto_exposure: false,
            exposure_us: 900,
            gain: 4200,
            laser_enabled: true,
            connected: true,
            button_config: ButtonMappingConfig {
                double_press_ms: 760,
                ..Default::default()
            },
            ..Default::default()
        };
        let mut d = DeviceStatus {
            hybrid_tracking: true,
            color_mapping: true,
            white_led_level: 3,
            laser_power: 2,
            ..Default::default()
        };
        d.capabilities
            .mode_working_distance_mm
            .push((source.scan_mode, [120., 380.]));
        let profile = ScannerProfile::from_device(&source);
        profile.apply(&mut d);
        assert!(!d.hybrid_tracking);
        assert_eq!(ScannerProfile::from_device(&d), profile);
        assert_eq!(d.capabilities.working_distance_mm, [120., 380.]);
        assert_eq!((d.color_mapping, d.white_led_level), (false, 0));
        assert!(!d.laser_enabled && !d.connected);
        assert_eq!(d.laser_power, 2);
    }
}
