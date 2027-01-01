//! User preferences, stored separately from window geometry.

use std::fs;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use crate::controls::Controls;
use scan_api::{RecordingMode, RecordingSettings};
use scan_backend::CaptureProfile;
use scan_compute::gpu::DeviceChoice;

// Shared by preferences and scan tiles. Persist stable keys, not localized labels.
pub(crate) fn recording_key(value: RecordingSettings) -> String {
    let mode = match value.mode {
        RecordingMode::Standard => "standard",
        RecordingMode::Full => "full",
        RecordingMode::Diagnostics => "diagnostics",
    };
    format!("{mode}:{}", value.buffer_mib)
}

pub(crate) fn parse_recording(key: &str) -> Option<RecordingSettings> {
    let (mode, mib) = key.split_once(':')?;
    let value = RecordingSettings {
        mode: match mode {
            "standard" => RecordingMode::Standard,
            "full" => RecordingMode::Full,
            "diagnostics" => RecordingMode::Diagnostics,
            _ => return None,
        },
        buffer_mib: mib.parse().ok()?,
    };
    value.validate().ok()?;
    Some(value)
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Language {
    #[default]
    Deutsch,
    English,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Design {
    #[default]
    Studio,
    Contrast,
    Graphite,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SsdMode {
    Auto,
    Fixed,
    Disabled,
}

pub const SSD_GIB_RANGE: std::ops::RangeInclusive<u64> = 1..=65_536;

#[derive(Clone, Debug, PartialEq)]
pub struct Preferences {
    pub render: DeviceChoice,
    pub compute: DeviceChoice,
    pub language: Language,
    pub design: Design,
    pub scale: f32,
    pub compact: bool,
    pub floating_tools: bool,
    pub performance: u8,
    pub capture: CaptureProfile,
    pub recording: RecordingSettings,
    pub ssd_mode: SsdMode,
    pub ssd_gib: u64,
    pub controls: Controls,
}

impl Default for Preferences {
    fn default() -> Self {
        Self {
            render: DeviceChoice::Auto,
            compute: DeviceChoice::Auto,
            language: Language::default(),
            design: Design::default(),
            scale: 1.0,
            compact: false,
            floating_tools: false,
            performance: 0,
            capture: CaptureProfile::Standard,
            recording: RecordingSettings::default(),
            ssd_mode: SsdMode::Fixed,
            ssd_gib: 16,
            controls: Controls::default(),
        }
    }
}

impl Preferences {
    pub(crate) fn ssd_limit_mib(&self) -> Option<u64> {
        match self.ssd_mode {
            SsdMode::Auto => None,
            SsdMode::Fixed => Some(self.ssd_gib * 1024),
            SsdMode::Disabled => Some(0),
        }
    }

    pub fn text<'a>(&self, de: &'a str, en: &'a str) -> &'a str {
        match self.language {
            Language::Deutsch => de,
            Language::English => en,
        }
    }

    pub fn load() -> Self {
        config_path().map_or_else(Self::default, |path| Self::load_from(&path))
    }

    pub fn save(&self) -> Result<(), String> {
        let path = config_path().ok_or("Neither XDG_CONFIG_HOME nor HOME is available")?;
        self.save_to(&path)
            .map_err(|err| format!("{}: {err}", path.display()))
    }

    fn load_from(path: &Path) -> Self {
        fs::read_to_string(path).map_or_else(|_| Self::default(), |text| Self::parse(&text))
    }

    fn parse(text: &str) -> Self {
        let mut legacy_high_end = false;
        let mut prefs = Self {
            controls: Controls::parse(text),
            ..Self::default()
        };
        for (key, value) in text.lines().filter_map(|line| line.split_once('=')) {
            match (key.trim(), value.trim()) {
                ("render", v) => prefs.render = parse_device(v),
                ("compute", v) => prefs.compute = parse_device(v),
                ("language", "en") => prefs.language = Language::English,
                ("design", "contrast") => prefs.design = Design::Contrast,
                ("design", "graphite") => prefs.design = Design::Graphite,
                ("scale", v) => prefs.scale = v.parse().unwrap_or(1.0),
                ("performance", v) => {
                    prefs.performance = v.parse().ok().filter(|n: &u8| *n <= 5).unwrap_or(0)
                }
                ("floating_tools", "true") => prefs.floating_tools = true,
                ("compact", v) => prefs.compact = v == "true",
                ("ssd_mode", v) => prefs.ssd_mode = match v {
                    "auto" => SsdMode::Auto,
                    "disabled" => SsdMode::Disabled,
                    _ => SsdMode::Fixed,
                },
                ("ssd_gib", v) => prefs.ssd_gib = v.parse().unwrap_or(prefs.ssd_gib),
                ("recording", v) => prefs.recording = parse_recording(v).unwrap_or_default(),
                ("capture", v) => {
                    legacy_high_end = v == "high-end";
                    prefs.capture = match v {
                        "raw-archive" | "high-end" => CaptureProfile::RawArchive,
                        _ => CaptureProfile::Standard,
                    };
                }
                _ => {}
            }
        }
        // The old default wrote high-end/full:0 even without a user choice.
        if legacy_high_end && prefs.recording.mode == RecordingMode::Full && prefs.recording.buffer_mib == 0 {
            prefs.capture = CaptureProfile::Standard;
        }
        prefs.normalized()
    }

    fn normalized(mut self) -> Self {
        if self.capture == CaptureProfile::Standard {
            self.recording.mode = RecordingMode::Standard;
        }
        self.capture = CaptureProfile::from_recording(self.recording);
        if self.render == DeviceChoice::Cpu {
            self.render = DeviceChoice::Auto;
        }
        self.ssd_gib = self.ssd_gib.clamp(*SSD_GIB_RANGE.start(), *SSD_GIB_RANGE.end());
        self.scale = if self.scale.is_nan() {
            1.0
        } else {
            self.scale.clamp(0.8, 1.5)
        };
        self
    }

    fn serialize(&self) -> String {
        let prefs = self.clone().normalized();
        let design = match prefs.design {
            Design::Studio => "studio",
            Design::Contrast => "contrast",
            Design::Graphite => "graphite",
        };
        format!(
            "render={}\ncompute={}\nlanguage={}\ndesign={design}\nscale={}\ncompact={}\nfloating_tools={}\nperformance={}\ncapture={}\nrecording={}\nssd_mode={}\nssd_gib={}\n{}",
            device_name(&prefs.render),
            device_name(&prefs.compute),
            prefs.text("de", "en"),
            prefs.scale,
            prefs.compact,
            prefs.floating_tools,
            prefs.performance,
            match prefs.capture {
                CaptureProfile::Standard => "standard",
                CaptureProfile::RawArchive => "raw-archive",
            },
            recording_key(prefs.recording),
            match prefs.ssd_mode {
                SsdMode::Auto => "auto",
                SsdMode::Fixed => "fixed",
                SsdMode::Disabled => "disabled",
            },
            prefs.ssd_gib,
            prefs.controls.serialize(),
        )
    }

    fn save_to(&self, path: &Path) -> io::Result<()> {
        save_atomic(path, self.serialize().as_bytes())
    }
}

pub(crate) fn save_atomic(path: &Path, data: &[u8]) -> io::Result<()> {
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let dir = path.parent().ok_or(io::ErrorKind::InvalidInput)?;
    fs::create_dir_all(dir)?;
    // Exclusive creation keeps concurrent saves independent, even after a crash.
    let (tmp, mut file) = loop {
        let id = NEXT.fetch_add(1, Ordering::Relaxed);
        let tmp = dir.join(format!(".preferences-{}-{id}.tmp", std::process::id()));
        match fs::File::create_new(&tmp) {
            Ok(file) => break (tmp, file),
            Err(err) if err.kind() == io::ErrorKind::AlreadyExists => continue,
            Err(err) => return Err(err),
        }
    };
    let result = file
        .write_all(data)
        .and_then(|_| file.sync_all())
        .and_then(|_| fs::rename(&tmp, path));
    if result.is_err() {
        let _ = fs::remove_file(tmp);
    }
    result
}

pub(crate) fn config_path() -> Option<PathBuf> {
    let absolute = |name| {
        std::env::var_os(name)
            .map(PathBuf::from)
            .filter(|p| p.is_absolute())
    };
    let root = absolute("XDG_CONFIG_HOME")
        .or_else(|| absolute("HOME").map(|home| home.join(".config")))?;
    Some(root.join("creality-raptor-reverse/preferences.conf"))
}

fn device_name(choice: &DeviceChoice) -> String {
    match choice {
        DeviceChoice::Auto => "auto".into(),
        DeviceChoice::Cpu => "cpu".into(),
        DeviceChoice::Adapter { vendor, device } => format!("{vendor}:{device}"),
    }
}

fn parse_device(value: &str) -> DeviceChoice {
    if value == "cpu" {
        DeviceChoice::Cpu
    } else if let Some((vendor, device)) = value.split_once(':')
        && let (Ok(vendor), Ok(device)) = (vendor.parse(), device.parse())
    {
        DeviceChoice::Adapter { vendor, device }
    } else {
        DeviceChoice::Auto
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recording_legacy_and_invalid_settings_default_to_no_raw() {
        for text in ["capture=classic", "recording=standard:500", "recording=unknown:512"] {
            let recording = Preferences::parse(text).recording;
            assert_eq!(recording.mode, RecordingMode::Standard);
            assert_eq!(recording.buffer_mib, 0);
        }
        for mode in [RecordingMode::Standard, RecordingMode::Full, RecordingMode::Diagnostics] {
            for buffer_mib in [0, 256, 512, 1024, 2048, 4096] {
                let recording = RecordingSettings { mode, buffer_mib };
                let prefs = Preferences { capture: CaptureProfile::from_recording(recording), recording, ..Default::default() };
                assert_eq!(Preferences::parse(&prefs.serialize()).recording, recording);
            }
        }
    }

    #[test]
    fn ssd_modes_and_fixed_limit_survive_preferences_roundtrip() {
        for mode in ["auto", "fixed", "disabled"] {
            let prefs = Preferences::parse(&format!("ssd_mode={mode}\nssd_gib=37"));
            let saved = prefs.serialize();
            assert!(saved.lines().any(|line| line == format!("ssd_mode={mode}")));
            assert!(saved.lines().any(|line| line == "ssd_gib=37"));
            assert_eq!(Preferences::parse(&saved), prefs);
        }
    }

    #[test]
    fn ssd_startup_limits_are_bounded_and_in_mib() {
        assert_eq!(Preferences::parse("language=en").ssd_limit_mib(), Some(16 * 1024));
        assert_eq!(Preferences::parse("ssd_mode=auto").ssd_limit_mib(), None);
        assert_eq!(Preferences::parse("ssd_mode=invalid").ssd_limit_mib(), Some(16 * 1024));
        assert_eq!(Preferences::parse("ssd_mode=disabled").ssd_limit_mib(), Some(0));
        for (value, gib) in [("invalid", 16), ("0", 1), ("37", 37), ("65537", 65_536)] {
            let prefs = Preferences::parse(&format!("ssd_mode=fixed\nssd_gib={value}"));
            assert_eq!(prefs.ssd_limit_mib(), Some(gib * 1024));
        }
    }

    #[test]
    fn controls_survive_preferences_roundtrip() {
        let ortho = Preferences::parse("projection=orthographic\nnavigation=left,right,-1.5");
        assert!(ortho.serialize().contains("projection=orthographic\n"));
        assert_eq!(Preferences::parse(&ortho.serialize()), ortho);
        let prefs = Preferences::parse("navigation=left,right,-1.5\nhotkey.fit=Alt+F");
        assert!(prefs.serialize().contains("navigation=left,right,-1.5\n"));
        assert!(prefs.serialize().contains("hotkey.fit=Alt+F\n"));
        assert_eq!(Preferences::parse(&prefs.serialize()), prefs);
    }

    #[test]
    fn defaults_and_translation() {
        let mut prefs = Preferences::default();
        assert_eq!(prefs.render, DeviceChoice::Auto);
        assert_eq!(prefs.compute, DeviceChoice::Auto);
        assert_eq!(prefs.language, Language::Deutsch);
        assert_eq!(prefs.design, Design::Studio);
        assert_eq!(prefs.scale, 1.0);
        assert!(!prefs.compact);
        assert_eq!(prefs.text("Ja", "Yes"), "Ja");
        prefs.language = Language::English;
        assert_eq!(prefs.text("Ja", "Yes"), "Yes");
    }

    #[test]
    fn laser_plus_round_trip_preserves_inspector_and_preview() {
        let prefs = Preferences::parse("performance=3\ncapture=laser-plus\nfloating_tools=true\n");
        assert_eq!(prefs.capture, CaptureProfile::Standard);
        assert!(prefs.floating_tools);
        assert_eq!(prefs.performance, 3);
        assert_eq!(Preferences::parse(&prefs.serialize()), prefs);
    }

    #[test]
    fn legacy_defaults_never_opt_into_raw() {
        for old in ["classic", "laser-plus", "high-end"] {
            let prefs = Preferences::parse(&format!("capture={old}\nrecording=full:0"));
            assert_eq!(prefs.recording.mode, RecordingMode::Standard);
        }
        assert_eq!(Preferences::parse("capture=high-end\nrecording=diagnostics:512").capture, CaptureProfile::RawArchive);
        for value in ["performance=1", "capture=unknown", "capture=high-end"] {
            assert_eq!(Preferences::parse(value).capture, CaptureProfile::Standard);
        }
        let prefs = Preferences::parse("performance=5\ncapture=classic\n");
        assert_eq!(prefs.capture, CaptureProfile::Standard);
        assert_eq!(prefs.performance, 5);
        assert_eq!(Preferences::parse(&prefs.serialize()), prefs);
    }
    #[test]
    fn performance_round_trip_and_default() {
        assert!(
            Preferences::default()
                .serialize()
                .contains("performance=0\n")
        );
        for i in 1..=5 {
            let s = format!("performance={i}\n");
            assert!(Preferences::parse(&s).serialize().contains(&s));
        }
        assert_eq!(Preferences::parse("performance=66"), Preferences::default());
    }
    #[test]
    fn floating_inspector_survives_preferences_roundtrip() {
        let saved = Preferences::parse("floating_tools=true").serialize();
        assert!(saved.contains("floating_tools=true\n"));
    }

    #[test]
    fn save_replaces_file_without_changing_old_readers() {
        let dir = std::env::temp_dir().join(format!("scan-prefs-{}", std::process::id()));
        fs::create_dir(&dir).unwrap();
        let path = dir.join("config/preferences.conf");
        assert_eq!(Preferences::load_from(&path), Preferences::default());
        let mut prefs = Preferences {
            render: DeviceChoice::Adapter {
                vendor: 1,
                device: u32::MAX,
            },
            compute: DeviceChoice::Cpu,
            language: Language::English,
            design: Design::Graphite,
            scale: 1.25,
            compact: true,
            floating_tools: true,
            performance: 4,
            capture: CaptureProfile::RawArchive,
            recording: RecordingSettings { mode: RecordingMode::Diagnostics, buffer_mib: 1024 },
            ssd_mode: SsdMode::Fixed,
            ssd_gib: 65_536,
            controls: Controls::parse("navigation=right,middle,-2\nhotkey.open=Ctrl+P"),
        };
        prefs.save_to(&path).unwrap();
        let old = dir.join("old");
        fs::hard_link(&path, &old).unwrap();
        let first = prefs.clone();
        prefs.design = Design::Contrast;
        prefs.ssd_mode = SsdMode::Disabled;
        prefs.compute = prefs.render.clone();
        prefs.save_to(&path).unwrap();
        assert_eq!(Preferences::load_from(&path), prefs);
        assert_eq!(Preferences::load_from(&old), first);
        assert!(prefs.save_to(&dir.join("config")).is_err());
        assert_eq!(fs::read_dir(&dir).unwrap().count(), 2);
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn invalid_render_and_scale_are_sanitized_in_both_directions() {
        for (scale, expected) in [(0.1, 0.8), (2.0, 1.5), (f32::NAN, 1.0)] {
            let parsed = Preferences::parse(&format!(
                "render=cpu\nscale={scale}\ncompute=12:x\ncompact=true"
            ));
            assert_eq!(parsed.render, DeviceChoice::Auto);
            assert_eq!(parsed.compute, DeviceChoice::Auto);
            assert_eq!(parsed.scale, expected);
            assert!(parsed.compact);
            let prefs = Preferences {
                render: DeviceChoice::Cpu,
                scale,
                ..Preferences::default()
            };
            let saved = prefs.serialize();
            assert!(saved.contains("render=auto\n"));
            assert!(saved.contains(&format!("scale={expected}\n")));
        }
    }
}
