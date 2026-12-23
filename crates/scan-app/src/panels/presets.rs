//! Persistent scan presets (built-in + user-saved in `~/.config/open3dscan/scan_presets.ini`).

use std::path::PathBuf;

use scan_api::{ButtonMappingConfig, DetectionTuning, ScannerButtonAction};

#[derive(Debug, Clone, PartialEq)]
pub struct ScanPreset {
    pub name: String,
    pub builtin: bool,
    pub auto_exposure: bool,
    pub exposure_us: u32,
    pub gain: u32,
    pub prune_noise_voxels: bool,
    pub tuning: DetectionTuning,
}

impl ScanPreset {
    pub fn builtins() -> Vec<Self> {
        vec![
            Self {
                name: "Standard (Default)".into(),
                builtin: true,
                auto_exposure: true,
                exposure_us: 2403,
                gain: 1000,
                prune_noise_voxels: true,
                tuning: DetectionTuning::default(),
            },
            Self {
                name: "3D-Scanspray (Matt / Weiß)".into(),
                builtin: true,
                auto_exposure: false,
                exposure_us: 1400,
                gain: 2000,
                prune_noise_voxels: true,
                tuning: DetectionTuning {
                    marker_threshold_min: 110,
                    marker_threshold_offset: 28,
                    laser_threshold_min: 28,
                    laser_threshold_offset: 12,
                    live_voxel_mm: 0.3,
                },
            },
            Self {
                name: "Dunkles / Schwarzes Bauteil".into(),
                builtin: true,
                auto_exposure: false,
                exposure_us: 2800,
                gain: 5000,
                prune_noise_voxels: true,
                tuning: DetectionTuning {
                    marker_threshold_min: 95,
                    marker_threshold_offset: 24,
                    laser_threshold_min: 14,
                    laser_threshold_offset: 6,
                    live_voxel_mm: 0.5,
                },
            },
            Self {
                name: "Glänzend / Metallisch".into(),
                builtin: true,
                auto_exposure: false,
                exposure_us: 1200,
                gain: 1500,
                prune_noise_voxels: true,
                tuning: DetectionTuning {
                    marker_threshold_min: 135,
                    marker_threshold_offset: 36,
                    laser_threshold_min: 36,
                    laser_threshold_offset: 16,
                    live_voxel_mm: 0.4,
                },
            },
        ]
    }
}

pub struct PresetStore {
    pub presets: Vec<ScanPreset>,
    path: PathBuf,
}

impl Default for PresetStore {
    fn default() -> Self {
        let path = presets_file_path();
        let mut presets = ScanPreset::builtins();
        presets.extend(load_custom_presets(&path));
        Self { presets, path }
    }
}

impl PresetStore {
    pub fn save_custom(&mut self, mut preset: ScanPreset) {
        preset.builtin = false;
        let name = preset.name.trim().to_string();
        if name.is_empty() {
            return;
        }
        preset.name = name;
        if let Some(existing) = self
            .presets
            .iter_mut()
            .find(|p| !p.builtin && p.name.eq_ignore_ascii_case(&preset.name))
        {
            *existing = preset;
        } else {
            self.presets.push(preset);
        }
        let _ = write_custom_presets(&self.path, &self.presets);
    }

    pub fn delete_custom(&mut self, name: &str) {
        let before = self.presets.len();
        self.presets.retain(|p| p.builtin || p.name != name);
        if self.presets.len() != before {
            let _ = write_custom_presets(&self.path, &self.presets);
        }
    }
}

fn presets_file_path() -> PathBuf {
    if let Ok(xdg) = std::env::var("XDG_CONFIG_HOME")
        && !xdg.is_empty()
    {
        return PathBuf::from(xdg)
            .join("open3dscan")
            .join("scan_presets.ini");
    }
    if let Ok(home) = std::env::var("HOME") {
        return PathBuf::from(home)
            .join(".config")
            .join("open3dscan")
            .join("scan_presets.ini");
    }
    PathBuf::from("scan_presets.ini")
}

fn load_custom_presets(path: &PathBuf) -> Vec<ScanPreset> {
    let Ok(text) = std::fs::read_to_string(path) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    let mut cur: Option<ScanPreset> = None;
    for raw_line in text.lines() {
        let line = raw_line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        if line.starts_with('[') && line.ends_with(']') {
            if let Some(p) = cur.take() {
                out.push(p);
            }
            let name = line[1..line.len() - 1].trim().to_string();
            if !name.is_empty() {
                cur = Some(ScanPreset {
                    name,
                    builtin: false,
                    auto_exposure: true,
                    exposure_us: 2403,
                    gain: 1000,
                    prune_noise_voxels: true,
                    tuning: DetectionTuning::default(),
                });
            }
            continue;
        }
        if let Some(p) = cur.as_mut()
            && let Some((k, v)) = line.split_once('=')
        {
            let k = k.trim();
            let v = v.trim();
            match k {
                "auto_exposure" => {
                    if let Ok(b) = v.parse() {
                        p.auto_exposure = b;
                    }
                }
                "exposure_us" => {
                    if let Ok(n) = v.parse() {
                        p.exposure_us = n;
                    }
                }
                "gain" => {
                    if let Ok(n) = v.parse() {
                        p.gain = n;
                    }
                }
                "prune_noise_voxels" => {
                    if let Ok(b) = v.parse() {
                        p.prune_noise_voxels = b;
                    }
                }
                "marker_threshold_min" => {
                    if let Ok(n) = v.parse() {
                        p.tuning.marker_threshold_min = n;
                    }
                }
                "marker_threshold_offset" => {
                    if let Ok(n) = v.parse() {
                        p.tuning.marker_threshold_offset = n;
                    }
                }
                "laser_threshold_min" => {
                    if let Ok(n) = v.parse() {
                        p.tuning.laser_threshold_min = n;
                    }
                }
                "laser_threshold_offset" => {
                    if let Ok(n) = v.parse() {
                        p.tuning.laser_threshold_offset = n;
                    }
                }
                "live_voxel_mm" => {
                    if let Ok(n) = v.parse() {
                        p.tuning.live_voxel_mm = n;
                    }
                }
                _ => {}
            }
        }
    }
    if let Some(p) = cur {
        out.push(p);
    }
    out
}

fn write_custom_presets(path: &PathBuf, presets: &[ScanPreset]) -> std::io::Result<()> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)?;
    }
    let mut out = String::from("# Open3DScan custom scan presets\n");
    for p in presets.iter().filter(|p| !p.builtin) {
        let safe_name = p.name.replace(['[', ']', '\n', '\r'], " ");
        out.push_str(&format!("\n[{safe_name}]\n"));
        out.push_str(&format!("auto_exposure = {}\n", p.auto_exposure));
        out.push_str(&format!("exposure_us = {}\n", p.exposure_us));
        out.push_str(&format!("gain = {}\n", p.gain));
        out.push_str(&format!("prune_noise_voxels = {}\n", p.prune_noise_voxels));
        out.push_str(&format!(
            "marker_threshold_min = {}\n",
            p.tuning.marker_threshold_min
        ));
        out.push_str(&format!(
            "marker_threshold_offset = {}\n",
            p.tuning.marker_threshold_offset
        ));
        out.push_str(&format!(
            "laser_threshold_min = {}\n",
            p.tuning.laser_threshold_min
        ));
        out.push_str(&format!(
            "laser_threshold_offset = {}\n",
            p.tuning.laser_threshold_offset
        ));
        out.push_str(&format!("live_voxel_mm = {:.2}\n", p.tuning.live_voxel_mm));
    }
    std::fs::write(path, out)
}

fn button_config_path() -> PathBuf {
    presets_file_path().with_file_name("button_config.ini")
}

pub fn load_button_config() -> ButtonMappingConfig {
    let mut cfg = ButtonMappingConfig::default();
    let Ok(text) = std::fs::read_to_string(button_config_path()) else {
        return cfg;
    };
    for raw in text.lines() {
        let line = raw.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        if let Some((k, v)) = line.split_once('=') {
            let k = k.trim();
            let v = v.trim();
            match k {
                "center_short" => {
                    if let Some(a) = ScannerButtonAction::from_key(v) {
                        cfg.center_short = a;
                    }
                }
                "center_long" => {
                    if let Some(a) = ScannerButtonAction::from_key(v) {
                        cfg.center_long = a;
                    }
                }
                "brightness_up" => {
                    if let Some(a) = ScannerButtonAction::from_key(v) {
                        cfg.brightness_up = a;
                    }
                }
                "brightness_down" => {
                    if let Some(a) = ScannerButtonAction::from_key(v) {
                        cfg.brightness_down = a;
                    }
                }
                "zoom_in" => {
                    if let Some(a) = ScannerButtonAction::from_key(v) {
                        cfg.zoom_in = a;
                    }
                }
                "zoom_out" => {
                    if let Some(a) = ScannerButtonAction::from_key(v) {
                        cfg.zoom_out = a;
                    }
                }
                "exposure_step_us" => {
                    if let Ok(n) = v.parse::<u32>() {
                        cfg.exposure_step_us = n.clamp(50, 1000);
                    }
                }
                "center_double_press_stop" => {
                    if let Ok(b) = v.parse() {
                        cfg.center_double_press_stop = b;
                    }
                }
                "double_press_ms" => {
                    if let Ok(n) = v.parse::<u32>() {
                        cfg.double_press_ms = n.clamp(250, 1000);
                    }
                }
                _ => {}
            }
        }
    }
    cfg
}

pub fn save_button_config(cfg: &ButtonMappingConfig) {
    let path = button_config_path();
    if let Some(parent) = path.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    let out = format!(
        "# Open3DScan Raptor physical button bindings\n\
center_short = {}\n\
center_long = {}\n\
brightness_up = {}\n\
brightness_down = {}\n\
zoom_in = {}\n\
zoom_out = {}\n\
exposure_step_us = {}\n\
center_double_press_stop = {}\n\
double_press_ms = {}\n",
        cfg.center_short.as_key(),
        cfg.center_long.as_key(),
        cfg.brightness_up.as_key(),
        cfg.brightness_down.as_key(),
        cfg.zoom_in.as_key(),
        cfg.zoom_out.as_key(),
        cfg.exposure_step_us,
        cfg.center_double_press_stop,
        cfg.double_press_ms,
    );
    let _ = std::fs::write(path, out);
}
