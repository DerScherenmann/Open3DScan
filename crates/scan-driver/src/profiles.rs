//! Static device profile loader for Orbbec / Creality 3D scanners.
//!
//! Reads declarative scanner specifications from `profiles/orbbec_scanners.toml`
//! (embedded at compile time via `include_str!`, with optional runtime loading
//! from disk) without pulling in external serialization crates.

use std::collections::HashMap;
use std::fs;
use std::path::Path;

use scan_api::{ScanMode, ScannerCapabilities, TrackingMode};

use crate::drivers::orbbec_family::{ModeSpec, OrbbecScannerSpec};
use crate::traits::ScannerComputeOverrides;
use crate::transport::orbbec_xu::{ORBBEC_XU_UNIT, WorkMode};

/// Compile-time embedded static profile database (`crates/scan-driver/profiles/orbbec_scanners.toml`).
pub const BUILTIN_ORBBEC_PROFILES_TOML: &str = include_str!("../profiles/orbbec_scanners.toml");

/// Load all built-in Orbbec / Creality scanner specifications from the static profile file.
pub fn load_builtin_orbbec_specs() -> Vec<OrbbecScannerSpec> {
    parse_orbbec_profiles(BUILTIN_ORBBEC_PROFILES_TOML)
        .expect("built-in profiles/orbbec_scanners.toml must be valid")
}

/// Load Orbbec / Creality scanner specifications from an external TOML profile file.
pub fn load_orbbec_profiles_from_path(path: &Path) -> Result<Vec<OrbbecScannerSpec>, String> {
    let contents = fs::read_to_string(path)
        .map_err(|e| format!("failed to read profile file {}: {e}", path.display()))?;
    parse_orbbec_profiles(&contents)
}

/// Parse an `orbbec_scanners.toml` document into [`OrbbecScannerSpec`] entries.
pub fn parse_orbbec_profiles(input: &str) -> Result<Vec<OrbbecScannerSpec>, String> {
    #[derive(Default)]
    struct RawScanner {
        fields: HashMap<String, String>,
        modes: Vec<HashMap<String, String>>,
    }

    let mut raw_scanners: Vec<RawScanner> = Vec::new();
    let mut in_mode = false;

    for (line_idx, raw_line) in input.lines().enumerate() {
        let line_no = line_idx + 1;
        let line = strip_comment(raw_line).trim();
        if line.is_empty() {
            continue;
        }
        if line == "[[scanner]]" {
            raw_scanners.push(RawScanner::default());
            in_mode = false;
            continue;
        }
        if line == "[[scanner.mode]]" {
            let current = raw_scanners.last_mut().ok_or_else(|| {
                format!("line {line_no}: [[scanner.mode]] before any [[scanner]]")
            })?;
            current.modes.push(HashMap::new());
            in_mode = true;
            continue;
        }
        let (key, val) = line
            .split_once('=')
            .ok_or_else(|| format!("line {line_no}: expected `key = value`, got `{line}`"))?;
        let key = key.trim().to_string();
        let val = val.trim().to_string();
        let current = raw_scanners
            .last_mut()
            .ok_or_else(|| format!("line {line_no}: key `{key}` before any [[scanner]]"))?;
        if in_mode {
            let mode_map = current.modes.last_mut().ok_or_else(|| {
                format!("line {line_no}: internal parser error: missing mode table")
            })?;
            mode_map.insert(key, val);
        } else {
            current.fields.insert(key, val);
        }
    }

    let mut specs = Vec::with_capacity(raw_scanners.len());
    for (idx, raw) in raw_scanners.into_iter().enumerate() {
        let f = &raw.fields;
        let driver_id = req_str(f, "driver_id", idx)?;
        let display_name = req_str(f, "display_name", idx)?;
        let vid = parse_u16(&req_val(f, "vid", &driver_id)?)?;
        let pids = parse_u16_array(&req_val(f, "pids", &driver_id)?)?;
        let verified = opt_bool(f, "verified", false)?;
        let xu_unit_id = opt_u8(f, "xu_unit_id", ORBBEC_XU_UNIT)?;
        let ir1_ifaces = opt_u8_array(f, "ir1_ifaces", &[0, 1])?;
        let ir2_ifaces = opt_u8_array(f, "ir2_ifaces", &[2, 3])?;
        let rgb_ifaces = opt_u8_array(f, "rgb_ifaces", &[4, 5])?;
        let hid_interface = match f.get("hid_interface") {
            Some(v) => Some(parse_u8(v)?),
            None => None,
        };
        let laser_flash_addr = opt_u32(f, "laser_flash_addr", 0x0020_0000)?;
        let laser_flash_len = opt_u32(f, "laser_flash_len", 16_384)? as usize;
        let mode_switch_settle_ms = opt_u64(f, "mode_switch_settle_ms", 360)?;

        let mut modes = Vec::with_capacity(raw.modes.len());
        for (m_idx, mf) in raw.modes.iter().enumerate() {
            let scan_mode = parse_scan_mode(&req_str(mf, "scan_mode", m_idx)?)?;
            let work_mode = parse_work_mode(&req_str(mf, "work_mode", m_idx)?)?;
            let work_mode_name = match mf.get("work_mode_name") {
                Some(v) => parse_str(v)?,
                None => work_mode.as_str().to_string(),
            };
            let width = parse_u32(&req_val(mf, "width", &driver_id)?)?;
            let height = parse_u32(&req_val(mf, "height", &driver_id)?)?;
            let fps = parse_u32(&req_val(mf, "fps", &driver_id)?)?;
            let depth_min_mm = opt_f32(mf, "depth_min_mm", 150.0)?;
            let depth_max_mm = opt_f32(mf, "depth_max_mm", 400.0)?;
            modes.push(ModeSpec {
                scan_mode,
                work_mode,
                work_mode_name,
                width,
                height,
                fps,
                depth_min_mm,
                depth_max_mm,
            });
        }

        let supported_modes: Vec<ScanMode> = modes.iter().map(|m| m.scan_mode).collect();
        let mode_working_distance_mm: Vec<(ScanMode, [f32; 2])> = modes
            .iter()
            .map(|m| (m.scan_mode, [m.depth_min_mm, m.depth_max_mm]))
            .collect();
        let supported_tracking = match f.get("supported_tracking") {
            Some(v) => parse_str_array(v)?
                .iter()
                .map(|s| parse_tracking_mode(s))
                .collect::<Result<Vec<_>, _>>()?,
            None => vec![
                TrackingMode::Marker,
                TrackingMode::Geometry,
                TrackingMode::Texture,
            ],
        };

        let exposure = opt_u32_pair(f, "exposure_range_us", (100, 12000))?;
        let ae_laser_range_us = opt_u32_pair(f, "ae_laser_range_us", (1000, 3000))?;
        let ae_nir_max_us = opt_u32(f, "ae_nir_max_us", 3000)?;
        let gain = opt_u32_pair(f, "gain_range", (1000, 15000))?;
        let working_distance_mm = opt_f32_pair(f, "working_distance_mm", [150.0, 400.0])?;
        let distance_bar_range_mm = opt_f32_pair(f, "distance_bar_range_mm", [100.0, 500.0])?;

        let capabilities = ScannerCapabilities {
            supported_modes,
            supported_tracking,
            has_imu: opt_bool(f, "has_imu", true)?,
            has_rgb: opt_bool(f, "has_rgb", true)?,
            has_physical_buttons: opt_bool(f, "has_physical_buttons", true)?,
            laser_power_supported: opt_bool(f, "laser_power_supported", false)?,
            exposure_range_us: exposure,
            ae_laser_range_us,
            ae_nir_max_us,
            gain_range: gain,
            working_distance_mm,
            distance_bar_range_mm,
            mode_working_distance_mm,
            optical_to_front_mm: opt_f32(f, "optical_to_front_mm", 0.0)?,
        };

        let mut default_overrides = ScannerComputeOverrides::default();
        if let Some(v) = f.get("nir_z_min_mm") {
            default_overrides.nir_z_min_mm = parse_f32(v)?;
        }
        if let Some(v) = f.get("nir_z_max_mm") {
            default_overrides.nir_z_max_mm = parse_f32(v)?;
        }
        if let Some(v) = f.get("marker_use_nir_detector") {
            default_overrides.marker_use_nir_detector = parse_bool(v)?;
        }

        specs.push(OrbbecScannerSpec {
            driver_id,
            display_name,
            vid,
            pids,
            verified,
            xu_unit_id,
            ir1_ifaces,
            ir2_ifaces,
            rgb_ifaces,
            hid_interface,
            laser_flash_addr,
            laser_flash_len,
            mode_switch_settle_ms,
            modes,
            capabilities,
            default_overrides,
        });
    }

    Ok(specs)
}

fn strip_comment(line: &str) -> &str {
    let mut in_quotes = false;
    for (i, ch) in line.char_indices() {
        match ch {
            '"' => in_quotes = !in_quotes,
            '#' if !in_quotes => return &line[..i],
            _ => {}
        }
    }
    line
}

fn req_val(map: &HashMap<String, String>, key: &str, ctx: &str) -> Result<String, String> {
    map.get(key)
        .cloned()
        .ok_or_else(|| format!("scanner `{ctx}`: missing required key `{key}`"))
}

fn req_str(map: &HashMap<String, String>, key: &str, idx: usize) -> Result<String, String> {
    let raw = map
        .get(key)
        .ok_or_else(|| format!("entry #{idx}: missing required string key `{key}`"))?;
    parse_str(raw)
}

fn parse_str(raw: &str) -> Result<String, String> {
    let s = raw.trim();
    if s.len() >= 2 && s.starts_with('"') && s.ends_with('"') {
        Ok(s[1..s.len() - 1].to_string())
    } else {
        Err(format!("expected quoted string, got `{raw}`"))
    }
}

fn parse_bool(raw: &str) -> Result<bool, String> {
    match raw.trim() {
        "true" => Ok(true),
        "false" => Ok(false),
        other => Err(format!("expected bool, got `{other}`")),
    }
}

fn opt_bool(map: &HashMap<String, String>, key: &str, default: bool) -> Result<bool, String> {
    match map.get(key) {
        Some(v) => parse_bool(v),
        None => Ok(default),
    }
}

fn parse_u64(raw: &str) -> Result<u64, String> {
    let s = raw.trim().replace('_', "");
    if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        u64::from_str_radix(hex, 16).map_err(|e| format!("invalid hex integer `{raw}`: {e}"))
    } else {
        s.parse::<u64>()
            .map_err(|e| format!("invalid integer `{raw}`: {e}"))
    }
}

fn parse_u32(raw: &str) -> Result<u32, String> {
    u32::try_from(parse_u64(raw)?).map_err(|_| format!("u32 overflow: `{raw}`"))
}

fn parse_u16(raw: &str) -> Result<u16, String> {
    u16::try_from(parse_u64(raw)?).map_err(|_| format!("u16 overflow: `{raw}`"))
}

fn parse_u8(raw: &str) -> Result<u8, String> {
    u8::try_from(parse_u64(raw)?).map_err(|_| format!("u8 overflow: `{raw}`"))
}

fn opt_u8(map: &HashMap<String, String>, key: &str, default: u8) -> Result<u8, String> {
    match map.get(key) {
        Some(v) => parse_u8(v),
        None => Ok(default),
    }
}

fn opt_u32(map: &HashMap<String, String>, key: &str, default: u32) -> Result<u32, String> {
    match map.get(key) {
        Some(v) => parse_u32(v),
        None => Ok(default),
    }
}

fn opt_u64(map: &HashMap<String, String>, key: &str, default: u64) -> Result<u64, String> {
    match map.get(key) {
        Some(v) => parse_u64(v),
        None => Ok(default),
    }
}

fn parse_f32(raw: &str) -> Result<f32, String> {
    raw.trim()
        .parse::<f32>()
        .map_err(|e| format!("invalid float `{raw}`: {e}"))
}

fn opt_f32(map: &HashMap<String, String>, key: &str, default: f32) -> Result<f32, String> {
    match map.get(key) {
        Some(v) => parse_f32(v),
        None => Ok(default),
    }
}

fn split_array(raw: &str) -> Result<Vec<&str>, String> {
    let s = raw.trim();
    if !(s.starts_with('[') && s.ends_with(']')) {
        return Err(format!("expected `[...]`, got `{raw}`"));
    }
    let inner = s[1..s.len() - 1].trim();
    if inner.is_empty() {
        return Ok(Vec::new());
    }
    Ok(inner.split(',').map(str::trim).collect())
}

fn parse_u16_array(raw: &str) -> Result<Vec<u16>, String> {
    split_array(raw)?.into_iter().map(parse_u16).collect()
}

fn parse_u8_array(raw: &str) -> Result<Vec<u8>, String> {
    split_array(raw)?.into_iter().map(parse_u8).collect()
}

fn opt_u8_array(
    map: &HashMap<String, String>,
    key: &str,
    default: &[u8],
) -> Result<Vec<u8>, String> {
    match map.get(key) {
        Some(v) => parse_u8_array(v),
        None => Ok(default.to_vec()),
    }
}

fn parse_str_array(raw: &str) -> Result<Vec<String>, String> {
    split_array(raw)?.into_iter().map(parse_str).collect()
}

fn opt_u32_pair(
    map: &HashMap<String, String>,
    key: &str,
    default: (u32, u32),
) -> Result<(u32, u32), String> {
    match map.get(key) {
        Some(v) => {
            let elems = split_array(v)?;
            if elems.len() != 2 {
                return Err(format!("key `{key}` expects 2 elements, got {}", elems.len()));
            }
            Ok((parse_u32(elems[0])?, parse_u32(elems[1])?))
        }
        None => Ok(default),
    }
}

fn opt_f32_pair(
    map: &HashMap<String, String>,
    key: &str,
    default: [f32; 2],
) -> Result<[f32; 2], String> {
    match map.get(key) {
        Some(v) => {
            let elems = split_array(v)?;
            if elems.len() != 2 {
                return Err(format!("key `{key}` expects 2 elements, got {}", elems.len()));
            }
            Ok([parse_f32(elems[0])?, parse_f32(elems[1])?])
        }
        None => Ok(default),
    }
}

fn parse_scan_mode(s: &str) -> Result<ScanMode, String> {
    match s {
        "blue_laser_7_line" => Ok(ScanMode::BlueLaser7Line),
        "blue_laser_cross_lines" => Ok(ScanMode::BlueLaserCrossLines),
        "nir_structured_light" => Ok(ScanMode::NirStructuredLight),
        "nir_binned" => Ok(ScanMode::NirBinned),
        other => Err(format!("unknown scan_mode `{other}`")),
    }
}

fn parse_work_mode(s: &str) -> Result<WorkMode, String> {
    match s {
        "laser_lines" => Ok(WorkMode::LaserLines),
        "chip_scale_speckle" => Ok(WorkMode::ChipScaleSpeckle),
        "sensor_binned_speckle" => Ok(WorkMode::SensorBinnedSpeckle),
        other => Err(format!("unknown work_mode `{other}`")),
    }
}

fn parse_tracking_mode(s: &str) -> Result<TrackingMode, String> {
    match s {
        "marker" => Ok(TrackingMode::Marker),
        "geometry" => Ok(TrackingMode::Geometry),
        "texture" => Ok(TrackingMode::Texture),
        other => Err(format!("unknown tracking_mode `{other}`")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    #[test]
    fn builtin_profiles_parse_and_only_raptor_gen1_is_verified() {
        let specs = load_builtin_orbbec_specs();
        assert!(specs.len() >= 10, "expected full Orbbec/Creality family");

        let verified: Vec<&str> = specs
            .iter()
            .filter(|s| s.verified)
            .map(|s| s.driver_id.as_str())
            .collect();
        assert_eq!(
            verified,
            vec!["creality-raptor"],
            "only 1st-gen CR-Scan Raptor should be marked verified"
        );

        let mut seen_pids = HashSet::new();
        for spec in &specs {
            assert!(!spec.pids.is_empty(), "{} has no PIDs", spec.driver_id);
            assert!(!spec.modes.is_empty(), "{} has no modes", spec.driver_id);
            for &pid in &spec.pids {
                assert!(
                    seen_pids.insert((spec.vid, pid)),
                    "duplicate VID:PID {:04x}:{:04x}",
                    spec.vid,
                    pid
                );
            }
        }

        let raptor = specs
            .iter()
            .find(|s| s.driver_id == "creality-raptor")
            .expect("creality-raptor profile missing");
        assert_eq!(raptor.vid, 0x2bc5);
        assert_eq!(raptor.pids, vec![0x06a8]);
        assert_eq!(raptor.capabilities.exposure_range_us, (100, 12000));
        assert_eq!(raptor.capabilities.working_distance_mm, [150.0, 400.0]);
        assert_eq!(raptor.modes.len(), 3);
    }
}
