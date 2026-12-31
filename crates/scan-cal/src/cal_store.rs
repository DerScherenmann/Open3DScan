//! Host-side calibration override store (`~/.config/open3dscan/calibrations/`).
//!
//! Scanner flash stays read-only. V2 stores a complete, absolute solve-time geometry.
//! Legacy V1 files contain only absolute stereo extrinsics and seven laser planes.

mod versions;
pub use versions::{
    export_version, import_version, list_versions, save_version, select_version, selected_override,
    selected_version,
};

use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use crate::calibrate_solve::CalibrationSolveReport;
use crate::model::{LaserPlane, RigidTransform, ScannerCalibration};

/// Persisted host-side CBR1 calibration override for one scanner driver.
#[derive(Debug, Clone, PartialEq)]
pub struct SavedCalibrationOverride {
    pub snapshot: Option<ScannerCalibration>,
    pub driver_id: String,
    pub board_serial: String,
    pub active: bool,
    pub created_unix_s: u64,
    pub pose_count: usize,
    pub cmm_rms_3d_mm: f64,
    pub factory_cmm_rms_3d_mm: f64,
    pub laser_depth_rms_mm: f64,
    pub factory_laser_depth_rms_mm: f64,
    pub scale_error_180mm_mm: f64,
    pub ir1_to_ir2: RigidTransform,
    pub laser_planes: Vec<LaserPlane>,
}

impl SavedCalibrationOverride {
    /// Construct a host-side override from a completed [`CalibrationSolveReport`].
    pub fn from_report(
        driver_id: &str,
        board_serial: &str,
        report: &CalibrationSolveReport,
        active: bool,
    ) -> Self {
        let created_unix_s = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0);
        Self {
            snapshot: Some(report.calibrated.clone()),
            driver_id: driver_id.to_string(),
            board_serial: board_serial.to_string(),
            active,
            created_unix_s,
            pose_count: report.calibrated_metrics.pose_count,
            cmm_rms_3d_mm: report.calibrated_metrics.cmm_rms_3d_mm,
            factory_cmm_rms_3d_mm: report.factory_metrics.cmm_rms_3d_mm,
            laser_depth_rms_mm: report.calibrated_metrics.laser_depth_rms_mm,
            factory_laser_depth_rms_mm: report.factory_metrics.laser_depth_rms_mm,
            scale_error_180mm_mm: report.calibrated_metrics.mean_scale_error_180mm_mm,
            ir1_to_ir2: report.calibrated.ir1_to_ir2,
            laser_planes: report.calibrated.laser_planes.clone(),
        }
    }

    /// Select exactly one geometry. Only V1 needs the device's missing parameters.
    pub fn apply_to_factory(&self, factory: &ScannerCalibration) -> ScannerCalibration {
        if let Some(snapshot) = &self.snapshot {
            return snapshot.clone();
        }
        let mut out = factory.clone();
        out.ir1_to_ir2 = self.ir1_to_ir2;
        if !self.laser_planes.is_empty() {
            out.laser_planes = self.laser_planes.clone();
        }
        out
    }

    /// Serialize to a deterministic human-readable text format.
    pub fn to_text(&self) -> String {
        let mut s = String::new();
        s.push_str("# Open3DScan Host-Side CBR1 Calibration Override (Scanner Flash Read-Only)\n");
        s.push_str(if self.snapshot.is_some() { "version=2\n" } else { "version=1\n" });
        s.push_str(&format!("driver_id={}\n", self.driver_id));
        s.push_str(&format!("board_serial={}\n", self.board_serial));
        s.push_str(&format!("active={}\n", self.active));
        s.push_str(&format!("created_unix_s={}\n", self.created_unix_s));
        s.push_str(&format!("pose_count={}\n", self.pose_count));
        s.push_str(&format!("cmm_rms_3d_mm={:.9}\n", self.cmm_rms_3d_mm));
        s.push_str(&format!(
            "factory_cmm_rms_3d_mm={:.9}\n",
            self.factory_cmm_rms_3d_mm
        ));
        s.push_str(&format!(
            "laser_depth_rms_mm={:.9}\n",
            self.laser_depth_rms_mm
        ));
        s.push_str(&format!(
            "factory_laser_depth_rms_mm={:.9}\n",
            self.factory_laser_depth_rms_mm
        ));
        s.push_str(&format!(
            "scale_error_180mm_mm={:.9}\n",
            self.scale_error_180mm_mm
        ));
        if let Some(snapshot) = &self.snapshot {
            use std::fmt::Write;
            s.push_str("geometry=");
            for byte in crate::capture::encode_active_calibration(snapshot) {
                write!(s, "{byte:02x}").unwrap();
            }
            s.push('\n');
            return s;
        }
        let r = &self.ir1_to_ir2.rotation;
        s.push_str(&format!(
            "ir1_to_ir2_r={:.12} {:.12} {:.12} {:.12} {:.12} {:.12} {:.12} {:.12} {:.12}\n",
            r[0][0], r[0][1], r[0][2], r[1][0], r[1][1], r[1][2], r[2][0], r[2][1], r[2][2]
        ));
        let t = &self.ir1_to_ir2.translation;
        s.push_str(&format!(
            "ir1_to_ir2_t={:.12} {:.12} {:.12}\n",
            t[0], t[1], t[2]
        ));
        for p in &self.laser_planes {
            s.push_str(&format!(
                "laser_plane_{}={:.12} {:.12} {:.12} {:.12} {:.12}\n",
                p.index, p.a, p.b, p.c, p.d, p.cy2
            ));
        }
        s
    }

    /// Parse from text serialized by [`Self::to_text`].
    pub fn from_text(text: &str) -> Result<Self, String> {
        fn numbers<const N: usize>(value: &str) -> Result<[f64; N], String> {
            let mut fields = value.split_whitespace();
            let mut out = [0.; N];
            for x in &mut out {
                *x = fields
                    .next()
                    .ok_or("Missing coefficient")?
                    .parse()
                    .map_err(|_| "Invalid coefficient")?;
            }
            if fields.next().is_some() {
                return Err("Extra coefficient".into());
            }
            Ok(out)
        }
        let mut fields = std::collections::HashMap::new();
        for line in text
            .lines()
            .map(str::trim)
            .filter(|l| !l.is_empty() && !l.starts_with('#'))
        {
            let (key, value) = line.split_once('=').ok_or("Malformed calibration entry")?;
            if fields.insert(key, value).is_some() {
                return Err(format!("Duplicate {key}"));
            }
        }
        let mut take = |key: &str| fields.remove(key).ok_or_else(|| format!("Missing {key}"));
        let (snapshot, ir1_to_ir2, laser_planes) = match take("version")? {
            "2" => {
                let hex = take("geometry")?;
                if hex.len() > 65536 || !hex.len().is_multiple_of(2) || !hex.is_ascii() {
                    return Err("Invalid CBR1 geometry encoding".into());
                }
                let bytes = (0..hex.len()).step_by(2)
                    .map(|i| u8::from_str_radix(&hex[i..i + 2], 16))
                    .collect::<Result<Vec<_>, _>>().map_err(|_| "Invalid CBR1 geometry")?;
                let cal = crate::capture::decode_active_calibration(&bytes)?;
                (Some(cal.clone()), cal.ir1_to_ir2, cal.laser_planes)
            }
            "1" => {
                let [a, b, c, d, e, f, g, h, i] = numbers(take("ir1_to_ir2_r")?)?;
                let stereo = RigidTransform {
                    rotation: [[a, b, c], [d, e, f], [g, h, i]],
                    translation: numbers(take("ir1_to_ir2_t")?)?,
                };
                let mut planes = Vec::new();
                for index in 0..7 {
                    let [a, b, c, d, cy2] = numbers(take(&format!("laser_plane_{index}"))?)?;
                    planes.push(LaserPlane { index, a, b, c, d, cy2 });
                }
                (None, stereo, planes)
            }
            _ => return Err("Unsupported calibration version".into()),
        };
        let value = Self {
            driver_id: take("driver_id")?.into(),
            board_serial: take("board_serial")?.into(),
            active: take("active")?.parse().map_err(|_| "Invalid active flag")?,
            created_unix_s: take("created_unix_s")?
                .parse()
                .map_err(|_| "Invalid timestamp")?,
            pose_count: take("pose_count")?
                .parse()
                .map_err(|_| "Invalid pose count")?,
            cmm_rms_3d_mm: take("cmm_rms_3d_mm")?
                .parse()
                .map_err(|_| "Invalid CMM RMS")?,
            factory_cmm_rms_3d_mm: take("factory_cmm_rms_3d_mm")?
                .parse()
                .map_err(|_| "Invalid factory CMM RMS")?,
            laser_depth_rms_mm: take("laser_depth_rms_mm")?
                .parse()
                .map_err(|_| "Invalid laser RMS")?,
            factory_laser_depth_rms_mm: take("factory_laser_depth_rms_mm")?
                .parse()
                .map_err(|_| "Invalid factory laser RMS")?,
            scale_error_180mm_mm: take("scale_error_180mm_mm")?
                .parse()
                .map_err(|_| "Invalid scale error")?,
            snapshot,
            ir1_to_ir2,
            laser_planes,
        };
        if !fields.is_empty() {
            return Err("Unknown calibration field".into());
        }
        value.validate()?;
        Ok(value)
    }

    fn validate(&self) -> Result<(), String> {
        if self.snapshot.as_ref().is_some_and(|s| {
            s.ir1_to_ir2 != self.ir1_to_ir2 || s.laser_planes != self.laser_planes
        }) {
            return Err("CBR1 geometry mismatch".into());
        }
        if !valid_label(&self.driver_id)
            || !valid_label(&self.board_serial)
            || self.created_unix_s == 0
            || self.pose_count == 0
            || !self.scale_error_180mm_mm.is_finite()
            || [
                self.cmm_rms_3d_mm,
                self.factory_cmm_rms_3d_mm,
                self.laser_depth_rms_mm,
                self.factory_laser_depth_rms_mm,
            ]
            .iter()
            .any(|v| !v.is_finite() || *v < 0.)
        {
            return Err("Invalid CBR1 metadata".into());
        }
        let [x, y, z] = self.ir1_to_ir2.translation;
        let baseline = x.hypot(y).hypot(z);
        let r = self.ir1_to_ir2.rotation;
        let [[a, b, c], [d, e, f], [g, h, i]] = r;
        let det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
        if !baseline.is_finite()
            || baseline <= 0.
            || !det.is_finite()
            || (det - 1.).abs() > 1e-4
            || r.iter().enumerate().any(|(i, row)| {
                r.iter().enumerate().any(|(j, other)| {
                    let dot = row.iter().zip(other).map(|(x, y)| x * y).sum::<f64>();
                    (dot - if i == j { 1. } else { 0. }).abs() > 1e-4
                })
            })
        {
            return Err("Invalid CBR1 stereo transform".into());
        }
        if self.laser_planes.len() != 7
            || self.laser_planes.iter().enumerate().any(|(i, p)| {
                p.index as usize != i
                    || ![p.a, p.b, p.c, p.d, p.cy2].iter().all(|v| v.is_finite())
                    || (p.a.hypot(p.b).hypot(p.c) - 1.).abs() > 1e-4
            })
        {
            return Err("Expected seven valid CBR1 planes".into());
        }
        Ok(())
    }
}

fn valid_label(s: &str) -> bool {
    !s.is_empty() && s.trim() == s && !s.contains(char::is_control)
}

/// Default config directory `~/.config/open3dscan/calibrations`.
pub fn default_calibration_dir() -> Option<PathBuf> {
    let home = std::env::var("HOME").ok()?;
    Some(PathBuf::from(home).join(".config/open3dscan/calibrations"))
}

/// Default saved override file path for a scanner driver (`blue_laser` mode).
pub fn override_path_for_driver(driver_id: &str) -> Option<PathBuf> {
    let safe_id: String = driver_id
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    Some(default_calibration_dir()?.join(format!("{safe_id}_blue_laser.cal")))
}

/// Default saved CBR1 QR payload file path (`~/.config/open3dscan/cbr1_qr.txt`).
pub fn default_cbr1_qr_path() -> Option<PathBuf> {
    let home = std::env::var("HOME").ok()?;
    Some(PathBuf::from(home).join(".config/open3dscan/cbr1_qr.txt"))
}

/// Load a saved calibration override from `path` (returns `Ok(None)` if file does not exist).
pub fn load_override_from_path(path: &Path) -> Result<Option<SavedCalibrationOverride>, String> {
    if !path.exists() {
        return Ok(None);
    }
    let raw = std::fs::read_to_string(path)
        .map_err(|e| format!("Failed to read {}: {e}", path.display()))?;
    SavedCalibrationOverride::from_text(&raw).map(Some)
}

/// Save a calibration override atomically to `path` (creating parent directories if needed).
pub fn save_override_to_path(path: &Path, ov: &SavedCalibrationOverride) -> Result<(), String> {
    ov.validate()?;
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)
            .map_err(|e| format!("Failed to create {}: {e}", parent.display()))?;
    }
    let tmp = path.with_extension("cal.tmp");
    std::fs::write(&tmp, ov.to_text())
        .map_err(|e| format!("Failed to write {}: {e}", tmp.display()))?;
    std::fs::rename(&tmp, path)
        .map_err(|e| format!("Failed to finalize {}: {e}", path.display()))?;
    Ok(())
}

/// Load the host-side calibration override for `driver_id` if present.
pub fn load_driver_override(driver_id: &str) -> Result<Option<SavedCalibrationOverride>, String> {
    let Some(path) = override_path_for_driver(driver_id) else {
        return Ok(None);
    };
    load_override_from_path(&path)
}

/// Save the host-side calibration override for `driver_id`.
pub fn save_driver_override(ov: &SavedCalibrationOverride) -> Result<PathBuf, String> {
    let path = override_path_for_driver(&ov.driver_id)
        .ok_or_else(|| "HOME not set; cannot determine calibration config path".to_string())?;
    save_override_to_path(&path, ov)?;
    Ok(path)
}

/// Toggle `active` flag on an existing saved override for `driver_id` without deleting it.
pub fn set_driver_override_active(driver_id: &str, active: bool) -> Result<bool, String> {
    let Some(path) = override_path_for_driver(driver_id) else {
        return Ok(false);
    };
    let Some(mut ov) = load_override_from_path(&path)? else {
        return Ok(false);
    };
    ov.active = active;
    save_override_to_path(&path, &ov)?;
    Ok(true)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{BrownDistortion, CameraIntrinsics, ImuCalibration, StereoFrameMapping};

    #[test]
    fn cbr1_versions_are_device_bound_and_immutable() {
        if std::env::var_os("CBR1_ISOLATED").is_none() {
            let root = std::env::temp_dir().join(format!("cbr1-{}", std::process::id()));
            std::fs::create_dir(&root).unwrap();
            let status = std::process::Command::new(std::env::current_exe().unwrap())
                .arg("cbr1_versions_are_device_bound_and_immutable")
                .env("CBR1_ISOLATED", "1")
                .env("HOME", &root)
                .env("XDG_CONFIG_HOME", &root)
                .status()
                .unwrap();
            std::fs::remove_dir_all(root).unwrap();
            assert!(status.success());
            return;
        }
        let mut ov = sample();
        let d = ov.driver_id.clone();
        let d = d.as_str();
        let s = "usb:1234:abcd:a/b";
        save_driver_override(&ov).unwrap();
        assert_eq!(selected_version(d, s).unwrap(), None);
        assert!(save_version("usb:1234:abcd:bus001:dev005", &ov).is_err());
        let first = save_version(s, &ov).unwrap();
        let bytes = std::fs::read(&first).unwrap();
        let id = selected_version(d, s).unwrap().unwrap();
        let second = save_version(s, &ov).unwrap();
        let id2 = selected_version(d, s).unwrap().unwrap();
        assert_ne!(id, id2);
        let versions = list_versions(d, s).unwrap();
        assert_eq!(versions.len(), 2);
        assert_eq!(versions[0].0, id2);
        assert!(versions[0].1.active);
        assert!(!versions[1].1.active);
        assert!(list_versions("other", s).unwrap().is_empty());
        assert!(select_version(d, "usb:1234:abcd:a_b", Some(&id)).is_err());
        assert!(select_version(d, s, Some("../active")).is_err());
        assert_eq!(selected_version(d, s).unwrap().unwrap(), id2);
        select_version(d, s, None).unwrap();
        assert_eq!(selected_version(d, s).unwrap(), None);
        select_version(d, s, Some(&id)).unwrap();
        assert_eq!(std::fs::read(&first).unwrap(), bytes);
        version_file_round_trip(d, s, &id, &id2, &second);
        ov.laser_planes.pop();
        assert!(save_version(s, &ov).is_err());
        std::fs::write(&second, "broken").unwrap();
        assert!(select_version(d, s, Some(&id2)).is_err());
        assert_eq!(selected_version(d, s).unwrap().unwrap(), id);
        std::fs::write(&first, "broken").unwrap();
        assert!(selected_version(d, s).is_err());
        select_version(d, s, None).unwrap();
        assert_eq!(selected_version(d, s).unwrap(), None);
    }

    fn version_file_round_trip(d: &str, s: &str, active_id: &str, id: &str, stored: &Path) {
        let file = PathBuf::from(std::env::var_os("XDG_CONFIG_HOME").unwrap()).join("export.cal");
        export_version(d, s, id, &file).unwrap();
        let original = std::fs::read(&file).unwrap();
        assert_eq!(original, std::fs::read(stored).unwrap());
        assert!(export_version(d, s, active_id, &file).is_err());
        assert_eq!(original, std::fs::read(&file).unwrap());
        std::fs::remove_file(stored).unwrap();
        assert!(import_version(d, "usb:1234:abcd:other", &file).is_err());
        assert!(import_version("other", s, &file).is_err());
        assert!(!stored.exists());
        assert_eq!(import_version(d, s, &file).unwrap(), id);
        assert_eq!(import_version(d, s, &file).unwrap(), id);
        assert_eq!(original, std::fs::read(stored).unwrap());
        assert_eq!(selected_version(d, s).unwrap().as_deref(), Some(active_id));
        let modified = String::from_utf8(original.clone()).unwrap().replace("CBR1", "BAD1");
        std::fs::write(&file, modified).unwrap();
        assert!(import_version(d, s, &file).is_err());
        let modified = String::from_utf8(original.clone())
            .unwrap()
            .replace("BCDH741002Y", "OTHER_BOARD");
        std::fs::write(&file, modified).unwrap();
        assert!(import_version(d, s, &file).is_err());
        assert_eq!(original, std::fs::read(stored).unwrap());
    }

    fn sample() -> SavedCalibrationOverride {
        SavedCalibrationOverride {
            snapshot: None,
            driver_id: "creality-raptor".into(),
            board_serial: "BCDH741002Y".into(),
            active: true,
            created_unix_s: 1734650000,
            pose_count: 9,
            cmm_rms_3d_mm: 0.0215,
            factory_cmm_rms_3d_mm: 0.0272,
            laser_depth_rms_mm: 0.0412,
            factory_laser_depth_rms_mm: 0.3455,
            scale_error_180mm_mm: -0.012,
            ir1_to_ir2: RigidTransform {
                rotation: [
                    [0.951056516295, 0.0, 0.309016994375],
                    [0.0, 1.0, 0.0],
                    [-0.309016994375, 0.0, 0.951056516295],
                ],
                translation: [-129.812345, 0.123456, 20.654321],
            },
            laser_planes: (0..7u8)
                .map(|p| {
                    LaserPlane::with_curvature(p, 1.0, -0.004, 0.30 - 0.06 * p as f64, -66.5, -1e-5)
                })
                .collect(),
        }
    }

    #[test]
    fn rejects_corrupt_cbr1() {
        let good = sample().to_text();
        for bad in [
            good.replace("pose_count=9", "pose_count=bad"),
            good.replace("version=1", ""),
            good.replace("laser_plane_1", "laser_plane_0"),
            good.replace("0.021500000", "NaN"),
            good.replace("0.951056516295", "0.0"),
            format!("{good}active=false\n"),
        ] {
            assert!(SavedCalibrationOverride::from_text(&bad).is_err());
        }
    }

    #[test]
    fn roundtrips_calibration_override_text_and_applies_to_factory() {
        let ov = sample();
        let text = ov.to_text();
        let parsed = SavedCalibrationOverride::from_text(&text).expect("round-trip parse");
        assert_eq!(parsed.driver_id, ov.driver_id);
        assert_eq!(parsed.board_serial, ov.board_serial);
        assert_eq!(parsed.active, ov.active);
        assert_eq!(parsed.laser_planes.len(), 7);
        for i in 0..3 {
            assert!((parsed.ir1_to_ir2.translation[i] - ov.ir1_to_ir2.translation[i]).abs() < 1e-9);
        }
        for (a, b) in parsed.laser_planes.iter().zip(ov.laser_planes.iter()) {
            assert_eq!(a.index, b.index);
            assert!((a.a - b.a).abs() < 1e-10);
            assert!((a.d - b.d).abs() < 1e-10);
            assert!((a.cy2 - b.cy2).abs() < 1e-10);
        }

        let k = CameraIntrinsics {
            width: 1920,
            height: 1200,
            fx: 2095.0,
            fy: 2095.0,
            cx: 972.0,
            cy: 608.0,
        };
        let factory = ScannerCalibration {
            ir1_intrinsics: k,
            ir1_distortion: BrownDistortion {
                k1: -0.08,
                ..Default::default()
            },
            ir2_intrinsics: k,
            ir2_distortion: BrownDistortion::default(),
            rgb_intrinsics: k,
            rgb_distortion: BrownDistortion::default(),
            ir1_to_ir2: RigidTransform::default(),
            ir1_to_rgb: RigidTransform::default(),
            laser_planes: Vec::new(),
            imu: ImuCalibration::default(),
            frame_mapping: StereoFrameMapping {
                swap_cameras: true,
                flip_x: true,
            },
        };
        let merged = parsed.apply_to_factory(&factory);
        assert_eq!(merged.ir1_distortion.k1, -0.08);
        assert_eq!(merged.frame_mapping, factory.frame_mapping);
        assert_eq!(merged.laser_planes.len(), 7);
        assert!((merged.ir1_to_ir2.translation[0] - (-129.812345)).abs() < 1e-6);
    }
}
