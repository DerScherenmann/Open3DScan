//! Formatted active calibration evidence, deliberately independent of `scan-cal`.
use std::collections::BTreeMap;
pub const ACTIVE_CALIBRATION_ID: u32 = 0xffff_fffe;
pub const ACTIVE_CALIBRATION_FOURCC: u32 = u32::from_le_bytes(*b"ACAL");
pub const ACTIVE_CALIBRATION_SCHEMA: &str = "OPEN3DSCAN_ACTIVE_CALIBRATION_V1";
fn numbers(value: &str, count: usize) -> Option<Vec<f64>> {
    let mut nums = Vec::with_capacity(count);
    for token in value.split_whitespace() {
        if nums.len() == count {
            return None;
        }
        let n: f64 = token.parse().ok()?;
        if !n.is_finite() {
            return None;
        }
        nums.push(n);
    }
    (nums.len() == count).then_some(nums)
}
fn rigid(values: &[f64]) -> bool {
    for row in 0..3 {
        for other in 0..3 {
            let dot: f64 = (0..3)
                .map(|c| values[row * 3 + c] * values[other * 3 + c])
                .sum();
            if (dot - if row == other { 1.0 } else { 0.0 }).abs() > 0.01 {
                return false;
            }
        }
    }
    let det = values[0] * (values[4] * values[8] - values[5] * values[7])
        - values[1] * (values[3] * values[8] - values[5] * values[6])
        + values[2] * (values[3] * values[7] - values[4] * values[6]);
    (det - 1.0).abs() < 0.01
}
pub(super) fn validate(payload: &[u8], laser: bool) -> Result<String, &'static str> {
    if payload.starts_with(b"ACTCAL01") {
        return validate_binary(payload, laser);
    }
    if payload.len() > 65536 {
        return Err("active calibration metadata exceeds 64 KiB");
    }
    let text = std::str::from_utf8(payload).map_err(|_| "active calibration not UTF-8")?;
    let mut lines = text.lines();
    if lines.next() != Some(ACTIVE_CALIBRATION_SCHEMA) {
        return Err("unknown active calibration schema");
    }
    let mut fields = BTreeMap::new();
    for line in lines {
        if line.is_empty() {
            continue;
        }
        if fields.len() >= 128 {
            return Err("too many active calibration fields");
        }
        let (key, value) = line
            .split_once('=')
            .ok_or("invalid active calibration field")?;
        if fields.insert(key, value).is_some() {
            return Err("duplicate active calibration field");
        }
    }
    let source = fields
        .get("source")
        .filter(|s| !s.is_empty())
        .ok_or("missing active calibration source")?;
    for cam in ["ir1", "ir2", "rgb"] {
        let k = fields
            .get(format!("{cam}_intrinsics").as_str())
            .and_then(|v| numbers(v, 6))
            .ok_or("missing/invalid active camera intrinsics")?;
        if k[0] <= 0.0
            || k[1] <= 0.0
            || k[0].fract() != 0.0
            || k[1].fract() != 0.0
            || k[2] <= 0.0
            || k[3] <= 0.0
        {
            return Err("invalid active calibration dimensions/focal lengths");
        }
        fields
            .get(format!("{cam}_distortion").as_str())
            .and_then(|v| numbers(v, 8))
            .ok_or("missing/invalid active distortion")?;
    }
    for transform in ["ir1_to_ir2", "ir1_to_rgb", "imu_to_ir1"] {
        let v = fields
            .get(transform)
            .and_then(|v| numbers(v, 12))
            .ok_or("missing/invalid active transform")?;
        if !rigid(&v) {
            return Err("invalid active calibration rotation");
        }
    }
    for key in ["imu_accel_bias", "imu_gyro_bias"] {
        fields
            .get(key)
            .and_then(|v| numbers(v, 3))
            .ok_or("missing/invalid active IMU bias")?;
    }
    let mapping = fields
        .get("frame_mapping")
        .and_then(|v| numbers(v, 2))
        .ok_or("missing active frame mapping")?;
    if mapping.iter().any(|v| *v != 0.0 && *v != 1.0) {
        return Err("invalid active frame mapping");
    }
    let mut plane_count = 0;
    for (key, value) in &fields {
        if let Some(index) = key.strip_prefix("laser_plane_") {
            if index.parse::<u8>().is_err() {
                return Err("invalid active laser plane index");
            }
            let plane = numbers(value, 5).ok_or("invalid active laser plane")?;
            if plane[..3].iter().map(|v| v * v).sum::<f64>() < 1e-12 {
                return Err("degenerate active laser plane");
            }
            plane_count += 1;
        }
    }
    if laser && plane_count == 0 {
        return Err("missing active laser planes");
    }
    Ok(source.to_string())
}

fn validate_binary(payload: &[u8], laser: bool) -> Result<String, &'static str> {
    fn take<'a>(p: &mut &'a [u8], n: usize) -> Result<&'a [u8], &'static str> {
        if p.len() < n {
            return Err("truncated ACTCAL01 active calibration");
        }
        let (head, tail) = p.split_at(n);
        *p = tail;
        Ok(head)
    }
    fn doubles<const N: usize>(p: &mut &[u8]) -> Result<[f64; N], &'static str> {
        let mut out = [0.; N];
        for v in &mut out {
            *v = f64::from_le_bytes(take(p, 8)?.try_into().unwrap());
            if !v.is_finite() {
                return Err("nonfinite ACTCAL01 active calibration");
            }
        }
        Ok(out)
    }
    let mut p = &payload[8..];
    for _ in 0..3 {
        let width = u32::from_le_bytes(take(&mut p, 4)?.try_into().unwrap());
        let height = u32::from_le_bytes(take(&mut p, 4)?.try_into().unwrap());
        let k = doubles::<4>(&mut p)?;
        if width == 0 || height == 0 || k[0] <= 0. || k[1] <= 0. {
            return Err("invalid ACTCAL01 intrinsics");
        }
    }
    doubles::<24>(&mut p)?;
    for _ in 0..2 {
        if !rigid(&doubles::<12>(&mut p)?) {
            return Err("invalid ACTCAL01 rotation");
        }
    }
    let count = u32::from_le_bytes(take(&mut p, 4)?.try_into().unwrap());
    if count > 256 || (laser && count == 0) {
        return Err("invalid/missing ACTCAL01 laser plane count");
    }
    let mut seen = [false; 256];
    for _ in 0..count {
        let index = usize::from(take(&mut p, 1)?[0]);
        if seen[index] {
            return Err("duplicate ACTCAL01 laser plane index");
        }
        seen[index] = true;
        let plane = doubles::<5>(&mut p)?;
        if plane[..3].iter().map(|v| v * v).sum::<f64>() < 1e-12 {
            return Err("degenerate ACTCAL01 laser plane");
        }
    }
    doubles::<6>(&mut p)?;
    if !rigid(&doubles::<12>(&mut p)?) {
        return Err("invalid ACTCAL01 IMU rotation");
    }
    if take(&mut p, 2)?.iter().any(|v| *v > 1) || !p.is_empty() {
        return Err("invalid ACTCAL01 frame mapping/trailing bytes");
    }
    Ok("effective ACTCAL01 snapshot; factory/custom provenance unspecified".into())
}
