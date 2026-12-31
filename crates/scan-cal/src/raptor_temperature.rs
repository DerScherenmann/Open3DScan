//! Raptor Gen 1, FW 1.5.9. Experimental host geometry, never a flash update.
use crate::ScannerCalibration;

pub const USER: u32 = 0x0b0000;
pub const BACKUP: u32 = 0x204000;
pub const CURRENT: u32 = 1056;

fn pair(data: &[u8]) -> Result<[f64; 2], String> {
    use crate::orbbec_flash::read_f32;
    let values = [read_f32(data, 0), read_f32(data, 4)];
    // Conservative experiment guard, not a manufacturer operating range.
    if values.iter().any(|t| !(1.0..=80.0).contains(t)) {
        return Err("Missing or implausible Raptor temperature".into());
    }
    Ok(values)
}

fn reference(data: &[u8]) -> Result<[f64; 2], String> {
    // Both observed blocks carry the logical user address, including the backup.
    if data.len() != 8192
        || &data[..4] != b"\x08sDF"
        || data[8..12] != 2952u32.to_le_bytes()
        || data[12..16] != USER.to_le_bytes()
        || &data[48..52] != b"\x05aDF"
        || data[52..56] != 3u32.to_le_bytes()
        || data[56..60] != 964u32.to_le_bytes()
        || data[1000..1008] != data[1964..1972]
        || data[1000..1008] != data[2928..2936]
    {
        return Err("Unsupported or inconsistent Raptor temperature calibration".into());
    }
    pair(&data[1000..1008])
}

pub const UPDATE: u32 = 0xffff_fffd;

pub fn temperatures(sample: &[u8]) -> Result<[f64; 2], String> {
    if sample.len() != 44 || sample[..2] != [0, 0] {
        return Err("Unknown Raptor 1056 temperature layout".into());
    }
    pair(&sample[2..10])
}

pub fn changed(last: &[u8], sample: &[u8]) -> Result<bool, String> {
    // Account for f32 rounding at the 0.2 K threshold.
    Ok(temperatures(last)?
        .into_iter()
        .zip(temperatures(sample)?)
        .any(|(a, b)| (a - b).abs() > 0.20001))
}

#[derive(Default)]
pub struct History {
    initial: Option<([f64; 2], ScannerCalibration)>,
    updates: std::collections::BTreeMap<i64, ScannerCalibration>,
}

impl History {
    pub fn start(&mut self, sample: &[u8], cal: ScannerCalibration) -> Result<(), String> {
        if self.initial.is_some() {
            return Err("Duplicate thermal calibration".into());
        }
        self.initial = Some((temperatures(sample)?, cal));
        Ok(())
    }

    pub fn push(&mut self, time: i64, data: &[u8]) -> Result<(), String> {
        let (reference, cal) = self
            .initial
            .as_ref()
            .ok_or("Missing initial thermal sample")?;
        if self
            .updates
            .last_key_value()
            .is_some_and(|(&last, _)| time <= last)
        {
            return Err("Unordered thermal calibration".into());
        }
        let (sample, bytes) = data.split_at_checked(44).ok_or("Short thermal record")?;
        let next = crate::capture::decode_active_calibration(bytes)?;
        // Validate relative to initial snapshot, replay exact stored bits.
        let mut expected = adjust(cal, *reference, *reference, temperatures(sample)?)?;
        for (a, b) in [
            (&mut expected.ir1_intrinsics.fx, next.ir1_intrinsics.fx),
            (&mut expected.ir1_intrinsics.fy, next.ir1_intrinsics.fy),
            (&mut expected.ir2_intrinsics.fx, next.ir2_intrinsics.fx),
            (&mut expected.ir2_intrinsics.fy, next.ir2_intrinsics.fy),
            (
                &mut expected.ir1_to_ir2.translation[0],
                next.ir1_to_ir2.translation[0],
            ),
        ] {
            if !b.is_finite() || (*a - b).abs() > 1e-9 {
                return Err("Thermal geometry disagrees with temperatures".into());
            }
            *a = b;
        }
        if expected != next {
            return Err("Unexpected non-thermal calibration change".into());
        }
        self.updates.insert(time, next);
        Ok(())
    }

    pub fn at(&self, time: i64) -> Option<&ScannerCalibration> {
        self.updates.range(..=time).next_back().map(|(_, cal)| cal)
    }
}
/// Apply once to the unmodified device geometry, not to an ACTCAL01 or CBR1 result.
/// Input is the complete XU extended response payload (version + data + padding).
pub fn snapshot(
    base: &ScannerCalibration,
    user: &[u8],
    backup: &[u8],
    sample: &[u8],
) -> Result<ScannerCalibration, String> {
    let [ul, ur] = reference(user)?;
    let [bl, br] = reference(backup)?;
    adjust(base, [ul, ur], [bl, br], temperatures(sample)?)
}

fn adjust(
    base: &ScannerCalibration,
    [ul, ur]: [f64; 2],
    [bl, br]: [f64; 2],
    [l, r]: [f64; 2],
) -> Result<ScannerCalibration, String> {
    let mut out = base.clone();
    for (k, delta) in [
        (&mut out.ir1_intrinsics, l - bl),
        (&mut out.ir2_intrinsics, r - br),
    ] {
        if (k.width, k.height) != (1920, 1200) {
            return Err("Expected full-resolution Raptor laser calibration".into());
        }
        for focal in [&mut k.fx, &mut k.fy] {
            let adjusted = *focal - 0.03 * delta;
            if !adjusted.is_finite() || *focal <= 0.0 || adjusted <= 0.0 {
                return Err("Invalid Raptor focal length".into());
            }
            *focal = adjusted;
        }
    }
    let tx = &mut out.ir1_to_ir2.translation[0];
    if !tx.is_finite() || *tx == 0.0 {
        return Err("Invalid Raptor stereo translation".into());
    }
    *tx += tx.signum() * 0.002 * ((l + r) - (ul + ur)) * 0.5;
    Ok(out)
}
