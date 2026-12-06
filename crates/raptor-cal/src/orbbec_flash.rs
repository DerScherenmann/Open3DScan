//! Parsers for Orbbec/Raptor binary factory calibration blobs (`flash_0x200000` & `prop_4027`).

use crate::model::{
    BrownDistortion, CameraIntrinsics, ImuCalibration, LaserPlane, RaptorCalibration,
    RigidTransform,
};

const SDF_MAGIC: &[u8; 3] = b"sDF";
const ADF_MAGIC: &[u8; 3] = b"aDF";
const LASER_ENTRY_STRIDE: usize = 0x0690;

fn read_u16(b: &[u8], off: usize) -> u16 {
    u16::from_le_bytes([b[off], b[off + 1]])
}

fn read_u32(b: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}

fn read_f32(b: &[u8], off: usize) -> f64 {
    f32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]]) as f64
}

fn parse_intrinsics(b: &[u8], off: usize) -> CameraIntrinsics {
    CameraIntrinsics {
        fx: read_f32(b, off),
        fy: read_f32(b, off + 4),
        cx: read_f32(b, off + 8),
        cy: read_f32(b, off + 12),
        width: read_u16(b, off + 16) as u32,
        height: read_u16(b, off + 18) as u32,
    }
}

fn parse_distortion(b: &[u8], off: usize) -> BrownDistortion {
    BrownDistortion {
        k1: read_f32(b, off),
        k2: read_f32(b, off + 4),
        k3: read_f32(b, off + 8),
        k4: read_f32(b, off + 12),
        k5: read_f32(b, off + 16),
        k6: read_f32(b, off + 20),
        p1: read_f32(b, off + 24),
        p2: read_f32(b, off + 28),
    }
}

fn parse_transform(b: &[u8], off: usize) -> RigidTransform {
    let mut r = [[0.0f64; 3]; 3];
    for (row, r_row) in r.iter_mut().enumerate() {
        for (col, cell) in r_row.iter_mut().enumerate() {
            *cell = read_f32(b, off + (row * 3 + col) * 4);
        }
    }
    let t = [
        read_f32(b, off + 36),
        read_f32(b, off + 40),
        read_f32(b, off + 44),
    ];
    RigidTransform {
        rotation: r,
        translation: t,
    }
}

/// Parse all line-laser & stereo calibration entries from the `flash_0x200000` (`sDF`/`aDF`) blob.
pub fn parse_laser_flash_blob(data: &[u8]) -> Result<Vec<RaptorCalibration>, String> {
    if data.len() < 0x40 || &data[1..4] != SDF_MAGIC {
        return Err("invalid sDF flash header".into());
    }
    if &data[0x31..0x34] != ADF_MAGIC {
        return Err("missing inner aDF header at 0x30".into());
    }
    let count = read_u32(data, 0x34) as usize;
    let stride = read_u32(data, 0x38) as usize;
    if stride != LASER_ENTRY_STRIDE {
        return Err(format!(
            "unexpected line-laser calibration stride 0x{stride:x} (expected 0x{LASER_ENTRY_STRIDE:x})"
        ));
    }

    let mut out = Vec::with_capacity(count);
    for idx in 0..count {
        let base = idx * stride;
        if base + 0x280 > data.len() {
            break;
        }
        let ir1_intrinsics = parse_intrinsics(data, base + 0x068);
        let ir1_distortion = parse_distortion(data, base + 0x07c);
        let ir2_intrinsics = parse_intrinsics(data, base + 0x09c);
        let ir2_distortion = parse_distortion(data, base + 0x0b0);
        let rgb_intrinsics = parse_intrinsics(data, base + 0x0d0);
        let rgb_distortion = parse_distortion(data, base + 0x0e4);
        let ir1_to_ir2 = parse_transform(data, base + 0x104);
        let ir1_to_rgb = parse_transform(data, base + 0x134);

        let mut laser_planes = Vec::with_capacity(7);
        for p in 0..7u8 {
            let poff = base + 0x164 + (p as usize) * 0x28;
            let _c0 = read_f32(data, poff);
            let py = read_f32(data, poff + 4);
            let pz = read_f32(data, poff + 8);
            let pd = read_f32(data, poff + 12);
            if py == 0.0 && pz == 0.0 && pd == 0.0 {
                continue;
            }
            // Physical laser sheet: x = py*y + pz*z + pd  =>  x - py*y - pz*z - pd = 0
            // Emitter sits at x ≈ +66.8 mm (midpoint of 131.27 mm stereo baseline);
            // at z = 300 mm, planes 0..6 fan left-to-right from x ≈ -45 mm to +63 mm.
            laser_planes.push(LaserPlane::new(p, 1.0, -py, -pz, -pd));
        }

        out.push(RaptorCalibration {
            ir1_intrinsics,
            ir1_distortion,
            ir2_intrinsics,
            ir2_distortion,
            rgb_intrinsics,
            rgb_distortion,
            ir1_to_ir2,
            ir1_to_rgb,
            laser_planes,
            imu: ImuCalibration::default(),
        });
    }

    if out.is_empty() {
        return Err("no calibration entries decoded from flash blob".into());
    }
    Ok(out)
}

/// Parsed entry from the 760-byte `prop_4027` (`0x0fbb`) runtime camera param table.
#[derive(Debug, Clone, PartialEq)]
pub struct RuntimeCameraParam {
    pub depth_intrinsics: CameraIntrinsics,
    pub rgb_intrinsics: CameraIntrinsics,
    pub depth_distortion: BrownDistortion,
    pub rgb_distortion: BrownDistortion,
    pub depth_to_rgb: RigidTransform,
}

/// Parse all 152-byte `ObCameraParam` records from `prop_4027` (`0x0fbb`).
pub fn parse_prop_4027_table(data: &[u8]) -> Result<Vec<RuntimeCameraParam>, String> {
    const RECORD_LEN: usize = 152;
    if data.len() < RECORD_LEN || !data.len().is_multiple_of(RECORD_LEN) {
        return Err(format!(
            "unexpected prop_4027 size {} (expected multiple of {RECORD_LEN})",
            data.len()
        ));
    }
    let count = data.len() / RECORD_LEN;
    let mut out = Vec::with_capacity(count);
    for i in 0..count {
        let off = i * RECORD_LEN;
        out.push(RuntimeCameraParam {
            depth_intrinsics: parse_intrinsics(data, off),
            rgb_intrinsics: parse_intrinsics(data, off + 0x14),
            depth_distortion: parse_distortion(data, off + 0x28),
            rgb_distortion: parse_distortion(data, off + 0x48),
            depth_to_rgb: parse_transform(data, off + 0x68),
        });
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_magic() {
        assert!(parse_laser_flash_blob(&[0u8; 64]).is_err());
    }
}
