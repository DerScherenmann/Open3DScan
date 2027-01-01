//! Parsers for Orbbec/Raptor binary factory calibration blobs (`flash_0x200000` & `prop_4027`).

use crate::model::{
    BrownDistortion, CameraIntrinsics, ImuCalibration, LaserPlane, RigidTransform,
    ScannerCalibration, StereoFrameMapping,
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

pub(crate) fn read_f32(b: &[u8], off: usize) -> f64 {
    f32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]]) as f64
}

fn read_f64(b: &[u8], off: usize) -> f64 {
    f64::from_le_bytes([
        b[off], b[off + 1], b[off + 2], b[off + 3], b[off + 4], b[off + 5], b[off + 6], b[off + 7],
    ])
}

fn read_vec3(b: &[u8], off: usize) -> [f64; 3] {
    [read_f64(b, off), read_f64(b, off + 8), read_f64(b, off + 16)]
}

fn read_mat3(b: &[u8], off: usize) -> [[f64; 3]; 3] {
    [read_vec3(b, off), read_vec3(b, off + 24), read_vec3(b, off + 48)]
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
pub fn parse_laser_flash_blob(data: &[u8]) -> Result<Vec<ScannerCalibration>, String> {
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

    let required = count
        .checked_sub(1)
        .and_then(|n| n.checked_mul(stride))
        .and_then(|n| n.checked_add(0x280));
    if required.is_none_or(|bytes| bytes > data.len()) {
        return Err("truncated or invalid calibration entry count".into());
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
            let c0 = read_f32(data, poff);
            let py = read_f32(data, poff + 4);
            let pz = read_f32(data, poff + 8);
            let pd = read_f32(data, poff + 12);
            if c0 == 0.0 && py == 0.0 && pz == 0.0 && pd == 0.0 {
                continue;
            }
            // Physical laser sheet: x = c0*y^2 + py*y + pz*z + pd
            // => x - py*y - pz*z - pd - c0*y^2 = 0
            // Emitter sits at x ≈ +66.8 mm (midpoint of 131.27 mm stereo baseline);
            // at z = 300 mm, planes 0..6 fan left-to-right from x ≈ -45 mm to +63 mm.
            laser_planes.push(LaserPlane::with_curvature(p, 1.0, -py, -pz, -pd, -c0));
        }

        out.push(ScannerCalibration {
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
            frame_mapping: StereoFrameMapping {
                swap_cameras: true,
                flip_x: true,
            },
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

/// Size of one `OBSingleIMUParams` record inside the prop 4036 blob
/// (little-endian, 8-byte-aligned doubles).
pub const SINGLE_IMU_PARAM_LEN: usize = 976;

/// Accelerometer intrinsic model (factory prop 4036).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuAccelIntrinsic {
    /// In-run bias instability (g/√Hz).
    pub noise_density: f64,
    /// Allan random walk (g/√Hz).
    pub random_walk: f64,
    /// Reference temperature (°C).
    pub reference_temp: f64,
    /// Per-axis bias (g).
    pub bias: [f64; 3],
    /// Gravity direction in the IMU frame at calibration time (g).
    pub gravity: [f64; 3],
    /// Scale factor + three-axis non-orthogonality matrix.
    pub scale_misalignment: [[f64; 3]; 3],
    /// Linear thermal drift coefficient.
    pub temp_slope: [[f64; 3]; 3],
}

/// Gyroscope intrinsic model (factory prop 4036).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuGyroIntrinsic {
    /// In-run bias instability ((deg/s)/√Hz).
    pub noise_density: f64,
    /// Allan random walk ((deg/s)/√Hz).
    pub random_walk: f64,
    /// Reference temperature (°C).
    pub reference_temp: f64,
    /// Per-axis bias (deg/s).
    pub bias: [f64; 3],
    /// Scale factor + three-axis non-orthogonality matrix.
    pub scale_misalignment: [[f64; 3]; 3],
    /// Linear thermal drift coefficient.
    pub temp_slope: [[f64; 3]; 3],
}

/// Magnetometer intrinsic model (factory prop 4036; parsed for completeness,
/// no magnetometer stream is used by the tracker).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuMagIntrinsic {
    /// Reference temperature (°C).
    pub reference_temp: f64,
    pub temp_slope: [[f64; 3]; 3],
    pub misalignment: [[f64; 3]; 3],
    pub soft_iron: [[f64; 3]; 3],
    pub scale: [f64; 3],
    pub hard_iron: [f64; 3],
}

/// Full factory calibration record for one IMU, as stored in prop 4036.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuFactoryParams {
    /// Sensor name (NUL-padded, up to 11 chars).
    pub name: [u8; 12],
    /// IMU calibration library version.
    pub version: u16,
    /// IMU model identifier.
    pub imu_model: u16,
    /// Rotation from body frame to gyroscope frame.
    pub body_to_gyroscope: [[f64; 3]; 3],
    /// Influence factor of accelerometer measurements on gyroscope measurements.
    pub acc_to_gyro_factor: [[f64; 3]; 3],
    pub accel: ImuAccelIntrinsic,
    pub gyro: ImuGyroIntrinsic,
    pub mag: ImuMagIntrinsic,
    /// Time offset between camera and IMU timestamps (s).
    pub timeshift_cam_to_imu: f64,
    /// IMU -> IR1 (depth camera) extrinsics (row-major 4x4).
    pub imu_to_ir1: RigidTransform,
}

impl ImuFactoryParams {
    /// Map to the tracker-facing [`ImuCalibration`] (biases + extrinsics + timeshift).
    pub fn to_imu_calibration(&self) -> ImuCalibration {
        ImuCalibration {
            accel_bias: self.accel.bias,
            gyro_bias: self.gyro.bias,
            imu_to_ir1: self.imu_to_ir1,
            timeshift_cam_to_imu: self.timeshift_cam_to_imu,
        }
    }

    fn all_finite(&self) -> bool {
        let mut v: Vec<f64> = Vec::new();
        v.extend_from_slice(&self.accel.bias);
        v.extend_from_slice(&self.accel.gravity);
        v.extend(self.accel.scale_misalignment.iter().flatten());
        v.extend(self.accel.temp_slope.iter().flatten());
        v.extend_from_slice(&self.gyro.bias);
        v.extend(self.gyro.scale_misalignment.iter().flatten());
        v.extend(self.gyro.temp_slope.iter().flatten());
        v.extend_from_slice(&self.mag.scale);
        v.extend_from_slice(&self.mag.hard_iron);
        v.extend(self.mag.temp_slope.iter().flatten());
        v.extend(self.mag.misalignment.iter().flatten());
        v.extend(self.mag.soft_iron.iter().flatten());
        v.extend(self.body_to_gyroscope.iter().flatten());
        v.extend(self.acc_to_gyro_factor.iter().flatten());
        v.extend(self.imu_to_ir1.rotation.iter().flatten());
        v.extend_from_slice(&self.imu_to_ir1.translation);
        v.extend_from_slice(&[
            self.accel.noise_density,
            self.accel.random_walk,
            self.accel.reference_temp,
            self.gyro.noise_density,
            self.gyro.random_walk,
            self.gyro.reference_temp,
            self.mag.reference_temp,
            self.timeshift_cam_to_imu,
        ]);
        v.iter().all(|x| x.is_finite())
    }
}

/// Parse one or more `OBSingleIMUParams` records (up to 3) from the raw
/// prop 4036 (`OB_RAW_DATA_IMU_CALIB_PARAM`) blob.
///
/// Record layout (little-endian, offsets in bytes):
/// `name[12] @0`, `version:u16 @12`, `imuModel:u16 @14`,
/// `body_to_gyroscope[9] @16`, `acc_to_gyro_factor[9] @88`,
/// accel intrinsics @160 (noiseDensity, randomWalk, referenceTemp, bias[3],
/// gravity[3], scaleMisalignment[9], tempSlope[9]),
/// gyro intrinsics @376 (noiseDensity, randomWalk, referenceTemp, bias[3],
/// scaleMisalignment[9], tempSlope[9]),
/// magnetometer intrinsics @568 (referenceTemp, tempSlope[9], misalignment[9],
/// softIron[9], scale[3], hardIron[3]),
/// `timeshift_cam_to_imu @840`, `imu_to_cam_extrinsics[16] @848`.
pub fn parse_imu_calib_blob(data: &[u8]) -> Result<Vec<ImuFactoryParams>, String> {
    if data.len() < SINGLE_IMU_PARAM_LEN || !data.len().is_multiple_of(SINGLE_IMU_PARAM_LEN) {
        return Err(format!(
            "unexpected prop_4036 size {} (expected multiple of {SINGLE_IMU_PARAM_LEN})",
            data.len()
        ));
    }
    let count = (data.len() / SINGLE_IMU_PARAM_LEN).min(3);
    let mut out = Vec::with_capacity(count);
    for i in 0..count {
        let off = i * SINGLE_IMU_PARAM_LEN;
        let name: [u8; 12] = data[off..off + 12].try_into().unwrap();
        let p = ImuFactoryParams {
            name,
            version: read_u16(data, off + 12),
            imu_model: read_u16(data, off + 14),
            body_to_gyroscope: read_mat3(data, off + 16),
            acc_to_gyro_factor: read_mat3(data, off + 88),
            accel: ImuAccelIntrinsic {
                noise_density: read_f64(data, off + 160),
                random_walk: read_f64(data, off + 168),
                reference_temp: read_f64(data, off + 176),
                bias: read_vec3(data, off + 184),
                gravity: read_vec3(data, off + 208),
                scale_misalignment: read_mat3(data, off + 232),
                temp_slope: read_mat3(data, off + 304),
            },
            gyro: ImuGyroIntrinsic {
                noise_density: read_f64(data, off + 376),
                random_walk: read_f64(data, off + 384),
                reference_temp: read_f64(data, off + 392),
                bias: read_vec3(data, off + 400),
                scale_misalignment: read_mat3(data, off + 424),
                temp_slope: read_mat3(data, off + 496),
            },
            mag: ImuMagIntrinsic {
                reference_temp: read_f64(data, off + 568),
                temp_slope: read_mat3(data, off + 576),
                misalignment: read_mat3(data, off + 648),
                soft_iron: read_mat3(data, off + 720),
                scale: read_vec3(data, off + 792),
                hard_iron: read_vec3(data, off + 816),
            },
            timeshift_cam_to_imu: read_f64(data, off + 840),
            imu_to_ir1: parse_transform_f64(data, off + 848),
        };
        if !p.all_finite() {
            return Err(format!("non-finite value in prop_4036 IMU record {i}"));
        }
        out.push(p);
    }
    Ok(out)
}

fn parse_transform_f64(b: &[u8], off: usize) -> RigidTransform {
    let mut r = [[0.0f64; 3]; 3];
    for (row, r_row) in r.iter_mut().enumerate() {
        for (col, cell) in r_row.iter_mut().enumerate() {
            *cell = read_f64(b, off + (row * 4 + col) * 8);
        }
    }
    let t = [
        read_f64(b, off + 12 * 8),
        read_f64(b, off + 13 * 8),
        read_f64(b, off + 14 * 8),
    ];
    RigidTransform {
        rotation: r,
        translation: t,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_magic() {
        assert!(parse_laser_flash_blob(&[0u8; 64]).is_err());
    }

    fn w64(b: &mut [u8], off: usize, v: f64) {
        b[off..off + 8].copy_from_slice(&v.to_le_bytes());
    }

    fn w3(b: &mut [u8], off: usize, v: [f64; 3]) {
        for (i, x) in v.iter().enumerate() {
            w64(b, off + i * 8, *x);
        }
    }

    fn identity_mat3(b: &mut [u8], off: usize) {
        for i in 0..3usize {
            w64(b, off + (i * 3 + i) * 8, 1.0);
        }
    }

    /// Build a synthetic 976-byte `OBSingleIMUParams` record with known values.
    fn synthetic_imu_record() -> Vec<u8> {
        let mut b = vec![0u8; SINGLE_IMU_PARAM_LEN];
        b[0..12].copy_from_slice(b"ICM-42668-P\0");
        b[12..14].copy_from_slice(&7u16.to_le_bytes());
        b[14..16].copy_from_slice(&1u16.to_le_bytes());
        identity_mat3(&mut b, 16); // body_to_gyroscope
        identity_mat3(&mut b, 88); // acc_to_gyro_factor
        w64(&mut b, 160, 0.001); // accel noiseDensity
        w64(&mut b, 168, 0.0001); // accel randomWalk
        w64(&mut b, 176, 25.0); // accel referenceTemp
        w3(&mut b, 184, [0.01, -0.02, 0.03]); // accel bias (g)
        w3(&mut b, 208, [0.0, 0.0, 1.0]); // accel gravity (g)
        identity_mat3(&mut b, 232); // accel scaleMisalignment
        // accel tempSlope @304 stays zero
        w64(&mut b, 376, 0.002); // gyro noiseDensity
        w64(&mut b, 384, 0.0002); // gyro randomWalk
        w64(&mut b, 392, 25.0); // gyro referenceTemp
        w3(&mut b, 400, [0.5, -1.5, 2.5]); // gyro bias (deg/s)
        identity_mat3(&mut b, 424); // gyro scaleMisalignment
        // gyro tempSlope @496 stays zero
        w64(&mut b, 568, 25.0); // mag referenceTemp
        w3(&mut b, 792, [1.0, 1.0, 1.0]); // mag scale
        w3(&mut b, 816, [0.1, 0.2, 0.3]); // mag hardIron
        w64(&mut b, 840, 0.0015); // timeshift_cam_to_imu
        // imu_to_cam_extrinsics @848: 4x4 identity (row-major diagonal @ 0, 5, 10, 15)
        for i in [0usize, 5, 10, 15] {
            w64(&mut b, 848 + i * 8, 1.0);
        }
        b
    }

    #[test]
    fn parses_single_imu_record_roundtrip() {
        let b = synthetic_imu_record();
        let v = parse_imu_calib_blob(&b).unwrap();
        assert_eq!(v.len(), 1);
        let p = &v[0];
        assert_eq!(p.name, *b"ICM-42668-P\0");
        assert_eq!(p.version, 7);
        assert_eq!(p.imu_model, 1);
        assert_eq!(p.body_to_gyroscope, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
        assert_eq!(p.accel.noise_density, 0.001);
        assert_eq!(p.accel.random_walk, 0.0001);
        assert_eq!(p.accel.reference_temp, 25.0);
        assert_eq!(p.accel.bias, [0.01, -0.02, 0.03]);
        assert_eq!(p.accel.gravity, [0.0, 0.0, 1.0]);
        assert_eq!(p.accel.scale_misalignment, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
        assert_eq!(p.gyro.noise_density, 0.002);
        assert_eq!(p.gyro.bias, [0.5, -1.5, 2.5]);
        assert_eq!(p.mag.reference_temp, 25.0);
        assert_eq!(p.mag.scale, [1.0, 1.0, 1.0]);
        assert_eq!(p.mag.hard_iron, [0.1, 0.2, 0.3]);
        assert_eq!(p.timeshift_cam_to_imu, 0.0015);
        assert_eq!(
            p.imu_to_ir1.rotation,
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        );
        assert_eq!(p.imu_to_ir1.translation, [0.0, 0.0, 0.0]);

        let cal = p.to_imu_calibration();
        assert_eq!(cal.accel_bias, [0.01, -0.02, 0.03]);
        assert_eq!(cal.gyro_bias, [0.5, -1.5, 2.5]);
        assert_eq!(cal.timeshift_cam_to_imu, 0.0015);
        assert_eq!(cal.imu_to_ir1, p.imu_to_ir1);
    }

    #[test]
    fn parses_multiple_records_and_caps_at_three() {
        let rec = synthetic_imu_record();
        let two = [rec.as_slice(), rec.as_slice()].concat();
        assert_eq!(parse_imu_calib_blob(&two).unwrap().len(), 2);
        let four = [rec.as_slice(); 4].concat();
        assert_eq!(parse_imu_calib_blob(&four).unwrap().len(), 3);
    }

    #[test]
    fn rejects_bad_imu_blob_sizes() {
        assert!(parse_imu_calib_blob(&[]).is_err());
        assert!(parse_imu_calib_blob(&vec![0u8; SINGLE_IMU_PARAM_LEN - 1]).is_err());
        assert!(parse_imu_calib_blob(&vec![0u8; SINGLE_IMU_PARAM_LEN + 1]).is_err());
        assert!(parse_imu_calib_blob(&vec![0u8; 1000]).is_err());
    }

    #[test]
    fn rejects_non_finite_imu_record() {
        let mut b = synthetic_imu_record();
        w64(&mut b, 400, f64::NAN); // gyro bias x
        assert!(parse_imu_calib_blob(&b).is_err());
        let mut b = synthetic_imu_record();
        w64(&mut b, 840, f64::INFINITY); // timeshift
        assert!(parse_imu_calib_blob(&b).is_err());
    }
}

/// Construct the rectified NIR stereo model from the active mode's runtime tables.
/// Property 4026 uses OBDepthCalibrationParam: mode, baseline, z0, focalPix,
/// unit, dispOffset, invalidDisp. Offset is added to observed disparity.
pub fn nir_stereo_calibration(
    params: &[u8],
    table: &[u8],
    width: u32,
    height: u32,
) -> Result<ScannerCalibration, String> {
    if params.len() != 28 || read_u32(params, 0) != 1 {
        return Err("expected binocular 28-byte depth calibration".into());
    }
    let baseline = read_f32(params, 4);
    let focal = read_f32(params, 12);
    let unit = read_f32(params, 16);
    let offset = read_f32(params, 20);
    if !baseline.is_finite()
        || baseline <= 0.0
        || !focal.is_finite()
        || focal <= 0.0
        || !unit.is_finite()
        || unit <= 0.0
        || !offset.is_finite()
    {
        return Err("invalid NIR stereo parameters".into());
    }
    let profile = parse_prop_4027_table(table)?
        .into_iter()
        .find(|p| {
            p.depth_intrinsics.width == width
                && p.depth_intrinsics.height == height
                && (p.depth_intrinsics.fx - focal).abs() < 1.0
        })
        .ok_or("no runtime NIR profile matches resolution and focal length")?;
    let mut left = profile.depth_intrinsics;
    if ![left.fx, left.fy, left.cx, left.cy]
        .iter()
        .all(|v| v.is_finite())
        || left.fy <= 0.0
    {
        return Err("invalid NIR intrinsics".into());
    }
    // The runtime table's cx is NOT the principal point of the delivered NIR
    // frames. It encodes a raw/rectification-space value: combined with the
    // disparity offset it would place the right camera's principal point
    // outside the image (963.047 + 658 = 1621 > 1280 width). Live laser-vs-NIR
    // ground truth (same scene, both modes): the table cx shifted the
    // reconstructed cloud ~-65 mm in X at z=338 mm; the rectified frame centre
    // W/2 aligns with the laser reference to ~1 mm. The disparity offset from
    // prop_4026 is preserved through right.cx = left.cx + offset, so the
    // matcher's search window and disparity formula are unchanged.
    left.cx = width as f64 / 2.0;
    let mut right = left;
    right.cx += offset;
    Ok(ScannerCalibration {
        ir1_intrinsics: left,
        ir2_intrinsics: right,
        ir1_distortion: BrownDistortion::default(),
        ir2_distortion: BrownDistortion::default(),
        ir1_to_ir2: RigidTransform {
            translation: [-baseline * unit, 0.0, 0.0],
            ..Default::default()
        },
        rgb_intrinsics: profile.rgb_intrinsics,
        rgb_distortion: profile.rgb_distortion,
        ir1_to_rgb: profile.depth_to_rgb,
        laser_planes: Vec::new(),
        imu: ImuCalibration::default(),
        frame_mapping: StereoFrameMapping::default(),
    })
}

#[cfg(test)]
mod nir_tests {
    use super::*;
    #[test]
    fn runtime_profile_uses_focal_length_and_disparity_offset() {
        let mut params = vec![0u8; 28];
        params[0..4].copy_from_slice(&1u32.to_le_bytes());
        for (off, v) in [(4, 130f32), (12, 1600f32), (16, 1f32), (20, 600f32)] {
            params[off..off + 4].copy_from_slice(&v.to_le_bytes());
        }
        let mut table = vec![0u8; 304];
        for (base, focal) in [(0, 2000f32), (152, 1600f32)] {
            for (off, v) in [(0, focal), (4, focal), (8, 900f32), (12, 400f32)] {
                table[base + off..base + off + 4].copy_from_slice(&v.to_le_bytes());
            }
            table[base + 16..base + 18].copy_from_slice(&1280u16.to_le_bytes());
            table[base + 18..base + 20].copy_from_slice(&800u16.to_le_bytes());
        }
        let cal = nir_stereo_calibration(&params, &table, 1280, 800).unwrap();
        assert_eq!(cal.ir1_intrinsics.fx, 1600.0);
        // Back-projection principal point is the rectified frame centre, not
        // the table cx (900); the disparity offset is preserved on ir2.
        assert_eq!(cal.ir1_intrinsics.cx, 640.0);
        assert_eq!(cal.ir2_intrinsics.cx, 1240.0);
        assert_eq!(cal.ir1_to_ir2.translation, [-130.0, 0.0, 0.0]);
        assert!(nir_stereo_calibration(&params, &table, 960, 600).is_err());
        params[12..16].copy_from_slice(&f32::NAN.to_le_bytes());
        assert!(nir_stereo_calibration(&params, &table, 1280, 800).is_err());
    }

    /// Regression: NIR back-projection must use the rectified frame centre, not
    /// the off-center table cx. A synthetic table stores cx=240 for a 320-wide
    /// profile (mirroring the real 963.047/1280 case); reconstructing a known
    /// stereo scene must recover X/Y/Z with the correct signs and magnitudes.
    /// With the table cx the X axis would be shifted by (160-240)*z/fx.
    #[test]
    fn nir_roundtrip_recovers_x_y_z_signs_with_centered_backprojection() {
        use crate::triangulate::{stereo_speckle_to_points, SpeckleMatchGates};
        let (w, h) = (320u32, 200u32);
        // prop_4026: baseline 80 mm, focal 800 px, dispOffset 120 px.
        let mut params = vec![0u8; 28];
        params[0..4].copy_from_slice(&1u32.to_le_bytes());
        for (off, v) in [(4, 80f32), (12, 800f32), (16, 1f32), (20, 120f32)] {
            params[off..off + 4].copy_from_slice(&v.to_le_bytes());
        }
        // prop_4027: one 320x200 profile with an off-center table cx (240).
        let mut table = vec![0u8; 152];
        for (off, v) in [(0, 800f32), (4, 800f32), (8, 240f32), (12, 100f32)] {
            table[off..off + 4].copy_from_slice(&v.to_le_bytes());
        }
        table[16..18].copy_from_slice(&(w as u16).to_le_bytes());
        table[18..20].copy_from_slice(&(h as u16).to_le_bytes());
        let cal = nir_stereo_calibration(&params, &table, w, h).unwrap();
        assert_eq!(cal.ir1_intrinsics.cx, 160.0);

        // Rectified geometry: fx=800, cx=160, cy=100, offset=120, baseline=80.
        // Scene at z=320 mm => disparity = 800*80/320 = 200 px, so the right
        // feature sits 80 px left of the left feature (offset - d = -80).
        let mut seed = 17u32;
        let a: Vec<u8> = (0..(w * h) as usize)
            .map(|_| {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                (seed >> 24) as u8
            })
            .collect();
        let mut b = vec![0u8; (w * h) as usize];
        for y in 0..h as usize {
            for x in 0..(w as usize - 80) {
                b[y * w as usize + x] = a[y * w as usize + x + 80];
            }
        }
        let pts = stereo_speckle_to_points(
            &a, &b, w, h, &cal, 4, 150., 400., SpeckleMatchGates::default(),
        );
        assert!(pts.len() > 100, "{}", pts.len());
        for p in &pts {
            assert!((p[2] - 320.).abs() < 1.0, "bad z {:?}", p);
        }
        // Known scene points: u = 160 + X*800/320, v = 100 + Y*800/320.
        for (x, y) in [(0.0, -8.0), (0.0, 8.0), (16.0, -8.0), (16.0, 8.0), (32.0, -8.0), (32.0, 8.0)] {
            assert!(
                pts.iter().any(|p| (p[0] - x).abs() < 0.5 && (p[1] - y).abs() < 0.5),
                "missing scene point ({x}, {y}) in cloud"
            );
        }
        // Sign structure: the cloud spans both sides of the principal point.
        assert!(pts.iter().any(|p| p[0] < -20.0), "no negative-X points");
        assert!(pts.iter().any(|p| p[0] > 40.0), "no positive-X points");
    }
}
