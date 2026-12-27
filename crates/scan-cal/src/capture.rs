//! Effective acquisition calibration snapshots shared by capture and offline replay.
//! ACTCAL01 preserves f64 coefficients exactly; it never reapplies host overrides.
use crate::*;
use std::io::{Cursor, Read};

pub const ACTIVE_CALIBRATION_RECORD_ID: u32 = 0xffff_fffe;

pub fn encode_active_calibration(cal: &ScannerCalibration) -> Vec<u8> {
    fn doubles(out: &mut Vec<u8>, values: impl IntoIterator<Item = f64>) {
        for v in values {
            out.extend_from_slice(&v.to_le_bytes());
        }
    }
    fn transform(out: &mut Vec<u8>, t: RigidTransform) {
        doubles(out, t.rotation.into_iter().flatten().chain(t.translation));
    }
    let mut out = b"ACTCAL01".to_vec();
    for k in [cal.ir1_intrinsics, cal.ir2_intrinsics, cal.rgb_intrinsics] {
        out.extend_from_slice(&k.width.to_le_bytes());
        out.extend_from_slice(&k.height.to_le_bytes());
        doubles(&mut out, [k.fx, k.fy, k.cx, k.cy]);
    }
    for d in [cal.ir1_distortion, cal.ir2_distortion, cal.rgb_distortion] {
        doubles(&mut out, [d.k1, d.k2, d.p1, d.p2, d.k3, d.k4, d.k5, d.k6]);
    }
    transform(&mut out, cal.ir1_to_ir2);
    transform(&mut out, cal.ir1_to_rgb);
    out.extend_from_slice(&(cal.laser_planes.len() as u32).to_le_bytes());
    for p in &cal.laser_planes {
        out.push(p.index);
        doubles(&mut out, [p.a, p.b, p.c, p.d, p.cy2]);
    }
    doubles(
        &mut out,
        cal.imu.accel_bias.into_iter().chain(cal.imu.gyro_bias),
    );
    transform(&mut out, cal.imu.imu_to_ir1);
    out.extend_from_slice(&[
        u8::from(cal.frame_mapping.swap_cameras),
        u8::from(cal.frame_mapping.flip_x),
    ]);
    out
}

pub fn decode_active_calibration(payload: &[u8]) -> Result<ScannerCalibration, String> {
    fn bytes<const N: usize>(r: &mut Cursor<&[u8]>) -> Result<[u8; N], String> {
        let mut b = [0; N];
        r.read_exact(&mut b)
            .map_err(|_| "truncated active calibration".to_string())?;
        Ok(b)
    }
    fn floats<const N: usize>(r: &mut Cursor<&[u8]>) -> Result<[f64; N], String> {
        let mut values = [0.; N];
        for v in &mut values {
            *v = f64::from_le_bytes(bytes(r)?);
            if !v.is_finite() {
                return Err("nonfinite active calibration coefficient".into());
            }
        }
        Ok(values)
    }
    fn camera(r: &mut Cursor<&[u8]>) -> Result<CameraIntrinsics, String> {
        let width = u32::from_le_bytes(bytes(r)?);
        let height = u32::from_le_bytes(bytes(r)?);
        let [fx, fy, cx, cy] = floats(r)?;
        if width == 0 || height == 0 || fx <= 0. || fy <= 0. {
            return Err("invalid active camera intrinsics".into());
        }
        Ok(CameraIntrinsics {
            width,
            height,
            fx,
            fy,
            cx,
            cy,
        })
    }
    fn distortion(r: &mut Cursor<&[u8]>) -> Result<BrownDistortion, String> {
        let [k1, k2, p1, p2, k3, k4, k5, k6] = floats(r)?;
        Ok(BrownDistortion {
            k1,
            k2,
            p1,
            p2,
            k3,
            k4,
            k5,
            k6,
        })
    }
    fn transform(r: &mut Cursor<&[u8]>) -> Result<RigidTransform, String> {
        let v: [f64; 12] = floats(r)?;
        let rotation = [[v[0], v[1], v[2]], [v[3], v[4], v[5]], [v[6], v[7], v[8]]];
        for i in 0..3 {
            for j in 0..3 {
                let dot = (0..3).map(|k| rotation[i][k] * rotation[j][k]).sum::<f64>();
                if (dot - if i == j { 1. } else { 0. }).abs() > 1e-5 {
                    return Err("nonrigid active calibration transform".into());
                }
            }
        }
        let [a, b, c] = rotation;
        let det = a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
            + a[2] * (b[0] * c[1] - b[1] * c[0]);
        if (det - 1.).abs() > 1e-5 {
            return Err("improper active calibration transform".into());
        }
        Ok(RigidTransform {
            rotation,
            translation: [v[9], v[10], v[11]],
        })
    }
    let mut r = Cursor::new(payload);
    if &bytes::<8>(&mut r)? != b"ACTCAL01" {
        return Err("unsupported active calibration snapshot".into());
    }
    let ir1_intrinsics = camera(&mut r)?;
    let ir2_intrinsics = camera(&mut r)?;
    let rgb_intrinsics = camera(&mut r)?;
    let ir1_distortion = distortion(&mut r)?;
    let ir2_distortion = distortion(&mut r)?;
    let rgb_distortion = distortion(&mut r)?;
    let ir1_to_ir2 = transform(&mut r)?;
    let ir1_to_rgb = transform(&mut r)?;
    let count = u32::from_le_bytes(bytes(&mut r)?);
    if count > 256 {
        return Err("too many active laser planes".into());
    }
    let mut seen = [false; 256];
    let mut laser_planes = Vec::new();
    for _ in 0..count {
        let index = bytes::<1>(&mut r)?[0];
        let [a, b, c, d, cy2] = floats(&mut r)?;
        if seen[index as usize] || a * a + b * b + c * c < 1e-24 {
            return Err("duplicate or degenerate active laser plane".into());
        }
        seen[index as usize] = true;
        // Never normalize persisted coefficients: their exact values are evidence.
        laser_planes.push(LaserPlane {
            index,
            a,
            b,
            c,
            d,
            cy2,
        });
    }
    let accel_bias = floats(&mut r)?;
    let gyro_bias = floats(&mut r)?;
    let imu_to_ir1 = transform(&mut r)?;
    let flags = bytes::<2>(&mut r)?;
    if flags.iter().any(|v| *v > 1) || r.position() != payload.len() as u64 {
        return Err("invalid active calibration flags or trailing data".into());
    }
    Ok(ScannerCalibration {
        ir1_intrinsics,
        ir2_intrinsics,
        rgb_intrinsics,
        ir1_distortion,
        ir2_distortion,
        rgb_distortion,
        ir1_to_ir2,
        ir1_to_rgb,
        laser_planes,
        imu: ImuCalibration {
            accel_bias,
            gyro_bias,
            imu_to_ir1,
            // ACTCAL01 predates the time shift. The factory blob (4036) is separate.
            timeshift_cam_to_imu: 0.0,
        },
        frame_mapping: StereoFrameMapping {
            swap_cameras: flags[0] != 0,
            flip_x: flags[1] != 0,
        },
    })
}
