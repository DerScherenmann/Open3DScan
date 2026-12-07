//! Project 3D points (in IR1 camera coordinates) into a calibrated RGB keyframe
//! using `ir1_to_rgb`, `rgb_intrinsics`, and `rgb_distortion` for per-point colorization.

use crate::geometry::project_point;
use crate::model::ScannerCalibration;

/// Sample RGB8 colors for 3D points in the IR1 camera frame using bilinear interpolation.
///
/// Points that project outside the RGB image receive `fallback_rgb`.
pub fn sample_rgb_for_ir1_points(
    points_ir1: &[[f64; 3]],
    rgb8: &[u8],
    rgb_width: u32,
    rgb_height: u32,
    cal: &ScannerCalibration,
    fallback_rgb: [u8; 3],
) -> Vec<[u8; 3]> {
    let w = rgb_width as usize;
    let h = rgb_height as usize;
    if rgb8.len() < w * h * 3 || w < 2 || h < 2 {
        return vec![fallback_rgb; points_ir1.len()];
    }

    let mut rgb_intrinsics = cal.rgb_intrinsics;
    if rgb_intrinsics.width == 0 || rgb_intrinsics.height == 0 {
        return vec![fallback_rgb; points_ir1.len()];
    }
    let sx = rgb_width as f64 / rgb_intrinsics.width as f64;
    let sy = rgb_height as f64 / rgb_intrinsics.height as f64;
    rgb_intrinsics.fx *= sx;
    rgb_intrinsics.cx *= sx;
    rgb_intrinsics.fy *= sy;
    rgb_intrinsics.cy *= sy;
    let mut out = Vec::with_capacity(points_ir1.len());
    for &p_ir1 in points_ir1 {
        let p_rgb = cal.ir1_to_rgb.transform_point(p_ir1);
        let Some((u, v)) = project_point(p_rgb, &rgb_intrinsics, &cal.rgb_distortion) else {
            out.push(fallback_rgb);
            continue;
        };
        if u < 0.0 || v < 0.0 || u >= (w - 1) as f64 || v >= (h - 1) as f64 {
            out.push(fallback_rgb);
            continue;
        }

        let x0 = u.floor() as usize;
        let y0 = v.floor() as usize;
        let fx = u - x0 as f64;
        let fy = v - y0 as f64;

        let px = |x: usize, y: usize, ch: usize| -> f64 { rgb8[(y * w + x) * 3 + ch] as f64 };
        let mut color = [0u8; 3];
        for (ch, slot) in color.iter_mut().enumerate() {
            let top = px(x0, y0, ch) * (1.0 - fx) + px(x0 + 1, y0, ch) * fx;
            let bot = px(x0, y0 + 1, ch) * (1.0 - fx) + px(x0 + 1, y0 + 1, ch) * fx;
            let val = top * (1.0 - fy) + bot * fy;
            *slot = val.round().clamp(0.0, 255.0) as u8;
        }
        out.push(color);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{BrownDistortion, CameraIntrinsics, ImuCalibration, RigidTransform};

    #[test]
    fn projects_center_point_and_samples_exact_rgb_pixel() {
        let k = CameraIntrinsics {
            width: 16,
            height: 16,
            fx: 100.0,
            fy: 100.0,
            cx: 8.0,
            cy: 8.0,
        };
        let cal = ScannerCalibration {
            ir1_intrinsics: k,
            ir1_distortion: BrownDistortion::default(),
            ir2_intrinsics: k,
            ir2_distortion: BrownDistortion::default(),
            rgb_intrinsics: k,
            rgb_distortion: BrownDistortion::default(),
            ir1_to_ir2: RigidTransform::default(),
            ir1_to_rgb: RigidTransform::default(),
            laser_planes: vec![],
            imu: ImuCalibration::default(),
            frame_mapping: Default::default(),
        };
        let mut rgb = vec![0u8; 16 * 16 * 3];
        let idx = (8 * 16 + 8) * 3;
        rgb[idx] = 42;
        rgb[idx + 1] = 180;
        rgb[idx + 2] = 250;

        let cols = sample_rgb_for_ir1_points(&[[0.0, 0.0, 200.0]], &rgb, 16, 16, &cal, [0, 0, 0]);
        assert_eq!(cols, vec![[42, 180, 250]]);
    }
}
