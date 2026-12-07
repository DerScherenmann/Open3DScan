//! Camera projection, Brown-Conrady iterative undistortion, and 3D rigid transforms.

use crate::model::{BrownDistortion, CameraIntrinsics, RigidTransform};

/// Apply radial + tangential Brown-Conrady distortion to normalized camera coordinates `(x, y)`.
pub fn distort_normalized(x: f64, y: f64, d: &BrownDistortion) -> (f64, f64) {
    let r2 = x * x + y * y;
    let r4 = r2 * r2;
    let r6 = r4 * r2;
    let num = 1.0 + d.k1 * r2 + d.k2 * r4 + d.k3 * r6;
    let den = 1.0 + d.k4 * r2 + d.k5 * r4 + d.k6 * r6;
    let radial = if den.abs() > 1e-12 { num / den } else { num };

    let xd = x * radial + 2.0 * d.p1 * x * y + d.p2 * (r2 + 2.0 * x * x);
    let yd = y * radial + d.p1 * (r2 + 2.0 * y * y) + 2.0 * d.p2 * x * y;
    (xd, yd)
}

/// Project a 3D point `(X, Y, Z)` in camera coordinates (mm) to pixel `(u, v)`.
pub fn project_point(
    pt: [f64; 3],
    k: &CameraIntrinsics,
    d: &BrownDistortion,
) -> Option<(f64, f64)> {
    if pt[2] <= 1e-6 {
        return None;
    }
    let x = pt[0] / pt[2];
    let y = pt[1] / pt[2];
    let (xd, yd) = distort_normalized(x, y, d);
    Some((k.fx * xd + k.cx, k.fy * yd + k.cy))
}

/// Undistort pixel `(u, v)` to normalized undistorted ray `(x, y, 1.0)` via fixed-point iteration.
pub fn undistort_pixel(u: f64, v: f64, k: &CameraIntrinsics, d: &BrownDistortion) -> [f64; 3] {
    let xd = (u - k.cx) / k.fx;
    let yd = (v - k.cy) / k.fy;

    let mut x = xd;
    let mut y = yd;
    for _ in 0..10 {
        let (fx, fy) = distort_normalized(x, y, d);
        let ex = xd - fx;
        let ey = yd - fy;
        x += ex;
        y += ey;
        if ex * ex + ey * ey < 1e-22 {
            break;
        }
    }
    [x, y, 1.0]
}

impl RigidTransform {
    /// Transform a 3D point: `R * p + t`.
    pub fn transform_point(&self, p: [f64; 3]) -> [f64; 3] {
        let r = &self.rotation;
        let t = &self.translation;
        [
            r[0][0] * p[0] + r[0][1] * p[1] + r[0][2] * p[2] + t[0],
            r[1][0] * p[0] + r[1][1] * p[1] + r[1][2] * p[2] + t[1],
            r[2][0] * p[0] + r[2][1] * p[1] + r[2][2] * p[2] + t[2],
        ]
    }

    /// Invert rigid transform: `R^T * (p - t)`.
    pub fn inverse(&self) -> Self {
        let r = &self.rotation;
        let rt = [
            [r[0][0], r[1][0], r[2][0]],
            [r[0][1], r[1][1], r[2][1]],
            [r[0][2], r[1][2], r[2][2]],
        ];
        let t = &self.translation;
        let it = [
            -(rt[0][0] * t[0] + rt[0][1] * t[1] + rt[0][2] * t[2]),
            -(rt[1][0] * t[0] + rt[1][1] * t[1] + rt[1][2] * t[2]),
            -(rt[2][0] * t[0] + rt[2][1] * t[1] + rt[2][2] * t[2]),
        ];
        Self {
            rotation: rt,
            translation: it,
        }
    }
}
