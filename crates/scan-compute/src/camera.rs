//! Unlimited 360° quaternion orbit / pan / zoom 3D viewport camera and column-major 4x4 math.

/// Interactive CAD trackball/orbit camera with unlimited 360° rotation in every axis,
/// smooth pan, zoom, bounding-box framing, and full 3-axis scanner pose locking.
#[derive(Debug, Clone, Copy)]
pub struct OrbitCamera {
    pub target: [f32; 3],
    /// Unit quaternion `[w, x, y, z]` mapping camera-local basis `(right=+X, up=+Y, back=+Z)`
    /// to world space. Eliminates pitch limits and gimbal lock for unlimited 360° rotation.
    pub orientation: [f32; 4],
    pub distance: f32,
    pub fov_y_rad: f32,
    /// Parallel rays matching the perspective scale on the pivot plane.
    pub orthographic: bool,
    pub near: f32,
    pub far: f32,
}

impl Default for OrbitCamera {
    fn default() -> Self {
        // Front is viewed from -Y. Elevate above XY, then orbit around world +Z.
        let q_yaw = quat_from_axis_angle([0.0, 0.0, 1.0], 0.65);
        let q_pitch = quat_from_axis_angle([1.0, 0.0, 0.0], std::f32::consts::FRAC_PI_2 - 0.42);
        Self {
            target: [0.0, 0.0, 20.0],
            orientation: quat_normalize(quat_mul(q_yaw, q_pitch)),
            distance: 260.0,
            orthographic: false,
            fov_y_rad: 45.0_f32.to_radians(),
            near: 1.0,
            far: 10_000.0,
        }
    }
}

impl OrbitCamera {
    pub fn right(&self) -> [f32; 3] {
        quat_rotate(self.orientation, [1.0, 0.0, 0.0])
    }

    pub fn up(&self) -> [f32; 3] {
        quat_rotate(self.orientation, [0.0, 1.0, 0.0])
    }

    pub fn back(&self) -> [f32; 3] {
        quat_rotate(self.orientation, [0.0, 0.0, 1.0])
    }

    pub fn eye(&self) -> [f32; 3] {
        let b = self.back();
        [
            self.target[0] + self.distance * b[0],
            self.target[1] + self.distance * b[1],
            self.target[2] + self.distance * b[2],
        ]
    }

    /// Unlimited 360° trackball orbit around the camera's current local up/right axes.
    pub fn orbit(&mut self, delta_x: f32, delta_y: f32) {
        let sensitivity = 0.0065;
        let dq_yaw = quat_from_axis_angle([0.0, 1.0, 0.0], -delta_x * sensitivity);
        let dq_pitch = quat_from_axis_angle([1.0, 0.0, 0.0], -delta_y * sensitivity);
        self.orientation = quat_normalize(quat_mul(self.orientation, quat_mul(dq_yaw, dq_pitch)));
    }

    pub fn pan(&mut self, delta_x: f32, delta_y: f32) {
        let right = self.right();
        let up = self.up();
        let scale = self.distance * 0.0014;
        for i in 0..3 {
            self.target[i] += (-right[i] * delta_x + up[i] * delta_y) * scale;
        }
    }

    pub fn zoom(&mut self, scroll_delta: f32) {
        let factor = (1.0 - scroll_delta * 0.0015).clamp(0.5, 2.0);
        self.distance = (self.distance * factor).clamp(15.0, 4500.0);
    }

    pub fn reset(&mut self) {
        *self = Self { orthographic: self.orthographic, ..Self::default() };
    }

    /// Smoothly position the camera so it looks from `eye` toward `target` with preferred `up`.
    /// CAD snaps (`blend = 1`): pass +Z for sides and +Y for top/bottom. A parallel
    /// +Z hint at either pole also snaps to +Y rather than retaining arbitrary roll.
    /// Uses smooth parallel transport near zenith/nadir and shortest-arc SLERP so orbiting
    /// around or over an object never flips 180° or spins 270° the wrong way.
    pub fn set_look_at(&mut self, eye: [f32; 3], target: [f32; 3], up: [f32; 3], blend: f32) {
        let offset = sub(eye, target);
        let dist = dot(offset, offset).sqrt().clamp(15.0, 4500.0);
        let back = normalize(offset);

        // Project preferred world-up onto the plane perpendicular to `back`.
        let up_in = normalize(up);
        let proj = |v: [f32; 3]| -> [f32; 3] {
            let d = dot(v, back);
            [v[0] - d * back[0], v[1] - d * back[1], v[2] - d * back[2]]
        };
        let pref_proj = proj(up_in);
        let pref_len = dot(pref_proj, pref_proj).sqrt();

        // Parallel-transport the current camera up vector so zenith/nadir crossings stay continuous.
        let cur_proj = proj(self.up());
        let cur_len = dot(cur_proj, cur_proj).sqrt();
        let cur_up = if cur_len > 1e-4 {
            [
                cur_proj[0] / cur_len,
                cur_proj[1] / cur_len,
                cur_proj[2] / cur_len,
            ]
        } else {
            let fallback = if back[1].abs() < 0.9 {
                [0.0, 1.0, 0.0]
            } else {
                [0.0, 0.0, 1.0]
            };
            normalize(proj(fallback))
        };

        let true_up = if blend >= 1.0 && pref_len < 1e-4 && back[2].abs() > 0.99999 {
            [0.0, 1.0, 0.0]
        } else if pref_len > 0.35 {
            [
                pref_proj[0] / pref_len,
                pref_proj[1] / pref_len,
                pref_proj[2] / pref_len,
            ]
        } else if pref_len > 0.05 {
            let w = (pref_len - 0.05) / 0.30;
            let pref_u = [
                pref_proj[0] / pref_len,
                pref_proj[1] / pref_len,
                pref_proj[2] / pref_len,
            ];
            // Never blend against an inverted up vector across a pole
            let aligned_pref = if dot(pref_u, cur_up) < 0.0 {
                [-pref_u[0], -pref_u[1], -pref_u[2]]
            } else {
                pref_u
            };
            normalize([
                cur_up[0] * (1.0 - w) + aligned_pref[0] * w,
                cur_up[1] * (1.0 - w) + aligned_pref[1] * w,
                cur_up[2] * (1.0 - w) + aligned_pref[2] * w,
            ])
        } else {
            cur_up
        };

        let right = normalize(cross(true_up, back));
        let ortho_up = normalize(cross(back, right));
        let q_target = mat3_basis_to_quat(right, ortho_up, back);

        let a = blend.clamp(0.0, 1.0);
        for k in 0..3 {
            self.target[k] += (target[k] - self.target[k]) * a;
        }
        self.distance += (dist - self.distance) * a;
        self.orientation = quat_slerp(self.orientation, q_target, a);
    }

    pub fn fit_bounds(&mut self, bounds_mm: [[f32; 3]; 2]) {
        let min = bounds_mm[0];
        let max = bounds_mm[1];
        if !min.iter().chain(max.iter()).all(|v| v.is_finite()) {
            return;
        }
        let center = [
            0.5 * (min[0] + max[0]),
            0.5 * (min[1] + max[1]),
            0.5 * (min[2] + max[2]),
        ];
        let dx = max[0] - min[0];
        let dy = max[1] - min[1];
        let dz = max[2] - min[2];
        let radius = 0.5 * (dx * dx + dy * dy + dz * dz).sqrt();
        self.target = center;
        self.distance = (radius / (self.fov_y_rad * 0.5).sin() * 1.35).clamp(25.0, 4000.0);
    }

    pub fn view_matrix(&self) -> [[f32; 4]; 4] {
        look_at_rh(self.eye(), self.target, self.up())
    }

    pub fn proj_matrix(&self, aspect: f32) -> [[f32; 4]; 4] {
        if self.orthographic {
            let s = 1. / (self.distance * (self.fov_y_rad * 0.5).tan());
            let nf = 1. / (self.near - self.far);
            return [
                [s / aspect.max(0.05), 0., 0., 0.],
                [0., s, 0., 0.],
                [0., 0., nf, 0.],
                [0., 0., self.near * nf, 1.],
            ];
        }
        perspective_rh_zo(self.fov_y_rad, aspect.max(0.05), self.near, self.far)
    }

    /// Tie-break picking candidates by distance along the viewing ray.
    pub fn pick_depth_squared(&self, p: [f32; 3]) -> f32 {
        let delta = sub(self.eye(), p);
        if self.orthographic { dot(delta, self.back()).powi(2) } else { dot(delta, delta) }
    }

    pub fn view_proj(&self, aspect: f32) -> [[f32; 4]; 4] {
        mat4_mul(self.proj_matrix(aspect), self.view_matrix())
    }

    /// Project a 3D world point to normalized viewport UV `[0..1, 0..1]` (top-left origin).
    pub fn project_point_uv(&self, pt: [f32; 3], aspect: f32) -> Option<[f32; 2]> {
        let vp = self.view_proj(aspect);
        let clip = mat4_mul_vec4(vp, [pt[0], pt[1], pt[2], 1.0]);
        if clip[3] <= 1e-5 {
            return None;
        }
        let ndc_x = clip[0] / clip[3];
        let ndc_y = clip[1] / clip[3];
        let ndc_z = clip[2] / clip[3];
        if !(0.0..=1.0).contains(&ndc_z) {
            return None;
        }
        Some([(ndc_x + 1.0) * 0.5, (1.0 - ndc_y) * 0.5])
    }
}

pub fn identity_mat4() -> [[f32; 4]; 4] {
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn normalize(v: [f32; 3]) -> [f32; 3] {
    let len = dot(v, v).sqrt();
    if len > 1e-8 {
        [v[0] / len, v[1] / len, v[2] / len]
    } else {
        [0.0, 0.0, 1.0]
    }
}

fn quat_from_axis_angle(axis: [f32; 3], angle_rad: f32) -> [f32; 4] {
    let half = angle_rad * 0.5;
    let (s, c) = half.sin_cos();
    [c, axis[0] * s, axis[1] * s, axis[2] * s]
}

fn quat_mul(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

fn quat_normalize(q: [f32; 4]) -> [f32; 4] {
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if n > 1e-8 {
        [q[0] / n, q[1] / n, q[2] / n, q[3] / n]
    } else {
        [1.0, 0.0, 0.0, 0.0]
    }
}

fn quat_rotate(q: [f32; 4], v: [f32; 3]) -> [f32; 3] {
    let u = [q[1], q[2], q[3]];
    let s = q[0];
    let uv = cross(u, v);
    let uuv = cross(u, uv);
    [
        v[0] + 2.0 * (s * uv[0] + uuv[0]),
        v[1] + 2.0 * (s * uv[1] + uuv[1]),
        v[2] + 2.0 * (s * uv[2] + uuv[2]),
    ]
}

fn quat_slerp(a: [f32; 4], mut b: [f32; 4], t: f32) -> [f32; 4] {
    let mut cos_theta = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    if cos_theta < 0.0 {
        cos_theta = -cos_theta;
        b = [-b[0], -b[1], -b[2], -b[3]];
    }
    if cos_theta > 0.9995 {
        return quat_normalize([
            a[0] + (b[0] - a[0]) * t,
            a[1] + (b[1] - a[1]) * t,
            a[2] + (b[2] - a[2]) * t,
            a[3] + (b[3] - a[3]) * t,
        ]);
    }
    let theta = cos_theta.clamp(-1.0, 1.0).acos();
    let sin_theta = theta.sin();
    let wa = ((1.0 - t) * theta).sin() / sin_theta;
    let wb = (t * theta).sin() / sin_theta;
    quat_normalize([
        a[0] * wa + b[0] * wb,
        a[1] * wa + b[1] * wb,
        a[2] * wa + b[2] * wb,
        a[3] * wa + b[3] * wb,
    ])
}

/// Convert orthonormal column basis `(right, up, back)` into a unit quaternion `[w, x, y, z]`.
fn mat3_basis_to_quat(r: [f32; 3], u: [f32; 3], b: [f32; 3]) -> [f32; 4] {
    let m00 = r[0];
    let m01 = u[0];
    let m02 = b[0];
    let m10 = r[1];
    let m11 = u[1];
    let m12 = b[1];
    let m20 = r[2];
    let m21 = u[2];
    let m22 = b[2];
    let trace = m00 + m11 + m22;
    let q = if trace > 0.0 {
        let s = (trace + 1.0).sqrt() * 2.0;
        [0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s]
    } else if m00 > m11 && m00 > m22 {
        let s = (1.0 + m00 - m11 - m22).sqrt() * 2.0;
        [(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s]
    } else if m11 > m22 {
        let s = (1.0 + m11 - m00 - m22).sqrt() * 2.0;
        [(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s]
    } else {
        let s = (1.0 + m22 - m00 - m11).sqrt() * 2.0;
        [(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s]
    };
    quat_normalize(q)
}

/// Column-major right-handed look-at matrix.
pub fn look_at_rh(eye: [f32; 3], target: [f32; 3], up: [f32; 3]) -> [[f32; 4]; 4] {
    let f = normalize(sub(target, eye));
    let s = normalize(cross(f, up));
    let u = cross(s, f);
    [
        [s[0], u[0], -f[0], 0.0],
        [s[1], u[1], -f[1], 0.0],
        [s[2], u[2], -f[2], 0.0],
        [-dot(s, eye), -dot(u, eye), dot(f, eye), 1.0],
    ]
}

/// Column-major right-handed perspective matrix with `[0, 1]` Vulkan/wgpu Z range.
pub fn perspective_rh_zo(fov_y_rad: f32, aspect: f32, near: f32, far: f32) -> [[f32; 4]; 4] {
    let f = 1.0 / (fov_y_rad * 0.5).tan();
    let nf = 1.0 / (near - far);
    [
        [f / aspect, 0.0, 0.0, 0.0],
        [0.0, f, 0.0, 0.0],
        [0.0, 0.0, far * nf, -1.0],
        [0.0, 0.0, far * near * nf, 0.0],
    ]
}

/// Column-major 4x4 matrix multiplication `a * b`.
pub fn mat4_mul(a: [[f32; 4]; 4], b: [[f32; 4]; 4]) -> [[f32; 4]; 4] {
    let mut out = [[0.0f32; 4]; 4];
    for c in 0..4 {
        for r in 0..4 {
            out[c][r] =
                a[0][r] * b[c][0] + a[1][r] * b[c][1] + a[2][r] * b[c][2] + a[3][r] * b[c][3];
        }
    }
    out
}

pub fn mat4_mul_vec4(m: [[f32; 4]; 4], v: [f32; 4]) -> [f32; 4] {
    [
        m[0][0] * v[0] + m[1][0] * v[1] + m[2][0] * v[2] + m[3][0] * v[3],
        m[0][1] * v[0] + m[1][1] * v[1] + m[2][1] * v[2] + m[3][1] * v[3],
        m[0][2] * v[0] + m[1][2] * v[1] + m[2][2] * v[2] + m[3][2] * v[3],
        m[0][3] * v[0] + m[1][3] * v[1] + m[2][3] * v[2] + m[3][3] * v[3],
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn orthographic_scale_matches_pivot_and_ignores_depth() {
        let mut c = OrbitCamera { orientation: [1.,0.,0.,0.], target: [0.;3], distance: 100., ..Default::default() };
        let uv = |c: &OrbitCamera, z| c.project_point_uv([10., 8., z], 1.6).unwrap();
        let mid = uv(&c, 0.);
        assert!(uv(&c, 50.)[0] > mid[0]);
        c.orthographic = true;
        for z in [-100., 0., 50.] {
            let p = uv(&c, z);
            assert!((p[0]-mid[0]).abs()<1e-6 && (p[1]-mid[1]).abs()<1e-6);
        }
        assert!(c.project_point_uv([0.,0.,101.],1.).is_none());
        c.reset();
        assert!(c.orthographic);
    }

    #[test]
    fn default_and_reset_frame_xy_ground_from_above_front_right() {
        let mut cam = OrbitCamera::default();
        for _ in 0..2 {
            assert_eq!(cam.target, [0.0, 0.0, 20.0]);
            let [x, y, z] = cam.back();
            assert!(x > 0.0 && y < 0.0 && z > 0.0);
            assert!(cam.right()[2].abs() < 1e-5 && cam.up()[2] > 0.0);
            let orientation = cam.orientation;
            cam.fit_bounds([[-20., -10., 0.], [40., 50., 80.]]);
            assert_eq!(cam.target, [10., 20., 40.]);
            assert_eq!(cam.orientation, orientation);
            cam.orbit(120., 60.);
            cam.reset();
        }
    }

    #[test]
    fn cad_snaps_project_right_and_up_without_reflection() {
        let mut cam = OrbitCamera::default();
        let x = [1., 0., 0.];
        let y = [0., 1., 0.];
        let z = [0., 0., 1.];
        let neg = |v: [f32; 3]| v.map(|c| -c);
        for (back, right, up) in [
            (neg(y), x, z),
            (x, y, z),
            (y, neg(x), z),
            (neg(x), neg(y), z),
            (z, x, y),
            (neg(z), neg(x), y),
        ] {
            for hint in [up, z] {
                cam.orbit(75., -50.);
                cam.set_look_at(back.map(|c| c * 100.), [0.; 3], hint, 1.);
                assert!(dot(cam.back(), back) > 0.99999);
                assert!(dot(cross(cam.right(), cam.up()), back) > 0.99999);
                let [rx, ry] = cam.project_point_uv(right, 1.).unwrap();
                let [ux, uy] = cam.project_point_uv(up, 1.).unwrap();
                assert!(rx > 0.5 && (ry - 0.5).abs() < 1e-5, "{back:?} {hint:?}");
                assert!(uy < 0.5 && (ux - 0.5).abs() < 1e-5);
            }
        }
    }

    #[test]
    fn orbit_camera_projects_target_to_center() {
        let cam = OrbitCamera::default();
        let uv = cam.project_point_uv(cam.target, 16.0 / 9.0).unwrap();
        assert!((uv[0] - 0.5).abs() < 1e-4);
        assert!((uv[1] - 0.5).abs() < 1e-4);
    }

    #[test]
    fn fit_bounds_centers_camera_on_box() {
        let mut cam = OrbitCamera::default();
        cam.fit_bounds([[-50.0, 0.0, -50.0], [50.0, 100.0, 50.0]]);
        assert!((cam.target[0] - 0.0).abs() < 1e-4);
        assert!((cam.target[1] - 50.0).abs() < 1e-4);
        assert!(cam.distance > 80.0);
    }
}
