//! Compact 3D vector, SE(3) rigid pose, quaternion, and small dense linear algebra utilities.

use scan_cal::RigidTransform;

pub fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub fn scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

pub fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

pub fn normalize(a: [f64; 3]) -> [f64; 3] {
    let n = norm(a);
    if n > 1e-12 {
        scale(a, 1.0 / n)
    } else {
        [0.0, 0.0, 0.0]
    }
}

pub fn mat3_mul_vec(r: &[[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    [
        r[0][0] * v[0] + r[0][1] * v[1] + r[0][2] * v[2],
        r[1][0] * v[0] + r[1][1] * v[1] + r[1][2] * v[2],
        r[2][0] * v[0] + r[2][1] * v[1] + r[2][2] * v[2],
    ]
}

pub fn mat3_mul(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    out
}

/// Rodrigues exponential map `so(3) -> SO(3)` for small or arbitrary rotation vector `w`.
pub fn exp_so3(w: [f64; 3]) -> [[f64; 3]; 3] {
    let theta = norm(w);
    if theta < 1e-10 {
        return [[1.0, -w[2], w[1]], [w[2], 1.0, -w[0]], [-w[1], w[0], 1.0]];
    }
    let k = scale(w, 1.0 / theta);
    let c = theta.cos();
    let s = theta.sin();
    let v = 1.0 - c;
    let [kx, ky, kz] = k;
    [
        [kx * kx * v + c, kx * ky * v - kz * s, kx * kz * v + ky * s],
        [ky * kx * v + kz * s, ky * ky * v + c, ky * kz * v - kx * s],
        [kz * kx * v - ky * s, kz * ky * v + kx * s, kz * kz * v + c],
    ]
}

/// Convert unit quaternion `[w, x, y, z]` to 3×3 rotation matrix.
pub fn quat_to_mat3(q: [f64; 4]) -> [[f64; 3]; 3] {
    let [w, x, y, z] = q;
    [
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - z * w),
            2.0 * (x * z + y * w),
        ],
        [
            2.0 * (x * y + z * w),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - x * w),
        ],
        [
            2.0 * (x * z - y * w),
            2.0 * (y * z + x * w),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ]
}

pub fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

pub fn quat_normalize(q: [f64; 4]) -> [f64; 4] {
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if n > 1e-12 {
        [q[0] / n, q[1] / n, q[2] / n, q[3] / n]
    } else {
        [1.0, 0.0, 0.0, 0.0]
    }
}

/// SE(3) rigid body pose (`p_world = R * p_local + t`, units in mm).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose3 {
    pub r: [[f64; 3]; 3],
    pub t: [f64; 3],
}

impl Default for Pose3 {
    fn default() -> Self {
        Self::identity()
    }
}

impl Pose3 {
    pub fn identity() -> Self {
        Self {
            r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            t: [0.0, 0.0, 0.0],
        }
    }

    pub fn from_rigid(rt: &RigidTransform) -> Self {
        Self {
            r: rt.rotation,
            t: rt.translation,
        }
    }

    pub fn transform_point(&self, p: [f64; 3]) -> [f64; 3] {
        add(mat3_mul_vec(&self.r, p), self.t)
    }

    pub fn transform_normal(&self, n: [f64; 3]) -> [f64; 3] {
        normalize(mat3_mul_vec(&self.r, n))
    }

    pub fn compose(&self, rhs: &Self) -> Self {
        Self {
            r: mat3_mul(&self.r, &rhs.r),
            t: add(mat3_mul_vec(&self.r, rhs.t), self.t),
        }
    }

    pub fn inverse(&self) -> Self {
        let rt = [
            [self.r[0][0], self.r[1][0], self.r[2][0]],
            [self.r[0][1], self.r[1][1], self.r[2][1]],
            [self.r[0][2], self.r[1][2], self.r[2][2]],
        ];
        let it = scale(mat3_mul_vec(&rt, self.t), -1.0);
        Self { r: rt, t: it }
    }

    pub fn to_col_major_f32(&self) -> [[f32; 4]; 4] {
        [
            [
                self.r[0][0] as f32,
                self.r[1][0] as f32,
                self.r[2][0] as f32,
                0.0,
            ],
            [
                self.r[0][1] as f32,
                self.r[1][1] as f32,
                self.r[2][1] as f32,
                0.0,
            ],
            [
                self.r[0][2] as f32,
                self.r[1][2] as f32,
                self.r[2][2] as f32,
                0.0,
            ],
            [self.t[0] as f32, self.t[1] as f32, self.t[2] as f32, 1.0],
        ]
    }
}

/// Solve a small `N x N` linear system `A x = b` via Gaussian elimination with partial pivoting.
pub fn solve_linear<const N: usize>(mut a: [[f64; N]; N], mut b: [f64; N]) -> Option<[f64; N]> {
    for col in 0..N {
        let mut pivot_row = col;
        let mut max_abs = a[col][col].abs();
        for (row, a_row) in a.iter().enumerate().skip(col + 1) {
            if a_row[col].abs() > max_abs {
                max_abs = a_row[col].abs();
                pivot_row = row;
            }
        }
        if max_abs < 1e-12 {
            return None;
        }
        if pivot_row != col {
            a.swap(col, pivot_row);
            b.swap(col, pivot_row);
        }
        let piv = a[col][col];
        for row in (col + 1)..N {
            let factor = a[row][col] / piv;
            for k in col..N {
                a[row][k] -= factor * a[col][k];
            }
            b[row] -= factor * b[col];
        }
    }

    let mut x = [0.0; N];
    for row in (0..N).rev() {
        let mut sum = b[row];
        for col in (row + 1)..N {
            sum -= a[row][col] * x[col];
        }
        x[row] = sum / a[row][row];
    }
    Some(x)
}
