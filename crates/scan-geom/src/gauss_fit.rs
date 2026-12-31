//! Gauß-Ausgleichselemente für Detektion, Messung und CAD (AP 1b, erster Schnitt).
//!
//! Ein Gauß-Element minimiert die Summe der quadrierten geometrischen Abstände
//! der verwendeten Messpunkte zum idealen Element — es ist kein
//! Gauß-Glättungsfilter. Alle Fits laufen in `f64` auf lokal zentrierten
//! Koordinaten (mm) und sind deterministisch (Mediane und Eigenzerlegung,
//! kein Zufall). Fehler bleiben unterscheidbar: ungenügende Stützung,
//! entartete Geometrie, Mehrdeutigkeit, fehlende Konvergenz, zu wenig Bogen,
//! zu rau, außerhalb des Maßstabs.
//!
//! Referenzverhalten: `docs/referenzmatrix-gauss-elemente.md` (ScanRuler
//! 0.15.6 als Funktionsreferenz, unabhängige Implementierung).

use std::collections::HashMap;

// ---------------------------------------------------------------------------
// Small linear algebra (f64, allocation-free where practical)
// ---------------------------------------------------------------------------

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn length(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

fn normalized(a: [f64; 3]) -> [f64; 3] {
    let l = length(a);
    if l > 1e-12 {
        [a[0] / l, a[1] / l, a[2] / l]
    } else {
        a
    }
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// Any orthonormal `(u, v)` basis perpendicular to a unit-ish `axis`.
fn ortho_basis(axis: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let a = normalized(axis);
    let seed = if a[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let u = normalized(cross(seed, a));
    let v = cross(a, u);
    (u, v)
}

/// Jacobi eigendecomposition of a symmetric 3×3 matrix; eigenpairs sorted by
/// descending eigenvalue.
fn sym_eigen3_desc(a: [[f64; 3]; 3]) -> [(f64, [f64; 3]); 3] {
    let mut m = a;
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..24 {
        let off = m[0][1].abs() + m[0][2].abs() + m[1][2].abs();
        if off < 1e-14 {
            break;
        }
        for (p, q) in [(0usize, 1usize), (0, 2), (1, 2)] {
            let apq = m[p][q];
            if apq.abs() < 1e-15 {
                continue;
            }
            let tau = (m[q][q] - m[p][p]) / (2.0 * apq);
            let t = if tau >= 0.0 {
                1.0 / (tau + (1.0 + tau * tau).sqrt())
            } else {
                -1.0 / (-tau + (1.0 + tau * tau).sqrt())
            };
            let c = 1.0 / (1.0 + t * t).sqrt();
            let s = t * c;
            // Two-sided rotation A' = Jᵀ·A·J in the (p, q) plane:
            // columns first, then rows, with the same J.
            for row in m.iter_mut() {
                let mkp = row[p];
                let mkq = row[q];
                row[p] = c * mkp - s * mkq;
                row[q] = s * mkp + c * mkq;
            }
            for k in 0..3 {
                let mpk = m[p][k];
                let mqk = m[q][k];
                m[p][k] = c * mpk - s * mqk;
                m[q][k] = s * mpk + c * mqk;
            }
            for row in &mut v {
                let vp = row[p];
                let vq = row[q];
                row[p] = c * vp - s * vq;
                row[q] = s * vp + c * vq;
            }
        }
    }
    let mut eigs = [
        (m[0][0], normalized([v[0][0], v[1][0], v[2][0]])),
        (m[1][1], normalized([v[0][1], v[1][1], v[2][1]])),
        (m[2][2], normalized([v[0][2], v[1][2], v[2][2]])),
    ];
    eigs.sort_by(|x, y| y.0.total_cmp(&x.0));
    eigs
}

/// Solve an `n × n` dense system with partial pivoting (`n <= 5`).
/// `mat` is row-major `n * n`; both are consumed.
fn solve_dense(n: usize, mat: &mut [f64], rhs: &mut [f64]) -> bool {
    for col in 0..n {
        let mut piv = col;
        let mut best = mat[col * n + col].abs();
        for r in col + 1..n {
            let v = mat[r * n + col].abs();
            if v > best {
                best = v;
                piv = r;
            }
        }
        if best.partial_cmp(&1e-14) != Some(std::cmp::Ordering::Greater) {
            return false;
        }
        if piv != col {
            for k in 0..n {
                mat.swap(col * n + k, piv * n + k);
            }
            rhs.swap(col, piv);
        }
        let d = mat[col * n + col];
        for r in col + 1..n {
            let f = mat[r * n + col] / d;
            if f == 0.0 {
                continue;
            }
            for k in col..n {
                mat[r * n + k] -= f * mat[col * n + k];
            }
            rhs[r] -= f * rhs[col];
        }
    }
    for r in (0..n).rev() {
        let mut s = rhs[r];
        for k in r + 1..n {
            s -= mat[r * n + k] * rhs[k];
        }
        rhs[r] = s / mat[r * n + r];
    }
    true
}

fn median_of(mut values: Vec<f64>) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    values.sort_by(|a, b| a.total_cmp(b));
    values[values.len() / 2]
}

// ---------------------------------------------------------------------------
// Element types and fit failures
// ---------------------------------------------------------------------------

/// Orthogonal-distance plane: `point` on the plane, unit `normal`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plane {
    pub point: [f64; 3],
    pub normal: [f64; 3],
}

/// Circle in a 2D coordinate frame (mm).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Circle {
    pub center: [f64; 2],
    pub radius_mm: f64,
}

/// Cylinder: any `point` on the axis, unit `axis` direction, `radius_mm`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cylinder {
    pub point: [f64; 3],
    pub axis: [f64; 3],
    pub radius_mm: f64,
}

/// Distinguishable fit failures (AP 0.3).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FitError {
    /// Fewer points than the element needs.
    InsufficientSupport { have: usize, need: usize },
    /// Degenerate input (collinear, coincident, non-invertible).
    Degenerate(&'static str),
    /// The input does not determine a unique answer (e.g. flat patch → axis).
    Ambiguous(&'static str),
    /// Damped Gauss–Newton did not converge.
    NotConverged { iterations: usize },
    /// Less than `coverage_deg` of arc: radius and axis position are guesses.
    ArcTooSmall { coverage_deg: f64 },
    /// RMS residual above the acceptance share of the radius.
    TooNoisy { sigma_mm: f64, radius_mm: f64 },
    /// Radius out of scale with the data (a flat patch fitted as a cylinder).
    OutOfScale { radius_mm: f64 },
    /// Axis-locked fit underdetermined on the used points: the Jacobian of
    /// the remaining free parameters is numerically rank-deficient (matrix
    /// rows 14/15) — e.g. all wall points on a single radial line. Never
    /// sharpen a rank-deficient constraint into an answer.
    Underdetermined {
        free_dof: usize,
        used_points: usize,
        conditioning: f64,
    },
}

impl FitError {
    /// Human-readable reason (logged by the backend).
    pub fn reason(&self) -> String {
        match self {
            Self::InsufficientSupport { have, need } => {
                format!("ungenügende Stützung: {have} Punkte, mindestens {need} nötig")
            }
            Self::Degenerate(w) => format!("entartete Geometrie: {w}"),
            Self::Ambiguous(w) => format!("mehrdeutig: {w}"),
            Self::NotConverged { iterations } => {
                format!("keine Konvergenz nach {iterations} Iterationen")
            }
            Self::ArcTooSmall { coverage_deg } => {
                format!(
                    "zu wenig Bogen ({coverage_deg:.0}°) — Radius und Achslage sind Schätzwerte"
                )
            }
            Self::TooNoisy {
                sigma_mm,
                radius_mm,
            } => {
                format!("zu rau: σ {sigma_mm:.3} mm über 3 % von R{radius_mm:.2} mm")
            }
            Self::OutOfScale { radius_mm } => {
                format!("außerhalb des Maßstabs (R{radius_mm:.1} mm) — eher eine Ebene")
            }
            Self::Underdetermined {
                free_dof,
                used_points,
                conditioning,
            } => {
                format!(
                    "unterbestimmt trotz Constraint: {free_dof} Freiheitsgrade auf \
                     {used_points} Punkten (Kondition {conditioning:.3e})"
                )
            }
        }
    }
}

/// Signed residual summary (mm). `span_mm` is peak-to-peak — a form-deviation
/// indicator, NOT a minimum-zone check; RMS is NOT a diameter uncertainty.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ResidualStats {
    pub rms_mm: f64,
    pub min_mm: f64,
    pub max_mm: f64,
    pub span_mm: f64,
}

fn stats_of_residuals(residuals: &[f64]) -> ResidualStats {
    let mut stats = ResidualStats::default();
    let mut sum_sq = 0.0;
    let mut count = 0usize;
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for &e in residuals {
        if !e.is_finite() {
            continue;
        }
        sum_sq += e * e;
        lo = lo.min(e);
        hi = hi.max(e);
        count += 1;
    }
    if count > 0 {
        stats.rms_mm = (sum_sq / count as f64).sqrt();
        stats.min_mm = lo;
        stats.max_mm = hi;
        stats.span_mm = hi - lo;
    }
    stats
}

// ---------------------------------------------------------------------------
// Plane (orthogonal total least squares)
// ---------------------------------------------------------------------------

/// Fit an orthogonal-distance plane through the selected points.
pub fn fit_plane(points: &[[f64; 3]], idx: &[u32]) -> Result<(Plane, ResidualStats), FitError> {
    plane_impl(points, idx, None)
}

fn checked_weights(points: &[[f64; 3]], idx: &[u32], weights: &[f64]) -> Result<f64, FitError> {
    let mut max: f64 = 0.;
    if weights.len() != points.len() {
        return Err(FitError::Degenerate("weight length"));
    }
    for &i in idx {
        let i = i as usize;
        if i >= points.len()
            || !weights[i].is_finite()
            || weights[i] <= 0.
            || !points[i].iter().all(|v| v.is_finite())
        {
            return Err(FitError::Degenerate("invalid weighted point"));
        }
        max = max.max(weights[i]);
    }
    Ok(max)
}

/// Weighted orthogonal fit. Residual statistics still describe all selected points equally.
pub fn fit_plane_weighted(
    points: &[[f64; 3]],
    idx: &[u32],
    weights: &[f64],
) -> Result<(Plane, ResidualStats), FitError> {
    let max = checked_weights(points, idx, weights)?;
    plane_impl(points, idx, Some((weights, max)))
}

fn plane_impl(
    points: &[[f64; 3]],
    idx: &[u32],
    weights: Option<(&[f64], f64)>,
) -> Result<(Plane, ResidualStats), FitError> {
    if idx.len() < 3 {
        return Err(FitError::InsufficientSupport {
            have: idx.len(),
            need: 3,
        });
    }
    let weight = |i: u32| weights.map_or(1., |(w, max)| w[i as usize] / max);
    let centroid = if weights.is_some() {
        let sum = idx.iter().map(|&i| weight(i)).sum::<f64>();
        std::array::from_fn(|k| {
            idx.iter()
                .map(|&i| points[i as usize][k] * weight(i))
                .sum::<f64>()
                / sum
        })
    } else {
        centroid_of(points, idx)
    };
    let mut cov = [[0.0f64; 3]; 3];
    for &i in idx {
        let d = sub(points[i as usize], centroid);
        for r in 0..3 {
            for c in 0..3 {
                cov[r][c] += weight(i) * d[r] * d[c];
            }
        }
    }
    let eigs = sym_eigen3_desc(cov);
    if eigs[0].0.partial_cmp(&1e-18) != Some(std::cmp::Ordering::Greater) {
        return Err(FitError::Degenerate("Punkte fallen zusammen"));
    }
    if eigs[1].0 <= 1e-9 * eigs[0].0 {
        return Err(FitError::Degenerate("Punkte sind kollinear"));
    }
    let normal = eigs[2].1;
    let residuals: Vec<f64> = idx
        .iter()
        .map(|&i| dot(normal, sub(points[i as usize], centroid)))
        .collect();
    Ok((
        Plane {
            point: centroid,
            normal,
        },
        stats_of_residuals(&residuals),
    ))
}

fn centroid_of(points: &[[f64; 3]], idx: &[u32]) -> [f64; 3] {
    let mut c = [0.0f64; 3];
    for &i in idx {
        let p = points[i as usize];
        c[0] += p[0];
        c[1] += p[1];
        c[2] += p[2];
    }
    let n = idx.len().max(1) as f64;
    [c[0] / n, c[1] / n, c[2] / n]
}

// ---------------------------------------------------------------------------
// 2D circle (used to seed a cylinder across its axis)
// ---------------------------------------------------------------------------

/// Fit a circle to 2D points: algebraic start (linearised circle equation)
/// followed by geometric (orthogonal-distance) Gauss–Newton refinement.
pub fn fit_circle_2d(points: &[[f64; 2]]) -> Result<Circle, FitError> {
    let n = points.len();
    if n < 3 {
        return Err(FitError::InsufficientSupport { have: n, need: 3 });
    }
    // Center coordinates for conditioning.
    let mut mean = [0.0f64; 2];
    for p in points {
        mean[0] += p[0];
        mean[1] += p[1];
    }
    mean[0] /= n as f64;
    mean[1] /= n as f64;

    // Algebraic system: x² + y² = 2·cu·x + 2·cv·y + b, r² = b + cu² + cv².
    let mut ata = [[0.0f64; 3]; 3];
    let mut atb = [0.0f64; 3];
    for p in points {
        let x = p[0] - mean[0];
        let y = p[1] - mean[1];
        let row = [2.0 * x, 2.0 * y, 1.0];
        let rhs = x * x + y * y;
        for r in 0..3 {
            atb[r] += row[r] * rhs;
            for c in 0..3 {
                ata[r][c] += row[r] * row[c];
            }
        }
    }
    let mut mat = vec![
        ata[0][0], ata[0][1], ata[0][2], ata[1][0], ata[1][1], ata[1][2], ata[2][0], ata[2][1],
        ata[2][2],
    ];
    if !solve_dense(3, &mut mat, &mut atb) {
        return Err(FitError::Degenerate("Kreisgleichung singulär (kollinear?)"));
    }
    let cu = atb[0];
    let cv = atb[1];
    let r2 = atb[2] + cu * cu + cv * cv;
    if r2.partial_cmp(&1e-18) != Some(std::cmp::Ordering::Greater) {
        return Err(FitError::Degenerate("Radius Null oder negativ"));
    }
    let mut center = [cu, cv];
    let mut radius = r2.sqrt();

    // Geometric refinement (damped Gauss–Newton on (cu, cv, r)).
    let mut lambda = 1e-6;
    for _ in 0..20 {
        let mut jtj = [0.0f64; 9];
        let mut jte = [0.0f64; 3];
        let mut cost = 0.0;
        for p in points {
            let dx = p[0] - mean[0] - center[0];
            let dy = p[1] - mean[1] - center[1];
            let rho = (dx * dx + dy * dy).sqrt();
            if rho.partial_cmp(&1e-12) != Some(std::cmp::Ordering::Greater) {
                continue;
            }
            let e = rho - radius;
            let row = [dx / rho, dy / rho, -1.0];
            cost += e * e;
            for r in 0..3 {
                jte[r] += row[r] * e;
                for c in 0..3 {
                    jtj[r * 3 + c] += row[r] * row[c];
                }
            }
        }
        if cost <= 1e-24 {
            break;
        }
        let mat = jtj.to_vec();
        let rhs = jte;
        let mut stepped = false;
        for _ in 0..6 {
            let mut d = mat.clone();
            for k in 0..3 {
                d[k * 3 + k] *= 1.0 + lambda;
            }
            let mut step = rhs;
            if solve_dense(3, &mut d, &mut step) && radius - step[2] > 1e-9 {
                let cand = [center[0] + step[0], center[1] + step[1]];
                let cand_r = radius - step[2];
                let mut new_cost = 0.0;
                for p in points {
                    let dx = p[0] - mean[0] - cand[0];
                    let dy = p[1] - mean[1] - cand[1];
                    let e = (dx * dx + dy * dy).sqrt() - cand_r;
                    new_cost += e * e;
                }
                if new_cost <= cost {
                    center = cand;
                    radius = cand_r;
                    lambda = (lambda * 0.3).max(1e-9);
                    stepped = true;
                    break;
                }
            }
            lambda *= 10.0;
        }
        if !stepped {
            break;
        }
    }
    Ok(Circle {
        center: [mean[0] + center[0], mean[1] + center[1]],
        radius_mm: radius,
    })
}

// ---------------------------------------------------------------------------
// Cylinder pieces
// ---------------------------------------------------------------------------

/// Axis direction from surface normals: every cylinder normal is
/// perpendicular to the axis, so the axis is the direction the normals
/// scatter least along. `None` when the patch is too flat to tell the two
/// smallest directions apart (ambiguous, not an error).
pub fn axis_from_normals(normals: &[[f64; 3]], idx: &[u32]) -> Option<[f64; 3]> {
    let mut cov = [[0.0f64; 3]; 3];
    let mut n = 0usize;
    for &i in idx {
        let v = normals.get(i as usize).copied().unwrap_or([0.0; 3]);
        let l = length(v);
        if l.partial_cmp(&1e-9) != Some(std::cmp::Ordering::Greater) {
            continue;
        }
        let u = [v[0] / l, v[1] / l, v[2] / l];
        for r in 0..3 {
            for c in 0..3 {
                cov[r][c] += u[r] * u[c];
            }
        }
        n += 1;
    }
    if n < 3 {
        return None;
    }
    let eigs = sym_eigen3_desc(cov);
    // A patch that curves too little leaves the two smallest directions
    // indistinguishable — the axis would be a coin toss.
    if eigs[1].0.partial_cmp(&(1e-6 * n as f64)) != Some(std::cmp::Ordering::Greater) {
        return None;
    }
    Some(eigs[2].1)
}

/// Signed radial residual of a point (positive outside the surface); NaN on
/// the axis where the radial direction is undefined.
pub fn cylinder_residual(p: [f64; 3], c: &Cylinder) -> f64 {
    let q = sub(p, c.point);
    let t = dot(q, c.axis);
    let w = [
        q[0] - t * c.axis[0],
        q[1] - t * c.axis[1],
        q[2] - t * c.axis[2],
    ];
    let rho = length(w);
    if rho.partial_cmp(&1e-12) != Some(std::cmp::Ordering::Greater) {
        return f64::NAN;
    }
    rho - c.radius_mm
}

/// Seed a cylinder on a fixed axis: project the points into the plane across
/// the axis through their centroid and fit the circle there.
pub fn cylinder_on_axis(
    points: &[[f64; 3]],
    idx: &[u32],
    axis: [f64; 3],
) -> Result<Cylinder, FitError> {
    if idx.len() < 5 {
        return Err(FitError::InsufficientSupport {
            have: idx.len(),
            need: 5,
        });
    }
    let a = normalized(axis);
    let (u, v) = ortho_basis(a);
    let centroid = centroid_of(points, idx);
    let proj: Vec<[f64; 2]> = idx
        .iter()
        .map(|&i| {
            let d = sub(points[i as usize], centroid);
            [dot(d, u), dot(d, v)]
        })
        .collect();
    let circle = fit_circle_2d(&proj)?;
    Ok(Cylinder {
        point: [
            centroid[0] + circle.center[0] * u[0] + circle.center[1] * v[0],
            centroid[1] + circle.center[0] * u[1] + circle.center[1] * v[1],
            centroid[2] + circle.center[0] * u[2] + circle.center[1] * v[2],
        ],
        axis: a,
        radius_mm: circle.radius_mm,
    })
}

/// Convergence bookkeeping of [`refine_cylinder`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RefineInfo {
    pub iterations: usize,
    pub converged: bool,
    pub rms_mm: f64,
}

/// Geometric refinement of a cylinder by damped Gauss–Newton. The axis
/// direction is perturbed inside the plane it is normal to (two angles) so
/// it stays a unit vector without a constraint equation; the axis point
/// slides in the same plane — the degrees of freedom that would just walk
/// along the axis are not in the parametrisation. With `held_radius` the
/// radius stays at that value and only four degrees of freedom move; the
/// caller keeps the free fit as the reference.
pub fn refine_cylinder(
    points: &[[f64; 3]],
    idx: &[u32],
    init: Cylinder,
    max_iterations: usize,
    held_radius: Option<f64>,
) -> Result<(Cylinder, RefineInfo), FitError> {
    refine_impl(points, idx, init, max_iterations, held_radius, None)
}

/// Free radial least squares on unchanged point membership; weights indexed by source point.
pub fn refine_cylinder_weighted(
    points: &[[f64; 3]],
    idx: &[u32],
    init: Cylinder,
    max_iterations: usize,
    weights: &[f64],
) -> Result<(Cylinder, RefineInfo), FitError> {
    let max = checked_weights(points, idx, weights)?;
    refine_impl(
        points,
        idx,
        init,
        max_iterations,
        None,
        Some((weights, max)),
    )
}

fn refine_impl(
    points: &[[f64; 3]],
    idx: &[u32],
    init: Cylinder,
    max_iterations: usize,
    held_radius: Option<f64>,
    weights: Option<(&[f64], f64)>,
) -> Result<(Cylinder, RefineInfo), FitError> {
    let weight = |j: usize| weights.map_or(1., |(w, max)| w[idx[j] as usize] / max);
    let held = held_radius.is_some();
    let need = if held { 5 } else { 6 };
    if idx.len() < need {
        return Err(FitError::InsufficientSupport {
            have: idx.len(),
            need,
        });
    }
    // Locally centred coordinates for conditioning; shift back at the end.
    let centroid = centroid_of(points, idx);
    let pts: Vec<[f64; 3]> = idx
        .iter()
        .map(|&i| sub(points[i as usize], centroid))
        .collect();

    let k = if held { 4 } else { 5 };
    let mut model = Cylinder {
        point: sub(init.point, centroid),
        axis: normalized(init.axis),
        radius_mm: held_radius.unwrap_or(init.radius_mm),
    };
    let rms_of = |m: &Cylinder| -> f64 {
        let mut ss = 0.0;
        let mut n = 0.;
        for (j, &q) in pts.iter().enumerate() {
            let e = cylinder_residual(q, m);
            if e.is_finite() {
                ss += weight(j) * e * e;
                n += weight(j);
            }
        }
        if n == 0. { f64::NAN } else { (ss / n).sqrt() }
    };
    let mut cost = rms_of(&model);
    if !cost.is_finite() {
        return Err(FitError::Degenerate("Startzylinder entartet"));
    }
    let mut lambda = 1e-6;
    let mut iterations = 0usize;
    let mut converged = cost <= 1e-12;

    for _ in 0..max_iterations {
        if converged {
            break;
        }
        iterations += 1;
        let (u, v) = ortho_basis(model.axis);
        let mut jtj = vec![0.0f64; k * k];
        let mut jte = [0.0f64; 5];
        let mut m = 0usize;
        for (j, &q) in pts.iter().enumerate() {
            // Relative to the model's axis point (not the centroid): the
            // derivatives must see the same frame the cost does.
            let dq = sub(q, model.point);
            let t = dot(dq, model.axis);
            let w = [
                dq[0] - t * model.axis[0],
                dq[1] - t * model.axis[1],
                dq[2] - t * model.axis[2],
            ];
            let rho = length(w);
            if rho.partial_cmp(&1e-12) != Some(std::cmp::Ordering::Greater) {
                continue;
            }
            let e = rho - model.radius_mm;
            if !e.is_finite() {
                continue;
            }
            let su = w[0] / rho * u[0] + w[1] / rho * u[1] + w[2] / rho * u[2];
            let sv = w[0] / rho * v[0] + w[1] / rho * v[1] + w[2] / rho * v[2];
            let row = [-su, -sv, -t * su, -t * sv, -1.0];
            for r in 0..k {
                jte[r] += weight(j) * row[r] * e;
                for c in 0..k {
                    jtj[r * k + c] += weight(j) * row[r] * row[c];
                }
            }
            m += 1;
        }
        if m < need {
            return Err(FitError::InsufficientSupport { have: m, need });
        }

        let mut applied = false;
        let mut step_converged = false;
        for _ in 0..12 {
            let mut mat = jtj.clone();
            for a in 0..k {
                mat[a * k + a] *= 1.0 + lambda;
            }
            let mut step = vec![0.0f64; k];
            for a in 0..k {
                step[a] = -jte[a];
            }
            if !solve_dense(k, &mut mat, &mut step) {
                lambda *= 10.0;
                continue;
            }
            let axis = normalized([
                model.axis[0] + step[2] * u[0] + step[3] * v[0],
                model.axis[1] + step[2] * u[1] + step[3] * v[1],
                model.axis[2] + step[2] * u[2] + step[3] * v[2],
            ]);
            let cand = Cylinder {
                point: [
                    model.point[0] + step[0] * u[0] + step[1] * v[0],
                    model.point[1] + step[0] * u[1] + step[1] * v[1],
                    model.point[2] + step[0] * u[2] + step[1] * v[2],
                ],
                axis,
                radius_mm: if k == 5 {
                    model.radius_mm + step[4]
                } else {
                    model.radius_mm
                },
            };
            if cand.radius_mm.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater)
                || !cand.point[0].is_finite()
            {
                lambda *= 10.0;
                continue;
            }
            let cand_cost = rms_of(&cand);
            // Accept a decrease, and also a numerically negligible increase
            // (at the optimum the recomputed cost can wobble by ~1e-16 and
            // would otherwise stall the loop with steps rejected forever).
            let improvement = cost - cand_cost;
            if cand_cost.is_finite() && improvement >= -1e-12 * cost.max(1e-9) {
                step_converged = improvement <= 1e-12 * cost.max(cand.radius_mm);
                model = cand;
                cost = cand_cost;
                lambda = (lambda * 0.3).max(1e-9);
                applied = true;
                break;
            }
            lambda *= 10.0;
        }
        if !applied || step_converged {
            converged = step_converged;
            break;
        }
    }

    Ok((
        Cylinder {
            point: [
                model.point[0] + centroid[0],
                model.point[1] + centroid[1],
                model.point[2] + centroid[2],
            ],
            axis: model.axis,
            radius_mm: model.radius_mm,
        },
        RefineInfo {
            iterations,
            converged,
            rms_mm: cost,
        },
    ))
}

/// Rank-deficiency threshold of an axis-locked fit (matrix rows 14/15): the
/// remaining free parameters count as underdetermined when the smallest
/// eigenvalue of JᵀJ over the used points is at most this fraction of the
/// largest. Deterministic — no randomised step is involved anywhere in the fit.
pub const UNDERDETERMINED_RANK_EPSILON: f64 = 1e-12;

/// Refine a cylinder with a locked axis direction (matrix rows 14/15):
/// perpendicular to a datum plane (pass its normal) or parallel to a
/// reference axis (pass its direction). Only the lateral axis position
/// (2 DOF) and — unless `held_radius` — the radius (1 DOF) are fitted; the
/// direction never moves and is returned sign-aligned with `init.axis`
/// (both signs are legal for the fit; the canonical sign is deterministic
/// for reporting). The free fit over the same `idx` stays the caller's
/// reference — comparisons are made on one shared point set.
///
/// [`FitError::Underdetermined`] fires when the remaining free parameters
/// are numerically rank-deficient on the used points — smallest eigenvalue
/// of JᵀJ at most [`UNDERDETERMINED_RANK_EPSILON`] times the largest (e.g.
/// all wall points on a single radial line). A small arc stays the measure
/// pipeline's `ArcTooSmall` coverage case; a rank-deficient constraint is
/// never sharpened into an answer.
pub fn refine_cylinder_axis_locked(
    points: &[[f64; 3]],
    idx: &[u32],
    axis: [f64; 3],
    init: Cylinder,
    max_iterations: usize,
    held_radius: Option<f64>,
) -> Result<(Cylinder, RefineInfo), FitError> {
    let held = held_radius.is_some();
    let need = if held { 3 } else { 4 };
    if idx.len() < need {
        return Err(FitError::InsufficientSupport {
            have: idx.len(),
            need,
        });
    }
    let mut locked = normalized(axis);
    if !locked[0].is_finite() || !locked[1].is_finite() || !locked[2].is_finite() {
        return Err(FitError::Degenerate("Leerachse als Constraint"));
    }
    let seed_dir = normalized(init.axis);
    if dot(locked, seed_dir) < 0.0 {
        locked = [-locked[0], -locked[1], -locked[2]];
    }
    // Locally centred coordinates for conditioning; shift back at the end.
    let centroid = centroid_of(points, idx);
    let pts: Vec<[f64; 3]> = idx
        .iter()
        .map(|&i| sub(points[i as usize], centroid))
        .collect();

    let k = if held { 2 } else { 3 };
    let mut model = Cylinder {
        point: sub(init.point, centroid),
        axis: locked,
        radius_mm: held_radius.unwrap_or(init.radius_mm),
    };
    let rms_of = |m: &Cylinder| -> f64 {
        let mut ss = 0.0;
        let mut n = 0usize;
        for &q in &pts {
            let e = cylinder_residual(q, m);
            if e.is_finite() {
                ss += e * e;
                n += 1;
            }
        }
        if n == 0 {
            f64::NAN
        } else {
            (ss / n as f64).sqrt()
        }
    };
    let mut cost = rms_of(&model);
    if !cost.is_finite() {
        return Err(FitError::Degenerate("Startzylinder entartet"));
    }
    let mut lambda = 1e-6;
    let mut iterations = 0usize;
    let mut converged = cost <= 1e-12;

    for _ in 0..max_iterations {
        if converged {
            break;
        }
        iterations += 1;
        let (u, v) = ortho_basis(model.axis);
        let mut jtj = vec![0.0f64; k * k];
        let mut jte = [0.0f64; 3];
        let mut m = 0usize;
        for &q in &pts {
            // Relative to the model's axis point (not the centroid): the
            // derivatives must see the same frame the cost does.
            let dq = sub(q, model.point);
            let t = dot(dq, model.axis);
            let w = [
                dq[0] - t * model.axis[0],
                dq[1] - t * model.axis[1],
                dq[2] - t * model.axis[2],
            ];
            let rho = length(w);
            if rho.partial_cmp(&1e-12) != Some(std::cmp::Ordering::Greater) {
                continue;
            }
            let e = rho - model.radius_mm;
            if !e.is_finite() {
                continue;
            }
            let su = w[0] / rho * u[0] + w[1] / rho * u[1] + w[2] / rho * u[2];
            let sv = w[0] / rho * v[0] + w[1] / rho * v[1] + w[2] / rho * v[2];
            let row = [-su, -sv, -1.0];
            for r in 0..k {
                jte[r] += row[r] * e;
                for c in 0..k {
                    jtj[r * k + c] += row[r] * row[c];
                }
            }
            m += 1;
        }
        if m < need {
            return Err(FitError::InsufficientSupport { have: m, need });
        }

        let mut applied = false;
        let mut step_converged = false;
        for _ in 0..12 {
            let mut mat = jtj.clone();
            for a in 0..k {
                mat[a * k + a] *= 1.0 + lambda;
            }
            let mut step = vec![0.0f64; k];
            for a in 0..k {
                step[a] = -jte[a];
            }
            if !solve_dense(k, &mut mat, &mut step) {
                lambda *= 10.0;
                continue;
            }
            let cand = Cylinder {
                point: [
                    model.point[0] + step[0] * u[0] + step[1] * v[0],
                    model.point[1] + step[0] * u[1] + step[1] * v[1],
                    model.point[2] + step[0] * u[2] + step[1] * v[2],
                ],
                axis: locked,
                radius_mm: if k == 3 {
                    model.radius_mm + step[2]
                } else {
                    model.radius_mm
                },
            };
            if cand.radius_mm.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater)
                || !cand.point[0].is_finite()
            {
                lambda *= 10.0;
                continue;
            }
            let cand_cost = rms_of(&cand);
            // Same acceptance slack as the free fit: at the optimum the
            // recomputed cost wobbles by ~1e-16 and a strict decrease would
            // reject every step forever.
            let improvement = cost - cand_cost;
            if cand_cost.is_finite() && improvement >= -1e-12 * cost.max(1e-9) {
                step_converged = improvement <= 1e-12 * cost.max(cand.radius_mm);
                model = cand;
                cost = cand_cost;
                lambda = (lambda * 0.3).max(1e-9);
                applied = true;
                break;
            }
            lambda *= 10.0;
        }
        if !applied || step_converged {
            converged = step_converged;
            break;
        }
    }

    // Rank check on the delivered model's used set: the remaining free
    // parameters must be identifiable from the data (matrix rows 14/15).
    {
        let (u, v) = ortho_basis(model.axis);
        let mut jtj = [[0.0f64; 3]; 3];
        let mut m = 0usize;
        for &q in &pts {
            let dq = sub(q, model.point);
            let t = dot(dq, model.axis);
            let w = [
                dq[0] - t * model.axis[0],
                dq[1] - t * model.axis[1],
                dq[2] - t * model.axis[2],
            ];
            let rho = length(w);
            if rho.partial_cmp(&1e-12) != Some(std::cmp::Ordering::Greater) {
                continue;
            }
            let e = rho - model.radius_mm;
            if !e.is_finite() {
                continue;
            }
            let su = w[0] / rho * u[0] + w[1] / rho * u[1] + w[2] / rho * u[2];
            let sv = w[0] / rho * v[0] + w[1] / rho * v[1] + w[2] / rho * v[2];
            let row = [-su, -sv, -1.0];
            for r in 0..k {
                for c in 0..k {
                    jtj[r][c] += row[r] * row[c];
                }
            }
            m += 1;
        }
        let (lambda_max, lambda_min) = if k == 3 {
            let eigs = sym_eigen3_desc(jtj);
            (eigs[0].0, eigs[2].0)
        } else {
            // Held radius: eigenvalues of the 2×2 lateral block.
            let (a, b, d) = (jtj[0][0], jtj[0][1], jtj[1][1]);
            let disc = ((a - d) * (a - d) + 4.0 * b * b).max(0.0).sqrt();
            (0.5 * (a + d + disc), 0.5 * (a + d - disc))
        };
        if !(lambda_max > 0.0) || lambda_min <= UNDERDETERMINED_RANK_EPSILON * lambda_max {
            let conditioning = if lambda_min > 0.0 {
                lambda_max / lambda_min
            } else {
                f64::INFINITY
            };
            return Err(FitError::Underdetermined {
                free_dof: k,
                used_points: m,
                conditioning,
            });
        }
    }

    Ok((
        Cylinder {
            point: [
                model.point[0] + centroid[0],
                model.point[1] + centroid[1],
                model.point[2] + centroid[2],
            ],
            axis: locked,
            radius_mm: model.radius_mm,
        },
        RefineInfo {
            iterations,
            converged,
            rms_mm: cost,
        },
    ))
}

/// Angular coverage of the used points around the axis, in degrees (5° bins).
/// Under ~25° of arc the circle through the points is barely curved and the
/// radius/axis position are guesses.
pub fn angular_coverage_deg(points: &[[f64; 3]], idx: &[u32], c: &Cylinder) -> f64 {
    const BINS: usize = 72;
    let mut seen = [false; BINS];
    let (u, v) = ortho_basis(c.axis);
    let mut filled = 0usize;
    for &i in idx {
        let d = sub(points[i as usize], c.point);
        let pu = dot(d, u);
        let pv = dot(d, v);
        if pu * pu + pv * pv < 1e-18 {
            continue;
        }
        let phi = pv.atan2(pu);
        let bin = (((phi + std::f64::consts::TAU) % std::f64::consts::TAU) / std::f64::consts::TAU
            * BINS as f64) as usize;
        let bin = bin.min(BINS - 1);
        if !seen[bin] {
            seen[bin] = true;
            filled += 1;
        }
    }
    filled as f64 * (360.0 / BINS as f64)
}

/// Axial extents `[t_min, t_max]` of the selected points along the cylinder axis.
pub fn axial_extents(points: &[[f64; 3]], idx: &[u32], c: &Cylinder) -> [f64; 2] {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for &i in idx {
        let t = dot(sub(points[i as usize], c.point), c.axis);
        lo = lo.min(t);
        hi = hi.max(t);
    }
    if !lo.is_finite() {
        [0.0, 0.0]
    } else {
        [lo, hi]
    }
}

/// Result of an iteratively sigma-clipped cylinder fit.
#[derive(Debug, Clone)]
pub struct ClippedFit {
    pub cylinder: Cylinder,
    /// Indices kept by the clipping (subset of the input `indices`).
    pub used: Vec<u32>,
    /// Input indices dropped by the clipping (sorted).
    pub excluded: Vec<u32>,
    /// Stats over the used points only.
    pub stats: ResidualStats,
    /// Clipping rounds actually run.
    pub rounds: usize,
    /// Whether clipping aborted at the minimum support (last good kept).
    pub aborted_at_min_support: bool,
    pub refine: RefineInfo,
}

/// Gaussian best fit with iterative sigma clipping: fit, discard residuals
/// beyond `sigma_factor * sigma`, refit, until the set is stable. Clipping
/// aborts at `min_support` and keeps the last good round. `k <= 0` uses all
/// points (free reference fit).
pub fn clipped_cylinder_fit(
    points: &[[f64; 3]],
    indices: &[u32],
    init: Cylinder,
    sigma_factor: f64,
    min_support: usize,
    held_radius: Option<f64>,
) -> Result<ClippedFit, FitError> {
    let mut used = indices.to_vec();
    let mut best: Option<ClippedFit> = None;
    for round in 0..12 {
        let (cyl, refine) = refine_cylinder(points, &used, init, 60, held_radius)?;
        let residuals: Vec<f64> = used
            .iter()
            .map(|&i| cylinder_residual(points[i as usize], &cyl))
            .collect();
        let stats = stats_of_residuals(&residuals);
        best = Some(ClippedFit {
            cylinder: cyl,
            used: used.clone(),
            excluded: Vec::new(),
            stats,
            rounds: round + 1,
            aborted_at_min_support: false,
            refine,
        });
        if sigma_factor <= 0.0 || stats.rms_mm < 1e-9 {
            break;
        }
        let thr = sigma_factor * stats.rms_mm;
        let kept: Vec<u32> = used
            .iter()
            .enumerate()
            .filter(|(i, _)| residuals[*i].abs() <= thr)
            .map(|(_, &v)| v)
            .collect();
        if kept.len() == used.len() {
            break;
        }
        if kept.len() < min_support {
            if let Some(b) = &mut best {
                b.aborted_at_min_support = true;
            }
            break;
        }
        used = kept;
    }
    let mut fit = best.ok_or(FitError::Degenerate("keine Fit-Runde erfolgreich"))?;
    let used_set: std::collections::HashSet<u32> = fit.used.iter().copied().collect();
    fit.excluded = indices
        .iter()
        .copied()
        .filter(|i| !used_set.contains(i))
        .collect();
    Ok(fit)
}

// ---------------------------------------------------------------------------
// Neighborhoods (point clouds have no mesh topology)
// ---------------------------------------------------------------------------

/// Uniform spatial grid over a point set for radius queries.
struct UniformGrid {
    cell: f64,
    map: HashMap<(i32, i32, i32), Vec<u32>>,
}

impl UniformGrid {
    fn new(points: &[[f64; 3]], cell: f64) -> Self {
        let mut map: HashMap<(i32, i32, i32), Vec<u32>> = HashMap::new();
        for (i, p) in points.iter().enumerate() {
            let key = (
                (p[0] / cell).floor() as i32,
                (p[1] / cell).floor() as i32,
                (p[2] / cell).floor() as i32,
            );
            map.entry(key).or_default().push(i as u32);
        }
        Self { cell, map }
    }

    /// Call `f` for every point within `radius` of `p` (mm, Euclidean).
    fn for_each_within(
        &self,
        points: &[[f64; 3]],
        p: [f64; 3],
        radius: f64,
        f: &mut impl FnMut(u32),
    ) {
        let span = ((radius / self.cell).ceil() as i32).max(1);
        let base = (
            (p[0] / self.cell).floor() as i32,
            (p[1] / self.cell).floor() as i32,
            (p[2] / self.cell).floor() as i32,
        );
        let r2 = radius * radius;
        for dx in -span..=span {
            for dy in -span..=span {
                for dz in -span..=span {
                    if let Some(bucket) = self.map.get(&(base.0 + dx, base.1 + dy, base.2 + dz)) {
                        for &i in bucket {
                            let q = points[i as usize];
                            let d = [q[0] - p[0], q[1] - p[1], q[2] - p[2]];
                            if dot(d, d) <= r2 {
                                f(i);
                            }
                        }
                    }
                }
            }
        }
    }
}

/// Neighborhood structure for a point cloud: a uniform grid, the robust
/// local point spacing `d` (AP 1.2, median nearest-neighbour distance) and
/// an anisotropy-safe BFS link radius (median distance to the 6th nearest
/// neighbour, so a wall sampled densely along its axis but coarsely around
/// it still links angularly).
pub struct Neighborhoods {
    grid: UniformGrid,
    /// Median nearest-neighbour distance (mm); 0 when undeterminable.
    pub spacing_mm: f64,
    /// BFS link radius (mm): connects neighbours on the same surface even
    /// under anisotropic sampling.
    pub link_mm: f64,
}

impl Neighborhoods {
    pub fn build(points: &[[f64; 3]]) -> Self {
        let spacing = estimate_spacing(points);
        let link = estimate_link_radius(points, spacing);
        Self {
            grid: UniformGrid::new(points, link.max(1e-3)),
            spacing_mm: spacing,
            link_mm: link,
        }
    }

    /// All points within `radius` of `p` (including `p` itself if present).
    pub fn for_each_within(
        &self,
        points: &[[f64; 3]],
        p: [f64; 3],
        radius: f64,
        f: &mut impl FnMut(u32),
    ) {
        self.grid.for_each_within(points, p, radius, f);
    }
}

/// Robust local point spacing: median nearest-neighbour distance over a
/// deterministic subsample, with adaptive search cells. 0 when not determinable.
pub fn estimate_spacing(points: &[[f64; 3]]) -> f64 {
    let n = points.len();
    if n < 2 {
        return 0.0;
    }
    let mut mn = [f64::INFINITY; 3];
    let mut mx = [f64::NEG_INFINITY; 3];
    for p in points {
        for k in 0..3 {
            mn[k] = mn[k].min(p[k]);
            mx[k] = mx[k].max(p[k]);
        }
    }
    let diag = length([mx[0] - mn[0], mx[1] - mn[1], mx[2] - mn[2]]);
    if diag.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
        return 0.0;
    }
    let stride = (n / 4096).max(1);
    let mut cell = (diag / 1024.0).max(1e-4);
    for _ in 0..12 {
        let grid = UniformGrid::new(points, cell);
        let mut found: Vec<f64> = Vec::new();
        let mut samples = 0usize;
        let mut s = 0usize;
        while s < n {
            let p = points[s];
            samples += 1;
            let mut best = f64::INFINITY;
            grid.for_each_within(points, p, cell * 2.5, &mut |i| {
                if i as usize == s {
                    return;
                }
                let d = length(sub(points[i as usize], p));
                if d > 1e-12 && d < best {
                    best = d;
                }
            });
            if best.is_finite() {
                found.push(best);
            }
            s += stride;
        }
        if found.len() >= samples.max(2) / 2 && !found.is_empty() {
            return median_of(found);
        }
        cell *= 2.0;
    }
    diag / 1024.0
}

/// Anisotropy-safe BFS link radius: median distance to the 6th nearest
/// neighbour over a deterministic subsample. A wall scanned densely along
/// its axis but coarsely around it has a tiny nearest-neighbour spacing
/// while its angular pitch is much larger — linking at `k * spacing` would
/// strand the region on a single axial column.
pub fn estimate_link_radius(points: &[[f64; 3]], spacing_hint: f64) -> f64 {
    let n = points.len();
    if n < 8 {
        return (spacing_hint * 3.0).max(1e-3);
    }
    let stride = (n / 2048).max(1);
    let mut cell = (spacing_hint * 3.0).max(1e-3);
    for _ in 0..12 {
        let grid = UniformGrid::new(points, cell);
        let mut found: Vec<f64> = Vec::new();
        let mut samples = 0usize;
        let mut s = 0usize;
        while s < n {
            let p = points[s];
            samples += 1;
            let mut dists: Vec<f64> = Vec::new();
            grid.for_each_within(points, p, cell * 2.5, &mut |i| {
                if i as usize == s {
                    return;
                }
                let d = length(sub(points[i as usize], p));
                if d > 1e-12 {
                    dists.push(d);
                }
            });
            if dists.len() >= 6 {
                dists.sort_by(|a, b| a.partial_cmp(b).unwrap());
                found.push(dists[5]);
            }
            s += stride;
        }
        if found.len() >= samples.max(2) / 2 && !found.is_empty() {
            return 1.5 * median_of(found);
        }
        cell *= 2.0;
    }
    (spacing_hint * 3.0).max(1e-3)
}

// ---------------------------------------------------------------------------
// Region growing (model-guided, point-cloud variant)
// ---------------------------------------------------------------------------

/// Tuning of [`grow_cylinder_region`]. Defaults follow the reference matrix.
#[derive(Debug, Clone, Copy)]
pub struct GrowParams {
    /// Multiplier on the estimated anisotropy-safe link radius.
    pub neighbor_factor: f64,
    /// Smallest |cos| between a point normal and the model's radial
    /// direction that still counts as the same surface (stops at edges).
    pub normal_cos_min: f64,
    /// Acceptance band = max(band_sigma_factor * sigma, band_radius_factor * r).
    pub band_sigma_factor: f64,
    pub band_radius_factor: f64,
    pub max_rounds: usize,
    pub min_region: usize,
    /// Per-round solve subsample cap; the region itself stays complete.
    pub fit_subsample: usize,
    /// Peel at most this many rim rings of edge rounding.
    pub max_peel_rings: usize,
}

impl Default for GrowParams {
    fn default() -> Self {
        Self {
            neighbor_factor: 1.0,
            normal_cos_min: (32.0f64).to_radians().cos(),
            band_sigma_factor: 3.5,
            band_radius_factor: 0.004,
            max_rounds: 30,
            min_region: 60,
            fit_subsample: 60_000,
            max_peel_rings: 6,
        }
    }
}

/// A grown region with its refit model.
#[derive(Debug, Clone)]
pub struct GrownRegion {
    pub indices: Vec<u32>,
    pub cylinder: Cylinder,
    pub sigma_mm: f64,
}

/// Grow the cylindrical surface around the seed. Membership needs BOTH a
/// distance inside the current noise band AND a normal that agrees with the
/// model's radial direction — the normal test is what stops the region at an
/// edge instead of leaking onto the neighbouring face. The model is refit
/// every round; growth is capped at 3× the previous region size so a bad
/// early model cannot flood the whole cloud. Rim rings of edge rounding are
/// peeled afterwards (never below half the region).
pub fn grow_cylinder_region(
    points: &[[f64; 3]],
    normals: &[[f64; 3]],
    seed: u32,
    init: Cylinder,
    init_sigma: f64,
    neigh: &Neighborhoods,
    params: &GrowParams,
) -> Result<GrownRegion, FitError> {
    let link = (params.neighbor_factor * neigh.link_mm).max(1e-3);
    // Signed normal convention taken from the seed: a bore wall's normals
    // point toward its axis (signed cos < 0), a shaft's away from it (> 0).
    // Opposite walls of a narrow gap carry the opposite sign and must not
    // join the region even when the distance band alone would let them.
    let seed_q = sub(points[seed as usize], init.point);
    let seed_t = dot(seed_q, init.axis);
    let seed_w = [
        seed_q[0] - seed_t * init.axis[0],
        seed_q[1] - seed_t * init.axis[1],
        seed_q[2] - seed_t * init.axis[2],
    ];
    let seed_n = normals.get(seed as usize).copied().unwrap_or([0.0; 3]);
    let seed_radial = length(seed_w);
    let seed_nl = length(seed_n);
    let side: f64 = if seed_radial > 1e-9 && seed_nl > 1e-9 {
        let d = dot(seed_n, seed_w) / (seed_nl * seed_radial);
        if d.abs() >= 0.2 { d.signum() } else { 0.0 }
    } else {
        0.0
    };
    let mut model = init;
    let mut sigma = init_sigma.max(1e-6);
    let mut prev = 50usize;
    let mut last_region: Vec<u32> = Vec::new();
    let mut last_hit_cap = true;

    for round in 0..params.max_rounds {
        let band =
            (params.band_sigma_factor * sigma).max(params.band_radius_factor * model.radius_mm);
        let cap = (prev * 3).max(6000);
        let mut stamp = vec![false; points.len()];
        let mut queue: Vec<u32> = Vec::new();
        stamp[seed as usize] = true;
        queue.push(seed);
        let mut head = 0usize;
        let mut hit_cap = false;
        while head < queue.len() {
            let v = queue[head];
            head += 1;
            let pv = points[v as usize];
            let mut stop = false;
            neigh.for_each_within(points, pv, link, &mut |nb| {
                if stop || stamp[nb as usize] {
                    return;
                }
                let p = points[nb as usize];
                let e = cylinder_residual(p, &model);
                if !e.is_finite() || e.abs() > band {
                    return;
                }
                // Normal test: the vertex normal must be radial.
                let q = sub(p, model.point);
                let t = dot(q, model.axis);
                let w = [
                    q[0] - t * model.axis[0],
                    q[1] - t * model.axis[1],
                    q[2] - t * model.axis[2],
                ];
                let rho = length(w);
                if rho.partial_cmp(&1e-12) != Some(std::cmp::Ordering::Greater) {
                    return;
                }
                let nrm = normals.get(nb as usize).copied().unwrap_or([0.0; 3]);
                let nl = length(nrm);
                if nl.partial_cmp(&1e-9) != Some(std::cmp::Ordering::Greater) {
                    return;
                }
                let cos = dot(nrm, w) / (nl * rho);
                let aligned = if side == 0.0 { cos.abs() } else { side * cos };
                if aligned < params.normal_cos_min {
                    return;
                }
                stamp[nb as usize] = true;
                queue.push(nb);
                if queue.len() >= cap {
                    hit_cap = true;
                    stop = true;
                }
            });
            if stop {
                break;
            }
        }
        if queue.len() < 10 {
            return Err(FitError::InsufficientSupport {
                have: queue.len(),
                need: 10,
            });
        }

        // Per-round refit (subsampled solve, complete region kept).
        let fit_idx: Vec<u32> = if queue.len() > params.fit_subsample {
            let stride = queue.len() as f64 / params.fit_subsample as f64;
            (0..params.fit_subsample)
                .map(|i| queue[(i as f64 * stride) as usize])
                .collect()
        } else {
            queue.clone()
        };
        match clipped_cylinder_fit(points, &fit_idx, model, 3.0, 30, None) {
            Ok(fit) => {
                model = fit.cylinder;
                sigma = fit.stats.rms_mm.max(1e-6);
            }
            Err(_) => return Err(FitError::NotConverged { iterations: round }),
        }

        let growth = queue.len().abs_diff(prev);
        prev = queue.len();
        last_region = queue;
        last_hit_cap = hit_cap;
        if !hit_cap && round >= 3 && growth <= (3usize).max((0.002 * prev as f64) as usize) {
            break;
        }
    }
    if last_region.is_empty() {
        return Err(FitError::InsufficientSupport {
            have: 0,
            need: params.min_region,
        });
    }
    if last_region.len() < params.min_region {
        return Err(FitError::InsufficientSupport {
            have: last_region.len(),
            need: params.min_region,
        });
    }

    // Peel rim rings of edge rounding: their normals turn away from the
    // model far more than the surface noise does. A capped region stops
    // mid-surface; its rim is the BFS front, not an edge — nothing to peel.
    if !last_hit_cap {
        peel_rounded_rim(points, normals, &mut last_region, &model, link, params);
    }

    Ok(GrownRegion {
        indices: last_region,
        cylinder: model,
        sigma_mm: sigma,
    })
}

/// Ring-by-ring rim peel while the frontier's median tilt exceeds twice the
/// region's median tilt (plus an absolute floor); at most `max_peel_rings`
/// rings and never below half the region.
fn peel_rounded_rim(
    points: &[[f64; 3]],
    normals: &[[f64; 3]],
    region: &mut Vec<u32>,
    model: &Cylinder,
    link: f64,
    params: &GrowParams,
) {
    let neigh = UniformGrid::new(points, link);
    let member: std::collections::HashSet<u32> = region.iter().copied().collect();

    let tilt_of = |i: u32| -> Option<f64> {
        let nrm = normals.get(i as usize).copied().unwrap_or([0.0; 3]);
        let nl = length(nrm);
        if nl.partial_cmp(&1e-9) != Some(std::cmp::Ordering::Greater) {
            return None;
        }
        let q = sub(points[i as usize], model.point);
        let t = dot(q, model.axis);
        let w = [
            q[0] - t * model.axis[0],
            q[1] - t * model.axis[1],
            q[2] - t * model.axis[2],
        ];
        let rho = length(w);
        if rho.partial_cmp(&1e-12) != Some(std::cmp::Ordering::Greater) {
            return None;
        }
        let cos = (dot(nrm, w) / (nl * rho)).abs().min(1.0);
        Some(cos.acos())
    };

    let interior_tilts: Vec<f64> = region.iter().filter_map(|&i| tilt_of(i)).collect();
    let noise_tilt = median_of(interior_tilts);
    let limit = (2.0 * noise_tilt).max(noise_tilt + (0.5f64).to_radians());

    let is_member = |i: u32| member.contains(&i);
    let mut ring: Vec<u32> = region
        .iter()
        .copied()
        .filter(|&v| {
            let pv = points[v as usize];
            let mut frontier = false;
            neigh.for_each_within(points, pv, link, &mut |nb| {
                if !is_member(nb) {
                    frontier = true;
                }
            });
            frontier
        })
        .collect();

    let mut remaining = region.len();
    let keep_at_least = (params.min_region).max(region.len() / 2);
    let mut current: Vec<u32> = region.clone();
    for _ in 0..params.max_peel_rings {
        if ring.is_empty() || remaining - ring.len() < keep_at_least {
            break;
        }
        let ring_tilts: Vec<f64> = ring.iter().filter_map(|&i| tilt_of(i)).collect();
        if ring_tilts.is_empty() || median_of(ring_tilts) <= limit {
            break;
        }
        let dropped: std::collections::HashSet<u32> = ring.iter().copied().collect();
        current.retain(|v| !dropped.contains(v));
        remaining = current.len();
        // Next ring: members adjacent to the removed points.
        let now: std::collections::HashSet<u32> = current.iter().copied().collect();
        ring = current
            .iter()
            .copied()
            .filter(|&v| {
                let pv = points[v as usize];
                let mut frontier = false;
                neigh.for_each_within(points, pv, link, &mut |nb| {
                    if !now.contains(&nb) {
                        frontier = true;
                    }
                });
                frontier
            })
            .collect();
    }
    *region = current;
}

// ---------------------------------------------------------------------------
// Measurement pipelines (click and selection share the same core)
// ---------------------------------------------------------------------------

/// Options of a cylinder measurement.
#[derive(Debug, Clone, Copy)]
pub struct MeasureOptions {
    /// Sigma-exclusion factor of the final fit (0 = use all points).
    pub sigma_factor: f64,
    /// Hold the radius at this value (known bore); only axis and position move.
    pub held_radius_mm: Option<f64>,
    /// Axial evaluation window `[inset_lo, inset_hi]` in mm from the region's
    /// two axial ends (excludes e.g. chamfer, counterbore, bottom).
    pub window_inset_mm: Option<[f64; 2]>,
    /// Minimum points a windowed/clipped fit must keep.
    pub min_support: usize,
}

impl Default for MeasureOptions {
    fn default() -> Self {
        Self {
            sigma_factor: 3.0,
            held_radius_mm: None,
            window_inset_mm: None,
            min_support: 30,
        }
    }
}

/// Lock only direction after the free window and clipping. Do not select again.
pub fn lock_measurement_axis(points: &[[f64; 3]], m: &mut CylinderMeasurement,
    axis: [f64; 3], held: Option<f64>) -> Result<(), FitError> {
    if m.used.iter().chain(&m.region).any(|&i| i as usize >= points.len())
        || held.is_some_and(|r| !r.is_finite() || r <= 0.)
        || !length(axis).is_finite() || length(axis) < 1e-12 {
        return Err(FitError::Degenerate("Ungültiger Achsbezug"));
    }
    let (c, info) = refine_cylinder_axis_locked(points, &m.used, axis, m.cylinder, 64, held)?;
    if !info.converged { return Err(FitError::NotConverged { iterations: info.iterations }); }
    let residuals: Vec<_> = m.used.iter().map(|&i| cylinder_residual(points[i as usize], &c)).collect();
    let stats = stats_of_residuals(&residuals);
    if !stats.rms_mm.is_finite() || !c.radius_mm.is_finite() || c.radius_mm <= 0. {
        return Err(FitError::Degenerate("Ungültiger Achsfit"));
    }
    let [lo, hi] = axial_extents(points, &m.region, &c);
    let [a, b] = axial_extents(points, &m.used, &c);
    m.center_mm = std::array::from_fn(|i| c.point[i] + 0.5 * (lo + hi) * c.axis[i]);
    m.length_mm = hi - lo;
    m.support_mm = b - a;
    m.coverage_deg = angular_coverage_deg(points, &m.used, &c);
    m.free_radius_mm = held.map(|_| m.cylinder.radius_mm);
    m.held_radius_mm = held;
    m.cylinder = c;
    m.sigma_mm = stats.rms_mm;
    m.stats = stats;
    m.refine_converged = info.converged;
    Ok(())
}

/// A finished cylinder measurement: the free/held Gauß element, its support
/// and its residual figures. The span is NOT a minimum-zone check; RMS is
/// NOT a diameter uncertainty; a Gauß diameter is not a guaranteed fit
/// diameter.
#[derive(Debug, Clone)]
pub struct CylinderMeasurement {
    pub cylinder: Cylinder,
    /// Midpoint of the axial extents of the region (mm).
    pub center_mm: [f64; 3],
    /// Axial support length of the whole region (mm).
    pub length_mm: f64,
    /// Axial span of actually used samples, not bore depth.
    pub support_mm: f64,
    pub sigma_mm: f64,
    pub stats: ResidualStats,
    pub coverage_deg: f64,
    /// Indices the final fit used (subset of `region`).
    pub used: Vec<u32>,
    /// Region indices excluded by sigma clipping.
    pub excluded: Vec<u32>,
    /// The whole grown/selected region.
    pub region: Vec<u32>,
    pub held_radius_mm: Option<f64>,
    /// With a held radius: the radius the same points give when free.
    pub free_radius_mm: Option<f64>,
    pub window_applied: bool,
    pub refine_converged: bool,
    /// Geometric determinacy of the final fit (AP 1b: uncertainty in
    /// addition to RMS and convergence — a short axial window cannot pin
    /// the axis, and that must be said instead of sharpened).
    pub uncertainty: FitUncertainty,
}

/// Geometric determinacy and 1-sigma parameter uncertainty of a cylinder
/// fit, from the normal-equation covariance `(JᵀJ)⁻¹·σ²` over the used
/// points. These are development-time figures derived from the residual
/// scatter and the support geometry, NOT calibrated probabilities; a
/// poorly determined fit is reported as such, never silently sharpened.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FitUncertainty {
    /// 1-sigma uncertainty of the axis direction (deg). Dominated by the
    /// axial support length: a short evaluation window leaves the tilt
    /// weakly determined.
    pub axis_deg: f64,
    /// 1-sigma uncertainty of the radius (mm); 0 when the radius is held.
    pub radius_mm: f64,
    /// 1-sigma uncertainty of the axis position across the axis (mm).
    pub position_mm: f64,
    /// Condition of the 5×5 (held: 4×4) normal matrix — numerical
    /// determinacy of the least-squares system.
    pub condition: f64,
    /// Conservative determinacy verdict (axis > 1°, free radius > 5 % of R,
    /// or condition > 1e8). False says nothing about correctness; true says
    /// the figures deserve caution.
    pub poorly_determined: bool,
}

/// Covariance-based uncertainty of a fitted cylinder over the selected
/// points. `None` when the normal matrix cannot be inverted (degenerate
/// support — itself a determinacy statement).
pub fn cylinder_fit_uncertainty(
    points: &[[f64; 3]],
    idx: &[u32],
    c: &Cylinder,
    residual_rms_mm: f64,
    held_radius: Option<f64>,
) -> Option<FitUncertainty> {
    let k = if held_radius.is_some() { 4 } else { 5 };
    if idx.len() < k + 1 {
        return None;
    }
    let (u, v) = ortho_basis(c.axis);
    let mut jtj = vec![0.0f64; k * k];
    let mut m = 0usize;
    for &i in idx {
        let q = sub(points[i as usize], c.point);
        let t = dot(q, c.axis);
        let w = [
            q[0] - t * c.axis[0],
            q[1] - t * c.axis[1],
            q[2] - t * c.axis[2],
        ];
        let rho = length(w);
        if rho.partial_cmp(&1e-12) != Some(std::cmp::Ordering::Greater) {
            continue;
        }
        let su = w[0] / rho * u[0] + w[1] / rho * u[1] + w[2] / rho * u[2];
        let sv = w[0] / rho * v[0] + w[1] / rho * v[1] + w[2] / rho * v[2];
        let row = [-su, -sv, -t * su, -t * sv, -1.0];
        for r in 0..k {
            for cc in 0..k {
                jtj[r * k + cc] += row[r] * row[cc];
            }
        }
        m += 1;
    }
    if m < k + 1 {
        return None;
    }
    // Column-wise inverse of the normal matrix.
    let mut cov = vec![0.0f64; k * k];
    for col in 0..k {
        let mut mat = jtj.clone();
        let mut rhs = vec![0.0f64; k];
        rhs[col] = 1.0;
        if !solve_dense(k, &mut mat, &mut rhs) {
            return None;
        }
        for r in 0..k {
            cov[r * k + col] = rhs[r];
        }
    }
    let sigma2 = residual_rms_mm * residual_rms_mm;
    let axis_var = sigma2 * (cov[2 * k + 2] + cov[3 * k + 3]);
    let position_var = sigma2 * (cov[0] + cov[k + 1]);
    let radius_var = if k == 5 { sigma2 * cov[4 * k + 4] } else { 0.0 };

    // Infinity-norm condition of E = D⁻¹(JᵀJ)D⁻¹. Equilibrate position
    // and tilt columns without changing the physical covariance. E⁻¹ = D cov D.
    let mut norm = 0.0_f64;
    let mut inverse_norm = 0.0_f64;
    for i in 0..k {
        let mut row = 0.0;
        let mut inverse_row = 0.0;
        for j in 0..k {
            let scale = jtj[i * k + i].sqrt() * jtj[j * k + j].sqrt();
            row += jtj[i * k + j].abs() / scale;
            inverse_row += cov[i * k + j].abs() * scale;
        }
        norm = norm.max(row);
        inverse_norm = inverse_norm.max(inverse_row);
    }
    let condition = norm * inverse_norm;
    if !condition.is_finite()
        || [axis_var, position_var, radius_var]
            .iter()
            .any(|v| !v.is_finite() || *v < 0.0)
    {
        return None;
    }

    let axis_deg = axis_var.max(0.0).sqrt().to_degrees();
    let radius_unc = radius_var.max(0.0).sqrt();
    let poorly_determined = axis_deg > 1.0
        || radius_unc > 0.05 * c.radius_mm
        || condition.partial_cmp(&1e8) != Some(std::cmp::Ordering::Less);
    Some(FitUncertainty {
        axis_deg,
        radius_mm: radius_unc,
        position_mm: position_var.max(0.0).sqrt(),
        condition,
        poorly_determined,
    })
}

/// Robust inlier split by median absolute residual (LMedS scale
/// `1.4826 · median |e|`): a first cut that ignores gross stray points
/// before any RMS-based band is formed.
fn lmeds_inliers(residuals: &[f64], current: &[u32], factor: f64) -> (Vec<u32>, f64) {
    let abs_sorted: Vec<f64> = residuals
        .iter()
        .filter(|e| e.is_finite())
        .map(|e| e.abs())
        .collect();
    let sigma = 1.4826 * median_of(abs_sorted);
    let thr = factor * sigma.max(1e-4);
    let inliers: Vec<u32> = residuals
        .iter()
        .zip(current)
        .filter(|(e, _)| e.is_finite() && e.abs() <= thr)
        .map(|(_, &v)| v)
        .collect();
    (inliers, sigma)
}

/// Robust start estimate around a seed: patches of growing size, collected
/// with a normal-continuity gate (the patch stays on the clicked surface and
/// does not cross onto an opposite wall), axis from the patch normals, circle
/// seed across the axis, and an LMedS inlier loop against stray points.
/// Radius plausibility is checked against the data extent.
fn seed_cylinder(
    points: &[[f64; 3]],
    normals: &[[f64; 3]],
    seed: u32,
    neigh: &Neighborhoods,
) -> Result<(Cylinder, f64, Vec<u32>), FitError> {
    let link = neigh.link_mm.max(1e-3);
    let diag = bounding_diag(points);
    let normal_gate = (35.0f64).to_radians().cos();
    for limit in [2000usize, 8000, 32000] {
        // Patch BFS around the seed; a neighbor joins only when its normal
        // agrees with the current point's (plain surface walk without a
        // model, but not across a crease or onto an opposite wall).
        let mut stamp = vec![false; points.len()];
        let mut queue: Vec<u32> = Vec::new();
        stamp[seed as usize] = true;
        queue.push(seed);
        let mut head = 0usize;
        while head < queue.len() && queue.len() < limit {
            let v = queue[head];
            head += 1;
            let pv = points[v as usize];
            let nv = normals.get(v as usize).copied().unwrap_or([0.0; 3]);
            let nv_ok = length(nv) > 1e-9;
            neigh.for_each_within(points, pv, link, &mut |nb| {
                if queue.len() >= limit || stamp[nb as usize] {
                    return;
                }
                if nv_ok {
                    let nn = normals.get(nb as usize).copied().unwrap_or([0.0; 3]);
                    if length(nn) > 1e-9 && dot(nv, nn) / (length(nv) * length(nn)) < normal_gate {
                        return;
                    }
                }
                stamp[nb as usize] = true;
                queue.push(nb);
            });
        }
        if queue.len() < 30 {
            break;
        }
        // Robust seeding loop: axis from normals, circle across, refine,
        // re-seed on LMedS inliers.
        let mut current = queue.clone();
        let mut best: Option<(Cylinder, f64)> = None;
        for _ in 0..3 {
            let Some(a) = axis_from_normals(normals, &current) else {
                break;
            };
            let cand = cylinder_on_axis(points, &current, a)?;
            let (refined, _info) = refine_cylinder(points, &current, cand, 30, None)?;
            let residuals: Vec<f64> = current
                .iter()
                .map(|&i| cylinder_residual(points[i as usize], &refined))
                .collect();
            let stats = stats_of_residuals(&residuals);
            best = Some((refined, stats.rms_mm));
            let (inliers, _sigma) = lmeds_inliers(&residuals, &current, 3.0);
            if inliers.len() == current.len() || inliers.len() < 30 {
                break;
            }
            current = inliers;
        }
        let Some((cyl, sigma)) = best else {
            continue;
        };
        // Radius plausibility: wildly out of scale with the patch is a plane.
        if !(cyl.radius_mm > 0.01 * diag && cyl.radius_mm <= 60.0 * diag) {
            return Err(FitError::OutOfScale {
                radius_mm: cyl.radius_mm,
            });
        }
        return Ok((cyl, sigma, queue));
    }
    Err(FitError::Ambiguous(
        "Achse aus Normalen nicht bestimmbar (zu flaches Patch?)",
    ))
}

fn bounding_diag(points: &[[f64; 3]]) -> f64 {
    let mut mn = [f64::INFINITY; 3];
    let mut mx = [f64::NEG_INFINITY; 3];
    for p in points {
        for k in 0..3 {
            mn[k] = mn[k].min(p[k]);
            mx[k] = mx[k].max(p[k]);
        }
    }
    length([mx[0] - mn[0], mx[1] - mn[1], mx[2] - mn[2]])
}

/// Full pipeline from a click: robust start on a patch around the seed,
/// model-guided region growing over the whole wall, clipped best fit (free
/// or with held radius), optional axial window, acceptance checks, residual
/// figures. Deterministic.
pub fn measure_cylinder_from_seed(
    points: &[[f64; 3]],
    normals: &[[f64; 3]],
    seed: u32,
    opts: &MeasureOptions,
) -> Result<CylinderMeasurement, FitError> {
    if seed as usize >= points.len() {
        return Err(FitError::InsufficientSupport { have: 0, need: 1 });
    }
    let neigh = Neighborhoods::build(points);
    let (init, init_sigma, _patch) = seed_cylinder(points, normals, seed, &neigh)?;
    let grown = grow_cylinder_region(
        points,
        normals,
        seed,
        init,
        init_sigma,
        &neigh,
        &GrowParams::default(),
    )?;
    // Replaying the saved region must use the same initial axis and window.
    measure_cylinder_on_indices(points, normals, &grown.indices, opts)
}

/// Measurement on an explicit selection (brush / painted region): same fit
/// service as the click path — automatic detection and manual selection use
/// the identical core.
pub fn measure_cylinder_on_indices(
    points: &[[f64; 3]],
    normals: &[[f64; 3]],
    indices: &[u32],
    opts: &MeasureOptions,
) -> Result<CylinderMeasurement, FitError> {
    if indices.len() < 30 {
        return Err(FitError::InsufficientSupport {
            have: indices.len(),
            need: 30,
        });
    }
    let mut current: Vec<u32> = indices.to_vec();
    let mut best: Option<Cylinder> = None;
    for _ in 0..3 {
        let Some(a) = axis_from_normals(normals, &current) else {
            break;
        };
        let cand = cylinder_on_axis(points, &current, a)?;
        let (refined, _info) = refine_cylinder(points, &current, cand, 30, None)?;
        let residuals: Vec<f64> = current
            .iter()
            .map(|&i| cylinder_residual(points[i as usize], &refined))
            .collect();
        best = Some(refined);
        let (inliers, _sigma) = lmeds_inliers(&residuals, &current, 3.0);
        if inliers.len() == current.len() || inliers.len() < 30 {
            break;
        }
        current = inliers;
    }
    let init = best.ok_or(FitError::Ambiguous(
        "Achse aus Normalen nicht bestimmbar (zu flache Auswahl?)",
    ))?;
    finish_measurement(points, indices.to_vec(), init, opts)
}

/// Optional comparison, never a replacement for the requested Gauß element.
/// `support` records the unconstrained fit on the diameter points. When a
/// wall direction is borrowed, its indices are separate from diameter support.
#[derive(Debug)]
pub struct PrecisionCylinder {
    pub support: CylinderMeasurement,
    pub cylinder: Cylinder,
    pub axis_support: Option<Vec<u32>>,
    pub robust: bool,
    pub rms_mm: f64,
}

/// Re-evaluate the original region without a prescribed design diameter.
/// Requires the original point/normal arrays and their unchanged indexing.
pub fn precision_cylinder(
    points: &[[f64; 3]],
    normals: &[[f64; 3]],
    region: &[u32],
    opts: &MeasureOptions,
) -> Result<PrecisionCylinder, FitError> {
    let free = MeasureOptions {
        held_radius_mm: None,
        ..*opts
    };
    let mut support = measure_cylinder_on_indices(points, normals, region, &free)?;
    let mut robust = false;
    if free.sigma_factor == 0.0 && !support.window_applied {
        // Only propose clipping for a sparse, well-separated tail. Ordinary
        // scatter and continuous form changes must not trigger a new fit.
        let errors: Vec<_> = support
            .used
            .iter()
            .map(|&i| cylinder_residual(points[i as usize], &support.cylinder).abs())
            .collect();
        let cutoff = (6.0 * 1.4826 * median_of(errors.clone())).max(1e-10);
        let spikes = errors.iter().filter(|&&e| e > cutoff).count();
        if spikes > 0 && spikes * 20 <= errors.len() {
            let clipped = measure_cylinder_on_indices(
                points,
                normals,
                region,
                &MeasureOptions {
                    sigma_factor: 3.0,
                    ..free
                },
            )?;
            if clipped.refine_converged
                && !clipped.uncertainty.poorly_determined
                && clipped.excluded.len() == spikes
                && clipped.excluded.iter().all(|&i| {
                    cylinder_residual(points[i as usize], &support.cylinder).abs() > cutoff
                })
            {
                // Neighboring deviations can be a real lip or groove, not
                // independent spikes. Use only this region's sampling pitch.
                let wall: Vec<_> = region.iter().map(|&i| points[i as usize]).collect();
                let link = 1.5 * estimate_spacing(&wall);
                if link > 0.0 {
                    let tail: Vec<_> = clipped
                        .excluded
                        .iter()
                        .map(|&i| points[i as usize])
                        .collect();
                    let grid = UniformGrid::new(&tail, link);
                    let isolated = tail.iter().enumerate().all(|(i, &p)| {
                        let mut adjacent = false;
                        grid.for_each_within(&tail, p, link, &mut |j| adjacent |= i != j as usize);
                        !adjacent
                    });
                    if isolated {
                        support = clipped;
                        robust = true;
                    }
                }
            }
        }
    }
    let mut cylinder = support.cylinder;
    let mut rms_mm = support.stats.rms_mm;
    let mut axis_support = None;
    // Use the full wall only as a direction reference. Reject steps, flares
    // and incompatible ends before they can influence the window estimate.
    if support.window_applied
        && support.refine_converged
        && support
            .excluded
            .iter()
            .all(|&i| cylinder_residual(points[i as usize], &cylinder).abs() <= 3.0 * rms_mm)
        && let Ok(wall) = measure_cylinder_on_indices(
            points,
            normals,
            region,
            &MeasureOptions {
                window_inset_mm: None,
                sigma_factor: 0.0,
                ..free
            },
        )
        && wall.refine_converged
        && !wall.uncertainty.poorly_determined
        && wall.uncertainty.axis_deg < support.uncertainty.axis_deg
        && dot(wall.cylinder.axis, cylinder.axis)
            .abs()
            .min(1.0)
            .acos()
            .to_degrees()
            <= 3.0 * support.uncertainty.axis_deg
        && let Ok((locked, info)) = refine_cylinder_axis_locked(
            points,
            &support.used,
            wall.cylinder.axis,
            cylinder,
            64,
            None,
        )
        && info.converged
    {
        cylinder = locked;
        rms_mm = info.rms_mm;
        axis_support = Some(wall.used);
    }
    Ok(PrecisionCylinder {
        support,
        cylinder,
        axis_support,
        robust,
        rms_mm,
    })
}

/// Shared tail of both pipelines: clipped fit (+ held radius / window),
/// acceptance checks, figures.
fn finish_measurement(
    points: &[[f64; 3]],
    region: Vec<u32>,
    init: Cylinder,
    opts: &MeasureOptions,
) -> Result<CylinderMeasurement, FitError> {
    if region.len() < 30 {
        return Err(FitError::InsufficientSupport {
            have: region.len(),
            need: 30,
        });
    }
    let mut window_applied = false;
    let mut fit_indices = region.clone();

    if let Some([in_lo, in_hi]) = opts.window_inset_mm {
        let [t_min, t_max] = axial_extents(points, &region, &init);
        let lo = t_min + in_lo.max(0.0);
        let hi = t_max - in_hi.max(0.0);
        if hi > lo {
            let kept: Vec<u32> = region
                .iter()
                .copied()
                .filter(|&i| {
                    let t = dot(sub(points[i as usize], init.point), init.axis);
                    t >= lo && t <= hi
                })
                .collect();
            if kept.len() >= opts.min_support {
                fit_indices = kept;
                window_applied = true;
            }
        }
    }

    if opts.window_inset_mm.is_some() && !window_applied {
        return Err(FitError::Degenerate(
            "Auswertefenster leer oder zu wenig Stützpunkte",
        ));
    }
    if !opts.sigma_factor.is_finite()
        || opts.sigma_factor < 0.0
        || opts
            .held_radius_mm
            .is_some_and(|r| !r.is_finite() || r <= 0.0)
        || opts
            .window_inset_mm
            .is_some_and(|w| w.iter().any(|x| !x.is_finite() || *x < 0.0))
    {
        return Err(FitError::Degenerate("Ungültige Fitparameter"));
    }
    // Decide membership without any nominal constraint. A design dimension
    // must not change which observations count as outliers.
    let mut fit = clipped_cylinder_fit(
        points,
        &fit_indices,
        init,
        opts.sigma_factor,
        opts.min_support,
        None,
    )?;
    let free_radius = opts.held_radius_mm.map(|_| fit.cylinder.radius_mm);
    if let Some(radius) = opts.held_radius_mm {
        let held = clipped_cylinder_fit(
            points,
            &fit.used,
            fit.cylinder,
            0.0,
            opts.min_support,
            Some(radius),
        )?;
        fit.cylinder = held.cylinder;
        fit.refine = held.refine;
        fit.stats = held.stats;
    }
    let c = fit.cylinder;
    if c.radius_mm.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater)
        || !c.radius_mm.is_finite()
    {
        return Err(FitError::Degenerate("Radius Null oder nicht endlich"));
    }
    let diag = bounding_diag(points);
    if c.radius_mm > 0.8 * diag {
        return Err(FitError::OutOfScale {
            radius_mm: c.radius_mm,
        });
    }
    if fit.stats.rms_mm > 0.03 * c.radius_mm {
        return Err(FitError::TooNoisy {
            sigma_mm: fit.stats.rms_mm,
            radius_mm: c.radius_mm,
        });
    }
    let coverage = angular_coverage_deg(points, &fit.used, &c);
    if coverage < 25.0 {
        return Err(FitError::ArcTooSmall {
            coverage_deg: coverage,
        });
    }

    let [start, end] = axial_extents(points, &fit.used, &c);
    if window_applied {
        let used: std::collections::HashSet<_> = fit.used.iter().copied().collect();
        fit.excluded = region
            .iter()
            .copied()
            .filter(|id| !used.contains(id))
            .collect();
    }

    let [t_min, t_max] = axial_extents(points, &region, &c);
    let mid = (t_min + t_max) / 2.0;
    let center = [
        c.point[0] + mid * c.axis[0],
        c.point[1] + mid * c.axis[1],
        c.point[2] + mid * c.axis[2],
    ];

    // Determinacy and 1-sigma parameter uncertainty of the final fit. With
    // a held radius the residual scatter includes the systematic offset to
    // the nominal, so those figures are conservative. A degenerate system
    // (no invertible normal matrix) is itself the verdict.
    let uncertainty =
        cylinder_fit_uncertainty(points, &fit.used, &c, fit.stats.rms_mm, opts.held_radius_mm)
            .unwrap_or(FitUncertainty {
                axis_deg: f64::INFINITY,
                radius_mm: f64::INFINITY,
                position_mm: f64::INFINITY,
                condition: f64::INFINITY,
                poorly_determined: true,
            });

    Ok(CylinderMeasurement {
        cylinder: c,
        center_mm: center,
        length_mm: t_max - t_min,
        support_mm: end - start,
        sigma_mm: fit.stats.rms_mm,
        stats: fit.stats,
        coverage_deg: coverage,
        used: fit.used,
        excluded: fit.excluded,
        region,
        held_radius_mm: opts.held_radius_mm,
        free_radius_mm: free_radius,
        window_applied,
        refine_converged: fit.refine.converged,
        uncertainty,
    })
}

// ---------------------------------------------------------------------------
// Tests: own synthetic reference bodies with known nominal values
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    /// Deterministic LCG noise generator (reproducible start value).
    struct Rng(u64);
    impl Rng {
        fn next_f64(&mut self) -> f64 {
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((self.0 >> 11) as f64 / (1u64 << 53) as f64) * 2.0 - 1.0
        }
        fn mm(&mut self, amp: f64) -> f64 {
            self.next_f64() * amp
        }
    }

    /// Points on a bore wall (normals pointing toward the axis = inside),
    /// `arc_deg` of the circumference, deterministic radial + axial noise.
    fn bore_wall(
        radius: f64,
        depth: f64,
        arc_deg: f64,
        rng: &mut Rng,
        noise: f64,
    ) -> (Vec<[f64; 3]>, Vec<[f64; 3]>) {
        let step_deg = 360.0 / 96.0;
        let n_arc = (arc_deg / step_deg).round() as usize;
        let n_ax = (depth / 0.5).round() as usize;
        let mut pts = Vec::new();
        let mut nrm = Vec::new();
        for k in 0..n_ax {
            let z = (k as f64 + 0.5) / n_ax as f64 * depth;
            for j in 0..n_arc {
                let phi = (j as f64 / n_arc as f64) * arc_deg.to_radians();
                let r = radius + rng.mm(noise);
                let p = [r * phi.cos(), r * phi.sin(), z];
                let radial = [-phi.cos(), -phi.sin(), 0.0];
                pts.push(p);
                nrm.push(radial);
            }
        }
        (pts, nrm)
    }

    #[test]
    fn precision_keeps_connected_relief() {
        let (mut pts, normals) = bore_wall(5., 5., 360., &mut Rng(712), 0.01);
        let all: Vec<_> = (0..pts.len() as u32).collect();
        for i in 200..210 {
            pts[i] = sub(pts[i], normals[i].map(|x| 0.2 * x));
        }
        let opts = MeasureOptions {
            sigma_factor: 0.,
            ..Default::default()
        };
        let proposal = precision_cylinder(&pts, &normals, &all, &opts).unwrap();
        assert!(!proposal.robust);
        assert_eq!(proposal.support.used.len(), all.len());
    }

    /// Plane patch in X-Z at height `y`, deterministic noise along Y.
    fn plane_patch(width: f64, depth: f64, step: f64, rng: &mut Rng, noise: f64) -> Vec<[f64; 3]> {
        let mut pts = Vec::new();
        let n = (width / step) as usize;
        let m = (depth / step) as usize;
        for i in 0..n {
            for j in 0..m {
                pts.push([i as f64 * step, rng.mm(noise), j as f64 * step]);
            }
        }
        pts
    }

    #[test]
    fn exact_plane_recovers_normal_and_distance() {
        let pts: Vec<[f64; 3]> = (0..20)
            .flat_map(|i| (0..20).map(move |j| (i, j)))
            .map(|(i, j)| [i as f64 * 0.7, 12.5, j as f64 * 0.7])
            .collect();
        let idx: Vec<u32> = (0..pts.len() as u32).collect();
        let (plane, stats) = fit_plane(&pts, &idx).unwrap();
        assert!(plane.normal[1].abs() > 0.999, "normal {:?}", plane.normal);
        assert!((plane.point[1] - 12.5).abs() < 1e-9);
        assert!(stats.rms_mm < 1e-9);
        assert!(stats.span_mm < 1e-9);
    }

    #[test]
    fn far_from_origin_plane_stays_accurate() {
        let off = [5000.0, -3000.0, 800.0];
        let mut pts = Vec::new();
        for i in 0..15 {
            for j in 0..15 {
                pts.push([
                    off[0] + i as f64 * 0.4,
                    off[1] + 0.02 * ((i * 7 + j * 13) % 5) as f64,
                    off[2] + j as f64 * 0.4,
                ]);
            }
        }
        let idx: Vec<u32> = (0..pts.len() as u32).collect();
        let (plane, stats) = fit_plane(&pts, &idx).unwrap();
        assert!(plane.normal[1].abs() > 0.999);
        assert!(stats.rms_mm < 0.05, "rms {}", stats.rms_mm);
    }

    #[test]
    fn plane_needs_three_non_collinear_points() {
        let pts = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]];
        let idx = [0u32, 1, 2];
        assert!(matches!(
            fit_plane(&pts, &idx),
            Err(FitError::Degenerate(_))
        ));
        assert!(matches!(
            fit_plane(&pts, &[0u32, 1]),
            Err(FitError::InsufficientSupport { have: 2, need: 3 })
        ));
    }

    #[test]
    fn weighted_radius_tracks_stronger_wall() {
        let init = Cylinder {
            point: [0.; 3],
            axis: [0., 0., 1.],
            radius_mm: 5.05,
        };
        let mut p = vec![];
        for r in [5., 5.1] {
            for z in [-2., 2.] {
                for i in 0..16 {
                    let (s, c) = (i as f64 * std::f64::consts::TAU / 16.).sin_cos();
                    p.push([r * c, r * s, z]);
                }
            }
        }
        let ids: Vec<u32> = (0..64).collect();
        let fit = |w: &[f64]| {
            refine_cylinder_weighted(&p, &ids, init, 50, w)
                .unwrap()
                .0
                .radius_mm
        };
        let mut weights = vec![1.; 64];
        weights[..32].fill(20.);
        assert!(fit(&weights) < 5.01);
        weights.reverse();
        assert!(fit(&weights) > 5.09);
    }

    #[test]
    fn weighted_plane_uses_original_points() {
        let p = [
            [0., 0., 0.],
            [1., 0., 0.],
            [0., 1., 0.],
            [0., 0., 0.1],
            [1., 0., 0.1],
            [0., 1., 0.1],
        ];
        let i = [0, 1, 2, 3, 4, 5];
        let run = |w: &[f64]| fit_plane_weighted(&p, &i, w);
        assert!(run(&[10., 10., 10., 1., 1., 1.]).unwrap().0.point[2] < 0.01);
        assert!(run(&[1., 1., 1., 10., 10., 10.]).unwrap().0.point[2] > 0.09);
        assert!(run(&[0.; 6]).is_err());
        assert!(run(&[1.; 5]).is_err());
        assert!(fit_plane_weighted(&p, &[0, 0, 1], &[1.; 6]).is_err());
    }

    #[test]
    fn circle_and_cylinder_seeded_on_axis() {
        // Quarter arc, radius 8, off-axis data.
        let mut rng = Rng(0x5EED_0001);
        let (pts, _) = bore_wall(8.0, 12.0, 90.0, &mut rng, 0.0);
        let idx: Vec<u32> = (0..pts.len() as u32).collect();
        let axis = [0.0, 0.0, 1.0];
        let cyl = cylinder_on_axis(&pts, &idx, axis).unwrap();
        assert!((cyl.radius_mm - 8.0).abs() < 1e-9, "r={}", cyl.radius_mm);
        assert!(cyl.point[0].abs() < 1e-9 && cyl.point[1].abs() < 1e-9);
        let (refined, info) = refine_cylinder(&pts, &idx, cyl, 60, None).unwrap();
        assert!(info.converged);
        assert!((refined.radius_mm - 8.0).abs() < 1e-6);
    }

    #[test]
    fn perpendicular_constraint_recovers_true_axis() {
        // Matrix 14: die Richtung bleibt exakt die gesperrte; laterale Lage
        // und Radius kommen aus der Region.
        let mut rng = Rng(0x5EED_0A14);
        let (pts, _) = bore_wall(6.0, 10.0, 140.0, &mut rng, 0.01);
        let idx: Vec<u32> = (0..pts.len() as u32).collect();
        let init = Cylinder {
            point: [0.4, -0.3, 5.0],
            axis: [0.0, 0.0, 1.0],
            radius_mm: 5.5,
        };
        let (cyl, info) =
            refine_cylinder_axis_locked(&pts, &idx, [0.0, 0.0, 1.0], init, 80, None).unwrap();
        assert!(info.converged, "not converged: {info:?}");
        assert!((cyl.radius_mm - 6.0).abs() < 1e-3, "r={}", cyl.radius_mm);
        assert!(
            cyl.point[0].abs() < 1e-3 && cyl.point[1].abs() < 1e-3,
            "c={:?}",
            cyl.point
        );
        assert_eq!(cyl.axis, [0.0, 0.0, 1.0]);
    }

    #[test]
    fn tilted_bore_constrained_fit_degrades_measurably() {
        // Matrix 14: um 5° gekippte Bohrung gegen gesperrte Achse — der Fit
        // bleibt messbar schlechter als der freie Fit und behält die Richtung.
        let mut rng = Rng(0x5EED_0B15);
        let (pts, _) = bore_wall(6.0, 12.0, 140.0, &mut rng, 0.005);
        let a = 5f64.to_radians();
        let pts: Vec<[f64; 3]> = pts
            .iter()
            .map(|p| {
                [
                    p[0],
                    p[1] * a.cos() - p[2] * a.sin(),
                    p[1] * a.sin() + p[2] * a.cos(),
                ]
            })
            .collect();
        let idx: Vec<u32> = (0..pts.len() as u32).collect();
        let seed = cylinder_on_axis(&pts, &idx, [0.0, 0.0, 1.0]).unwrap();
        let (free, free_info) = refine_cylinder(&pts, &idx, seed, 80, None).unwrap();
        assert!(free_info.rms_mm < 0.05, "free rms {}", free_info.rms_mm);
        // The free fit must actually tilt away from z — otherwise the
        // comparison below would be vacuous.
        assert!(
            free.axis[1] < -0.05,
            "free axis did not tilt: {:?}",
            free.axis
        );
        let (locked, lock_info) =
            refine_cylinder_axis_locked(&pts, &idx, [0.0, 0.0, 1.0], seed, 80, None).unwrap();
        assert_eq!(locked.axis, [0.0, 0.0, 1.0]);
        assert!(
            lock_info.rms_mm > 10.0 * free_info.rms_mm,
            "locked {} vs free {}",
            lock_info.rms_mm,
            free_info.rms_mm
        );
    }

    #[test]
    fn constrained_vs_free_same_point_set() {
        // Grenzlimit aus der Matrix: Vergleichs-RMS beider Fits über dieselbe
        // Punktmenge (gleiches idx — kein unterschiedlicher Ausschluss kann
        // dem gesperrten Fit ein besseres Ergebnis vortäuschen).
        let mut rng = Rng(0x5EED_0C16);
        let (pts, _) = bore_wall(5.0, 8.0, 120.0, &mut rng, 0.02);
        let idx: Vec<u32> = (0..pts.len() as u32).collect();
        let seed = cylinder_on_axis(&pts, &idx, [0.0, 0.0, 1.0]).unwrap();
        let (_, free_info) = refine_cylinder(&pts, &idx, seed, 80, None).unwrap();
        let (locked, lock_info) =
            refine_cylinder_axis_locked(&pts, &idx, [0.0, 1.0, 0.0], seed, 80, None).unwrap();
        assert_eq!(locked.axis, [0.0, 1.0, 0.0]);
        assert!(
            lock_info.rms_mm > 10.0 * free_info.rms_mm,
            "locked {} vs free {}",
            lock_info.rms_mm,
            free_info.rms_mm
        );
    }

    #[test]
    fn parallel_fit_takes_direction_only() {
        // Matrix 15: nur die Richtung des Referenzzylinders wird übernommen
        // (± beide legal, kanonisch zum Seed); Lage und Radius stammen aus
        // der Zielregion, nicht aus der Referenz.
        let mut rng = Rng(0x5EED_0D17);
        let (pts, _) = bore_wall(4.0, 6.0, 150.0, &mut rng, 0.01);
        let pts: Vec<[f64; 3]> = pts
            .iter()
            .map(|p| [p[0] + 40.0, p[1] + 12.0, p[2] + 3.0])
            .collect();
        let idx: Vec<u32> = (0..pts.len() as u32).collect();
        let reference_axis = [0.0, 0.0, -1.0]; // sign-flipped reference
        let init = Cylinder {
            point: [39.6, 12.4, 6.0],
            axis: [0.0, 0.0, 1.0],
            radius_mm: 4.4,
        };
        let (cyl, info) =
            refine_cylinder_axis_locked(&pts, &idx, reference_axis, init, 80, None).unwrap();
        assert!(info.converged, "not converged: {info:?}");
        // Uniform ±0.01 mm noise over ~480 points: parameter uncertainty is
        // ~1e-3 mm — 3e-3 is 3σ, tight but not knife-edge.
        assert!((cyl.radius_mm - 4.0).abs() < 3e-3, "r={}", cyl.radius_mm);
        assert!(
            (cyl.point[0] - 40.0).abs() < 3e-3 && (cyl.point[1] - 12.0).abs() < 3e-3,
            "c={:?}",
            cyl.point
        );
        assert_eq!(cyl.axis, [0.0, 0.0, 1.0]);
    }

    #[test]
    fn held_radius_with_locked_axis_is_two_dof() {
        let mut rng = Rng(0x5EED_0E18);
        let (pts, _) = bore_wall(4.0, 6.0, 150.0, &mut rng, 0.01);
        let idx: Vec<u32> = (0..pts.len() as u32).collect();
        let init = Cylinder {
            point: [0.3, -0.2, 3.0],
            axis: [0.0, 0.0, 1.0],
            radius_mm: 4.0,
        };
        let (cyl, info) =
            refine_cylinder_axis_locked(&pts, &idx, [0.0, 0.0, 1.0], init, 80, Some(4.0)).unwrap();
        assert_eq!(cyl.radius_mm, 4.0); // gehalten
        assert!(info.converged, "not converged: {info:?}");
        assert!(
            cyl.point[0].abs() < 1e-3 && cyl.point[1].abs() < 1e-3,
            "c={:?}",
            cyl.point
        );
        assert_eq!(cyl.axis, [0.0, 0.0, 1.0]);
    }

    #[test]
    fn locked_axis_rank_deficient_reports_underdetermined() {
        // Matrix 14 Fehlerfall: alle Wandpunkte auf EINER radialen Linie
        // (bore_wall mit 3° Bogen rundet auf n_arc = 1) — die Restfreiheits-
        // grade sind rangdefizit; eine geschärfte Antwort ist verboten.
        let mut rng = Rng(0x5EED_0F19);
        let (pts, _) = bore_wall(6.0, 5.0, 3.0, &mut rng, 0.0);
        let idx: Vec<u32> = (0..pts.len() as u32).collect();
        let init = Cylinder {
            point: [0.0, 0.0, 2.5],
            axis: [0.0, 0.0, 1.0],
            radius_mm: 6.0,
        };
        let err =
            refine_cylinder_axis_locked(&pts, &idx, [0.0, 0.0, 1.0], init, 40, None).unwrap_err();
        assert!(
            matches!(
                err,
                FitError::Underdetermined {
                    free_dof: 3,
                    used_points: 10,
                    ..
                }
            ),
            "{err:?}"
        );
        // Dasselbe bei gehaltenem Ø: nur noch 2 Restfreiheitsgrade.
        let err = refine_cylinder_axis_locked(&pts, &idx, [0.0, 0.0, 1.0], init, 40, Some(6.0))
            .unwrap_err();
        assert!(
            matches!(
                err,
                FitError::Underdetermined {
                    free_dof: 2,
                    used_points: 10,
                    ..
                }
            ),
            "{err:?}"
        );
    }

    #[test]
    fn flat_patch_reports_ambiguous_axis() {
        // Normals of a flat patch all +Y: axis undeterminable.
        let normals = vec![[0.0, 1.0, 0.0]; 500];
        let idx: Vec<u32> = (0..500).collect();
        assert!(axis_from_normals(&normals, &idx).is_none());
    }

    #[test]
    fn noisy_bore_arc_recovers_radius_and_rms() {
        let mut rng = Rng(0xC0FF_E001);
        let noise = 0.02;
        let (pts, nrm) = bore_wall(4.5, 18.0, 210.0, &mut rng, noise);
        let idx: Vec<u32> = (0..pts.len() as u32).collect();
        // Seed from normals, refine, and clip.
        let axis = axis_from_normals(&nrm, &idx).unwrap();
        let seed = cylinder_on_axis(&pts, &idx, axis).unwrap();
        let fit = clipped_cylinder_fit(&pts, &idx, seed, 3.0, 30, None).unwrap();
        assert!(
            (fit.cylinder.radius_mm - 4.5).abs() < 0.03,
            "r={}",
            fit.cylinder.radius_mm
        );
        assert!(fit.stats.rms_mm < 1.6 * noise, "rms {}", fit.stats.rms_mm);
        assert!(fit.refine.converged || fit.refine.iterations >= 60);
        // Residual figures are over the used points only.
        assert_eq!(fit.used.len() + fit.excluded.len(), idx.len());
    }

    #[test]
    fn held_radius_keeps_diameter() {
        let mut rng = Rng(0xD1A);
        let (pts, _) = bore_wall(5.0, 15.0, 150.0, &mut rng, 0.01);
        let idx: Vec<u32> = (0..pts.len() as u32).collect();
        // A pin 0.3 mm smaller than the bore: the held fit keeps the pin
        // diameter and its residuals show the offset; the free fit of the
        // same points recovers the bore.
        let held = 4.7;
        let axis = [0.0, 0.0, 1.0];
        let seed = cylinder_on_axis(&pts, &idx, axis)
            .map(|c| Cylinder {
                radius_mm: 4.7,
                ..c
            })
            .unwrap();
        let fit = clipped_cylinder_fit(&pts, &idx, seed, 3.0, 30, Some(held)).unwrap();
        assert!((fit.cylinder.radius_mm - held).abs() < 1e-12);
        // The free fit of the same points recovers the bore.
        let free = clipped_cylinder_fit(&pts, &idx, fit.cylinder, 0.0, 30, None).unwrap();
        assert!((free.cylinder.radius_mm - 5.0).abs() < 0.02);
        // Holding the radius takes the radius/axis trade-off away: on a
        // partial arc the held fit is measurably worse and its axis sits
        // off the free fit's.
        assert!(
            fit.stats.rms_mm > 5.0 * free.stats.rms_mm,
            "held rms {} vs free {}",
            fit.stats.rms_mm,
            free.stats.rms_mm
        );
        let d = sub(free.cylinder.point, fit.cylinder.point);
        let t = dot(d, fit.cylinder.axis);
        let perp = length([
            d[0] - t * fit.cylinder.axis[0],
            d[1] - t * fit.cylinder.axis[1],
            d[2] - t * fit.cylinder.axis[2],
        ]);
        assert!(perp > 0.2, "held axis must be displaced, off={perp}");
    }

    #[test]
    fn sigma_clipping_drops_planted_outliers() {
        let mut rng = Rng(0x71_E5);
        let (mut pts, nrm) = bore_wall(6.0, 10.0, 180.0, &mut rng, 0.01);
        let base = pts.len();
        // Plant stray points (5 %) 1 mm outside the wall.
        let n_stray = base / 20;
        for k in 0..n_stray {
            let phi = (k as f64 / n_stray as f64) * std::f64::consts::PI;
            pts.push([7.0 * phi.cos(), 7.0 * phi.sin(), (k % 20) as f64 * 0.5]);
        }
        let idx: Vec<u32> = (0..pts.len() as u32).collect();
        let axis = axis_from_normals(&nrm, &idx).unwrap();
        let seed = cylinder_on_axis(&pts, &idx, axis).unwrap();
        let fit = clipped_cylinder_fit(&pts, &idx, seed, 3.0, 30, None).unwrap();
        assert!(
            (fit.cylinder.radius_mm - 6.0).abs() < 0.05,
            "r={}",
            fit.cylinder.radius_mm
        );
        // All planted outliers must be excluded.
        assert!(fit.excluded.iter().all(|&i| (i as usize) >= base));
        assert!(!fit.excluded.is_empty());
    }

    #[test]
    fn region_stops_at_edge_and_floor() {
        // Bore wall (r=4.5, depth 12) with a flat annulus floor at the
        // bottom (z=0) reaching outward: growing must stop at the edge.
        let mut rng = Rng(0xB0_FE);
        let (mut pts, mut nrm) = bore_wall(4.5, 12.0, 360.0, &mut rng, 0.005);
        // Floor: annulus 4.5..9 mm at z=0, normals -Z.
        for k in 0..360 {
            let phi = k as f64 * std::f64::consts::TAU / 360.0;
            for r in [4.7f64, 5.6, 6.5, 7.4, 8.3] {
                pts.push([r * phi.cos(), r * phi.sin(), 0.0]);
                nrm.push([0.0, 0.0, -1.0]);
            }
        }
        let neigh = Neighborhoods::build(&pts);
        // Seed on the wall at mid-height.
        let seed = pts
            .iter()
            .position(|p| (p[2] - 6.0).abs() < 0.3 && p[0] > 4.0 && p[1].abs() < 0.5)
            .unwrap() as u32;
        let (init, sigma, _) = seed_cylinder(&pts, &nrm, seed, &neigh).unwrap();
        let grown = grow_cylinder_region(
            &pts,
            &nrm,
            seed,
            init,
            sigma,
            &neigh,
            &GrowParams::default(),
        )
        .unwrap();
        // No floor point may be in the region.
        let floor_start = 96 * 24; // wall points before the floor
        assert!(grown.indices.iter().all(|&i| (i as usize) < floor_start));
        assert!(grown.indices.len() > floor_start / 2);
        // And the wall fit stays on radius.
        assert!(
            (grown.cylinder.radius_mm - 4.5).abs() < 0.05,
            "r={}",
            grown.cylinder.radius_mm
        );
    }

    #[test]
    fn opposite_walls_do_not_merge() {
        // Two coaxial bore walls facing each other across a 0.5 mm slot:
        // growing from the first wall must not include the second even
        // though the surfaces are spatially adjacent.
        let mut rng = Rng(0x51_07);
        let (mut pts, mut nrm) = bore_wall(30.0, 20.0, 60.0, &mut rng, 0.005);
        let base = pts.len();
        // Second wall: mirrored so it faces the first across a 0.5 mm gap
        // (centers 60.5 mm apart), normals pointing into its own axis.
        let (pts2, nrm2) = bore_wall(30.0, 20.0, 60.0, &mut Rng(0x51_07), 0.005);
        for (mut p, mut n) in pts2.into_iter().zip(nrm2) {
            p[0] = 60.5 - p[0];
            n[0] = -n[0];
            pts.push(p);
            nrm.push(n);
        }
        let neigh = Neighborhoods::build(&pts);
        // Seed on the first wall, at the point nearest the gap.
        let seed = pts
            .iter()
            .take(base)
            .enumerate()
            .max_by(|(_, a), (_, b)| a[0].partial_cmp(&b[0]).unwrap())
            .map(|(i, _)| i)
            .unwrap() as u32;
        let (init, sigma, _) = seed_cylinder(&pts, &nrm, seed, &neigh).unwrap();
        let grown = grow_cylinder_region(
            &pts,
            &nrm,
            seed,
            init,
            sigma,
            &neigh,
            &GrowParams::default(),
        )
        .unwrap();
        assert!(
            grown.indices.iter().all(|&i| (i as usize) < base),
            "region leaked onto the opposite wall"
        );
    }

    #[test]
    fn stepped_bore_window_keeps_first_step() {
        // Narrow bore r=4.5 over 9 mm, then wider r=4.95 over 16 mm, shared
        // axis. A window inset from the far end must recover the narrow step.
        let mut rng = Rng(0x57_E9);
        let (mut pts, mut nrm) = bore_wall(4.5, 9.0, 300.0, &mut rng, 0.005);
        let (pts2, nrm2) = bore_wall(4.95, 16.0, 300.0, &mut rng, 0.005);
        for (mut p, n) in pts2.into_iter().zip(nrm2) {
            p[2] += 9.0;
            pts.push(p);
            nrm.push(n);
        }
        // A few bridging points so the region can run over the step
        // (a drafted shoulder in a real scan).
        let bridge = 200;
        for k in 0..bridge {
            let phi = k as f64 * std::f64::consts::TAU / bridge as f64;
            let r = 4.5 + 0.45 * (k % 7) as f64 / 7.0;
            pts.push([r * phi.cos(), r * phi.sin(), 9.0 + 0.02]);
            let _ = &mut nrm;
            nrm.push([-phi.cos(), -phi.sin(), 0.0]);
        }
        let idx_all: Vec<u32> = (0..pts.len() as u32).collect();
        // Unwindowed fit over both steps is one noisy cylinder (or refused).
        let axis = axis_from_normals(&nrm, &idx_all).unwrap();
        let seed_all = cylinder_on_axis(&pts, &idx_all, axis).unwrap();
        let whole = clipped_cylinder_fit(&pts, &idx_all, seed_all, 3.0, 30, None).unwrap();
        assert!(
            whole.stats.rms_mm > 0.1,
            "both steps in one fit must be noisy"
        );
        // Windowed measurement from a seed on the narrow part.
        let seed = pts
            .iter()
            .position(|p| p[2] > 3.0 && p[2] < 4.0 && p[0] > 4.0)
            .unwrap() as u32;
        let opts = MeasureOptions {
            window_inset_mm: Some([0.0, 17.0]), // keep the narrow step only
            ..Default::default()
        };
        let m = measure_cylinder_from_seed(&pts, &nrm, seed, &opts).unwrap();
        assert!(
            (m.cylinder.radius_mm - 4.5).abs() < 0.03,
            "r={}",
            m.cylinder.radius_mm
        );
        assert!(m.window_applied);
        // The reported length still covers the whole grown surface.
        assert!(m.length_mm > 20.0, "length {}", m.length_mm);
    }

    #[test]
    fn click_measurement_recovers_full_bore() {
        let mut rng = Rng(0xBE_EF);
        let (pts, nrm) = bore_wall(6.35, 20.0, 360.0, &mut rng, 0.015);
        let seed = pts.len() / 2 + 7;
        let m = measure_cylinder_from_seed(&pts, &nrm, seed as u32, &Default::default()).unwrap();
        assert!(
            (m.cylinder.radius_mm - 6.35).abs() < 0.03,
            "r={}",
            m.cylinder.radius_mm
        );
        assert!(m.cylinder.axis[2].abs() > 0.999);
        assert!(m.coverage_deg > 350.0);
        assert!(m.sigma_mm < 0.03);
        assert!(m.refine_converged);
        assert!((m.length_mm - 20.0).abs() < 1.5);
    }

    #[test]
    fn selection_fit_matches_click_fit() {
        let mut rng = Rng(0x5A_1E);
        let (pts, nrm) = bore_wall(5.0, 15.0, 240.0, &mut rng, 0.01);
        let all: Vec<u32> = (0..pts.len() as u32).collect();
        let m_sel = measure_cylinder_on_indices(&pts, &nrm, &all, &Default::default()).unwrap();
        let seed = 123u32;
        let m_click = measure_cylinder_from_seed(&pts, &nrm, seed, &Default::default()).unwrap();
        // Same point set → same core result.
        assert!(
            (m_sel.cylinder.radius_mm - m_click.cylinder.radius_mm).abs() < 1e-9,
            "sel={} click={}",
            m_sel.cylinder.radius_mm,
            m_click.cylinder.radius_mm
        );
        assert!((m_sel.cylinder.radius_mm - 5.0).abs() < 0.03);
    }

    #[test]
    fn too_noisy_bore_is_refused_not_smoothed() {
        let mut rng = Rng(0xBAD);
        let (pts, nrm) = bore_wall(4.5, 12.0, 300.0, &mut rng, 0.35);
        let seed = 10u32;
        match measure_cylinder_from_seed(&pts, &nrm, seed, &Default::default()) {
            Err(FitError::TooNoisy { .. }) => {}
            Err(other) => panic!("expected TooNoisy, got {other:?}"),
            Ok(m) => panic!("expected refusal, got r={}", m.cylinder.radius_mm),
        }
    }

    #[test]
    fn narrow_arc_is_reported_as_too_small() {
        let mut rng = Rng(0x0A_C1);
        let (pts, nrm) = bore_wall(10.0, 8.0, 12.0, &mut rng, 0.002);
        let seed = 5u32;
        match measure_cylinder_from_seed(&pts, &nrm, seed, &Default::default()) {
            // 12° of arc at this density is under the minimum region size —
            // an honest refusal either way, never a sharpened answer.
            Err(FitError::ArcTooSmall { .. }) | Err(FitError::InsufficientSupport { .. }) => {}
            Err(other) => panic!("expected ArcTooSmall, got {other:?}"),
            Ok(m) => panic!("expected refusal, got {m:?}"),
        }
    }

    #[test]
    fn flat_patch_seed_is_refused_cleanly() {
        let mut rng = Rng(0xF1_A7);
        let pts = plane_patch(30.0, 30.0, 0.25, &mut rng, 0.002);
        let normals: Vec<[f64; 3]> = vec![[0.0, 1.0, 0.0]; pts.len()];
        let seed = pts.len() / 3;
        match measure_cylinder_from_seed(&pts, &normals, seed as u32, &Default::default()) {
            Err(FitError::Ambiguous(_)) | Err(FitError::OutOfScale { .. }) => {}
            Err(FitError::ArcTooSmall { .. }) => {}
            Err(other) => panic!("expected clean refusal, got {other:?}"),
            Ok(m) => panic!("flat patch fitted as cylinder r={}", m.cylinder.radius_mm),
        }
    }

    #[test]
    fn short_window_reports_large_axis_uncertainty() {
        // The precision-bench short-window case: a 4 mm wall, window inset
        // 0.5 mm each end, leaves the tilt weakly determined — the fit must
        // SAY so (axis 1-sigma above the bench's 0.1° development limit)
        // instead of sharpening. On the full wall the same geometry is
        // well determined.
        let mut rng = Rng(0x5EED_0F11);
        let (pts, nrm) = bore_wall(5.0, 4.0, 360.0, &mut rng, 0.012);
        let all: Vec<u32> = (0..pts.len() as u32).collect();
        let full = measure_cylinder_on_indices(&pts, &nrm, &all, &Default::default()).unwrap();
        assert!(
            full.uncertainty.axis_deg < 0.1,
            "full wall must be well determined, got {}",
            full.uncertainty.axis_deg
        );
        assert!(!full.uncertainty.poorly_determined);
        let windowed = measure_cylinder_on_indices(
            &pts,
            &nrm,
            &all,
            &MeasureOptions {
                window_inset_mm: Some([0.5, 0.5]),
                ..Default::default()
            },
        )
        .unwrap();
        assert!(
            windowed.uncertainty.axis_deg > full.uncertainty.axis_deg * 1.4,
            "window must inflate axis uncertainty: {} vs {}",
            windowed.uncertainty.axis_deg,
            full.uncertainty.axis_deg
        );
        // Determinacy is a property of the support, not of the noiseless
        // answer: radius and axis error stay small on clean data.
        assert!((windowed.cylinder.radius_mm - 5.0).abs() < 0.01);
    }

    #[test]
    fn exact_data_has_near_zero_uncertainty() {
        let mut rng = Rng(0x2E_40);
        let (pts, nrm) = bore_wall(6.0, 10.0, 360.0, &mut rng, 0.0);
        let all: Vec<u32> = (0..pts.len() as u32).collect();
        let m = measure_cylinder_on_indices(&pts, &nrm, &all, &Default::default()).unwrap();
        assert!(m.uncertainty.axis_deg < 1e-6);
        assert!(m.uncertainty.radius_mm < 1e-6);
        assert!(m.uncertainty.condition.is_finite());
        assert!(!m.uncertainty.poorly_determined);
    }

    #[test]
    fn held_radius_reports_zero_radius_uncertainty() {
        let mut rng = Rng(0x3E_D1);
        let (pts, nrm) = bore_wall(5.0, 12.0, 300.0, &mut rng, 0.005);
        let all: Vec<u32> = (0..pts.len() as u32).collect();
        let m = measure_cylinder_on_indices(
            &pts,
            &nrm,
            &all,
            &MeasureOptions {
                held_radius_mm: Some(5.0),
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!(m.uncertainty.radius_mm, 0.0);
        assert!(m.uncertainty.axis_deg < 1.0);
    }

    #[test]
    fn partial_arc_condition_increases_as_coverage_shrinks() {
        let estimate = |arc| {
            let (p, _) = bore_wall(5.0, 5.0, arc, &mut Rng(51), 0.0);
            let ids: Vec<_> = (0..p.len() as u32).collect();
            let c = Cylinder {
                point: [0.0, 0.0, 2.5],
                axis: [0.0, 0.0, 1.0],
                radius_mm: 5.0,
            };
            cylinder_fit_uncertainty(&p, &ids, &c, 0.01, None).unwrap()
        };
        let full = estimate(360.0);
        let arc = estimate(60.0);
        assert!(arc.condition > 100.0 * full.condition, "{arc:?} / {full:?}");
        assert!(arc.axis_deg > full.axis_deg && arc.radius_mm > full.radius_mm);
    }

    #[test]
    fn clipping_preserves_oval_and_wave_with_isolated_spikes() {
        let (mut p, n) = bore_wall(5.0, 10.0, 360.0, &mut Rng(73), 0.001);
        for (i, q) in p.iter_mut().enumerate() {
            let phi = q[1].atan2(q[0]);
            let delta = 0.020 * (2.0 * phi).cos()
                + 0.008 * (6.0 * phi).cos()
                + if i % 23 == 0 { 0.3 } else { 0.0 };
            q[0] += delta * phi.cos();
            q[1] += delta * phi.sin();
        }
        let ids: Vec<_> = (0..p.len() as u32).collect();
        let measure = |held| {
            measure_cylinder_on_indices(
                &p,
                &n,
                &ids,
                &MeasureOptions {
                    sigma_factor: 3.0,
                    held_radius_mm: held,
                    ..Default::default()
                },
            )
            .unwrap()
        };
        let m = measure(None);
        assert_eq!(
            m.excluded,
            ids.iter().copied().step_by(23).collect::<Vec<_>>()
        );
        assert!(m.stats.span_mm > 0.054);
        let held = measure(Some(5.04));
        assert_eq!(m.used, held.used);
        assert_eq!(Some(m.cylinder.radius_mm), held.free_radius_mm);
    }

    #[test]
    fn axial_window_never_falls_back_to_full_wall() {
        let (p, n) = bore_wall(5.0, 10.0, 270.0, &mut Rng(39), 0.005);
        let ids = (0..p.len() as u32).collect::<Vec<_>>();
        let fit = |w| {
            measure_cylinder_on_indices(
                &p,
                &n,
                &ids,
                &MeasureOptions {
                    window_inset_mm: Some(w),
                    ..Default::default()
                },
            )
        };
        assert!(fit([6.0, 6.0]).is_err());
        let m = fit([2.0, 2.0]).unwrap();
        assert!(m.support_mm <= 6.0);
        assert_eq!(m.used.len() + m.excluded.len(), ids.len());
    }

    #[test]
    fn spacing_estimation_is_stable() {
        let mut rng = Rng(0x5A_CE);
        let (pts, _) = bore_wall(5.0, 10.0, 360.0, &mut rng, 0.0);
        let d = estimate_spacing(&pts);
        // Circumference step at r=5 with 96 div/rev: ~0.33 mm; axial 0.5.
        assert!(d > 0.15 && d < 0.6, "d={d}");
    }
}
