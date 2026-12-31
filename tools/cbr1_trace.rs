/// Raw ±24 px around the rounded observation. Enough context to replay
/// the adaptive background taps (±13 px) for the inner ±11 px.
pub(super) fn window<T>(image: &[T], w: usize, [u, v]: [f64; 2]) -> Option<&[T]> {
    if w < 49
        || !(24.0..(w - 24) as f64).contains(&u.round())
        || v.fract() != 0.
        || !(0.0..(image.len() / w) as f64).contains(&v)
    {
        return None;
    }
    let start = v as usize * w + u.round() as usize - 24;
    Some(&image[start..start + 49])
}

#[test]
fn fractional_rle_requires_finite_target() {
    assert!(fractional_rle(&[], 64, [32., 1.], f64::NAN).is_none());
}

// Only adjacent observed rows; no extrapolation across missing signal.
#[allow(dead_code)]
pub(super) fn fractional_rle(
    raw: &[u16],
    w: usize,
    [x, y]: [f64; 2],
    target: f64,
) -> Option<[f64; 2]> {
    if !target.is_finite() || (target - y).abs() > 1. || y.fract() != 0. {
        return None;
    }
    let at = |row| symmetric_center(raw, w, [x, row], 2);
    let a = at(y)?;
    let b = at(if target < y {
        target.floor()
    } else {
        target.ceil()
    })?;
    if (a - b).abs() > 2. {
        return None;
    }
    Some([a + (b - a) * (target - y).abs(), target])
}

#[test]
fn fractional_rle_needs_both_measured_rows() {
    let mut raw = [160u16; 192];
    raw[95..98].copy_from_slice(&[600, 960, 600]);
    assert_eq!(fractional_rle(&raw, 64, [32., 1.], 1.25), None);
    raw[160..163].copy_from_slice(&[600, 960, 600]);
    assert_eq!(
        fractional_rle(&raw, 64, [32., 1.], 1.25),
        Some([32.25, 1.25])
    );
    assert_eq!(fractional_rle(&raw, 64, [32., 1.], 2.1), None);
}

#[test]
fn capped_keeps_run_and_uses_low_bits() {
    let mut row = [40u8; 49];
    row[23..26].copy_from_slice(&[150, 247, 200]);
    row[29] = 255;
    assert_eq!(capped(&row, 49, [24., 0.], 0), Some(24.));
    row[23..26].copy_from_slice(&[60, 200, 60]);
    let mut raw = row.map(|v| u16::from(v) * 4);
    raw[25] += 3;
    assert!(capped(&raw, 49, [24., 0.], 2).unwrap() > 24.);
    row[23] = 40;
    row[25] = 40;
    assert_eq!(capped(&row, 49, [24., 0.], 0), None);
    row[13..24].fill(200);
    assert_eq!(capped(&row, 49, [24., 0.], 0), None);
}

#[test]
fn preserve_single_pixel_steps_in_both_directions() {
    for dx in [-1isize, 1] {
        let mut image = [40u8; 245];
        for (i, row) in image.chunks_mut(49).enumerate() {
            let x = if i < 3 { 24 } else { (24 + dx) as usize };
            row[x - 1..=x + 1].fill(200);
        }
        let uv = [24., 2.];
        assert_eq!(trace_center(&image, 49, uv, 0), Some(24. + dx as f64 / 3.));
        assert_eq!(guarded_center(&image, 49, uv, 0), Some(24.));
    }
}

#[test]
fn quantify_half_pixel_step_and_missing_support() {
    let mut image = [40u8; 245];
    for (i, row) in image.chunks_mut(49).enumerate() {
        row[23..26 + usize::from(i >= 3)].fill(200);
    }
    let uv = [24., 2.];
    // Known limitation: the half-pixel step still passes the line test.
    assert_eq!(guarded_center(&image, 49, uv, 0), Some(24.2));
    assert_eq!(step_center(&image, 49, uv, 0), Some(24.));
    image[..49].fill(40);
    assert_eq!(guarded_center(&image, 49, uv, 0), Some(24.));
}

#[test]
fn steps_survive_tilt_but_isolated_jitter_is_not_a_step() {
    for split in [2, 3] {
        for jump in [-0.5, 0.5] {
            let mut u = [23.6, 23.8, 24., 24.2, 24.4];
            for x in &mut u[split..] {
                *x += jump;
            }
            u[0] += 0.02;
            assert!(step_supported(u));
        }
    }
    assert!(!step_supported([23.6, 23.8, 24., 24.2, 24.4]));
    assert!(!step_supported([24., 24., 24.3, 24., 24.]));
}

/// Only borrow rows if all five measured centers support a straight trace.
/// The bound is an experimental pixel tolerance, not a sensor sigma.
pub(super) fn guarded_center<T: Copy + Into<u16>>(
    image: &[T],
    w: usize,
    [x, y]: [f64; 2],
    bits: u32,
) -> Option<f64> {
    five_center(image, w, [x, y], bits, false, capped)
}

pub(super) fn step_center<T: Copy + Into<u16>>(
    image: &[T],
    w: usize,
    uv: [f64; 2],
    bits: u32,
) -> Option<f64> {
    five_center(image, w, uv, bits, true, capped)
}

// Offline alternative: fit log(signal) with squared signal weights to
// approximate least squares in intensity space. Never drop a capped run.
#[allow(dead_code)] // Not enabled in the CLI replay.
pub(super) fn gaussian_center<T: Copy + Into<u16>>(
    image: &[T],
    w: usize,
    uv: [f64; 2],
    bits: u32,
) -> Option<f64> {
    five_center(image, w, uv, bits, false, gaussian_at)
}

fn gaussian_at<T: Copy + Into<u16>>(img: &[T], width: usize, pos: [f64; 2], b: u32) -> Option<f64> {
    let base = capped(img, width, pos, b)?;
    let origin = pos[0].round();
    Some(
        gaussian_row(window(img, width, pos)?, b, base - origin)
            .map(|x| origin + x)
            .unwrap_or(base),
    )
}

// Freeze row selection using only capped centers, even when the new
// estimator crosses the continuity threshold.
#[allow(dead_code)]
pub(super) fn fixed_gaussian_center<T: Copy + Into<u16>>(
    image: &[T],
    w: usize,
    [x, y]: [f64; 2],
    bits: u32,
) -> Option<f64> {
    let uv = [x, y];
    let mid = gaussian_at(image, w, uv, bits)?;
    let rows = [-2., -1., 0., 1., 2.].map(|dy| [x, y + dy]);
    let [Some(a), Some(b), Some(m), Some(c), Some(d)] = rows.map(|pos| capped(image, w, pos, bits))
    else {
        return Some(mid);
    };
    if !continuous_trace([a, b, m, c, d]) {
        return Some(mid);
    }
    let mut total = 0.;
    for pos in rows {
        total += gaussian_at(image, w, pos, bits)?;
    }
    Some(total / 5.)
}

fn gaussian_row<T: Copy + Into<u16>>(p: &[T], bits: u32, base: f64) -> Option<f64> {
    let weight = weights(p, bits);
    let lo = (13..24).rev().find(|&i| weight(i) == 0.)? + 1;
    let hi = (25..=35).find(|&i| weight(i) == 0.)?;
    if hi - lo < 5 {
        return None;
    }
    let bg = [12usize, 13, 14, 34, 35, 36]
        .into_iter()
        .map(|i| f64::from(p[i].into()))
        .sum::<f64>()
        / 6.;
    let mut s = [0.; 5];
    let mut t = [0.; 3];
    for i in lo..hi {
        let raw = p[i].into();
        let signal = f64::from(raw) - bg;
        if raw >= (256u16 << bits) - 1 || signal <= 0. {
            return None;
        }
        let x = i as f64 - 24.;
        let log = signal.ln();
        let mut term = signal * signal;
        for (j, moment) in s.iter_mut().enumerate() {
            *moment += term;
            if j < 3 {
                t[j] += term * log;
            }
            term *= x;
        }
    }
    let [s0, s1, s2, s3, s4] = s;
    let [t0, t1, t2] = t;
    let a = s2 - s1 * s1 / s0;
    let b = s3 - s1 * s2 / s0;
    let c = s4 - s2 * s2 / s0;
    let d = t1 - s1 * t0 / s0;
    let e = t2 - s2 * t0 / s0;
    let det = a * c - b * b;
    if det <= 0. {
        return None;
    }
    let lin = (d * c - e * b) / det;
    let quad = (a * e - b * d) / det;
    let mu = -lin / (2. * quad);
    if quad >= 0. || !(lo as f64 - 24. ..=hi as f64 - 25.).contains(&mu) || (mu - base).abs() > 0.5
    {
        return None;
    }
    let intercept = (t0 - lin * s1 - quad * s2) / s0;
    let error = (lo..hi)
        .map(|i| {
            let x = i as f64 - 24.;
            (f64::from(p[i].into()) - bg - (intercept + x * (lin + x * quad)).exp()).powi(2)
        })
        .sum::<f64>();
    (error <= 0.01 * s0).then_some(mu)
}

// Compare a straight line to two parallel segments split just before or
// after the center. Templates are unit steps projected off [1, y].
fn step_supported(u: [f64; 5]) -> bool {
    let mean = u.iter().sum::<f64>() / 5.;
    let slope = (2. * (u[4] - u[0]) + u[3] - u[1]) / 10.;
    let residual: [f64; 5] = std::array::from_fn(|i| u[i] - mean - slope * (i as f64 - 2.));
    let sse = residual.iter().map(|r| r * r).sum::<f64>();
    let templates = [[0., -0.3, 0.4, 0.1, -0.2], [0.2, -0.1, -0.4, 0.3, 0.]];
    templates.iter().any(|t| {
        let dot = residual.iter().zip(t).map(|(r, v)| r * v).sum::<f64>();
        // Both template squared norms are 0.3. Experimental: at least
        // 0.25 px jump and at least 90% reduction in squared residual.
        dot.abs() >= 0.25 * 0.3 && dot * dot >= 0.9 * sse * 0.3
    })
}

fn five_center<T: Copy + Into<u16>>(
    image: &[T],
    w: usize,
    [x, y]: [f64; 2],
    bits: u32,
    protect_step: bool,
    row_center: fn(&[T], usize, [f64; 2], u32) -> Option<f64>,
) -> Option<f64> {
    let at = |dy| row_center(image, w, [x, y + dy], bits);
    let mid = at(0.)?;
    let [Some(a), Some(b), Some(c), Some(d)] = [-2., -1., 1., 2.].map(at) else {
        return Some(mid);
    };
    if protect_step && step_supported([a, b, mid, c, d]) {
        return Some(mid);
    }
    Some(if continuous_trace([a, b, mid, c, d]) {
        (a + b + mid + c + d) / 5.
    } else {
        mid
    })
}

fn continuous_trace(rows: [f64; 5]) -> bool {
    trace_deviation(rows) <= 0.35
}

fn trace_deviation([a, b, mid, c, d]: [f64; 5]) -> f64 {
    let intercept = (a + b + mid + c + d) / 5.;
    let slope = (2. * (d - a) + c - b) / 10.;
    [a, b, mid, c, d]
        .iter()
        .enumerate()
        .map(|(i, u)| (u - intercept - slope * (i as f64 - 2.)).abs())
        .fold(0., f64::max)
}

// Offline sensitivity control: taper five-row support over 0.20..0.40 px.
#[allow(dead_code)]
pub(super) fn soft_center<T: Copy + Into<u16>>(
    image: &[T],
    w: usize,
    [x, y]: [f64; 2],
    bits: u32,
) -> Option<f64> {
    tapered(image, w, [x, y], bits, 0.4)
}

// Extra rows only assess the step model; they never enter the centroid.
#[allow(dead_code)]
pub(super) fn sustained_center<T: Copy + Into<u16>>(
    image: &[T],
    w: usize,
    [x, y]: [f64; 2],
    bits: u32,
) -> Option<f64> {
    let base = symmetric_center(image, w, [x, y], bits)?;
    let mut u = [0.; 9];
    for (i, v) in u.iter_mut().enumerate() {
        let Some(value) = capped(image, w, [x, y + (i as f64 - 4.)], bits) else {
            return Some(base);
        };
        *v = value;
    }
    let edge = step_weight(u);
    Some(base + edge * (u[4] - base))
}

#[derive(Clone, Copy)]
struct StepFit {
    weight: f64,
    split: usize,
    jump: f64,
}

fn step_weight(u: [f64; 9]) -> f64 {
    step_fit(u).map_or(0., |s| s.weight)
}

fn step_fit(u: [f64; 9]) -> Option<StepFit> {
    // Remove constant and slope from observations and both unit steps.
    let residual = |v: [f64; 9]| -> [f64; 9] {
        let mean = v.iter().sum::<f64>() / 9.;
        let slope = v
            .iter()
            .enumerate()
            .map(|(i, x)| (i as f64 - 4.) * x)
            .sum::<f64>()
            / 60.;
        std::array::from_fn(|i| v[i] - mean - slope * (i as f64 - 4.))
    };
    let r = residual(u);
    let energy = r.iter().map(|v| v * v).sum::<f64>();
    if energy == 0. {
        return None;
    }
    let ramp = |x: f64| {
        let t = x.clamp(0., 1.);
        t * t * (3. - 2. * t)
    };
    [4, 5]
        .into_iter()
        .map(|split| {
            let h = residual(std::array::from_fn(|i| if i >= split { 1. } else { 0. }));
            let norm = h.iter().map(|v| v * v).sum::<f64>();
            let dot = r.iter().zip(h).map(|(v, t)| v * t).sum::<f64>();
            let gain = dot * dot / (norm * energy);
            let weight = ramp((gain - 0.80) / 0.15) * ramp((dot.abs() / norm - 0.15) / 0.2);
            StepFit {
                weight,
                split,
                jump: dot / norm,
            }
        })
        .filter(|s| s.weight > 0.)
        .max_by(|a, b| a.weight.total_cmp(&b.weight))
}

fn trace_nine<T: Copy + Into<u16>>(
    image: &[T],
    w: usize,
    [x, y]: [f64; 2],
    bits: u32,
) -> Option<[f64; 9]> {
    let mut u = [0.; 9];
    for (i, v) in u.iter_mut().enumerate() {
        *v = capped(image, w, [x, y + (i as f64 - 4.)], bits)?;
    }
    Some(u)
}

#[allow(dead_code)]
pub(super) fn step_evidence<T: Copy + Into<u16>>(
    image: &[T],
    w: usize,
    uv: [f64; 2],
    bits: u32,
) -> Option<bool> {
    Some(step_fit(trace_nine(image, w, uv, bits)?).is_some())
}

// Only compare projected differences: a constant inter-camera column
// bias cancels. Both measured centers are retained if evidence is absent.
#[allow(dead_code)]
pub(super) fn stereo_step(
    jpeg: &[u8],
    rle: &[u16],
    w: usize,
    [x, y]: [f64; 2],
    [p, q]: [f64; 2],
    project: impl Fn(f64, f64) -> Option<(f64, f64)>,
) -> Option<[f64; 2]> {
    let a = trace_nine(jpeg, w, [x, y], 0)?;
    let b = trace_nine(rle, w, [p, q], 2)?;
    let first = step_fit(a)?;
    let second = step_fit(b)?;
    // Remove fitted step, then evaluate the shared slope at the split.
    let line = |u: [f64; 9], fit: StepFit| {
        let mut straight = u;
        for v in &mut straight[fit.split..] {
            *v -= fit.jump;
        }
        let slope = straight
            .iter()
            .enumerate()
            .map(|(i, x)| (i as f64 - 4.) * x)
            .sum::<f64>()
            / 60.;
        (straight.iter().sum::<f64>() / 9., slope)
    };
    let (mean, slope) = line(a, first);
    let dy = first.split as f64 - 4.5;
    let u = mean + slope * dy;
    let (x0, y0) = project(u, y + dy)?;
    let (x1, y1) = project(u + first.jump, y + dy)?;
    let row = q + second.split as f64 - 4.5;
    if !((y0 - row).abs() <= 0.75 && (y1 - row).abs() <= 0.75) {
        return None;
    }
    let (_, slope2) = line(b, second);
    let predicted = x1 - x0 - slope2 * (y1 - y0);
    if !(0.5..=2.).contains(&(predicted / second.jump)) {
        return None;
    }
    let weight = first.weight.min(second.weight);
    let s = symmetric_center(jpeg, w, [x, y], 0)?;
    let t = symmetric_center(rle, w, [p, q], 2)?;
    Some([s + weight * (a[4] - s), t + weight * (b[4] - t)])
}

// Same width as soft_center, midpoint at the guard threshold.
#[allow(dead_code)]
pub(super) fn symmetric_center<T: Copy + Into<u16>>(
    image: &[T],
    w: usize,
    uv: [f64; 2],
    bits: u32,
) -> Option<f64> {
    tapered(image, w, uv, bits, 0.45)
}

fn tapered<T: Copy + Into<u16>>(
    image: &[T],
    w: usize,
    [x, y]: [f64; 2],
    bits: u32,
    end: f64,
) -> Option<f64> {
    let at = |dy| capped(image, w, [x, y + dy], bits);
    let mid = at(0.)?;
    let [Some(a), Some(b), Some(c), Some(d)] = [-2., -1., 1., 2.].map(at) else {
        return Some(mid);
    };
    let dev = trace_deviation([a, b, mid, c, d]);
    let t = ((end - dev) / 0.2).clamp(0., 1.);
    let weight = t * t * (3. - 2. * t);
    let mean = (a + b + mid + c + d) / 5.;
    Some(if t == 1. {
        mean
    } else {
        mid + weight * (mean - mid)
    })
}

/// Offline local line fit. Keep the central run at missing or bent traces.
pub(super) fn trace_center<T: Copy + Into<u16>>(
    image: &[T],
    w: usize,
    [x, y]: [f64; 2],
    bits: u32,
) -> Option<f64> {
    let at = |v| capped(image, w, [x, v], bits);
    let mid = at(y)?;
    if let (Some(a), Some(b)) = (at(y - 1.), at(y + 1.))
        && (a - mid).abs().max((b - mid).abs()) <= 2.
        && ((a + b) * 0.5 - mid).abs() <= 0.5
    {
        return Some((a + mid + b) / 3.);
    }
    Some(mid)
}

#[test]
fn trace_respects_missing_rows_and_discontinuities() {
    let mut image = [40u8; 147];
    for row in image.chunks_mut(49) {
        row[23..26].fill(200);
    }
    image[49 + 26] = 200;
    let center = |p: &[u8], y| trace_center(p, 49, [24., y], 0);
    assert_eq!(center(&image, 1.), Some(24. + 0.5 / 3.));
    assert_eq!(center(&image, 0.), Some(24.));
    image[98..].fill(40);
    assert_eq!(center(&image, 1.), Some(24.5));
    image[98 + 20..98 + 25].fill(200);
    assert_eq!(center(&image, 1.), Some(24.5));
    assert_eq!(center(&[40; 147], 1.), None);
}

fn weights<T: Copy + Into<u16>>(p: &[T], bits: u32) -> impl Fn(usize) -> f64 + '_ {
    let gray = move |i: usize| p[i].into() >> bits;
    move |i: usize| {
        let side = |a, b, c| gray(a).min(gray(b)).min(gray(c));
        let bg = side(i - 5, i - 9, i - 13).max(side(i + 5, i + 9, i + 13));
        let threshold = (bg + 8).max(16);
        let low = if bits == 2 {
            (f64::from(p[i].into() & 3) - 1.5) / 4.
        } else {
            0.
        };
        if gray(i) < threshold {
            0.
        } else {
            f64::from(gray(i) + 1 - threshold) + low
        }
    }
}

/// Test only: limit the leverage of bright pixels without changing the run.
pub(super) fn capped<T: Copy + Into<u16>>(
    image: &[T],
    w: usize,
    uv: [f64; 2],
    bits: u32,
) -> Option<f64> {
    let weight = weights(window(image, w, uv)?, bits);
    if weight(24) == 0. {
        return None;
    }
    let lo = (13..24).rev().find(|&i| weight(i) == 0.)? + 1;
    let hi = (25..=35).find(|&i| weight(i) == 0.)?;
    if hi - lo < 2 {
        return None;
    }
    let cap = (lo..hi).map(&weight).fold(0., f64::max) * 0.5;
    let (mut sum, mut moment) = (0., 0.);
    for i in lo..hi {
        let v = weight(i).min(cap);
        moment += (i as f64 - 24.) * v;
        sum += v;
    }
    Some(uv[0].round() + moment / sum)
}
