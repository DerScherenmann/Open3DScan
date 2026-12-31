/// Peak DN, flank background DN, half-prominence width in pixels, full-scale flag.
/// Missing crossings remain NaN; retain the observation and other measurements.
pub(super) fn profile<T: Copy + Into<f64>>(
    image: &[T],
    w: usize,
    uv: [f64; 2],
    max: u16,
) -> Option<[f64; 4]> {
    let (top, bg, edges) = measure(image, w, uv)?;
    let width = edges.map_or(f64::NAN, |[l, r]| r - l);
    Some([top, bg, width, if top == f64::from(max) { 1. } else { 0. }])
}

fn measure<T: Copy + Into<f64>>(
    image: &[T],
    w: usize,
    [u, v]: [f64; 2],
) -> Option<(f64, f64, Option<[f64; 2]>)> {
    if w < 17
        || !(8.0..(w - 8) as f64).contains(&u.round())
        || v.fract() != 0.
        || v < 0.
        || v >= (image.len() / w) as f64
    {
        return None;
    }
    let start = v as usize * w + u.round() as usize - 8;
    let p = |i: usize| -> f64 { image[start + i].into() };
    let bg = (p(0) + p(1) + p(15) + p(16)) / 4.;
    let peak = (6..=10).max_by(|&a, &b| p(a).total_cmp(&p(b)))?;
    let top = p(peak);
    let half = (top + bg) * 0.5;
    let crossing =
        |i: usize, j: usize| i as f64 + (j as f64 - i as f64) * (half - p(i)) / (p(j) - p(i));
    let left = (0..peak).rev().find(|&i| p(i) < half);
    let right = (peak + 1..17).find(|&i| p(i) < half);
    let edges = match (left, right) {
        (Some(l), Some(r)) if top > bg => Some([crossing(l, l + 1), crossing(r, r - 1)]),
        _ => None,
    };
    Some((top, bg, edges))
}
