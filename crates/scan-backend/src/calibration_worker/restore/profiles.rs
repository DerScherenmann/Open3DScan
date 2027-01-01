//! Offline profile diagnostics only. Never change stripe eligibility.
include!("../../../../../tools/cbr1_profile.rs");

/// Offline choice of estimator only; full-scale code does not prove sensor clipping.
pub(super) fn try_mixed(rle: &[u16], jpeg: &[u8], w: usize, a: [f64; 2], b: [f64; 2]) -> bool {
    match (measure(rle, w, a), measure(jpeg, w, b)) {
        (Some((x, _, _)), Some((y, _, _))) => x < 1023. || y < 255.,
        _ => false,
    }
}

#[test]
fn mixed_center_requires_both_profiles_and_at_least_one_below_full_scale() {
    let mut rle = [1023u16; 17];
    let jpeg = [255u8; 17];
    let uv = [8., 0.];
    assert!(!try_mixed(&rle, &jpeg, 17, uv, uv));
    rle.fill(1022);
    assert!(try_mixed(&rle, &jpeg, 17, uv, uv));
    assert!(!try_mixed(&rle, &jpeg, 17, uv, [0., 0.]));
}

pub(super) fn half_center<T: Copy + Into<f64>>(image: &[T], w: usize, uv: [f64; 2]) -> Option<f64> {
    let [l, r] = measure(image, w, uv)?.2?;
    Some(uv[0].round() - 8. + (l + r) * 0.5)
}

include!("../../../../../tools/cbr1_trace.rs");

#[test]
fn weak_run_uses_total_signal_not_just_the_central_pixel() {
    let mut row = [40u8; 49];
    row[24..26].copy_from_slice(&[50, 50]);
    row[29..32].copy_from_slice(&[80, 200, 80]);
    assert_eq!(satellite(&row, 49, [24., 0.], 0), None);
    assert_eq!(weak_run(&row, 49, [24., 0.], 0, 3), Some(30.));
    row[25] = 90;
    assert_eq!(weak_run(&row, 49, [24., 0.], 0, 3), None);
}

#[test]
fn full_context_recovers_a_run_touching_the_old_window() {
    let mut row = [40u8; 65];
    row[32] = 50;
    row[35..44].fill(200);
    assert_eq!(weak_run(&row, 65, [32., 0.], 0, 3), None);
    assert_eq!(context_run(&row, 65, [32., 0.], 0, 3, 32), Some(39.));
    row[44..52].fill(200);
    assert_eq!(context_run(&row, 65, [32., 0.], 0, 3, 32), None);
}

/// Diagnostic only. Replay adaptive thresholds on complete runs; do not
/// count a run clipped at either boundary of the valid background taps.
pub(super) fn satellite<T: Copy + Into<u16>>(
    image: &[T],
    w: usize,
    uv: [f64; 2],
    bits: u32,
) -> Option<f64> {
    weak_run(image, w, uv, bits, 1)
}

pub(super) fn weak_run<T: Copy + Into<u16>>(
    image: &[T],
    w: usize,
    uv: [f64; 2],
    bits: u32,
    max_width: usize,
) -> Option<f64> {
    context_run(image, w, uv, bits, max_width, 24)
}

pub(super) fn context_run<T: Copy + Into<u16>>(
    image: &[T],
    w: usize,
    uv: [f64; 2],
    bits: u32,
    max_width: usize,
    radius: usize,
) -> Option<f64> {
    let [u, v] = uv;
    if !matches!(radius, 24 | 32)
        || w <= 2 * radius
        || !(radius as f64..(w - radius) as f64).contains(&u.round())
        || v.fract() != 0.
        || !(0.0..(image.len() / w) as f64).contains(&v)
    {
        return None;
    }
    let start = v as usize * w + u.round() as usize - radius;
    let p = &image[start..=start + 2 * radius];
    let end = 2 * radius - 13;
    let weight = weights(p, bits);
    if weight(radius) == 0. {
        return None;
    }
    let (mut lo, mut hi) = (radius, radius);
    while lo > 13 && weight(lo - 1) > 0. {
        lo -= 1;
    }
    while hi < end && weight(hi + 1) > 0. {
        hi += 1;
    }
    if lo == 13 || hi == end || hi - lo + 1 > max_width {
        return None;
    }
    let center: f64 = (lo..=hi).map(&weight).sum();
    let mut other = None;
    let mut i = 13;
    while i <= end {
        if weight(i) == 0. {
            i += 1;
            continue;
        }
        let start = i;
        let (mut sum, mut moment) = (0., 0.);
        while i <= end && weight(i) > 0. {
            let val = weight(i);
            sum += val;
            moment += val * i as f64;
            i += 1;
        }
        if start == 13 || i > end || i - start < 3 || sum < 10. * center {
            continue;
        }
        let x = uv[0].round() - radius as f64 + moment / sum;
        if (3.0..=8.0).contains(&(x - uv[0]).abs()) {
            if other.is_some() {
                return None;
            }
            other = Some(x);
        }
    }
    other
}

#[test]
fn resolve_groups_never_steals_or_applies_partial_moves() {
    let a = [10., 2.];
    let b = [10., 3.];
    let c = [10., 4.];
    let source = [a, a, c, c];
    let plan = |targets: [Option<[f64; 2]>; 4]| resolve_groups(&source, &targets);
    assert_eq!(plan([Some(a), Some(b), None, None]), vec![(1, b)]);
    assert!(plan([None, Some(b), None, None]).is_empty());
    assert!(plan([Some(a), Some(c), None, None]).is_empty());
    assert!(plan([Some(a), Some(b), Some(b), Some(c)]).is_empty());
    assert!(plan([Some(b), Some(b), None, None]).is_empty());
}

#[test]
fn shared_hits_preserve_indices_and_separate_rows() {
    let uv = [[101., 5.], [101., 6.], [101., 5.], [102., 5.], [101., 5.]];
    assert_eq!(shared_hits(uv), vec![vec![0, 2, 4]]);
    assert!(shared_hits([[1., 2.], [1.1, 2.]]).is_empty());
}

/// Conservative simultaneous proposals: every member must have its own measured
/// target. Reserve original positions even for groups that might move away.
pub(super) fn resolve_groups(
    source: &[[f64; 2]],
    targets: &[Option<[f64; 2]>],
) -> Vec<(usize, [f64; 2])> {
    assert_eq!(source.len(), targets.len());
    let key = |uv: [f64; 2]| uv.map(f64::to_bits);
    let occupied: std::collections::BTreeSet<_> = source.iter().copied().map(key).collect();
    let mut claims = std::collections::BTreeMap::new();
    for &uv in targets.iter().flatten() {
        *claims.entry(key(uv)).or_insert(0usize) += 1;
    }
    let mut moves = Vec::new();
    for group in shared_hits(source.iter().copied()) {
        if group.iter().all(|&j| {
            targets[j].is_some_and(|uv| {
                claims[&key(uv)] == 1 && (uv == source[j] || !occupied.contains(&key(uv)))
            })
        }) {
            for j in group {
                let uv = targets[j].unwrap();
                if uv != source[j] {
                    moves.push((j, uv));
                }
            }
        }
    }
    moves
}

/// Exact reuse of a measured peak within one pose, not mere proximity.
pub(super) fn shared_hits(hits: impl IntoIterator<Item = [f64; 2]>) -> Vec<Vec<usize>> {
    let mut groups = std::collections::BTreeMap::new();
    for (j, [x, y]) in hits.into_iter().enumerate() {
        assert!(x.is_finite() && y.is_finite());
        groups
            .entry((y.to_bits(), x.to_bits()))
            .or_insert_with(Vec::new)
            .push(j);
    }
    groups.into_values().filter(|v| v.len() > 1).collect()
}

#[test]
fn bracket_needs_two_unique_actual_rows() {
    let rows = [vec![], vec![32.], vec![33.], vec![32., 33.]];
    let mut raw = [160u16; 256];
    raw[95..98].copy_from_slice(&[600, 960, 600]);
    raw[160..163].copy_from_slice(&[600, 960, 600]);
    let sample = |t| measured_bracket(&raw, 64, &rows, [32., 3.], t, |x| x);
    assert_eq!(sample(1.25), Some([32.25, 1.25]));
    assert_eq!(sample(2.5), None);
    assert_eq!(sample(0.9), None);
    assert_eq!(
        measured_bracket(&raw, 64, &rows, [32., 4.], 1.25, |x| x),
        None
    );
}

#[test]
fn projected_peak_requires_measured_unambiguous_row() {
    let rows = [vec![15.], vec![14.9, 15.1], vec![15.3]];
    assert_eq!(projected_peak(&rows, 15., 1.8), Some([15.3, 2.]));
    for y in [-0.1, 0.5, 1., 2.7, f64::NAN] {
        assert_eq!(projected_peak(&rows, 15., y), None);
    }
    assert_eq!(projected_peak(&rows, 12., 0.), None);
}

/// Return raw coordinates; detected row peaks and the source are calibrated coordinates.
pub(super) fn measured_bracket(
    raw: &[u16],
    w: usize,
    rows: &[Vec<f64>],
    [x, y]: [f64; 2],
    target: f64,
    flip: impl Fn(f64) -> f64,
) -> Option<[f64; 2]> {
    if (target - y).abs() > 2. {
        return None;
    }
    let at = |row| {
        let [p, q] = projected_peak(rows, x, row)?;
        symmetric_center(raw, w, [flip(p), q], 2)
    };
    let a = at(target.floor())?;
    let b = at(target.ceil())?;
    if (a - b).abs() > 2. {
        return None;
    }
    Some([a + (b - a) * target.fract(), target])
}

/// Reacquire on the nearest measured row; no edge clamping or tie breaking.
pub(super) fn projected_peak(rows: &[Vec<f64>], x: f64, y: f64) -> Option<[f64; 2]> {
    if !(0.0..rows.len() as f64).contains(&y) || y.fract() == 0.5 {
        return None;
    }
    let row = y.round() as usize;
    let mut peaks = rows.get(row)?.iter().filter(|&&p| (p - x).abs() <= 2.);
    let u = *peaks.next()?;
    peaks.next().is_none().then_some([u, row as f64])
}

/// No input-order tie breaking and no sharing even on just one camera.
pub(super) fn unclaimed(
    target: [[f64; 2]; 2],
    others: impl IntoIterator<Item = [[f64; 2]; 2]>,
) -> bool {
    !others.into_iter().any(|pair| {
        target
            .iter()
            .zip(pair)
            .any(|(&[u, v], [x, y])| v == y && (u - x).abs() <= 0.5)
    })
}

/// The two adjacent scanlines must predict the current column unambiguously.
pub(super) fn supported(x: f64, above: &[f64], below: &[f64]) -> bool {
    let mut mid = 0.;
    for row in [above, below] {
        let mut near = row.iter().filter(|&&u| (u - x).abs() <= 2.);
        let Some(&u) = near.next() else {
            return false;
        };
        if near.next().is_some() {
            return false;
        }
        mid += 0.5 * u;
    }
    (mid - x).abs() <= 0.5
}

#[test]
fn satellite_requires_an_isolated_sample_and_unique_stronger_neighbour() {
    let mut row = [40u8; 49];
    row[24] = 50;
    row[28..31].copy_from_slice(&[80, 200, 80]);
    assert_eq!(satellite(&row, 49, [24., 0.], 0), Some(29.));
    assert_eq!(satellite(&row, 49, [29., 0.], 0), None);
    let ten = row.map(|p| u16::from(p) * 4 + 2);
    assert_eq!(satellite(&ten, 49, [24., 0.], 2), Some(29.));
    row[18..21].copy_from_slice(&[80, 200, 80]);
    assert_eq!(satellite(&row, 49, [24., 0.], 0), None);
}

#[test]
fn claims_on_either_camera_veto_both_competing_proposals() {
    let target = [[10., 4.], [50., 5.]];
    let rival = [[12., 4.], [50.2, 5.]];
    let other_row = [[10., 3.], [50., 4.]];
    assert!(unclaimed(target, [other_row]));
    assert!(!unclaimed(target, [other_row, rival]));
    assert!(!unclaimed(rival, [target]));
}

#[test]
fn row_support_requires_one_continuous_trace_on_both_sides() {
    assert!(supported(10., &[9.5], &[10.5]));
    assert!(!supported(10., &[], &[10.5]));
    assert!(!supported(10., &[9.5, 11.], &[10.5]));
    assert!(!supported(10., &[11.5], &[11.5]));
}

#[test]
fn raw_window_never_crosses_row_boundaries() {
    let image: Vec<u16> = (0..100).collect();
    assert_eq!(window(&image, 50, [24.7, 1.]), Some(&image[51..100]));
    assert_eq!(window(&image, 50, [23., 1.]), None);
    assert_eq!(window(&image, 50, [26., 0.]), None);
    assert_eq!(window(&image, 50, [25., 0.1]), None);
    assert_eq!(window(&image, 0, [25., 0.]), None);
}

#[test]
fn half_height_center_is_mirror_symmetric_and_preserves_missing_edges() {
    let mut row = [10u16; 21];
    row[8..13].copy_from_slice(&[30, 70, 110, 90, 50]);
    // Half-height 60 DN: crossings at 8.75 and 11.75.
    let center = |p: &[u16]| half_center(p, 21, [10.1, 0.]).unwrap();
    assert_eq!(center(&row), 10.25);
    row.reverse();
    assert_eq!(center(&row), 9.75);
    assert_eq!(half_center(&[10u8; 21], 21, [10., 0.]), None);
}

#[test]
fn stripe_profile_keeps_clipping_and_missing_width_distinct() {
    let mut row = [10u16; 17];
    row[6..11].copy_from_slice(&[30, 60, 110, 60, 30]);
    assert_eq!(profile(&row, 17, [8., 0.], 110), Some([110., 10., 2., 1.]));
    assert_eq!(profile(&row, 17, [8., 0.], 1023), Some([110., 10., 2., 0.]));
    assert!(profile(&row, 17, [0., 0.], 1023).is_none());
    assert!(profile(&row, 17, [8., 0.5], 1023).is_none());
    assert!(profile(&[10u8; 17], 17, [8., 0.], 255).unwrap()[2].is_nan());
}
