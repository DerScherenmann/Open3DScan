const BINS: usize = 96;

/// Estimate the circular shift from IR1 to IR2 in pixels. The global column
/// profile can match unrelated reflections, so never resync on that alone.
pub(super) fn detect_ir1_horizontal_wrap(
    ir1: &[u8],
    ir2: &[u8],
    width: u32,
    height: u32,
) -> Option<i32> {
    let w = width as usize;
    let h = height as usize;
    if w < BINS || h < 32 || ir1.len().min(ir2.len()) < w.checked_mul(h)? {
        return None;
    }
    let mut p1 = [0.0f64; BINS];
    let mut p2 = [0.0f64; BINS];
    let mut y = 16usize;
    while y < h {
        let row = y * w;
        let mut x = 0usize;
        while x < w {
            let b = (x * BINS) / w;
            let v1 = ir1[row + x];
            if v1 > 30 {
                p1[b] += f64::from(v1 - 30);
            }
            let v2 = ir2[row + x];
            if v2 > 30 {
                p2[b] += f64::from(v2 - 30);
            }
            x += 4;
        }
        y += 32;
    }
    let m1 = p1.iter().sum::<f64>() / BINS as f64;
    let m2 = p2.iter().sum::<f64>() / BINS as f64;
    let mut n1 = 0.0f64;
    let mut n2 = 0.0f64;
    for b in 0..BINS {
        p1[b] -= m1;
        p2[b] -= m2;
        n1 += p1[b] * p1[b];
        n2 += p2[b] * p2[b];
    }
    let denom = (n1 * n2).sqrt();
    if denom < 1e-3 {
        return None;
    }
    let inv_d = 1.0 / denom;
    let mut best_normal = f64::NEG_INFINITY;
    let mut best_wrap = f64::NEG_INFINITY;
    let mut best_wrap_lag = 0i32;
    for lag in -(BINS as i32 / 2)..(BINS as i32 / 2) {
        let mut dot = 0.0f64;
        for i in 0..BINS {
            let j = (i as i32 - lag).rem_euclid(BINS as i32) as usize;
            dot += p1[j] * p2[i];
        }
        let corr = dot * inv_d;
        // Normal Raptor stereo disparity sits around -3 bins (-60 px) and stays within
        // -15..=+9 bins (-300..+180 px) across the full 140..550 mm working range.
        if (-15..=9).contains(&lag) {
            if corr > best_normal {
                best_normal = corr;
            }
        } else if (lag <= -18 || lag >= 12) && corr > best_wrap {
            best_wrap = corr;
            best_wrap_lag = lag;
        }
    }
    if best_wrap > best_normal + 0.18
        && best_wrap > 0.42
        && corroborated(ir1, ir2, w, h, best_wrap_lag)
    {
        Some((f64::from(best_wrap_lag) * w as f64 / BINS as f64).round() as i32)
    } else {
        None
    }
}

// Signed edges ignore a uniform background. Do not form an edge across
// either image boundary: such an edge could be caused by the readout itself.
fn edges(row: &[u8]) -> [f32; BINS] {
    let mut bins = [0.0; BINS];
    for x in (0..row.len()).step_by(4) {
        bins[x * BINS / row.len()] += f32::from(row[x].saturating_sub(30));
    }
    for i in 0..BINS - 1 {
        bins[i] = bins[i + 1] - bins[i];
    }
    bins
}

fn matches(a: &[f32], b: &[f32]) -> bool {
    let (mut aa, mut bb, mut dot) = (0.0, 0.0, 0.0);
    let mut rise = false;
    let mut fall = false;
    for (&x, &y) in a.iter().zip(b) {
        aa += x * x;
        bb += y * y;
        dot += x * y;
        // Both flanks must agree: a single spot cut in two by the seam
        // must not count as independent evidence on both sides.
        rise |= x > 30.0 && y > 30.0;
        fall |= x < -30.0 && y < -30.0;
    }
    rise && fall && dot > 0.55 * (aa * bb).sqrt()
}

fn corroborated(ir1: &[u8], ir2: &[u8], w: usize, h: usize, lag: i32) -> bool {
    let split = lag.rem_euclid(BINS as i32) as usize;
    let cut = BINS - split;
    let mut left = 0;
    let mut right = 0;
    let mut wrap_rows = 0;
    let mut normal_rows = 0;
    for y in (16..h).step_by(32) {
        let a = edges(&ir1[y * w..(y + 1) * w]);
        let b = edges(&ir2[y * w..(y + 1) * w]);
        // Positive lags wrap into the left part of IR2; negative into the right.
        let l = matches(&a[cut..BINS - 1], &b[..split - 1]);
        let r = matches(&a[..cut - 1], &b[split..BINS - 1]);
        left += usize::from(l);
        right += usize::from(r);
        wrap_rows += usize::from(l || r);

        // Count each row once, irrespective of brightness. Ordinary disparity
        // is not circular: compare only the overlapping edges at each lag.
        if (-15_i32..=9).any(|dx| {
            let x = (-dx).max(0) as usize;
            let z = dx.max(0) as usize;
            matches(&a[x..BINS - 1 - z], &b[z..BINS - 1 - x])
        }) {
            normal_rows += 1;
        }
    }
    left >= 3 && right >= 3 && wrap_rows > normal_rows
}

#[cfg(test)]
mod tests {
    use super::*;

    const W: usize = 1920;
    const H: usize = 1200;

    fn spot(img: &mut [u8], x: usize, y: usize, radius: usize, level: u8) {
        for row in y - radius..=y + radius {
            for col in x - radius..=x + radius {
                if row.abs_diff(y).pow(2) + col.abs_diff(x).pow(2) <= radius * radius {
                    img[row * W + col] = level;
                }
            }
        }
    }

    fn scene() -> Vec<u8> {
        let mut a = vec![12; W * H];
        for (x, y, r, v) in [
            (84, 160, 50, 175),
            (314, 450, 59, 135),
            (702, 990, 86, 191),
            (1010, 370, 44, 240),
            (1270, 860, 74, 164),
            (1720, 540, 65, 215),
        ] {
            spot(&mut a, x, y, r, v);
        }
        a
    }

    fn shifted(a: &[u8], dx: i32) -> Vec<u8> {
        let mut b = a.to_vec();
        for row in b.chunks_exact_mut(W) {
            row.rotate_right(dx.rem_euclid(W as i32) as usize);
        }
        b
    }

    fn detect(a: &[u8], b: &[u8]) -> Option<i32> {
        detect_ir1_horizontal_wrap(a, b, W as u32, H as u32)
    }

    #[test]
    fn matching_columns_in_unrelated_rows_do_not_confirm_a_wrap() {
        let a = scene();
        let mut b = shifted(&a, 840);
        // Preserve the column sums on the wrapped side but scramble its rows.
        for y in 0..H / 2 {
            for x in 0..840 {
                b.swap(y * W + x, (y + H / 2) * W + x);
            }
        }
        assert_eq!(detect(&a, &b), None);
    }

    #[test]
    fn one_reflection_is_not_a_wrap_even_in_the_same_rows() {
        let mut a = vec![10; W * H];
        spot(&mut a, 900, 740, 72, 160);
        for dx in [-460, 840] {
            assert_eq!(detect(&a, &shifted(&a, dx)), None);
        }
    }

    #[test]
    fn confirms_both_directions_with_exposure_and_sub_bin_offset() {
        let a = scene();
        for (dx, expected) in [(-464, -460), (843, 840)] {
            let mut b = shifted(&a, dx);
            for v in &mut b {
                *v = *v / 2 + 9;
            }
            assert_eq!(detect(&a, &b), Some(expected));
        }
    }

    #[test]
    fn ordinary_disparity_and_missing_signal_do_not_trigger() {
        let a = scene();
        for dx in [-300, -60, 0, 180] {
            assert_eq!(detect(&a, &shifted(&a, dx)), None);
        }
        assert_eq!(detect(&a, &vec![12; W * H]), None);
        assert_eq!(detect(&a, &a[..W * H - 1]), None);
    }

    #[test]
    fn normal_stereo_rows_outvote_two_bright_false_matches() {
        let mut a = vec![10; W * H];
        for i in 0..10 {
            spot(&mut a, 250 + 143 * i, 80 + 80 * i, 34, 72);
        }
        let mut b = shifted(&a, -60);
        for (x, y) in [(400, 920), (1450, 1110)] {
            spot(&mut a, x, y, 76, 240);
            spot(&mut b, (x + 840) % W, y, 76, 240);
        }
        assert_eq!(detect(&a, &b), None);
    }

    #[test]
    fn a_single_spot_straddling_the_seam_is_not_two_features() {
        let mut a = vec![10; W * H];
        spot(&mut a, 1080, 740, 85, 200);
        assert_eq!(detect(&a, &shifted(&a, 840)), None);
    }
}
