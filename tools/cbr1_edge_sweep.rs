//! Offline synthetic test, no device noise or optical calibration implied.
#[path = "cbr1_trace.rs"]
mod trace;

#[test]
fn distinguish_missing_support_from_no_step() {
    let rows = wide(0., 0., 1.7, 1, 0., 0., 17);
    assert_eq!(trace::step_evidence(&rows, 49, [24., 4.], 2), Some(false));
    assert_eq!(trace::step_evidence(&rows, 49, [24., 3.], 2), None);
    let edge = wide(0., 0., 1.7, 1, 0.5, 0., 17);
    assert_eq!(trace::step_evidence(&edge, 49, [24., 4.], 2), Some(true));
}

#[test]
fn mirrored_stereo_sweep_includes_unconfirmed_cases() {
    let uv = [24., 4.];
    for jump in [0., 0.25, 0.5, 1.] {
        let mut n = 0u32;
        let mut accepted = 0;
        let mut errors = [0.; 2];
        for i in 0..32 {
            let phase = (f64::from(i) + 0.5) / 32. - 0.5;
            for slope in [-0.4, -0.2, 0., 0.2, 0.4] {
                for width in [0.8, 1.3, 2.] {
                    for side in [-1, 1] {
                        for sign in [-1., 1.] {
                            let a = wide(phase, slope, width, side, sign * jump, 3., 17 + n)
                                .map(|p| (p >> 2) as u8);
                            let b = wide(-phase, -slope, width, side, -sign * jump, 3., 99173 + n);
                            let base = [
                                trace::symmetric_center(&a, 49, uv, 0).unwrap(),
                                trace::symmetric_center(&b, 49, uv, 2).unwrap(),
                            ];
                            let pair =
                                trace::stereo_step(&a, &b, 49, uv, uv, |x, y| Some((48. - x, y)));
                            accepted += usize::from(pair.is_some());
                            for (e, [u, v]) in errors.iter_mut().zip([base, pair.unwrap_or(base)]) {
                                *e += (u - v - 2. * phase).powi(2);
                            }
                            n += 1;
                        }
                    }
                }
            }
        }
        let rms = errors.map(|s| (s / f64::from(n)).sqrt());
        eprintln!("jump={jump} n={n} accepted={accepted} disparity_rms={rms:?}");
        assert_eq!(n, 1920);
        if jump == 0. {
            assert_eq!(accepted, 0);
        } else {
            assert!(rms[1] < rms[0]);
        }
    }
}

#[test]
fn stereo_step_requires_projected_sign_and_row() {
    let a = wide(0., 0., 1.7, 1, 0.5, 0., 17);
    let b = wide(0., 0., 1.7, 1, -0.5, 0., 17);
    let uv = [24., 4.];
    let fit = |other: &[u16], dy: f64| {
        trace::stereo_step(&a.map(|v| (v >> 2) as u8), other, 49, uv, uv, |x, y| {
            Some((48. - x, y + dy))
        })
    };
    assert!(fit(&b, 0.).is_some());
    assert!(fit(&a, 0.).is_none());
    assert!(fit(&b, 2.).is_none());
    assert!(fit(&b[..245], 0.).is_none());
}

#[test]
fn sustained_step_not_bridged_but_missing_context_keeps_symmetric() {
    for side in [-1, 1] {
        for jump in [-0.5, 0.5] {
            let f = wide(0.31, 0.2, 1.7, side, jump, 0., 17);
            let u = trace::sustained_center(&f, 49, [24., 4.], 2).unwrap();
            assert!((u - 24.31).abs() < 0.04, "{side} {jump} {u}");
            let short = &f[98..343];
            assert_eq!(
                trace::sustained_center(short, 49, [24., 2.], 2),
                trace::symmetric_center(short, 49, [24., 2.], 2)
            );
        }
    }
}

// Preserve the original five input rows (including noise) for all controls.
fn wide(
    phase: f64,
    slope: f64,
    width: f64,
    side: i32,
    jump: f64,
    noise: f64,
    seed: u32,
) -> [u16; 441] {
    let mut image = [0; 441];
    image[98..343].copy_from_slice(&render(phase, slope, width, side, jump, noise, seed));
    for (dy, start) in [(-4, 0usize), (4, 343)] {
        let shift = if side * dy > 0 { jump } else { 0. };
        let rows = render(
            phase + shift + slope * f64::from(dy),
            slope,
            width,
            side,
            0.,
            noise,
            seed.wrapping_add(start as u32 + 777),
        );
        let first = if dy < 0 { 98 } else { 49 };
        image[start..start + 98].copy_from_slice(&rows[first..first + 98]);
    }
    image
}

#[test]
fn halfway_at_old_threshold() {
    let f = render(0.31, 0., 1.7, 1, 0.875, 0., 17);
    let u = trace::symmetric_center(&f, 49, [24., 2.], 2).unwrap();
    let mid = trace::capped(&f, 49, [24., 2.], 2).unwrap();
    assert!((u - mid - 0.175).abs() < 0.01, "{u} {mid}");
}

#[test]
fn no_abrupt_switch_near_guard_threshold() {
    for bits in [0, 2] {
        let mut last: Option<f64> = None;
        for i in 700..=1100 {
            let frame =
                render(0.31, 0., 1.7, 1, f64::from(i) / 1000., 0., 17).map(|p| p >> (2 - bits));
            let u = trace::soft_center(&frame, 49, [24., 2.], bits).unwrap();
            if let Some(prev) = last {
                assert!((prev - u).abs() < 0.05, "{bits} {i} {prev} {u}");
            }
            last = Some(u);
        }
    }
}

#[test]
fn fixed_support_uses_guard_decision_near_jump() {
    for i in 800..1000 {
        let frame = render(0.31, 0., 1.7, 1, f64::from(i) / 1000., 0., 17);
        let uv = [24., 2.];
        let mid = trace::capped(&frame, 49, uv, 2).unwrap();
        let single = |row: usize| {
            trace::gaussian_center(&frame[row * 49..row * 49 + 49], 49, [24., 0.], 2).unwrap()
        };
        let expected = if trace::guarded_center(&frame, 49, uv, 2).unwrap() == mid {
            single(2usize)
        } else {
            (0..5usize).map(single).sum::<f64>() / 5.
        };
        let actual = trace::fixed_gaussian_center(&frame, 49, uv, 2).unwrap();
        assert!((actual - expected).abs() < 1e-10, "{i} {actual} {expected}");
    }
}

#[test]
fn gaussian_preserves_phase_and_falls_back_at_full_scale() {
    for bits in [0, 2] {
        let mut frame = render(0.31, 0., 1.7, 1, 0., 0., 17).map(|p| p >> (2 - bits));
        let uv = [24., 2.];
        let fit = trace::gaussian_center(&frame, 49, uv, bits).unwrap();
        assert!((fit - 24.31).abs() < 0.006, "{fit}");
        for row in frame.chunks_mut(49) {
            row[24] = 1023 >> (2 - bits);
        }
        assert_eq!(
            trace::gaussian_center(&frame, 49, uv, bits),
            trace::guarded_center(&frame, 49, uv, bits)
        );
    }
}

fn sweep(jump: f64, noise: f64, bits: u32) -> [Vec<f64>; 8] {
    let mut scores: [Vec<f64>; 8] = Default::default();
    for i in 0..32 {
        let phase = (f64::from(i) + 0.5) / 32. - 0.5;
        for slope in [-0.4, -0.2, 0., 0.2, 0.4] {
            for width in [0.8, 1.3, 2.] {
                for side in [-1, 1] {
                    for sign in [-1., 1.] {
                        let frame = wide(
                            phase,
                            slope,
                            width,
                            side,
                            sign * jump,
                            noise,
                            scores[0].len() as u32 + 17,
                        )
                        .map(|p| p >> (2 - bits));
                        let fits = [
                            trace::capped::<u16>,
                            trace::trace_center,
                            trace::guarded_center,
                            trace::step_center,
                            trace::gaussian_center,
                            trace::soft_center,
                            trace::symmetric_center,
                            trace::sustained_center,
                        ];
                        for (dst, fit) in scores.iter_mut().zip(fits) {
                            dst.push(
                                fit(&frame, 49, [24., 4.], bits).expect("missing central peak")
                                    - (24. + phase),
                            );
                        }
                    }
                }
            }
        }
    }
    scores
}

fn main() {
    println!(
        "bits noise jump n single_rms trace_rms guard_rms step_rms gauss_rms soft_rms symmetric_rms sustained_rms changed"
    );
    for bits in [0, 2] {
        for noise in [0., 3.] {
            for jump in [0., 0.25, 0.5, 1.] {
                let scores = sweep(jump, noise, bits);
                let n = scores[0].len();
                print!("{} {noise} {jump} {n}", 8 + bits);
                for errors in &scores {
                    print!(
                        " {:.6}",
                        (errors.iter().map(|x| x * x).sum::<f64>() / n as f64).sqrt()
                    );
                }
                println!(
                    " {}",
                    scores[2]
                        .iter()
                        .zip(&scores[3])
                        .filter(|(a, b)| a != b)
                        .count()
                );
            }
        }
    }
}

#[test]
fn flat_and_step_sweeps_are_paired() {
    for jump in [0., 0.5] {
        let scores = sweep(jump, 0., 2);
        assert!(scores.iter().all(|s| s.len() == 32 * 5 * 3 * 2 * 2));
    }
}

// Gaussian averaged over a pixel aperture, then quantized once to 10 bits.
fn render(
    phase: f64,
    slope: f64,
    width: f64,
    side: i32,
    jump: f64,
    noise: f64,
    mut seed: u32,
) -> [u16; 245] {
    std::array::from_fn(|i| {
        let dy = (i / 49) as i32 - 2;
        let center = 24. + phase + slope * f64::from(dy) + if dy * side > 0 { jump } else { 0. };
        let signal = (0..8)
            .map(|k| {
                let x = (i % 49) as f64 + (f64::from(k) + 0.5) / 8. - 0.5;
                (-0.5 * ((x - center) / width).powi(2)).exp()
            })
            .sum::<f64>()
            / 8.;
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        let jitter = noise * (2. * f64::from(seed) / f64::from(u32::MAX) - 1.);
        ((40. + 160. * signal + jitter) * 4.)
            .round()
            .clamp(0., 1023.) as u16
    })
}

#[test]
fn jump_is_on_the_neighbor_not_the_measured_row() {
    for side in [-1, 1] {
        let frame = render(0., 0., 1., side, 1., 0., 17);
        let peak = |y: usize| (0..49).max_by_key(|x| frame[49 * y + x]).unwrap();
        assert_eq!(peak(2), 24);
        assert_eq!(peak((2 + side) as usize), 25);
        assert_eq!(peak((2 - side) as usize), 24);
    }
}
