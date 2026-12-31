//! Offline CBR1 intensity-centroid control. No activation or capture changes.
/// Iterate the mean of equally spaced half-contrast edge locations.
/// Missing crossings fall back to the original centroid at the call site.
pub(super) fn center(img: &[u8], w: usize, mut xy: [f64; 2], r: f64) -> Option<[f64; 2]> {
    if w < 2 || img.len() / w < 2 || !(2.0..=100.).contains(&r) {
        return None;
    }
    let sample = |x: f64, y: f64| {
        if !(0.0..(w - 1) as f64).contains(&x) || !(0.0..(img.len() / w - 1) as f64).contains(&y) {
            return None;
        }
        let i = y as usize * w + x as usize;
        let row =
            |k: usize| f64::from(img[k]) * (1. - x.fract()) + f64::from(img[k + 1]) * x.fract();
        Some(row(i) * (1. - y.fract()) + row(i + w) * y.fract())
    };
    for _ in 0..8 {
        let mut sum = [0.; 2];
        for k in 0..64 {
            let (s, c) = (std::f64::consts::TAU * k as f64 / 64.).sin_cos();
            let ray = |t: f64| sample(xy[0] + c * t, xy[1] + s * t);
            let mut a = 0.4 * r;
            let mut b = 1.6 * r;
            let (inside, outside) = (ray(a)?, ray(b)?);
            if inside - outside < 10. {
                return None;
            }
            for _ in 0..12 {
                let m = (a + b) * 0.5;
                if ray(m)? > (inside + outside) * 0.5 {
                    a = m;
                } else {
                    b = m;
                }
            }
            sum[0] += c * (a + b) * 0.5;
            sum[1] += s * (a + b) * 0.5;
        }
        xy[0] += sum[0] / 64.;
        xy[1] += sum[1] / 64.;
    }
    Some(xy)
}

/// Projected area centroid minus projection of the physical center, in pixels.
/// Uniform 5 mm CBR1 disk; offsets in the board plane are in mm.
pub(super) fn disk_bias(project: impl Fn(f64, f64) -> Option<(f64, f64)>) -> Option<[f64; 2]> {
    let (u, v) = project(0., 0.)?;
    let point = |i: usize| {
        let (s, c) = (std::f64::consts::TAU * (i % 256) as f64 / 256.).sin_cos();
        let (x, y) = project(2.5 * c, 2.5 * s)?;
        Some((x - u, y - v))
    };
    let mut a = point(0)?;
    let mut area2 = 0.;
    let mut sum = [0.; 2];
    for i in 1..=256 {
        let b = point(i)?;
        let cross = a.0 * b.1 - a.1 * b.0;
        area2 += cross;
        sum[0] += (a.0 + b.0) * cross;
        sum[1] += (a.1 + b.1) * cross;
        a = b;
    }
    if area2.abs() < 1e-10 || !area2.is_finite() {
        return None;
    }
    let bias = sum.map(|s| s / (3. * area2));
    bias.iter().all(|v| v.is_finite()).then_some(bias)
}

#[test]
fn disk_projection_matches_ellipse_extrema() {
    for slope in [-0.6, 0., 0.6] {
        let project = |x: f64, y: f64| {
            Some((
                960. + 1200. * 0.8 * x / (200. + slope * x),
                600. + 1200. * y / (200. + slope * x),
            ))
        };
        let [dx, dy] = disk_bias(project).unwrap();
        let exact = (project(-2.5, 0.).unwrap().0 + project(2.5, 0.).unwrap().0) / 2. - 960.;
        assert!((dx - exact).abs() < 0.0001 && dy.abs() < 1e-8);
    }
    assert!(disk_bias(|_, _| None).is_none());
    assert!(disk_bias(|_, _| Some((0., 0.))).is_none());
}

#[test]
fn subpixel_disk_and_missing_contrast() {
    let mut image = vec![0u8; 64 * 64];
    for (i, p) in image.iter_mut().enumerate() {
        let x = (i % 64) as f64 - 32.35;
        let y = (i / 64) as f64 - 30.65;
        *p = (120. + 80. * (10. - x.hypot(y))).clamp(20., 220.) as u8;
    }
    let [x, y] = center(&image, 64, [31.8, 31.], 10.).unwrap();
    assert!((x - 32.35).hypot(y - 30.65) < 0.05);
    assert!(center(&image, 64, [2., 3.], 10.).is_none());
    image.fill(220);
    assert!(center(&image, 64, [32., 32.], 10.).is_none());
}
