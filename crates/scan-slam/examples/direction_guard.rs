//! Offline diagnostic only. Two views, measured in the known local tangent frame.
use scan_slam::{FusionWeighting, TsdfVolume};

// Vertical intersection heights at off-grid interior probes. Count each field
// independently: coincident output from two layers is still duplicate geometry.
fn intersections(v: &TsdfVolume, phase: f64) -> Vec<Vec<f64>> {
    let mesh = v.extract_mesh_filtered(1., 1, 0);
    let mut hits = vec![Vec::<f64>::new(); 121];
    for face in mesh.indices {
        let [a, b, c] = face.map(|i| mesh.vertices[i as usize].map(f64::from));
        let u = [b[0] - a[0], b[1] - a[1]];
        let w = [c[0] - a[0], c[1] - a[1]];
        let det = u[0] * w[1] - u[1] * w[0];
        if det.abs() < 1e-12 {
            continue;
        }
        for (i, h) in hits.iter_mut().enumerate() {
            let dx = phase + 0.0137 + (i % 11) as f64 * 0.193 - 0.965 - a[0];
            let dy = 0.0043 + (i / 11) as f64 * 0.191 - 0.955 - a[1];
            let s = (dx * w[1] - dy * w[0]) / det;
            let t = (u[0] * dy - u[1] * dx) / det;
            if s >= -1e-9 && t >= -1e-9 && s + t <= 1. + 1e-9 {
                h.push(a[2] + s * (b[2] - a[2]) + t * (c[2] - a[2]) - phase);
            }
        }
    }
    for h in &mut hits {
        h.sort_by(f64::total_cmp);
        h.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    }
    hits
}
fn opposite(views: &[[f64; 3]], fits: &[Option<([f64; 3], [f64; 3])>], h: f32) -> bool {
    let [Some((a, n)), Some((b, m))] = fits else {
        return false;
    };
    let dot = |x: &[f64; 3], y: &[f64; 3]| x.iter().zip(y).map(|(i, j)| i * j).sum::<f64>();
    let delta = std::array::from_fn(|i| b[i] - a[i]);
    dot(n, m).abs() > 0.98
        && [n, m].iter().all(|axis| {
            let p = dot(axis, &views[0]);
            let q = dot(axis, &views[1]);
            p * q < 0. && p.abs().min(q.abs()) > 0.3 && dot(axis, &delta).abs() > f64::from(h)
        })
}

fn main() {
    println!("shape,width,angle,phase,h,mode,missing,extra,correct,within50,max_err_mm");
    for (shape, width) in [
        ("sheet", 0.),
        ("slab", 0.5),
        ("slab", 0.75),
        ("slab", 1.),
        ("skew", 0.5),
    ] {
        for angle in [0_f64, 30., 50., 65.] {
            let (s, c) = angle.to_radians().sin_cos();
            for phase in [0.017, 0.097, 0.177] {
                for h in [0.25, 0.125] {
                    let mut common = TsdfVolume::new(h);
                    let mut layers = [TsdfVolume::new(h), TsdfVolume::new(h)];
                    let mut views = vec![];
                    let mut fits = vec![];
                    for (layer, sign) in layers.iter_mut().zip([-1., 1.]) {
                        let x_dir = if shape == "skew" { s } else { s * sign };
                        let ray = [x_dir, 0., if shape == "sheet" { c } else { sign * c }];
                        views.push(ray);
                        let mut pts = vec![];
                        for ix in -30..=30 {
                            for iy in -30..=30 {
                                let x = ix as f64 * 0.1 + phase;
                                let y = iy as f64 * 0.1;
                                // A deterministic 20 micron view bias and 10 micron local disturbance.
                                let z = phase
                                    + sign * (width / 2. + 0.02)
                                    + 0.01 * (x * 13. + y * 7. + sign).sin();
                                pts.push([x, y, z]);
                            }
                        }
                        fits.push(scan_slam::multiscan::fit_planar_patch(&pts, 0.01));
                        let rays = vec![ray; pts.len()];
                        for v in [&mut common, layer] {
                            v.integrate_frame_reported(
                                &pts,
                                &rays,
                                None,
                                Some(&rays),
                                None,
                                3.,
                                &FusionWeighting::UNIFORM,
                                None,
                            )
                            .unwrap();
                        }
                    }
                    let combined = intersections(&common, phase);
                    let mut split = intersections(&layers[0], phase);
                    for (a, b) in split.iter_mut().zip(intersections(&layers[1], phase)) {
                        a.extend(b);
                        a.sort_by(f64::total_cmp);
                    }
                    let dot: f64 = views[0].iter().zip(views[1]).map(|(a, b)| a * b).sum();
                    for (mode, heights) in [
                        ("joint", &combined),
                        ("angle", if dot < -0.5 { &split } else { &combined }),
                        (
                            "estimated",
                            if opposite(&views, &fits, h) {
                                &split
                            } else {
                                &combined
                            },
                        ),
                    ] {
                        let (mut missing, mut extra, mut good, mut within) = (0, 0, 0, 0);
                        let mut worst = 0_f64;
                        for z in heights {
                            let n = if shape == "sheet" { 1 } else { 2 };
                            if z.len() < n {
                                missing += 1;
                                continue;
                            }
                            if z.len() > n {
                                extra += 1;
                                continue;
                            }
                            good += 1;
                            let err = (z[0] + width / 2.).abs().max((z[n - 1] - width / 2.).abs());
                            worst = worst.max(err);
                            if err <= 0.05 {
                                within += 1;
                            }
                        }
                        assert_eq!(missing + extra + good, 121);
                        if good == 0 {
                            worst = f64::NAN;
                        }
                        println!(
                            "{shape},{width},{angle},{phase},{h},{mode},{missing},{extra},{good},{within},{worst}"
                        );
                    }
                }
            }
        }
    }
}
