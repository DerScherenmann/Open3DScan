use super::*;
#[derive(Clone, Copy)]
pub struct Sample {
    pub region: &'static str,
    pub cad: P,
    pub truth: P,
    pub normal: P,
    pub raw: P,
    pub locked: bool,
}
pub const Z: P = [0., 0., 1.];
pub const X: P = [1., 0., 0.];
pub fn add(p: P, n: P, a: f64) -> P {
    std::array::from_fn(|i| p[i] + n[i] * a)
}
pub fn dot(a: P, b: P) -> f64 {
    (0..3).map(|i| a[i] * b[i]).sum()
}
pub fn dist(a: P, b: P) -> f64 {
    let d = add(a, b, -1.);
    dot(d, d).sqrt()
}
pub fn scene(mut seed: u64) -> Vec<Sample> {
    let mut s = vec![];
    let mut put = |region, cad, truth, normal| {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
        let noise = ((seed >> 32) as f64 / u32::MAX as f64 - 0.5) * 0.04;
        let locked = region == "back";
        s.push(Sample {
            region,
            cad,
            truth,
            normal,
            locked,
            raw: add(truth, normal, if locked { 0. } else { noise }),
        });
    };
    for i in 0..1600 {
        let p = [(i % 40) as f64 * 0.25, (i / 40) as f64 * 0.25, 0.];
        put("plane", p, p, Z);
    }
    for i in 0..32 {
        let (y, x) = (std::f64::consts::TAU * i as f64 / 32.).sin_cos();
        let n = [x, y, 0.];
        for j in 0..9 {
            let c = [20., 0., -0.5 * j as f64];
            put("bore", add(c, n, 5.), add(c, n, 5.0125), n);
        }
    }
    for j in 0..6 {
        let y = j as f64 * 0.25;
        for i in 0..5 {
            let x = i as f64 * 0.1;
            let p = [30. + x, y, x - 0.4];
            put(
                "chamfer",
                p,
                p,
                [
                    -std::f64::consts::FRAC_1_SQRT_2,
                    0.,
                    std::f64::consts::FRAC_1_SQRT_2,
                ],
            );
        }
        for i in 0..8 {
            let x = i as f64 * 0.25;
            for (r, p, n) in [
                ("top", [30.65 + x, y, 0.], Z),
                ("side", [30., y, -0.65 - x], X),
                ("front", [40. + x, y, 0.08], Z),
                ("back", [40. + x, y, 0.], [0., 0., -1.]),
            ] {
                put(r, p, p, n);
            }
        }
    }
    // Trihedral datum-independent corner and matched sharp ridge.
    for i in 0..8 {
        for j in 0..8 {
            let u = i as f64 * 0.25;
            let v = j as f64 * 0.25;
            for (r, p, n) in [
                ("edge", [50. + u, v, 0.], Z),
                ("flank", [50., v, -u - 0.25], X),
                ("end", [50.25 + u, 0., -v - 0.25], [0., 1., 0.]),
                ("groove_left", [60., v, -u], X),
                ("groove_right", [60.6, v, -u], [-1., 0., 0.]),
            ] {
                put(r, p, p, n);
            }
            if i < 3 {
                let p = [60.1 + u * 0.8, v, -2.];
                put("floor", p, p, Z);
            }
            let (z, x) = (std::f64::consts::FRAC_PI_2 * i as f64 / 7.).sin_cos();
            for (r, c, sign) in [("inner", 70., -1.), ("outer", 75., 1.)] {
                let p = [c + x, v, z];
                put(r, p, p, [x * sign, 0., z * sign]);
            }
        }
    }
    s
}
pub fn control(s: &[Sample], mode: &str) -> Vec<Option<P>> {
    s.iter()
        .enumerate()
        .map(|(i, a)| {
            let [x, y, z] = a.truth;
            Some(match (mode, a.region) {
                ("offset", "plane") => [x, y, 0.02],
                ("cad", "bore") => a.cad,
                ("erase", "chamfer") => {
                    if x < 30.2 {
                        [30., y, z]
                    } else {
                        [x, y, 0.]
                    }
                }
                ("mix", "front") => [x, y, 0.],
                ("drop", "plane") if i % 10 == 0 => return None,
                ("unlock", "back") => [x, y, 0.001],
                ("detail", "edge") if x == 50. => [x + 0.03, y, z - 0.03],
                ("transform" | "inverse", _) => {
                    let sensor = [-y + 8., x + 4., z];
                    if mode == "inverse" {
                        [-sensor[1] + 8., sensor[0] + 4., z]
                    } else {
                        [sensor[1] - 4., 8. - sensor[0], z]
                    }
                }
                ("slide", "plane") => [x + 0.2, y, z],
                ("trim", "plane") if a.raw[2].abs() > 0.012 => return None,
                ("trim" | "raw", _) => a.raw,
                _ => a.truth,
            })
        })
        .collect()
}
pub fn xyz(points: &[Option<P>]) -> String {
    let mut text = String::from("# mm ABC x y z id\n");
    for (i, p) in points.iter().enumerate() {
        if let Some([x, y, z]) = p {
            text += &format!("{x} {y} {z} {i}\n");
        }
    }
    text
}
