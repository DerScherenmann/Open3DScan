use super::*;

const HOLES: [(f64, f64); 2] = [(-5., 1.5), (-2., 0.6)];
fn hole(x: f64, y: f64) -> Option<usize> {
    HOLES.iter().position(|&(cx, r)| (x - cx).hypot(y) < r)
}
fn height(x: f64, y: f64) -> Option<f64> {
    hole(x, y)
        .is_none()
        .then_some(if x < 2. { 250. } else { 250.9 })
}
fn gap(x: f64) -> bool {
    x.abs() < 0.36
}

#[derive(Default, Debug)]
struct Score {
    holes: [usize; 2],
    blocked: [usize; 2],
    target: [usize; 4],
    correct: [usize; 4],
}

// Orthographic first intersection from negative Z. Score in coupon coordinates,
// never align the generated mesh to the reference.
fn score(mesh: &TsdfMesh, offset: Point) -> Score {
    const NX: usize = 280;
    const NY: usize = 160;
    let mut depth = vec![f64::INFINITY; NX * NY];
    let coord = |i: usize, n: usize| (i as f64 + 0.5 - n as f64 * 0.5) * 0.05;
    for tri in &mesh.indices {
        let t = tri.map(|i| sub(mesh.vertices[i as usize].map(f64::from), offset));
        let [a, b, c] = t;
        let n = cross(sub(b, a), sub(c, a));
        if n[2].abs() < 1e-14 {
            continue;
        }
        let span = |axis: usize, len: usize| {
            let v = t.map(|p| p[axis] * 20. + len as f64 * 0.5);
            (v.into_iter().fold(f64::INFINITY, f64::min).floor() as usize)
                ..(v.into_iter().fold(f64::NEG_INFINITY, f64::max).ceil() as usize).min(len)
        };
        for j in span(1, NY) {
            for i in span(0, NX) {
                let x = coord(i, NX);
                let y = coord(j, NY);
                if [(a, b), (b, c), (c, a)]
                    .into_iter()
                    .all(|(u, v)| cross(sub(v, u), sub([x, y, 0.], u))[2] * n[2].signum() >= -1e-12)
                {
                    let z = a[2] - (n[0] * (x - a[0]) + n[1] * (y - a[1])) / n[2];
                    depth[j * NX + i] = depth[j * NX + i].min(z);
                }
            }
        }
    }
    let mut s = Score::default();
    for (k, z) in depth.into_iter().enumerate() {
        let x = coord(k % NX, NX);
        let y = coord(k / NX, NY);
        if let Some(i) = hole(x, y) {
            s.holes[i] += 1;
            s.blocked[i] += usize::from(z.is_finite());
            continue;
        }
        let i = if gap(x) {
            1
        } else if (x - 2.).abs() < 0.45 {
            2
        } else if x >= 2. {
            3
        } else {
            0
        };
        s.target[i] += 1;
        s.correct[i] += usize::from((z - height(x, y).unwrap()).abs() < 0.1);
    }
    s
}

#[test]
fn coupon_radius_sweep() {
    for (radius, adaptive) in [
        (None, None),
        (Some(0.30), None),
        (Some(0.375), None),
        (Some(0.45), None),
        (None, Some(local::Mode::AnyMiss)),
        (None, Some(local::Mode::Directed)),
    ] {
        let mut totals = Score::default();
        for phase in 0..4 {
            let offset = [
                0.075 * phase as f64,
                0.05 * phase as f64,
                0.075 * phase as f64,
            ];
            let mut frames = Vec::new();
            for j in -25..=25 {
                let y = j as f64 * 0.2;
                let mut points = Vec::new();
                for i in -40..=40 {
                    let x = i as f64 * 0.2;
                    if !gap(x)
                        && let Some(z) = height(x, y)
                    {
                        points.push(add([x, y, z], offset));
                    }
                }
                let rays = vec![[0., 0., 1.]; points.len()];
                frames.push((points, rays));
            }
            let (mesh, _) = reconstruct(frames, radius, adaptive, &[]);
            let s = score(&mesh, offset);
            assert!(s.correct[0] > s.target[0] / 2 && s.correct[3] > s.target[3] / 2);
            for i in 0..2 {
                totals.blocked[i] += s.blocked[i];
                totals.holes[i] += s.holes[i];
            }
            for i in 0..4 {
                totals.correct[i] += s.correct[i];
                totals.target[i] += s.target[i];
            }
            eprintln!("PHASE {radius:?} {phase} {s:?}");
        }
        // Broad regression bounds for this idealized fixture, not product thresholds.
        assert!(totals.blocked[0] * 10 < totals.holes[0]);
        assert!(totals.blocked[1] * 3 < totals.holes[1]);
        assert!(totals.correct[1] > 0 && totals.correct[2] > 0);
        assert_eq!(totals.correct[3], totals.target[3]);
        eprintln!("COUPON {radius:?} local={adaptive:?} {totals:?}");
    }
}

#[test]
fn projection_distinguishes_voids_bridges_and_step_errors() {
    assert_eq!(height(-5., 0.), None);
    assert_eq!(height(-2., 0.), None);
    assert_eq!(height(5., 0.), Some(250.9));
    let blank = score(&TsdfMesh::default(), [0.; 3]);
    assert_eq!(blank.correct, [0; 4]);
    let filled = TsdfMesh {
        vertices: vec![
            [-10., -10., 250.],
            [10., -10., 250.],
            [10., 10., 250.],
            [-10., 10., 250.],
        ],
        indices: vec![[0, 1, 2], [0, 2, 3]],
        ..Default::default()
    };
    let s = score(&filled, [0.; 3]);
    assert_eq!(s.blocked, s.holes);
    assert_eq!(s.correct[0], s.target[0]);
    assert_eq!(s.correct[1], s.target[1]);
    assert_eq!(s.correct[3], 0);
    assert!(s.target.iter().chain(&s.holes).all(|&x| x > 0));
}
