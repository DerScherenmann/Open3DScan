#[cfg(test)]
#[path = "coupon.rs"]
mod coupon;
#[path = "local.rs"]
mod local;
use super::*;
use scan_slam::math::{dot, normalize};
use scan_slam::replay_normals::ReplayNormals;
use scan_slam::tsdf::{FusionWeighting, TsdfMesh, TsdfVolume};

fn distance2(p: Point, [a, b, c]: [Point; 3]) -> f64 {
    let n = cross(sub(b, a), sub(c, a));
    let edges = [(a, b), (b, c), (c, a)];
    if dot(n, n) > 0.
        && edges
            .iter()
            .all(|&(u, v)| dot(cross(sub(v, u), sub(p, u)), n) >= 0.)
    {
        return dot(sub(p, a), n).powi(2) / dot(n, n);
    }
    edges
        .into_iter()
        .map(|(u, v)| {
            let d = sub(v, u);
            let q = sub(p, u);
            let t = if dot(d, d) > 0. {
                (dot(q, d) / dot(d, d)).clamp(0., 1.)
            } else {
                0.
            };
            let r = sub(q, scale(d, t));
            dot(r, r)
        })
        .fold(f64::INFINITY, f64::min)
}

// Index the test points, not mesh vertices. Expand every triangle's box by
// the largest scoring radius so interior and edge hits cannot be missed.
fn coverage(mesh: &TsdfMesh, queries: &[Point]) -> [usize; 4] {
    let mut cells = std::collections::HashMap::<[i32; 3], Vec<usize>>::new();
    let mut best = vec![f64::INFINITY; queries.len()];
    for (i, p) in queries.iter().enumerate() {
        assert!(p.iter().all(|x| x.is_finite()));
        cells
            .entry(p.map(|x| x.floor() as i32))
            .or_default()
            .push(i);
    }
    for tri in &mesh.indices {
        let t = tri.map(|j| mesh.vertices[j as usize].map(f64::from));
        assert!(t.iter().flatten().all(|x| x.is_finite()));
        let range = |i: usize| {
            let v = t.map(|p| p[i]);
            let lo = v.into_iter().fold(f64::INFINITY, f64::min) - 0.5;
            let hi = v.into_iter().fold(f64::NEG_INFINITY, f64::max) + 0.5;
            lo.floor() as i32..=hi.floor() as i32
        };
        for x in range(0) {
            for y in range(1) {
                for z in range(2) {
                    if let Some(ids) = cells.get(&[x, y, z]) {
                        for &i in ids {
                            best[i] = best[i].min(distance2(queries[i], t));
                        }
                    }
                }
            }
        }
    }
    let [a, b, c] = [0.1, 0.25, 0.5].map(|r| best.iter().filter(|&&d| d < r * r).count());
    [a, b, c, queries.len()]
}

#[derive(Default, Debug)]
struct Support {
    total: f64,
    near: [f64; 3],
    far: f64,
    degenerate: usize,
}

// Four equal-area quadrature samples per triangle. Subdivide large cells
// further so the fixed 0.75 mm spatial search covers 0.5 mm plus cell radius.
fn support(mesh: &TsdfMesh, points: &[Point]) -> Support {
    assert!(points.iter().flatten().all(|v| v.is_finite()));
    let grid = scan_slam::tracker::SpatialPointGrid::build(points, 0.75);
    let mut result = Support::default();
    let mut stack = Vec::new();
    for tri in &mesh.indices {
        let t = tri.map(|i| mesh.vertices[i as usize].map(f64::from));
        let [a, b, c] = t;
        let area = norm(cross(sub(b, a), sub(c, a))) * 0.5;
        assert!(area.is_finite());
        if area == 0. {
            result.degenerate += 1;
            continue;
        }
        result.total += area;
        stack.push((t, area, true));
        while let Some((cell, weight, first)) = stack.pop() {
            let [a, b, c] = cell;
            let center = scale(add(add(a, b), c), 1. / 3.);
            let radius = cell
                .map(|v| norm(sub(v, center)))
                .into_iter()
                .fold(0., f64::max);
            if first || radius > 0.25 {
                let [ab, bc, ca] = [add(a, b), add(b, c), add(c, a)].map(|v| scale(v, 0.5));
                for child in [[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]] {
                    stack.push((child, weight * 0.25, false));
                }
                continue;
            }
            let d = grid
                .nearest_within(points, center, 0.75 * 0.75)
                .map_or(0.75, |(_, d2)| d2.sqrt());
            for (sum, r) in result.near.iter_mut().zip([0.1, 0.25, 0.5]) {
                if d < r {
                    *sum += weight;
                }
            }
            // Every point in this subtriangle lies at least d-radius from the data.
            if d - radius >= 0.5 {
                result.far += weight;
            }
        }
    }
    result
}

fn reconstruct(
    training: Vec<(Vec<Point>, Vec<Point>)>,
    radius: Option<f32>,
    mode: Option<local::Mode>,
    origins: &[Point],
) -> (TsdfMesh, Vec<Point>) {
    let adaptive = mode.is_some();
    let mut field = ReplayNormals::new(128 * 1024 * 1024);
    if radius.is_some() || adaptive {
        for (id, (points, rays)) in training.iter().enumerate() {
            for (&q, &r) in points.iter().zip(rays) {
                field.push(q, r, id).unwrap();
            }
        }
        field.build(&mut || false).unwrap();
    }
    let mut volume = TsdfVolume::new(0.30);
    let source: Vec<_> = training
        .iter()
        .flat_map(|(p, _)| p.iter().copied())
        .collect();
    let local = mode.map(|m| {
        let mut f = local::Field::new(&source);
        if matches!(m, local::Mode::Sight | local::Mode::Deep) {
            for (id, (points, rays)) in training.iter().enumerate() {
                for (&q, &r) in points.iter().zip(rays) {
                    if m == local::Mode::Deep {
                        f.observe_deep(id, q, r, norm(sub(q, origins[id])));
                    } else {
                        f.observe(id, q, r);
                    }
                }
            }
        }
        (f, m)
    });
    let mut counts = [0usize; 3];
    for (points, rays) in training {
        if radius.is_some() || adaptive {
            let normals: Vec<_> = points
                .iter()
                .zip(&rays)
                .map(|(&p, &r)| field.estimate(p, r))
                .collect();
            if let Some((local, m)) = &local {
                let radii: Vec<_> = points
                    .iter()
                    .zip(&normals)
                    .map(|(&p, &n)| local.radius_for(p, n, *m))
                    .collect();
                for &r in &radii {
                    counts[if r == 0.30 {
                        0
                    } else if r == 0.375 {
                        1
                    } else {
                        2
                    }] += 1;
                }
                volume
                    .integrate_frame_local(
                        &points,
                        &normals,
                        &rays,
                        3.,
                        &radii,
                        &FusionWeighting::UNIFORM,
                    )
                    .unwrap();
            } else if let Some(radius) = radius {
                volume
                    .integrate_frame_v2(
                        &points,
                        &normals,
                        None,
                        &rays,
                        3.,
                        radius,
                        &FusionWeighting::UNIFORM,
                        None,
                    )
                    .unwrap();
            }
        } else {
            volume
                .integrate_points_world(&points, &rays, None, Some(&rays), 3.)
                .unwrap();
        }
    }
    if adaptive {
        assert_eq!(counts.iter().sum::<usize>(), source.len());
        eprintln!("LOCAL radii={counts:?}");
        if let Some((f, local::Mode::Sight | local::Mode::Deep)) = &local {
            eprintln!("RAY crossings_without_consensus={}", f.singles.get());
        }
    }
    let mesh = volume.extract_mesh(1.);
    assert!(!mesh.indices.is_empty());
    (mesh, source)
}

pub(super) fn compare(frames: &[Frame], adjusted: &[Pose3], local: &BTreeMap<u32, Vec<[f32; 3]>>) {
    assert_eq!(frames.len(), adjusted.len());
    let mut cases = vec![
        (false, None),
        (true, None),
        (false, Some(0.45)),
        (true, Some(0.45)),
    ];
    if std::env::args_os().any(|a| a == "--radius-sweep") {
        cases.extend([(true, Some(0.375)), (true, Some(0.30))]);
    }
    let extra = [
        ("--local-radius", local::Mode::AnyMiss),
        ("--directed-radius", local::Mode::Directed),
        ("--sight-radius", local::Mode::Sight),
        ("--deep-radius", local::Mode::Deep),
    ]
    .into_iter()
    .filter_map(|(flag, m)| {
        std::env::args_os()
            .any(|a| a == flag)
            .then_some((true, None, Some(m)))
    });
    for (bundle, radius, mode) in cases.into_iter().map(|(b, r)| (b, r, None)).chain(extra) {
        let v2 = radius.is_some() || mode.is_some();
        eprintln!("RADIUS mm={radius:?} mode={mode:?}");

        let mut training = Vec::new();
        let mut origins = Vec::new();
        let mut tests = [Vec::new(), Vec::new()];
        for (f, &p) in frames.iter().zip(adjusted) {
            let pose = if bundle { p } else { f.pose };
            let points: Vec<_> = local[&f.seq]
                .iter()
                .map(|q| pose.transform_point(q.map(f64::from)))
                .collect();
            match f.seq {
                0..=1251 if f.archived => {
                    let rays: Vec<_> = points.iter().map(|&q| normalize(sub(q, pose.t))).collect();

                    training.push((points, rays));
                    origins.push(pose.t);
                }
                1252..=1386 if !f.archived => tests[0].extend(points),
                1387..=1414 if f.archived => tests[1].extend(points),
                _ => (),
            }
        }
        let (mesh, source) = reconstruct(training, radius, mode, &origins);
        let count = source.len();
        let area = support(&mesh, &source);
        eprintln!("AREA bundle={bundle} v2={v2} mm2={area:?}");
        let scores = tests.each_ref().map(|q| coverage(&mesh, q));
        eprintln!(
            "MESH bundle={bundle} v2={v2} source={count} vertices={} triangles={} scores={scores:?}",
            mesh.vertices.len(),
            mesh.indices.len()
        );
    }
}

#[test]
fn reverse_support_weights_area_and_counts_unsupported_geometry() {
    let mut mesh = TsdfMesh {
        vertices: vec![
            [0., 0., 0.],
            [0.125, 0., 0.],
            [0., 0.125, 0.],
            [2., 0., 0.],
            [3., 0., 0.],
            [2., 1., 0.],
        ],
        indices: vec![[0, 1, 2], [3, 4, 5], [0, 0, 0]],
        ..Default::default()
    };
    let points = [[0., 0., 0.]];
    let area = support(&mesh, &points);
    assert_eq!(area.total, 0.5 + 1. / 128.);
    assert_eq!(area.near[1], 1. / 128.);
    assert_eq!(area.far, 0.5);
    assert_eq!(area.degenerate, 1);
    mesh.indices.reverse();
    assert_eq!(support(&mesh, &[]).far, area.total);
}

#[test]
fn reverse_support_exposes_bridge_invisible_to_forward_distance() {
    let mut mesh = TsdfMesh {
        vertices: vec![[0., 0., 0.], [6., 0., 0.], [0., 6., 0.]],
        indices: vec![],
        ..Default::default()
    };
    let points = mesh
        .vertices
        .iter()
        .map(|p| p.map(f64::from))
        .collect::<Vec<_>>();
    mesh.indices.push([0, 1, 2]);
    assert_eq!(coverage(&mesh, &points), [3; 4]);
    let area = support(&mesh, &points);
    assert!(area.far > 0. && area.near[2] < area.total);
}

#[test]
fn triangle_distance_checks_interiors_edges_and_misses() {
    let mesh = TsdfMesh {
        vertices: vec![[-2., -2., 0.], [2., -2., 0.], [0., 2., 0.]],
        indices: vec![[0, 1, 2]],
        ..Default::default()
    };
    let queries = [
        [0., 0., 0.05],
        [0., -2.2, 0.],
        [0., 2., 0.375],
        [5., 5., 0.],
    ];
    assert_eq!(coverage(&mesh, &queries), [1, 2, 3, 4]);
    assert_eq!(coverage(&TsdfMesh::default(), &queries), [0, 0, 0, 4]);
}
