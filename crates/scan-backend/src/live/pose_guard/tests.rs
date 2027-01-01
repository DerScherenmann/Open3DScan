use super::*;

fn displaced(mm: f64) -> Pose3 {
    let (s, c) = (mm * 0.004).sin_cos();
    Pose3 {
        t: [mm, 0., 0.],
        r: [[c, -s, 0.], [s, c, 0.], [0., 0., 1.]],
    }
}
fn stripes() -> Vec<[f64; 3]> {
    (0..700)
        .map(|i| [(i / 100) as f64 * 6., (i % 100) as f64, 250.])
        .collect()
}

#[test]
fn replaces_isolated_wrong_fit_but_never_chains_predictions() {
    let mut g = Guard::default();
    let p = stripes();
    for i in 1..=4 {
        g.remember(i * 20000, displaced(0.), &p);
    }
    let bad = displaced(91.);
    let moved: Vec<_> = p.iter().map(|&x| bad.transform_point(x)).collect();
    let next = Some((120000, Pose3::identity(), p.as_slice()));
    assert!(g.resolve(100000, bad, &moved, Some(0.), next).is_some());
    assert!(g.resolve(100000, bad, &moved, None, next).is_none());
}
#[test]
fn respects_motion_gaps_and_new_surfaces() {
    let mut g = Guard::default();
    let p = stripes();
    for i in 1..=4 {
        g.remember(i * 20000, displaced(0.), &p);
    }
    let bad = displaced(91.);
    let moved: Vec<_> = p.iter().map(|&x| bad.transform_point(x)).collect();
    let next = Some((120000, Pose3::identity(), p.as_slice()));
    assert!(g.resolve(100000, bad, &moved, None, None).is_none());
    assert!(
        g.resolve(100000, bad, &moved, None, Some((120000, bad, &p)))
            .is_none()
    );
    assert!(g.resolve(100000, bad, &moved, Some(20.), next).is_none());
    assert!(!g.suspicious(1050000, bad, None));
    assert!(
        g.resolve(100000, bad, &[[0., 0., 500.]; 120], None, next)
            .is_none()
    );
}

#[test]
#[ignore = "private Laser+ journal, read-only"]
fn replay_pose_guard() {
    let path = std::env::var_os("ODS_POSE_JOURNAL").unwrap();
    let data = crate::timeline::Timeline::recover(std::path::Path::new(&path)).unwrap();
    let mut g = Guard::default();
    let mut changed = 0;
    let mut total = 0;
    for (i, f) in data.frames.iter().enumerate() {
        let d = f.laser.as_ref().unwrap();
        let pose = decode(d.pose);
        let p = &f.points;
        let next = data.frames.get(i + 1).map(|n| {
            (
                n.timestamp,
                decode(n.laser.as_ref().unwrap().pose),
                n.points.as_slice(),
            )
        });
        let fix = g.resolve(f.timestamp, pose, p, None, next);
        if std::env::var("ODS_EXPECT_STEP")
            .ok()
            .and_then(|v| v.parse().ok())
            == Some(i + 1)
        {
            assert!(fix.is_some());
        }
        if let Some((new, a, b)) = fix {
            changed += 1;
            let mut reference = Vec::new();
            for (j, other) in data.frames.iter().enumerate() {
                if j != i && j.abs_diff(i) <= 25 {
                    reference.extend_from_slice(&other.points);
                }
            }
            let all = grid(reference.into_iter());
            let delta = new.compose(&pose.inverse());
            let old = support(&all, Pose3::identity(), p);
            let after = support(&all, delta, p);
            let held = grid(
                data.frames
                    .iter()
                    .skip(i + 2)
                    .take(24)
                    .flat_map(|x| x.points.iter().copied()),
            );
            eprintln!(
                "held-out future {} -> {}",
                support(&held, Pose3::identity(), p),
                support(&held, delta, p)
            );
            eprintln!(
                "change {} {}% -> {}% check {old}/{after} total {}",
                i + 1,
                a,
                b,
                p.len()
            );
            assert!(after > old);
        } else {
            g.remember(f.timestamp, pose, p);
        }
        total += p.len();
    }
    eprintln!(
        "frames {} points {total} corrected {changed}",
        data.frames.len()
    );
    if let Ok(n) = std::env::var("ODS_EXPECT_CHANGES") {
        assert_eq!(changed, n.parse::<usize>().unwrap());
    }
}
