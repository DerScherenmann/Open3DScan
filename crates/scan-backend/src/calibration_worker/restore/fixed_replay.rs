//! Compare free and frozen IR1 assignments on held-out board images.
#[path = "endpoint_control.rs"]
mod endpoint_control;
use scan_cal::triangulate::{
    JointSources, TriangulatedLaserPoint, joint_fixed_secondary, trace_joint,
};

#[test]
fn alternative_support_respects_flip_and_row_distance() {
    let peaks = [(9., 7.), (10., 6.), (11., 5.)];
    assert_eq!(support_gap(&peaks, (20., 4.), 32, true), Some(0.));
    assert_eq!(support_gap(&peaks, (20., 4.), 32, false), Some(9.));
    assert_eq!(support_gap(&peaks, (9., 10.), 32, false), None);
}

#[test]
fn alternative_support_compares_actual_raw_endpoints() {
    let peaks = [(9., 7.), (15., 7.), (12., 10.)];
    let chosen = [(7, 9f64.to_bits()), (10, 12f64.to_bits())];
    assert_eq!(board_support(&peaks, chosen, 10.5, 8.), Some((-0.5, true)));
    let (gap, same) = board_support(&peaks, chosen, 14., 8.).unwrap();
    assert!(gap.abs() < 1e-12 && !same);
    assert_eq!(board_support(&peaks, chosen, 10., 4.), None);
    assert_eq!(
        board_support(&peaks, [chosen[0]; 2], 10.5, 8.),
        Some((-0.5, false))
    );
}

fn board_support(
    peaks: &[(f64, f64)],
    chosen: [(u32, u64); 2],
    x: f64,
    y: f64,
) -> Option<(f64, bool)> {
    let (gap, indices) = bracket(peaks, x, y)?;
    let pair = indices.map(|i| (peaks[i].1 as u32, peaks[i].0.to_bits()));
    Some((gap, pair == chosen))
}

#[test]
fn alternative_support_reverse_needs_both_endpoints_and_keeps_rivals() {
    let peaks = [(9., 7.), (15., 7.), (9., 10.), (15., 10.)];
    let score = |a, b| reverse_score(&peaks, [Some([a, 8.]), Some([b, 9.])]);
    assert_eq!(score(9., 9.5), Some(0.5));
    assert!(score(15., 15.).unwrap() < 1e-12);
    assert_eq!(reverse_score(&peaks, [Some([9., 8.]), None]), None);
    assert_eq!(
        reverse_score(&peaks, [Some([9., 8.]), Some([9., 12.])]),
        None
    );
}

#[test]
fn alternative_support_nearest_per_sheet_not_per_sample() {
    let p = TriangulatedLaserPoint {
        plane_index: 2,
        row: 15,
        point_mm: [0., 0., 200.],
        match_error_px: 0.,
    };
    let a = TriangulatedLaserPoint {
        plane_index: 1,
        row: 3,
        point_mm: [3., 0., 204.],
        ..p
    };
    let b = TriangulatedLaserPoint {
        plane_index: 3,
        row: 27,
        point_mm: [0., 6., 200.],
        ..p
    };
    let outside = TriangulatedLaserPoint {
        plane_index: 4,
        row: 28,
        point_mm: [1., 0., 200.],
        ..p
    };
    let same = TriangulatedLaserPoint {
        point_mm: [1., 0., 200.],
        ..p
    };
    assert_eq!(
        cross_sheet_neighbors(&p, &[same, outside, a, b, a], 12),
        [Some((0.8, a.point_mm)), Some((0., b.point_mm))]
    );
    assert_eq!(
        cross_sheet_neighbors(&p, &[same, outside, a, a], 12),
        [Some((0.8, a.point_mm)), None]
    );
    assert_eq!(
        cross_sheet_neighbors(&p, &[same, outside], 12),
        [None, None]
    );
    assert_eq!(
        cross_sheet_neighbors(&p, &[b, same, outside, a], 12)[0],
        Some((0.8, a.point_mm))
    );
}

// Camera-space axial fraction for the two closest distinct other laser sheets.
// No board pose, crop, or residual labels participate in the lookup.
fn cross_sheet_neighbors(
    p: &TriangulatedLaserPoint,
    frame: &[TriangulatedLaserPoint],
    rows: u32,
) -> [Option<(f64, [f64; 3])>; 2] {
    let mut best = std::collections::BTreeMap::new();
    for q in frame {
        if q.plane_index == p.plane_index || q.row.abs_diff(p.row) > rows {
            continue;
        }
        let [x, y, z] = std::array::from_fn(|i| q.point_mm[i] - p.point_mm[i]);
        let distance = x.hypot(y).hypot(z);
        if distance.is_finite() && distance > 0. {
            let candidate = (distance, z.abs() / distance, q.point_mm);
            let entry = best.entry(q.plane_index).or_insert(candidate);
            if candidate < *entry {
                *entry = candidate;
            }
        }
    }
    let mut ranked: Vec<_> = best.into_values().collect();
    ranked.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    std::array::from_fn(|i| ranked.get(i).map(|pair| (pair.1, pair.2)))
}

// Diagnostic score in raw pixels; primary peaks sorted by image row.
fn reverse_score(peaks: &[(f64, f64)], projections: [Option<[f64; 2]>; 2]) -> Option<f64> {
    let mut worst = 0f64;
    for projection in projections {
        let [x, y] = projection?;
        let start = peaks.partition_point(|&(_, r)| r < y - 6.);
        let end = peaks.partition_point(|&(_, r)| r <= y + 6.);
        worst = worst.max(bracket_gap(&peaks[start..end], x, y)?.abs());
    }
    Some(worst)
}

// Diagnostic proximity only, not the interpolated matching score.
fn support_gap(peaks: &[(f64, f64)], (u, v): (f64, f64), width: u32, flip: bool) -> Option<f64> {
    let x = if flip { f64::from(width - 1) - u } else { u };
    peaks
        .iter()
        .filter(|(_, r)| (r - v).abs() <= 2.5)
        .map(|(c, _)| (c - x).abs())
        .min_by(f64::total_cmp)
}

#[test]
fn alternative_support_interpolates_only_consistent_brackets() {
    let peaks = [(9., 7.), (15., 7.), (12., 10.)];
    assert_eq!(bracket_gap(&peaks, 10.5, 8.), Some(-0.5));
    assert_eq!(bracket_gap(&peaks, 10.5, 6.), None);
    assert_eq!(bracket_gap(&[(9., 7.), (14., 10.)], 10.5, 8.), None);
    assert_eq!(bracket_gap(&[(9., 1.), (12., 10.)], 10.5, 8.), None);
}

#[test]
fn alternative_support_equal_gap_does_not_imply_same_peaks() {
    let peaks = [(9., 7.), (15., 7.), (9., 10.), (15., 10.), (9., 13.)];
    let a = bracket(&peaks, 9., 8.).unwrap();
    let b = bracket(&peaks, 15., 8.).unwrap();
    assert!((a.0 - b.0).abs() < 1e-12);
    assert_ne!(a.1, b.1);
    assert_eq!(a.1, bracket(&peaks, 9.2, 9.).unwrap().1);
    assert_ne!(a.1, bracket(&peaks, 9., 11.).unwrap().1);
}

fn bracket_gap(peaks: &[(f64, f64)], x: f64, y: f64) -> Option<f64> {
    bracket(peaks, x, y).map(|p| p.0)
}

fn bracket(peaks: &[(f64, f64)], x: f64, y: f64) -> Option<(f64, [usize; 2])> {
    let nearest = |below: bool| {
        peaks
            .iter()
            .copied()
            .enumerate()
            .filter(|&(_, (_, r))| (r <= y) == below && (r - y).abs() <= 6.)
            .min_by(|&(_, (a, r)), &(_, (b, s))| {
                (r - y)
                    .abs()
                    .total_cmp(&(s - y).abs())
                    .then_with(|| (a - x).abs().total_cmp(&(b - x).abs()))
            })
    };
    let (i, (a, r)) = nearest(true)?;
    let (j, (b, s)) = nearest(false)?;
    if (a - b).abs() > 4. {
        return None;
    }
    let t = (y - r) / (s - r);
    Some((a * (1. - t) + b * t - x, [i, j]))
}

#[test]
fn alternative_support_board_ray_uses_no_laser_sheet() {
    let ray = [0.25, 0., 1.];
    assert_eq!(
        board_hit(ray, &|p| Some(p[2] + p[0] - 375.)),
        Some([75., 0., 300.])
    );
    assert_eq!(board_hit(ray, &|_| None), None);
    assert_eq!(board_hit(ray, &|_| Some(1.)), None);
    assert_eq!(board_hit(ray, &|p| Some(p[2] + 300.)), None);
}

// Signed board height is affine along a ray. Two positive depths avoid
// evaluating the footprint at the optical centre (undefined sightline).
fn board_hit(ray: [f64; 3], height: &impl Fn([f64; 3]) -> Option<f64>) -> Option<[f64; 3]> {
    let at = |t: f64| ray.map(|v| v * t);
    let a = height(at(200.))?;
    let b = height(at(400.))?;
    let t = 200. - 200. * a / (b - a);
    let p = at(t);
    (t.is_finite() && t > 0. && height(p)?.abs() < 1e-8).then_some(p)
}

#[test]
fn alternative_support_archive_groups_exclude_every_test_pose() {
    let groups = archive_groups(9, 9);
    assert_eq!(groups.len(), 18);
    for &held in &groups[..9] {
        let train: Vec<_> = (0..18).filter(|&i| groups[i] != held).collect();
        assert_eq!(train, (9..18).collect::<Vec<_>>());
    }
    assert_eq!(
        groups[9..]
            .iter()
            .collect::<std::collections::BTreeSet<_>>()
            .len(),
        9
    );
}

fn archive_groups(test: usize, training: usize) -> Vec<usize> {
    std::iter::repeat_n(0, test).chain(1..=training).collect()
}

// Cross-session repeatability, not an independent dimensional standard.
pub(super) fn cross_session(
    training: &super::archive::Archive,
    test_path: &std::path::Path,
    board: &scan_cal::board::CalibrationBoard,
    id: &scan_api::ScannerId,
) {
    let source = super::archive::Archive::open_holdout(test_path).unwrap();
    let set = super::load(training, board, id, None).unwrap();
    let factory = &set.factory;
    let cfg = &super::CalibrationSolveConfig {
        refine_stereo_extrinsics: true,
        ..Default::default()
    };
    let train = set.poses.map(Option::unwrap);
    let slots: Vec<_> = (0..train.len()).filter(|&i| source.recorded(i)).collect();
    let test: Vec<_> = super::load(&source, board, id, Some(factory))
        .unwrap()
        .poses
        .into_iter()
        .flatten()
        .collect();
    assert_eq!(slots.len(), test.len());
    let frames: Vec<_> = slots
        .iter()
        .map(|&i| source.read_pose(i).unwrap().2)
        .collect();
    for i in 0..train.len() {
        let pair = training.read_pose(i).unwrap().2;
        assert!(
            !frames
                .iter()
                .any(|other| (0..2).any(|eye| other[eye].payload == pair[eye].payload)),
            "shared camera payload at training slot {}",
            i + 1
        );
    }
    let n = test.len();
    let groups = archive_groups(n, train.len());
    let poses: Vec<_> = test.into_iter().chain(train).collect();
    let mut folds = scan_cal::calibrate_solve::validate_cbr1_grouped_lengths(
        factory, board, &poses, cfg, &groups,
    )
    .unwrap();
    for (i, fold) in folds[..n].iter().enumerate() {
        assert_eq!(fold.index, i);
        assert_eq!(fold.fitted_z_mm, folds[0].fitted_z_mm);
        eprintln!(
            "CROSS pose={} length_rms_mm={:?}",
            slots[i] + 1,
            fold.rms_mm
        );
    }
    for (fold, slot) in folds[..n].iter_mut().zip(slots) {
        fold.index = slot;
    }
    run(&source, board, &folds[..n], factory);
}

#[test]
fn alternative_support_excludes_own_view_and_counts_each_other_view_once() {
    let views = vec![
        (3, vec![[0.; 3]]),
        (1, vec![[0., 0., 2.], [1., 0., 0.]]),
        (7, vec![[0., 3., 4.]]),
    ];
    assert_eq!(view_distances(&views, 3, [0.; 3]), [Some(1.), Some(5.)]);
    assert_eq!(view_distances(&views[..2], 3, [0.; 3]), [Some(1.), None]);
    assert_eq!(view_distances(&views[..1], 3, [0.; 3]), [None, None]);
}

#[test]
fn alternative_support_joint_uses_signed_raw_gap_in_calibration_coordinates() {
    let peaks = [(12., 3.), (14., 5.)];
    assert_eq!(
        joint_pixels(&peaks, 32, true, 6., (19., 4.)),
        Some((1., [25., 18., 4.]))
    );
    assert_eq!(
        joint_pixels(&peaks, 32, false, 6., (12., 4.)),
        Some((1., [6., 13., 4.]))
    );
    assert_eq!(joint_pixels(&peaks, 32, true, 6., (19., 6.)), None);
}

// Raw horizontal residual, then the calibrated pixels expected by JointModel.
fn joint_pixels(
    peaks: &[(f64, f64)],
    width: u32,
    flip: bool,
    primary: f64,
    (x, y): (f64, f64),
) -> Option<(f64, [f64; 3])> {
    let mirror = |u| if flip { f64::from(width - 1) - u } else { u };
    let raw = mirror(x);
    let gap = bracket_gap(peaks, raw, y)?;
    Some((gap, [mirror(primary), mirror(raw + gap), y]))
}

#[test]
fn alternative_support_epipolar_crossing_is_half_open_and_not_extrapolated() {
    let t = scan_cal::model::RigidTransform {
        translation: [-50., 0., 0.],
        ..Default::default()
    };
    let ray = [0., 0., 1.];
    let segment = |a, b| [[-0.25, a, 1.], [-0.25, b, 1.]];
    for (a, b) in [(-0.02, 0.01), (0., 0.02)] {
        let p = epipolar_hit(ray, segment(a, b), &t).unwrap();
        assert!((p[2] - 200.).abs() < 1e-8);
    }
    for (a, b) in [(-0.02, 0.), (0.01, 0.02), (0., 0.)] {
        assert!(epipolar_hit(ray, segment(a, b), &t).is_none());
    }
}

// Intersect the secondary undistorted stripe segment with the epipolar plane.
// This diagnostic has no sheet index, board height or plate pose input.
fn epipolar_hit(
    ray: [f64; 3],
    [a, b]: [[f64; 3]; 2],
    t: &scan_cal::model::RigidTransform,
) -> Option<[f64; 3]> {
    let [x, y, z] = t.translation;
    let [u, v, w] = t
        .rotation
        .map(|r| r[0] * ray[0] + r[1] * ray[1] + r[2] * ray[2]);
    let normal = [y * w - z * v, z * u - x * w, x * v - y * u];
    let signed = |p: [f64; 3]| normal[0] * p[0] + normal[1] * p[1] + normal[2] * p[2];
    let d = signed(a);
    let f = d / (d - signed(b));
    if !(0.0..1.0).contains(&f) {
        return None;
    }
    let other = std::array::from_fn(|i| a[i] + f * (b[i] - a[i]));
    let (p, _) = scan_cal::triangulate::triangulate_stereo_rays(ray, other, t)?;
    p.iter().all(|v| v.is_finite()).then_some(p)
}

#[test]
fn alternative_support_stereo_requires_unique_two_view_confirmation() {
    let choose = |old, seconds: &[f64]| stereo_proposal(old, seconds.iter().copied(), 10.);
    assert_eq!(choose(11., &[11., 10.]), Some(1));
    assert_eq!(choose(10., &[1.]), None);
    assert_eq!(choose(11., &[1., 2.]), None);
    assert_eq!(choose(f64::NAN, &[1.]), None);
    assert_eq!(choose(11., &[f64::NAN]), None);
}

// Exploratory only. No height residuals or sheet labels in this decision.
fn stereo_proposal(
    original: f64,
    second_distances: impl Iterator<Item = f64>,
    radius: f64,
) -> Option<usize> {
    if !original.is_finite() || original <= radius {
        return None;
    }
    let mut supported = second_distances.enumerate().filter(|(_, d)| *d <= radius);
    let (index, _) = supported.next()?;
    supported.next().is_none().then_some(index)
}

// Only one nearest observation per other slot, regardless of stripe density.
fn view_distances(views: &[(usize, Vec<[f64; 3]>)], own: usize, p: [f64; 3]) -> [Option<f64>; 2] {
    let mut distances = Vec::new();
    for (slot, points) in views {
        if *slot == own {
            continue;
        }
        let mut best = f64::INFINITY;
        for q in points {
            let x = q[0] - p[0];
            if x * x >= best {
                continue;
            }
            let y = q[1] - p[1];
            let z = q[2] - p[2];
            best = best.min(x * x + y * y + z * z);
        }
        if best.is_finite() {
            distances.push(best.sqrt());
        }
    }
    distances.sort_by(f64::total_cmp);
    std::array::from_fn(|i| distances.get(i).copied())
}

pub(super) fn run(
    source: &super::archive::Archive,
    board: &scan_cal::board::CalibrationBoard,
    folds: &[scan_cal::calibrate_solve::LengthFold],
    factory: &super::ScannerCalibration,
) {
    use std::io::Write;
    let mut sheets = std::env::var_os("SCAN_CBR1_SHEETS_CSV").map(|path| {
        let mut out = std::io::BufWriter::new(std::fs::File::create_new(path).unwrap());
        writeln!(
            out,
            "pose,variant,row,u_bits,peak,line,error,board_z_mm,fit_min,fit_max"
        )
        .unwrap();
        out
    });
    let mut csv = std::env::var_os("SCAN_CBR1_FIXED_CSV").map(|path| {
        let mut out = std::io::BufWriter::new(std::fs::File::create_new(path).unwrap());
        writeln!(
            out,
            "kind,pose,row,chosen,error,line,dz,jpeg,jwidth,rle,rwidth,gap8,gap10,board10,same_pair,primary_u,board_z_mm,board8,chosen_is_board8,chosen_u0,chosen_u1,board_u,board_v,reverse_chosen,reverse_rival,reverse_line,reverse_count,single,rival_height0,rival_height1,axial_first,axial_second,neighbor_height"
        )
        .unwrap();
        out
    });
    let pipe = scan_compute::DepthPipeline::cpu_reference(Default::default());
    let mut paired_z = std::collections::BTreeMap::<u8, Vec<[f64; 2]>>::new();
    let mut assignment = std::env::var_os("SCAN_CBR1_ASSIGNMENT_CSV").map(|path| {
        let mut out = std::io::BufWriter::new(std::fs::File::create_new(path).unwrap());
        writeln!(
            out,
            "pose,row,u_bits,chosen,proposed,status,original_mm,proposal_mm"
        )
        .unwrap();
        out
    });
    let mut groups = [const { Vec::new() }; 4];
    let mut counts = [0usize; 4];
    let views_path = std::env::var_os("SCAN_CBR1_VIEWS_CSV");
    let mut xyz_csv = std::env::var_os("SCAN_CBR1_XYZ_CSV").map(|path| {
        assert!(views_path.is_some(), "XYZ requires matching VIEWS_CSV");
        let mut out = std::io::BufWriter::new(std::fs::File::create_new(path).unwrap());
        writeln!(out, "pose,row,u_bits,chosen,line,cx,cy,cz,x,y,z").unwrap();
        out
    });
    let mut views = Vec::new();
    let mut queries = Vec::new();
    let stereo_path = std::env::var_os("SCAN_CBR1_STEREO_CSV");
    let mut stereo_queries = Vec::new();
    for fold in folds {
        let (cal, height) = fold.replay_reference(board);
        assert!(fold.replay_position([0.; 3]).iter().all(|v| v.is_finite()));
        assert!(cal.frame_mapping.swap_cameras);
        let (_, _, [l, r]) = source.read_pose(fold.index).unwrap();
        let (w, h) = (usize::from(l.width), usize::from(l.height));
        let (gray, bits) =
            scan_driver::rle::extract_gray8_with_low2_from_rle(&l.payload, w, h).unwrap();
        let jpeg = scan_driver::rle::decode_mjpg_gray(&r.payload, w, h).unwrap();
        let (w, h) = (w as u32, h as u32);
        let [left, right] = pipe.extract_stripes_stereo(&gray, &jpeg, w, h).unwrap();
        let mut refined = left.clone();
        pipe.refine_ir1_10bit(&mut refined, &gray, &bits, w, h)
            .unwrap();
        let depth = [135., 520.];
        let (eight, src, _) = trace_joint([&left, &right], cal, depth);
        let fixed = joint_fixed_secondary([&left, &right], &refined, cal, depth).unwrap();
        let (free, other, _) = trace_joint([&refined, &right], cal, depth);
        assert_eq!(fixed.len(), src.len());
        assert_eq!(fixed.len(), eight.len());
        // Hold both calibration and correspondence fixed. Score only where
        // both rays reach the board interior in the held-out view.
        let mut profile = left.clone();
        pipe.refine_ir1_profile(&mut profile, &gray, &bits, w, h).unwrap();
        let native = joint_fixed_secondary([&left, &right], &profile, cal, depth).unwrap();
        assert_eq!(native.len(), fixed.len());
        for (a, b) in fixed.iter().zip(&native) {
            assert_eq!((a.row, a.plane_index), (b.row, b.plane_index));
            if let (Some(x), Some(y)) = (height(a.point_mm), height(b.point_mm)) {
                assert!(x.is_finite() && y.is_finite());
                paired_z.entry(a.plane_index).or_default().push([x, y]);
            }
        }
        assert_eq!(free.len(), other.len());
        let key = |s: &JointSources| {
            (
                s.primary.row,
                s.primary.subpixel_col.to_bits(),
                s.primary.peak_intensity,
            )
        };
        if std::env::var_os("SCAN_CBR1_PATHS").is_some() {
            let (paths, sources, _) =
                scan_cal::triangulate::trace_joint_paths([&left, &right], cal, depth);
            let indexed = |points: &[scan_cal::triangulate::TriangulatedLaserPoint],
                           sources: &[JointSources]| {
                assert_eq!(points.len(), sources.len());
                let mut map = std::collections::BTreeMap::new();
                for (p, s) in points.iter().zip(sources) {
                    assert!(map.insert(key(s), (*p, s.secondary)).is_none());
                }
                map
            };
            let old = indexed(&eight, &src);
            let new = indexed(&paths, &sources);
            for (id, value) in &old {
                if let Some(other) = new.get(id) {
                    assert_eq!(value, other);
                }
            }
            for (label, a, b) in [("added", &new, &old), ("lost", &old, &new)] {
                let delta: Vec<_> = a.iter().filter(|(id, _)| !b.contains_key(*id)).collect();
                let errors: Vec<_> = delta
                    .iter()
                    .filter_map(|(_, (p, _))| height(p.point_mm))
                    .collect();
                eprintln!(
                    "PATHS pose={} {label} total={} errors={errors:?}",
                    fold.index + 1,
                    delta.len()
                );
            }
        }
        let lut = scan_cal::geometry::UndistortLut::build(&cal.ir1_intrinsics, &cal.ir1_distortion);
        if let Some(out) = &mut sheets {
            // Only swap sheets. Keep the held-out camera model, pose, peaks and gates.
            let mut original = cal.clone();
            original.laser_planes.clone_from(&factory.laser_planes);
            let (_, baseline_src, _) = trace_joint([&left, &right], &original, depth);
            let baseline =
                joint_fixed_secondary([&left, &right], &refined, &original, depth).unwrap();
            for (variant, sources, points) in [
                ("trained", &src, &fixed),
                ("factory", &baseline_src, &baseline),
            ] {
                assert_eq!(sources.len(), points.len());
                let mut seen = std::collections::BTreeSet::new();
                for (s, p) in sources.iter().zip(points) {
                    let (row, bits, peak) = key(s);
                    assert!(seen.insert((row, bits, peak)));
                    let u = s.primary.subpixel_col;
                    let ray = lut.undistort(
                        if cal.frame_mapping.flip_x {
                            f64::from(w - 1) - u
                        } else {
                            u
                        },
                        f64::from(row),
                    );
                    let Some(hit) = board_hit(ray, &height) else {
                        continue;
                    };
                    let err = height(p.point_mm).unwrap_or(f64::NAN);
                    let line = p.plane_index;
                    // Bounds always describe the fold fit for this line, never factory data.
                    let [lo, hi] = fold.fitted_z_mm[usize::from(line)].unwrap_or([f64::NAN; 2]);
                    writeln!(
                        out,
                        "{},{variant},{row},{bits},{peak},{line},{err},{},{lo},{hi}",
                        fold.index + 1,
                        hit[2]
                    )
                    .unwrap();
                }
            }
        }
        let peaks: Vec<_> = refined
            .iter()
            .flatten()
            .map(|p| (p.subpixel_col, f64::from(p.row)))
            .collect();
        let raw_peaks: Vec<_> = left
            .iter()
            .flatten()
            .map(|p| (p.subpixel_col, f64::from(p.row)))
            .collect();
        // Board-only oracle: the frozen factory sheets choose the ID; the trained
        // sheets and actual raw support must then independently supply a fit.
        if let Some(out) = &mut assignment {
            let model = scan_cal::triangulate::uncertainty::JointModel::new(cal);
            let raw = |x: f64| {
                if cal.frame_mapping.flip_x {
                    f64::from(w - 1) - x
                } else {
                    x
                }
            };
            let project = |p| {
                scan_cal::geometry::project_point(
                    cal.ir1_to_ir2.transform_point(p),
                    &cal.ir2_intrinsics,
                    &cal.ir2_distortion,
                )
            };
            for (s, p) in src.iter().zip(&fixed) {
                let (row, bits, _) = key(s);
                let u = raw(s.primary.subpixel_col);
                let ray = lut.undistort(u, f64::from(row));
                let mut proposed = None;
                let proposal = (|| -> Result<[f64; 3], &str> {
                    let glass = board_hit(ray, &height).ok_or("outside")?;
                    let (sheet, _) =
                        scan_cal::cbr1::unique_glass_sheet(glass, &factory.laser_planes)
                            .ok_or("no_unique_sheet")?;
                    proposed = Some(sheet.index);
                    if sheet.index == p.plane_index {
                        return Err("same");
                    }
                    let plane = cal
                        .laser_planes
                        .iter()
                        .find(|q| q.index == sheet.index)
                        .ok_or("missing")?;
                    let q =
                        scan_cal::triangulate::intersect_ray_plane(ray, plane).ok_or("parallel")?;
                    if !(depth[0]..=depth[1]).contains(&q[2]) {
                        return Err("depth");
                    }
                    let (a, b) = project(glass).ok_or("projection")?;
                    let (x, y) = project(q).ok_or("projection")?;
                    let (board_gap, board_pair) =
                        bracket(&peaks, raw(a), b).ok_or("board_support")?;
                    let (gap, pair) = bracket(&peaks, raw(x), y).ok_or("support")?;
                    if pair != board_pair {
                        return Err("different_pair");
                    }
                    if board_gap.abs() > 2.6 || gap.abs() > 1.5 {
                        return Err("gap");
                    }
                    let (fit, _) = model
                        .response(plane, row, [u, raw(raw(x) + gap), y])
                        .ok_or("fit")?;
                    if !(depth[0]..=depth[1]).contains(&fit.point_mm[2]) {
                        return Err("depth");
                    }
                    Ok(fit.point_mm)
                })();
                // The original and proposed signed distances never enter the choice.
                let status = proposal.as_ref().err().copied().unwrap_or("proposed");
                let after = proposal.ok().and_then(&height).unwrap_or(f64::NAN);
                let original = height(p.point_mm).unwrap_or(f64::NAN);
                writeln!(
                    out,
                    "{},{row},{bits},{},{},{status},{original},{after}",
                    fold.index + 1,
                    p.plane_index,
                    proposed.map_or(-1, i32::from)
                )
                .unwrap();
            }
        }
        if views_path.is_some() || stereo_path.is_some() {
            let model = scan_cal::triangulate::uncertainty::JointModel::new(cal);
            assert!(!views.iter().any(|(slot, _)| *slot == fold.index));
            views.push((
                fold.index,
                fixed
                    .iter()
                    .map(|p| fold.replay_position(p.point_mm))
                    .collect(),
            ));
            let flip = cal.frame_mapping.flip_x;
            let mut segments = Vec::new();
            if stereo_path.is_some() {
                assert!(peaks.windows(2).all(|p| p[0].1 <= p[1].1));
                let rays: Vec<_> = peaks
                    .iter()
                    .map(|&(x, y)| {
                        scan_cal::geometry::undistort_pixel(
                            if flip { f64::from(w - 1) - x } else { x },
                            y,
                            &cal.ir2_intrinsics,
                            &cal.ir2_distortion,
                        )
                    })
                    .collect();
                for (i, &(x, y)) in peaks.iter().enumerate() {
                    let mut end = y + 6.;
                    for (j, &(u, v)) in peaks.iter().enumerate().skip(i + 1) {
                        if v > end {
                            break;
                        }
                        if v > y && (x - u).abs() <= 4. {
                            end = v;
                            segments.push([rays[i], rays[j]]);
                        }
                    }
                }
            }
            for (s, p) in src.iter().zip(&fixed) {
                let (row, bits, _) = key(s);
                let u = s.primary.subpixel_col;
                let ray =
                    lut.undistort(if flip { f64::from(w - 1) - u } else { u }, f64::from(row));
                if stereo_path.is_some() {
                    let hits: Vec<_> = segments
                        .iter()
                        .filter_map(|&seg| epipolar_hit(ray, seg, &cal.ir1_to_ir2))
                        .filter(|q| (depth[0]..=depth[1]).contains(&q[2]))
                        .map(|q| (fold.replay_position(q), height(q).unwrap_or(f64::NAN)))
                        .collect();
                    stereo_queries.push((
                        fold.index,
                        row,
                        bits,
                        fold.replay_position(p.point_mm),
                        hits,
                    ));
                }
                if views_path.is_none() {
                    continue;
                }
                let mut emit = |line, xyz| {
                    if let Some(out) = &mut xyz_csv {
                        let [cx, cy, cz] = fold.replay_position([0.; 3]);
                        let [x, y, z] = fold.replay_position(xyz);
                        writeln!(
                            out,
                            "{},{row},{bits},{},{line},{cx},{cy},{cz},{x},{y},{z}",
                            fold.index + 1,
                            p.plane_index
                        )
                        .unwrap();
                    }
                };
                emit(p.plane_index, p.point_mm);
                let mut record = |line, xyz, gap| {
                    let position = fold.replay_position(xyz);
                    let error = height(xyz).unwrap_or(f64::NAN);
                    if error.is_finite() {
                        assert_eq!(error, position[2]);
                    }
                    queries.push((
                        fold.index,
                        row,
                        bits,
                        p.plane_index,
                        line,
                        position,
                        error,
                        gap,
                    ));
                };
                record(p.plane_index, p.point_mm, [[f64::NAN; 4]; 2]);
                for plane in &cal.laser_planes {
                    if plane.index == p.plane_index {
                        continue;
                    }
                    let Some(q) = scan_cal::triangulate::intersect_ray_plane(ray, plane) else {
                        continue;
                    };
                    if !(depth[0]..=depth[1]).contains(&q[2]) {
                        continue;
                    }
                    let projection = scan_cal::geometry::project_point(
                        cal.ir1_to_ir2.transform_point(q),
                        &cal.ir2_intrinsics,
                        &cal.ir2_distortion,
                    );
                    let mut probe = |samples: &[(f64, f64)], ten_bit: bool| {
                        let Some((gap, pixels)) =
                            projection.and_then(|xy| joint_pixels(samples, w, flip, u, xy))
                        else {
                            return [f64::NAN; 4];
                        };
                        let raw_x = if flip {
                            f64::from(w - 1) - pixels[1]
                        } else {
                            pixels[1]
                        };
                        let back = scan_cal::triangulate::reverse_sheet_pixel(
                            cal,
                            plane,
                            [raw_x, pixels[2]],
                            depth,
                        )
                        .map_or(f64::NAN, |(uv, _)| (uv[0] - u).abs());
                        // A failed fit or sensitivity evaluation is not a primary fallback.
                        let Some((fit, _)) = model
                            .response(plane, row, pixels)
                            .filter(|(fit, _)| (depth[0]..=depth[1]).contains(&fit.point_mm[2]))
                        else {
                            return [gap, f64::NAN, f64::NAN, back];
                        };
                        if ten_bit {
                            emit(plane.index, fit.point_mm);
                        }
                        [
                            gap,
                            height(fit.point_mm).unwrap_or(f64::NAN),
                            f64::from(fit.match_error_px),
                            back,
                        ]
                    };
                    record(
                        plane.index,
                        q,
                        [probe(&peaks, true), probe(&raw_peaks, false)],
                    );
                }
            }
        }
        let primary: Vec<_> = right
            .iter()
            .flatten()
            .map(|p| (p.subpixel_col, f64::from(p.row)))
            .collect();
        assert!(primary.windows(2).all(|p| p[0].1 <= p[1].1));
        let ten = csv.as_ref().map(|_| {
            scan_driver::rle::decode_raptor_ir1_10bit(&l.payload, w as usize, h as usize).unwrap()
        });
        let mut inspect = |kind: &str,
                           s: &JointSources,
                           point: &TriangulatedLaserPoint,
                           err: f64| {
            let chosen = point.plane_index;
            let control = err.abs() <= 10.;
            if control && csv.is_none() {
                return;
            }
            let flip = cal.frame_mapping.flip_x;
            let u = s.primary.subpixel_col;
            let ray = lut.undistort(
                if flip { f64::from(w - 1) - u } else { u },
                f64::from(s.primary.row),
            );
            let alt = cal
                .laser_planes
                .iter()
                .filter(|plane| (plane.index == chosen) == control)
                .filter_map(|plane| {
                    let p = scan_cal::triangulate::intersect_ray_plane(ray, plane)?;
                    if !(depth[0]..=depth[1]).contains(&p[2]) {
                        return None;
                    }
                    let dz = height(p)?;
                    let gap = scan_cal::geometry::project_point(
                        cal.ir1_to_ir2.transform_point(p),
                        &cal.ir2_intrinsics,
                        &cal.ir2_distortion,
                    )
                    .and_then(|uv| support_gap(&peaks, uv, w, flip));
                    Some((plane.index, dz, gap))
                })
                .min_by(|a, b| a.1.abs().total_cmp(&b.1.abs()));
            if let (Some(out), Some(image)) = (&mut csv, &ten) {
                let row = s.primary.row;
                let frame = if kind == "free" { &free } else { &fixed };
                let neighbors = cross_sheet_neighbors(point, frame, 12);
                let [first, second] = neighbors.map(|v| v.map_or(f64::NAN, |pair| pair.0));
                let neighbor_height = neighbors[0]
                    .and_then(|pair| height(pair.1))
                    .unwrap_or(f64::NAN);
                let [j, _, jw, _] =
                    super::profiles::profile(&jpeg, w as usize, [u, f64::from(row)], 255)
                        .unwrap_or([f64::NAN; 4]);
                let mut values = [f64::NAN; 6];
                let mut laser = None;
                if let Some((line, dz, _)) = alt {
                    values[0] = f64::from(line);
                    values[1] = dz;
                    let plane = cal.laser_planes.iter().find(|p| p.index == line).unwrap();
                    let p = scan_cal::triangulate::intersect_ray_plane(ray, plane).unwrap();
                    if let Some((x, y)) = scan_cal::geometry::project_point(
                        cal.ir1_to_ir2.transform_point(p),
                        &cal.ir2_intrinsics,
                        &cal.ir2_distortion,
                    ) {
                        let x = if flip { f64::from(w - 1) - x } else { x };
                        let [r, _, rw, _] =
                            super::profiles::profile(image, w as usize, [x, y.round()], 1023)
                                .unwrap_or([f64::NAN; 4]);
                        values[2] = r;
                        values[3] = rw;
                        values[4] = bracket_gap(&raw_peaks, x, y).unwrap_or(f64::NAN);
                        laser = bracket(&peaks, x, y);
                        values[5] = laser.map_or(f64::NAN, |p| p.0);
                    }
                }
                let hit = board_hit(ray, &height);
                let board_z_mm = hit.map_or(f64::NAN, |p| p[2]);
                // Raw identities exist only for the frozen selection, not the free 10-bit pass.
                let (bx, by) = hit
                    .and_then(|p| {
                        scan_cal::geometry::project_point(
                            cal.ir1_to_ir2.transform_point(p),
                            &cal.ir2_intrinsics,
                            &cal.ir2_distortion,
                        )
                    })
                    .map(|(x, y)| (if flip { f64::from(w - 1) - x } else { x }, y))
                    .unwrap_or((f64::NAN, f64::NAN));
                let [u0, u1] = s.secondary.map(|(_, bits)| f64::from_bits(bits));
                let (board8, chosen_is_board8) = board_support(&raw_peaks, s.secondary, bx, by)
                    .map(|(gap, same)| {
                        (
                            gap,
                            if kind == "free" {
                                f64::NAN
                            } else {
                                f64::from(u8::from(same))
                            },
                        )
                    })
                    .unwrap_or((f64::NAN, f64::NAN));
                let reference = bracket(&peaks, bx, by);
                let board10 = reference.map_or(f64::NAN, |p| p.0);
                let same_pair = laser
                    .zip(reference)
                    .map_or(f64::NAN, |(a, b)| f64::from(u8::from(a.1 == b.1)));
                let [line, dz, r, rw, g8, g10] = values;
                let mut selected = f64::NAN;
                let mut rival = f64::NAN;
                let mut rival_line = f64::NAN;
                let mut rival_hits = [None; 2];
                let mut count = 0;
                let single = u8::from(s.secondary[0] == s.secondary[1]);
                for plane in &cal.laser_planes {
                    let projections = s.secondary.map(|(row, bits)| {
                        scan_cal::triangulate::reverse_sheet_pixel(
                            cal,
                            plane,
                            [f64::from_bits(bits), f64::from(row)],
                            depth,
                        )
                    });
                    if let Some(score) =
                        reverse_score(&primary, projections.map(|hit| hit.map(|p| p.0)))
                    {
                        count += 1;
                        if plane.index == chosen {
                            selected = score;
                        } else if !rival.is_finite() || score < rival {
                            rival = score;
                            rival_line = f64::from(plane.index);
                            rival_hits = projections.map(|hit| hit.map(|p| p.1));
                        }
                    }
                }
                let [h0, h1] = rival_hits.map(|hit| hit.and_then(&height).unwrap_or(f64::NAN));
                writeln!(
                    out,
                    "{kind},{},{row},{chosen},{err},{line},{dz},{j},{jw},{r},{rw},{g8},{g10},{board10},{same_pair},{u},{board_z_mm},{board8},{chosen_is_board8},{u0},{u1},{bx},{by},{selected},{rival},{rival_line},{count},{single},{h0},{h1},{first},{second},{neighbor_height}",
                    fold.index + 1
                )
                .unwrap();
            }
            if control {
                return;
            }
            eprintln!(
                "ALT {kind} {} {} {} {chosen} {err} {alt:?}",
                fold.index + 1,
                s.primary.row,
                s.primary.peak_intensity
            );
        };
        let mut lookup = std::collections::BTreeMap::new();
        for (s, p) in other.iter().zip(&free) {
            assert!(lookup.insert(key(s), (s, p)).is_none());
        }
        let mut local = [0usize; 4];
        for (s, p) in src.iter().zip(&fixed) {
            if let Some((_, q)) = lookup.remove(&key(s)) {
                assert_eq!(p.plane_index, q.plane_index);
                local[0] += 1;
                local[1] += 1;
                if let (Some(a), Some(b)) = (height(p.point_mm), height(q.point_mm)) {
                    groups[0].push(a);
                    inspect("both", s, p, a);
                    groups[1].push(b);
                }
            } else {
                local[2] += 1;
                if let Some(z) = height(p.point_mm) {
                    inspect("fixed", s, p, z);
                    groups[2].push(z);
                }
            }
        }
        local[3] = lookup.len();
        for (s, p) in lookup.values() {
            if let Some(z) = height(p.point_mm) {
                inspect("free", s, p, z);
                groups[3].push(z);
            }
        }
        assert_eq!(local[0] + local[2], fixed.len());
        assert_eq!(local[1] + local[3], free.len());
        for i in 0..4 {
            counts[i] += local[i];
        }
        eprintln!("BOARD_FIXED pose={} counts={local:?}", fold.index + 1);
    }
    assert!(!paired_z.is_empty());
    for (sheet, pairs) in paired_z {
        let scores = [0, 1].map(|i| {
            let mut z: Vec<_> = pairs.iter().map(|p| p[i].abs()).collect();
            z.sort_unstable_by(f64::total_cmp);
            let rms = (z.iter().map(|d| d * d).sum::<f64>() / z.len() as f64).sqrt();
            (rms, z[(95 * z.len()).div_ceil(100) - 1])
        });
        eprintln!("PROFILE_BOARD sheet={sheet} n={} rms_p95_mm={scores:?}", pairs.len());
    }
    if let Some(mut out) = assignment {
        out.flush().unwrap();
    }
    if let Some(path) = stereo_path {
        let mut out = std::io::BufWriter::new(std::fs::File::create_new(path).unwrap());
        writeln!(
            out,
            "pose,row,u_bits,count,error,d1_mm,d2_mm,original_d1_mm,proposal"
        )
        .unwrap();
        for (slot, row, bits, original, hits) in stereo_queries {
            let n = hits.len();
            let old = view_distances(&views, slot, original)[0].unwrap_or(f64::NAN);
            if n == 0 {
                writeln!(out, "{},{row},{bits},0,NaN,NaN,NaN,{old},0", slot + 1).unwrap();
            }
            let distances: Vec<_> = hits
                .iter()
                .map(|(p, _)| view_distances(&views, slot, *p).map(|d| d.unwrap_or(f64::NAN)))
                .collect();
            let choice = stereo_proposal(old, distances.iter().map(|pair| pair[1]), 10.);
            for (i, ((_, error), [a, b])) in hits.into_iter().zip(distances).enumerate() {
                let proposed = u8::from(choice == Some(i));
                writeln!(
                    out,
                    "{},{row},{bits},{n},{error},{a},{b},{old},{proposed}",
                    slot + 1
                )
                .unwrap();
            }
        }
        out.flush().unwrap();
    }
    if let Some(mut out) = xyz_csv {
        out.flush().unwrap();
    }
    if let Some(path) = views_path {
        let mut out = std::io::BufWriter::new(std::fs::File::create_new(path).unwrap());
        writeln!(out, "pose,row,u_bits,chosen,line,error,gap10,d1_mm,d2_mm,gap8,joint10_mm,joint8_mm,rms10_px,rms8_px,back10_px,back8_px").unwrap();
        for (slot, row, bits, chosen, line, p, error, [[gap, j10, r10, b10], [g8, j8, r8, b8]]) in
            queries
        {
            let [a, b] = view_distances(&views, slot, p).map(|d| d.unwrap_or(f64::NAN));
            writeln!(
                out,
                "{},{row},{bits},{chosen},{line},{error},{gap},{a},{b},{g8},{j10},{j8},{r10},{r8},{b10},{b8}",
                slot + 1
            )
            .unwrap();
        }
        out.flush().unwrap();
    }
    if let Some(mut out) = sheets {
        out.flush().unwrap();
    }
    if let Some(mut out) = csv {
        out.flush().unwrap();
    }
    assert!(!groups[0].is_empty());
    for (i, v) in groups.iter_mut().enumerate() {
        eprintln!(
            "BOARD_FIXED group={i} total={} interior={}",
            counts[i],
            v.len()
        );
        if !v.is_empty() {
            let above = [1., 10., 50.].map(|limit| v.iter().filter(|x| x.abs() > limit).count());
            eprintln!("BOARD_FIXED above_1_10_50mm={above:?}");
            v.sort_by(|a, b| a.abs().total_cmp(&b.abs()));
            let rms = (v.iter().map(|x| x * x).sum::<f64>() / v.len() as f64).sqrt();
            eprintln!(
                "BOARD_FIXED rms={rms} p95={} max={}",
                v[(95 * v.len()).div_ceil(100) - 1].abs(),
                v.last().unwrap().abs()
            );
        }
    }
}
