//! Read-only comparison of retakes across complete archives.
use super::*;
use scan_cal::calibrate_solve::{CalibrationPoseCapture, PoseLaserObservation};

use super::review::append_unique;

// Peak DN, contrast DN and contiguous half-height sample count in native pixels.
fn centered_profile<T: Into<u16>>(window: [T; 25]) -> Option<(u16, u16, usize)> {
    let p = window.map(Into::into);
    let mut edges = [0; 8];
    edges[..4].copy_from_slice(&p[..4]);
    edges[4..].copy_from_slice(&p[21..]);
    edges.sort_unstable();
    let background = edges[3].midpoint(edges[4]);
    let center = [12, 11, 13]
        .into_iter()
        .reduce(|a, b| if p[b] > p[a] { b } else { a })?;
    let contrast = p[center].checked_sub(background)?;
    if contrast == 0 {
        return None;
    }
    let half = background + contrast.div_ceil(2);
    let left = p[..center].iter().rposition(|&x| x < half)?;
    let right = center + p[center..].iter().position(|&x| x < half)?;
    Some((p[center], contrast, right - left - 1))
}

#[test]
fn centered_profile_ignores_distant_brighter_peak() {
    let mut profile = [10_u16; 25];
    profile[10..=14].copy_from_slice(&[30, 60, 110, 60, 30]);
    profile[18] = 1023;
    assert_eq!(centered_profile(profile), Some((110, 100, 3)));
    assert_eq!(centered_profile([10_u8; 25]), None);
    assert_eq!(centered_profile([1023_u16; 25]), None);
}

// Signed mean, RMS, absolute nearest-rank P50/P95 (mm), top 1% and total SSE (mm²).
fn residual_metrics(samples: &[f64]) -> Option<[f64; 6]> {
    let n = samples.len();
    if n == 0 || !samples.iter().all(|v| v.is_finite()) {
        return None;
    }
    let mut sorted: Vec<_> = samples.iter().map(|x| x.abs()).collect();
    sorted.sort_by(f64::total_cmp);
    let energy = |slice: &[f64]| slice.iter().map(|x| x * x).sum::<f64>();
    let sse = energy(&sorted);
    Some([
        samples.iter().sum::<f64>() / n as f64,
        (sse / n as f64).sqrt(),
        sorted[n.div_ceil(2) - 1],
        sorted[(95 * n).div_ceil(100) - 1],
        energy(&sorted[n - n.div_ceil(100)..]),
        sse,
    ])
}

#[test]
fn residual_tail_preserves_signed_bias_and_outliers() {
    let mut samples = vec![1.; 99];
    samples.insert(0, -9.);
    let [mean, rms, p50, p95, top_sse, sse] = residual_metrics(&samples).unwrap();
    assert_eq!([mean, p50, p95, top_sse, sse], [0.9, 1., 1., 81., 180.]);
    assert_eq!(rms, 1.8_f64.sqrt());
    assert_eq!(residual_metrics(&[]), None);
    assert_eq!(residual_metrics(&[1., f64::NAN]), None);
}

// Center in calibration coordinates, preserve native DN and reverse raw X only once.
fn profile_window<T: Copy>(data: &[T], w: usize, [u, v]: [f64; 2], flip: bool) -> Option<[T; 25]> {
    if w < 25
        || !(12.0..(w - 12) as f64).contains(&u.round())
        || v.fract() != 0.
        || !(0.0..(data.len() / w) as f64).contains(&v)
    {
        return None;
    }
    let start = u.round() as usize - 12;
    Some(std::array::from_fn(|i| {
        let x = start + i;
        data[v as usize * w + if flip { w - 1 - x } else { x }]
    }))
}

fn report(name: &str, values: &[[f64; 2]]) {
    assert!(!values.is_empty());
    let rms = [0, 1]
        .map(|i| (values.iter().map(|v| v[i].powi(2)).sum::<f64>() / values.len() as f64).sqrt());
    let max = [0, 1].map(|i| values.iter().map(|v| v[i].abs()).fold(0., f64::max));
    eprintln!(
        "{name} n={} rms_mm={rms:.7?} max_mm={max:.7?}",
        values.len()
    );
}

#[derive(Default)]
struct NormalComparison {
    total: usize,
    common: usize,
    squares: [f64; 3],
    mean: [f64; 3],
    m2: [f64; 3],
}

impl NormalComparison {
    // Hold the original three-ray cohort fixed. Height is interpolated at
    // the stereo midpoint, not an independent measurement at the joint hit.
    fn add_control(
        &mut self,
        rays: [Option<f64>; 3],
        stereo: Option<[f64; 2]>,
        local: Option<f64>,
    ) {
        if let ([Some(_), Some(_), Some(j)], Some([s, _]), Some(h)) =
            (rays.map(|v| v.filter(|x| x.is_finite())), stereo, local)
        {
            self.add([Some(j - s), Some(s - h), Some(j - h)]);
        } else {
            self.add([None; 3]);
        }
    }

    fn add(&mut self, values: [Option<f64>; 3]) {
        self.total += 1;
        if let [Some(a), Some(b), Some(c)] = values.map(|v| v.filter(|x| x.is_finite())) {
            self.common += 1;
            for (j, x) in [a, b, c].into_iter().enumerate() {
                self.squares[j] += x * x;
                let delta = x - self.mean[j];
                self.mean[j] += delta / self.common as f64;
                self.m2[j] += delta * (x - self.mean[j]);
            }
        }
    }

    // Population spread around the observed mean, not a sensor noise estimate.
    fn mean_and_spread(&self) -> Option<([f64; 3], [f64; 3])> {
        (self.common > 0).then(|| (self.mean, self.m2.map(|v| (v / self.common as f64).sqrt())))
    }

    fn rms(&self) -> Option<[f64; 3]> {
        (self.common > 0).then(|| self.squares.map(|s| (s / self.common as f64).sqrt()))
    }
}

#[test]
fn same_rays_require_all_three_normal_errors() {
    let mut group = NormalComparison::default();
    group.add([Some(-3.), Some(4.), Some(2.)]);
    group.add([Some(3.), Some(4.), Some(0.)]);
    group.add([Some(1.), None, Some(1.)]);
    group.add([Some(1.), Some(1.), Some(f64::NAN)]);
    assert_eq!((group.total, group.common), (4, 2));
    assert_eq!(group.rms(), Some([3., 4., 2_f64.sqrt()]));
    assert_eq!(group.mean_and_spread(), Some(([0., 4., 1.], [3., 0., 1.])));
    assert_eq!(NormalComparison::default().mean_and_spread(), None);
    assert_eq!(NormalComparison::default().rms(), None);
}

#[test]
fn board_control_preserves_signed_differences_and_missing_support() {
    let mut group = NormalComparison::default();
    let rays = [Some(-1.), Some(3.), Some(1.)];
    group.add_control(rays, Some([0.75, 12.]), Some(0.25));
    group.add_control(rays, Some([0.75, 12.]), None);
    group.add_control(rays, None, Some(0.25));
    group.add_control([None, Some(3.), Some(1.)], Some([0.75, 12.]), Some(0.25));
    assert_eq!((group.total, group.common), (4, 1));
    assert_eq!(group.mean_and_spread().unwrap().0, [0.25, 0.5, 0.75]);
}

#[test]
#[ignore = "CBR1_SESSION plus CBR1_EXTRA path list of complete retake archives"]
fn private_cbr1_series() {
    let path = std::env::var_os("CBR1_SESSION").unwrap();
    let source = archive::Archive::open_complete(std::path::Path::new(&path)).unwrap();
    let meta = source.read_pose(0).unwrap().0;
    let s = &meta["session"];
    let board = CalibrationBoard {
        points_mm: serde_json::from_value(s["points_mm"].clone()).unwrap(),
        reference_values: serde_json::from_value(s["reference_values"].clone()).unwrap(),
        serial: s["board"].as_str().unwrap().to_owned(),
    };
    let id = scan_api::ScannerId(s["scanner"].as_str().unwrap().to_owned());
    let set = load(&source, &board, &id, None).unwrap();
    let mut poses = Vec::new();
    for p in set.poses {
        assert!(append_unique(&mut poses, p.unwrap()));
    }
    let n = poses.len();
    let mut repeated = vec![false; n];
    let mut groups: Vec<_> = (0..n).collect();
    let mut origins = vec![std::path::PathBuf::from(&path); n];
    for dir in std::env::split_paths(&std::env::var_os("CBR1_EXTRA").unwrap()) {
        let source = archive::Archive::open_complete(&dir).unwrap();
        let other = load(&source, &board, &id, Some(&set.factory)).unwrap();
        for (i, p) in other.poses.into_iter().enumerate() {
            if append_unique(&mut poses, p.unwrap()) {
                repeated[i] = true;
                groups.push(i);
                origins.push(dir.clone());
                eprintln!(
                    "extra slot={} distance_mm={:?}",
                    i + 1,
                    other.summaries[i].as_ref().unwrap().distance_mm
                );
            }
        }
    }
    assert!(poses.len() > n);
    let order =
        scan_cal::calibrate_solve::coverage::rank_extra_views(&set.factory, &poses, n).unwrap();
    assert_eq!(order.len(), poses.len() - n);
    let differences =
        scan_cal::calibrate_solve::coverage::view_differences(&set.factory, &poses, n, &order)
            .unwrap();
    for (gain, diff) in order.into_iter().zip(differences) {
        eprintln!("priority {gain:?} {diff:?}");
    }
    let [base, extended] = [&poses[..n], &poses[..]].map(|input| {
        let cfg = CalibrationSolveConfig {
            refine_stereo_extrinsics: true,
            ..Default::default()
        };
        let report = solve_cbr1_calibration(&set.factory, &board, input, &cfg).unwrap();
        if let Some(dir) = std::env::var_os("CBR1_AB_DIR") {
            use std::io::Write;
            assert!(report.safety_passed);
            let name = if input.len() == n {
                "base.actcal"
            } else {
                "extra.actcal"
            };
            let bytes = scan_cal::capture::encode_active_calibration(&report.calibrated);
            std::fs::File::create_new(std::path::Path::new(&dir).join(name))
                .unwrap()
                .write_all(&bytes)
                .unwrap();
        }
        let a = &set.factory.ir1_to_ir2.rotation;
        let b = &report.calibrated.ir1_to_ir2.rotation;
        let trace = a
            .iter()
            .flatten()
            .zip(b.iter().flatten())
            .map(|(x, y)| x * y)
            .sum::<f64>();
        let legacy = ((trace - 1.) * 0.5).clamp(-1., 1.).acos().to_degrees();
        let angle = report.stereo_rotation_delta_deg;
        assert!(angle.is_finite());
        eprintln!(
            "gate poses={} legacy_deg={legacy:.9} measured_deg={angle:.9} passed={}",
            input.len(),
            report.safety_passed
        );
        for message in report.warnings.iter().chain(&report.gate_failures) {
            eprintln!("validation poses={}: {message}", input.len());
        }
        if angle > 0. {
            let strict = solve_cbr1_calibration(
                &set.factory,
                &board,
                input,
                &CalibrationSolveConfig {
                    max_stereo_rotation_deg: angle * 0.5,
                    ..cfg
                },
            )
            .unwrap();
            assert!(!strict.safety_passed);
            assert!(
                strict
                    .gate_failures
                    .iter()
                    .any(|m| m.starts_with("Stereo rotation shifted"))
            );
            assert_eq!(report.calibrated, strict.calibrated);
        }
        let support =
            scan_cal::calibrate_solve::coverage::depth_support(&set.factory, input).unwrap();
        let hits = support[..n].iter().flatten().flatten();
        eprintln!(
            "poses={} original support={}/{}",
            input.len(),
            hits.clone().filter(|h| h.inside_other_ranges > 0).count(),
            hits.count()
        );
        let validate = match std::env::var_os("CBR1_SHEET_TEST") {
            None => scan_cal::calibrate_solve::validate_cbr1_lengths,
            Some(v) if v == "curvature" => {
                scan_cal::calibrate_solve::validate_cbr1_curvature_lengths
            }
            Some(v) => panic!("unknown sheet control: {v:?}"),
        };
        validate(
            &set.factory,
            &board,
            input,
            &CalibrationSolveConfig {
                refine_stereo_extrinsics: true,
                ..Default::default()
            },
        )
        .unwrap()
    });
    assert_eq!(base.len(), n);
    assert_eq!(extended.len(), poses.len());
    if std::env::var_os("CBR1_GROUP_HOLDOUT").is_some() {
        assert!(std::env::var_os("CBR1_SHEET_TEST").is_none());
        let grouped = scan_cal::calibrate_solve::validate_cbr1_grouped_lengths(
            &set.factory,
            &board,
            &poses,
            &CalibrationSolveConfig {
                refine_stereo_extrinsics: true,
                ..Default::default()
            },
            &groups,
        )
        .unwrap();
        assert_eq!(grouped.len(), extended.len());
        let mut optical = std::env::var_os("CBR1_OPTICAL_CSV").map(|file| {
            let mut out = std::io::BufWriter::new(std::fs::File::create_new(file).unwrap());
            writeln!(out,"slot,view,k,line,u,v,x,y,residual_mm,gap_mm,ir1_mm_px,ir2_mm_px,ir1_peak,ir1_contrast,ir1_width,ir2_peak,ir2_contrast,ir2_width").unwrap();
            out
        });
        // Score only original views so repeats do not overweight one position.
        let support = scan_cal::calibrate_solve::coverage::grouped_depth_support(
            &set.factory,
            &poses,
            &groups,
        )
        .unwrap();
        let mut stats = std::collections::BTreeMap::new();
        let mut views = std::collections::BTreeMap::new();
        let mut controls = std::collections::BTreeMap::new();
        for (i, fold) in grouped[..n].iter().enumerate() {
            assert_eq!(fold.index, i);
            let (count, beta, rms) = fold.local_bias_probe(&poses[..n]).unwrap();
            eprintln!(
                "BIAS slot={} n={count}/{} beta={beta:.9?} rms={rms:.9?}",
                i + 1,
                poses[i].laser_obs.len()
            );
            for (k, obs) in poses[i].laser_obs.iter().enumerate() {
                let line = obs.plane_index as usize;
                let region = match support[i][k] {
                    None => "unknown",
                    Some(s) if s.inside_other_ranges > 0 => "overlap",
                    Some(_) => "outside",
                };
                let key = (line, region, fold.laser_planes_updated[line]);
                let values = [fold.primary_mm[k], fold.secondary_mm[k], fold.joint_mm[k]];
                controls
                    .entry((key, i + 1))
                    .or_insert_with(NormalComparison::default)
                    .add_control(values, fold.stereo_control[k], fold.dot_height_mm[k]);
                views
                    .entry((key, i + 1))
                    .or_insert_with(NormalComparison::default)
                    .add(values);
                stats
                    .entry(key)
                    .or_insert_with(NormalComparison::default)
                    .add(values);
            }
        }
        for (((line, region, fitted), slot), g) in controls {
            eprintln!(
                "CONTROL line={line} region={region} fitted={fitted} slot={slot} common={}/{} joint_stereo__stereo_local__joint_local_mm={:.9?}",
                g.common,
                g.total,
                g.mean_and_spread()
            );
        }
        for (((line, region, fitted), slot), g) in views {
            eprintln!(
                "VIEW line={line} region={region} fitted={fitted} slot={slot} common={}/{} mean_spread_mm={:.9?}",
                g.common,
                g.total,
                g.mean_and_spread()
            );
        }
        for ((line, region, fitted), g) in stats {
            eprintln!(
                "NORMAL line={line} region={region} fitted={fitted} common={}/{} primary_secondary_joint_mm={:.7?}",
                g.common,
                g.total,
                g.rms()
            );
        }
        for (i, (a, b)) in extended.iter().zip(&grouped).enumerate() {
            let slot = groups[i];
            if !repeated[slot] {
                assert_eq!(a.depth_errors, b.depth_errors);
                continue;
            }
            assert_eq!(b.training_rays, grouped[slot].training_rays);
            let mut original = poses[..n].to_vec();
            let reference = &grouped[slot];
            let (_, beta, _) = reference.local_bias_probe(&original).unwrap();
            original[slot] = poses[i].clone();
            let (expected, check, rms) = reference.local_bias_probe(&original).unwrap();
            assert_eq!(beta, check);
            let images = optical.as_ref().map(|_| {
                let archive = archive::Archive::open_complete(&origins[i]).unwrap();
                let (_, _, [l, r]) = archive.read_pose(slot).unwrap();
                assert_eq!((l.width, l.height), (r.width, r.height));
                assert!(set.factory.frame_mapping.swap_cameras);
                let (w, h) = (usize::from(l.width), usize::from(l.height));
                (
                    w,
                    scan_driver::rle::decode_raptor_ir1_10bit(&l.payload, w, h).unwrap(),
                    scan_driver::rle::decode_mjpg_gray(&r.payload, w, h).unwrap(),
                )
            });
            let mut lines = std::collections::BTreeMap::<u8, Vec<f64>>::new();
            let mut all = Vec::new();
            for (k, obs) in poses[i].laser_obs.iter().enumerate() {
                let line = lines.entry(obs.plane_index).or_default();
                if let (Some([s, gap]), Some(h), Some(response)) = (
                    b.stereo_control[k],
                    b.dot_height_mm[k],
                    b.stereo_column_response(obs),
                ) {
                    let r = s - h - beta[0];
                    if let (Some(out), Some((w, ir1, ir2))) = (optical.as_mut(), images.as_ref()) {
                        let flip = set.factory.frame_mapping.flip_x;
                        let [u, v] = obs.ir1_cal_uv;
                        let [x, y] = obs.ir2_cal_uv;
                        write!(
                            out,
                            "{},{i},{k},{},{u},{v},{x},{y},{r},{gap},{},{}",
                            slot + 1,
                            obs.plane_index,
                            response[0][1],
                            response[1][1]
                        )
                        .unwrap();
                        for profile in [
                            profile_window(ir1, *w, [x, y], flip).and_then(centered_profile),
                            profile_window(ir2, *w, [u, v], flip).and_then(centered_profile),
                        ] {
                            match profile {
                                Some((peak, contrast, width)) => {
                                    write!(out, ",{peak},{contrast},{width}")
                                }
                                None => write!(out, ",,,"),
                            }
                            .unwrap();
                        }
                        writeln!(out).unwrap();
                    }
                    line.push(r);
                    all.push(r);
                }
            }
            assert_eq!(all.len(), expected);
            let metrics = residual_metrics(&all).unwrap();
            assert!((metrics[1] - rms[1]).abs() < 1e-9);
            eprintln!(
                "TAIL slot={} index={i} n={}/{} metrics={metrics:.8?}",
                slot + 1,
                all.len(),
                poses[i].laser_obs.len()
            );
            for (id, values) in lines {
                eprintln!(
                    "TAIL index={i} line={id} n={} metrics={:.8?}",
                    values.len(),
                    residual_metrics(&values)
                );
            }
            let mut paired = Vec::new();
            let mut availability = [0usize; 4];
            assert_eq!(a.depth_errors.len(), b.depth_errors.len());
            for (x, y) in a.depth_errors.iter().zip(&b.depth_errors) {
                availability[2 * usize::from(x[1].is_some()) + usize::from(y[1].is_some())] += 1;
                if let (Some(u), Some(v)) = (x[1], y[1]) {
                    paired.push([u, v]);
                }
            }
            eprintln!(
                "GROUP slot={} index={i} availability={availability:?}",
                slot + 1
            );
            report("ordinary_vs_group", &paired);
            if let Some(out) = optical.as_mut() {
                out.flush().unwrap();
            }
        }
    }
    for folds in [&base, &extended] {
        let mut peak = [0_f64; 2];
        let mut count = 0;
        for (i, a) in folds[..n].iter().enumerate() {
            if repeated[i] {
                continue;
            }
            for (j, b) in folds[..i].iter().enumerate() {
                if repeated[j] {
                    continue;
                }
                for (m, d) in peak.iter_mut().zip(a.stereo_change(b)) {
                    assert!(d.is_finite());
                    *m = m.max(d);
                }
                count += 1;
            }
        }
        assert!(count > 0);
        eprintln!(
            "spread poses={} comparisons={count} max_mm_deg={peak:?}",
            folds.len()
        );
    }
    use std::io::Write;
    let mut windows = std::env::var_os("CBR1_WINDOW_LOG")
        .map(|path| std::io::BufWriter::new(std::fs::File::create_new(path).unwrap()));
    // Retakes are correlated with the training views. Export separately;
    // never mix them into the independent-slot summary.
    let retake = std::env::var_os("CBR1_RETAKE_CSV");
    let regular = std::env::var_os("CBR1_PROJECTION_CSV");
    assert!(retake.is_none() || regular.is_none());
    let retakes_only = retake.is_some();
    let mut projection = retake.or(regular).map(|path| {
        let mut out = std::io::BufWriter::new(std::fs::File::create_new(path).unwrap());
        writeln!(out, "slot,index,line,u,v,z_base,z_extra,dx_base,dx_extra,dy_base,dy_extra,obs_board_base,obs_board_extra,min_base,max_base,min_extra,max_extra,dz_base,dz_extra").unwrap();
        out
    });
    let mut lengths = vec![];
    let mut depths = vec![];
    for (i, (a, b)) in base.iter().zip(&extended).enumerate() {
        assert_eq!((a.index, b.index), (i, i));
        assert_eq!(a.pairs.len(), b.pairs.len());
        let pairs: Vec<_> = a
            .pairs
            .iter()
            .zip(&b.pairs)
            .map(|(x, y)| {
                assert_eq!(x.dots, y.dots);
                [x.error_mm[1], y.error_mm[1]]
            })
            .collect();
        assert_eq!(a.depth_errors.len(), b.depth_errors.len());
        let z: Vec<_> = a
            .depth_errors
            .iter()
            .zip(&b.depth_errors)
            .filter_map(|(x, y)| Some([x[1]?, y[1]?]))
            .collect();
        eprintln!(
            "slot={} repeated={} depth counts={}/{}/{}",
            i + 1,
            repeated[i],
            a.laser_counts[1],
            b.laser_counts[1],
            a.depth_errors.len()
        );
        report("length", &pairs);
        report("z", &z);
        if !repeated[i] {
            if let Some(out) = windows.as_mut() {
                let (_, _, [l, r]) = source.read_pose(i).unwrap();
                assert_eq!((l.width, l.height), (r.width, r.height));
                let (w, h) = (usize::from(l.width), usize::from(l.height));
                let map = &set.factory.frame_mapping;
                assert!(map.swap_cameras);
                let rle = scan_driver::rle::decode_raptor_ir1_10bit(&l.payload, w, h).unwrap();
                let jpeg = scan_driver::rle::decode_mjpg_gray(&r.payload, w, h).unwrap();
                let peaks = scan_cal::triangulate::extract_vertical_stripes_adaptive(
                    &jpeg, w as u32, h as u32, 1, 1, 22,
                );
                for (j, obs) in poses[i].laser_obs.iter().enumerate() {
                    let [u, v] = obs.ir1_cal_uv;
                    let near: Vec<_> = peaks[v as usize]
                        .iter()
                        .filter_map(|p| {
                            let x = if map.flip_x {
                                (w - 1) as f64 - p.subpixel_col
                            } else {
                                p.subpixel_col
                            };
                            ((x - u).abs() <= 12.).then_some((x, p.peak_intensity))
                        })
                        .collect();
                    assert!(near.iter().any(|p| p.0 == u));
                    let a = profile_window(&jpeg, w, obs.ir1_cal_uv, map.flip_x);
                    let b = profile_window(&rle, w, obs.ir2_cal_uv, map.flip_x);
                    writeln!(
                        out,
                        "{} {j} {:?} {a:?} {b:?} {near:?}",
                        i + 1,
                        obs.ir2_cal_uv
                    )
                    .unwrap();
                }
                out.flush().unwrap();
            }
        }
        if repeated[i] == retakes_only {
            if let Some(out) = projection.as_mut() {
                assert_eq!(a.view.len(), poses[i].laser_obs.len());
                assert_eq!(b.view.len(), a.view.len());
                for (j, obs) in poses[i].laser_obs.iter().enumerate() {
                    let line = obs.plane_index as usize;
                    if retakes_only
                        && a.depth_errors[j][1].is_some() != b.depth_errors[j][1].is_some()
                    {
                        eprintln!(
                            "RETAKE_CHANGE slot={} index={j} line={line} base={:?} extra={:?}",
                            i + 1,
                            (a.board_xy_mm[j], a.primary_miss[j]),
                            (b.board_xy_mm[j], b.primary_miss[j])
                        );
                    }
                    let [[lo, hi], [lo2, hi2]] = [a, b].map(|fold| {
                        assert_eq!(
                            fold.fitted_z_mm[line].is_some(),
                            fold.laser_planes_updated[line]
                        );
                        fold.fitted_z_mm[line].unwrap_or([f64::NAN; 2])
                    });
                    let [dz, dz2] = [a, b].map(|fold| fold.depth_errors[j][1].unwrap_or(f64::NAN));
                    let [u, v] = obs.ir1_cal_uv;
                    let [x, y] = [a.view[j], b.view[j]].map(|view| {
                        view.and_then(|hit| {
                            let [dx, dy] = hit.sheet_minus_board_px?;
                            Some([hit.z_mm, dx, dy, hit.secondary_delta_px[0]])
                        })
                        .unwrap_or([f64::NAN; 4])
                    });
                    writeln!(
                        out,
                        "{},{j},{},{u},{v},{},{},{},{},{},{},{},{},{lo},{hi},{lo2},{hi2},{dz},{dz2}",
                        i + 1,
                        obs.plane_index,
                        x[0],
                        y[0],
                        x[1],
                        y[1],
                        x[2],
                        y[2],
                        x[3],
                        y[3]
                    )
                    .unwrap();
                }
            }
        }
        if !repeated[i] {
            lengths.extend(pairs);
            depths.extend(z);
        }
    }
    if let Some(mut out) = projection {
        out.flush().unwrap();
    }
    report("other length", &lengths);
    report("other z", &depths);
}

#[test]
fn profile_window_preserves_sensor_units_and_calibration_order() {
    let row: Vec<u16> = (0..60).map(|i| i * 16).collect();
    let w = profile_window(&row, 30, [14.75, 1.], true).unwrap();
    assert_eq!([w[0], w[12], w[24]], [896, 704, 512]);
    assert_eq!(profile_window(&row, 30, [15., 0.], false).unwrap()[12], 240);
    assert!(profile_window(&row, 30, [11., 0.], true).is_none());
    assert!(profile_window(&row, 30, [15., 0.5], false).is_none());
}

#[test]
fn copies_do_not_count_as_repeats() {
    let mut p = CalibrationPoseCapture {
        label: "original".into(),
        dots: vec![],
        mean_accel_g: None,
        laser_obs: vec![PoseLaserObservation {
            plane_index: 0,
            ir1_cal_uv: [1., 2.],
            ir2_cal_uv: [3., 4.],
        }],
    };
    let mut poses = vec![p.clone()];
    p.label = "copy".into();
    assert!(!append_unique(&mut poses, p.clone()));
    p.laser_obs[0].ir2_cal_uv[0] += 0.001;
    assert!(append_unique(&mut poses, p.clone()));
    assert!(!append_unique(&mut poses, p));
    assert_eq!(poses.len(), 2);
}
