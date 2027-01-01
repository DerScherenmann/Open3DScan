//! Diagnostic only: fit board registration without either suspect endpoint.
//! No predicted pixel is ever returned to the calibration solver.
use super::super::*;
use scan_cal::{
    calibrate_solve::validate_cbr1_lengths,
    cbr1::align_planar_board_to_3d,
    geometry::{project_point, undistort_pixel},
    triangulate::triangulate_stereo_rays,
};

#[test]
#[ignore = "requires original nine-pose SCAN_CBR1_ARCHIVE"]
fn private_cbr1_endpoint_control() {
    compare_archive(false);
}

#[test]
#[ignore = "requires nine legacy Raptor pairs with original RLE"]
fn private_cbr1_phase3() {
    compare_archive(true);
}

fn compare_archive(profile: bool) {
    let path = std::env::var_os("SCAN_CBR1_ARCHIVE").unwrap();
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
    let poses = set.poses.map(Option::unwrap);
    let cfg = CalibrationSolveConfig { refine_stereo_extrinsics: true, ..Default::default() };
    let folds = validate_cbr1_lengths(&set.factory, &board, &poses, &cfg).unwrap();
    let (fold, pair) = folds.iter().flat_map(|f| f.pairs.iter().map(move |p| (f,p)))
        .max_by(|a,b| a.1.error_mm[1].abs().total_cmp(&b.1.error_mm[1].abs())).unwrap();
    let dots = &poses[fold.index].dots;
    let updated = GUIDED_POSES.iter().enumerate().map(|(i, spec)| {
        let (_, cal, [left, right]) = source.read_pose(i).unwrap();
        let (w,h) = (left.width.into(), left.height.into());
        let decode = |r: &scan_io::raw_recording::RawRecord| {
            scan_driver::rle::decode_mjpg_gray(&r.payload, r.width.into(), r.height.into()).unwrap()
        };
        let (a,b) = (decode(&left),decode(&right));
        let ev = scan_cal::cbr1::evaluate_cbr1_stereo_frame_v2(&a,&b,w,h,&cal,&board);
        let bits = profile.then(|| {
            let (gray, low) = archive::decode_profile(&left).unwrap();
            assert_eq!(gray, a);
            low
        });
        let p = capture_evaluated_pose([&a,&b],(w,h),&cal,&board,spec.label,&ev,bits.as_deref()).unwrap().0;
        assert!(p.dots.iter().map(|d| d.dot_index).eq(poses[i].dots.iter().map(|d| d.dot_index)));
        p
    }).collect::<Vec<_>>();
    let new = validate_cbr1_lengths(&set.factory, &board, &updated, &cfg).unwrap();
    let stats = [&folds,&new].map(|fs| {
        let errors = fs.iter().flat_map(|f| &f.pairs).map(|p|p.error_mm[1]).collect::<Vec<_>>();
        if !profile { assert_eq!(errors.len(),3331); }
        assert!(!errors.is_empty());
        let max = errors.iter().map(|e| e.abs()).fold(0.,f64::max);
        let rms = (errors.iter().map(|e| e*e).sum::<f64>()/errors.len() as f64).sqrt();
        let target = fs.iter().find(|f|f.index==fold.index).unwrap().pairs.iter().find(|p|p.dots==pair.dots).unwrap().error_mm[1];
        (max,rms,target)
    });
    eprintln!("CROSSING max/rms/pair={stats:?}");
    if profile {
        // Same calibrated primary ray, not just a matching scanline. A changed
        // secondary centroid is precisely what this Profile V3 check exercises.
        assert!(set.factory.frame_mapping.swap_cameras);
        for sheet in 0..7 {
            let mut sq = [0.; 4];
            let mut counts = [0usize; 3];
            for f in &folds {
                let i = f.index;
                let g = new.iter().find(|g| g.index == i).unwrap();
                let key = |o: &PoseLaserObservation| o.ir1_cal_uv.map(f64::to_bits);
                let mut hits = std::collections::BTreeMap::new();
                for (o, e) in updated[i].laser_obs.iter().zip(&g.depth_errors) {
                    if o.plane_index == sheet {
                        counts[1] += 1;
                        assert!(hits.insert(key(o), e).is_none());
                    }
                }
                for (o, e) in poses[i].laser_obs.iter().zip(&f.depth_errors) {
                    if o.plane_index != sheet { continue; }
                    counts[0] += 1;
                    let Some(other) = hits.remove(&key(o)) else { continue };
                    if let ([Some(a),Some(b)], [Some(c),Some(d)]) = (*e,*other) {
                        counts[2] += 1;
                        for (s,x) in sq.iter_mut().zip([a,b,c,d]) { *s += x*x; }
                    }
                }
            }
            assert!(counts[2] > 0);
            let rms = sq.map(|s: f64| (s/counts[2] as f64).sqrt());
            eprintln!("PHASE3 sheet={sheet} old/new/common={counts:?} rms={rms:?}");
        }
        return;
    }
    assert!(stats[1].0 < stats[0].0 && stats[1].1 < stats[0].1);
    let (trained, _) = fold.replay_reference(&board);
    for (model, cal) in [&set.factory, trained].into_iter().enumerate() {
        let measure = |[u,v,x,y]: [f64;4]| {
            triangulate_stereo_rays(
                undistort_pixel(u,v,&cal.ir1_intrinsics,&cal.ir1_distortion),
                undistort_pixel(x,y,&cal.ir2_intrinsics,&cal.ir2_distortion),
                &cal.ir1_to_ir2,
            ).unwrap()
        };
        let pixels = |d: &scan_cal::calibrate_solve::PoseDotObservation| {
            let [u,v] = d.ir1_cal_uv;
            let [x,y] = d.ir2_cal_uv;
            [u,v,x,y]
        };
        let (xy, xyz): (Vec<_>,Vec<_>) = dots.iter()
            .filter(|d| !pair.dots.contains(&d.dot_index))
            .map(|d| (d.board_mm,measure(pixels(d)).0)).unzip();
        let (pose, _) = align_planar_board_to_3d(&xy,&xyz).unwrap();
        let ends = pair.dots.map(|id| dots.iter().find(|d| d.dot_index == id).unwrap());
        let observed = ends.map(pixels);
        let error = |uv: [[f64;4];2]| {
            let [a,b] = uv.map(|p| measure(p).0);
            (0..3).map(|k| (a[k]-b[k]).powi(2)).sum::<f64>().sqrt()-pair.nominal_mm
        };
        assert!((error(observed)-pair.error_mm[model]).abs()<1e-9);
        for (i,d) in ends.iter().enumerate() {
            let [x,y] = d.board_mm;
            let p = pose.transform_point([x,y,0.]);
            let (a,b) = project_point(p,&cal.ir1_intrinsics,&cal.ir1_distortion).unwrap();
            let (c,e) = project_point(cal.ir1_to_ir2.transform_point(p),&cal.ir2_intrinsics,&cal.ir2_distortion).unwrap();
            let expected = [a,b,c,e];
            let delta: [f64;4] = std::array::from_fn(|k| observed[i][k]-expected[k]);
            let effect: [f64;4] = std::array::from_fn(|k| {
                let mut probe = observed;
                probe[i][k] = expected[k];
                error(observed)-error(probe)
            });
            let (mid, skew) = measure(observed[i]);
            let local = pose.inverse().transform_point(mid);
            eprintln!("END pose={} model={model} id={} err={} uv={:?} delta={delta:?} effect={effect:?} skew={skew} xyz={:?}",fold.index+1,d.dot_index,error(observed),observed[i],[local[0]-x,local[1]-y,local[2]]);
        }
    }
}
