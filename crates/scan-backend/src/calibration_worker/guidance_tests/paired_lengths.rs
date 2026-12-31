use super::*;

#[derive(PartialEq)]
struct Dot {
    id: usize,
    xy: [f64; 2],
    xyz: [f64; 3],
    clipped: bool,
}

// One vote per physical length, even when one class has more repeats.
fn compare(views: &[Vec<Dot>]) -> Vec<([usize; 2], [f64; 2])> {
    let mut groups = std::collections::BTreeMap::new();
    for dots in views {
        for a in dots {
            for b in dots.iter().filter(|b| b.id > a.id) {
                let nominal = (a.xy[0] - b.xy[0]).hypot(a.xy[1] - b.xy[1]);
                let measured = (a.xyz[0] - b.xyz[0])
                    .hypot(a.xyz[1] - b.xyz[1])
                    .hypot(a.xyz[2] - b.xyz[2]);
                assert!(nominal.is_finite() && measured.is_finite());
                let stats = groups.entry([a.id, b.id]).or_insert([(0., 0usize); 2]);
                let (sum, n) = &mut stats[usize::from(a.clipped || b.clipped)];
                *sum += (measured - nominal).powi(2);
                *n += 1;
            }
        }
    }
    groups
        .into_iter()
        .filter(|(_, s)| s.iter().all(|(_, n)| *n > 0))
        .map(|(ids, s)| (ids, s.map(|(sum, n)| (sum / n as f64).sqrt())))
        .collect()
}

#[test]
#[ignore = "CBR1_REPEATS: colon-separated complete archives; CBR1_POSITION: 1..9"]
fn paired_clipping_replay() {
    let slot = std::env::var("CBR1_POSITION")
        .unwrap()
        .parse::<usize>()
        .unwrap();
    assert!((1..=9).contains(&slot));
    let mut views = Vec::new();
    let mut reference = None;
    for path in std::env::split_paths(&std::env::var_os("CBR1_REPEATS").unwrap()) {
        let source = archive::Archive::open_complete(&path).unwrap();
        let (meta, cal, [left, right]) = source.read_pose(slot - 1).unwrap();
        let s = &meta["session"];
        let board = CalibrationBoard {
            serial: s["board"].as_str().unwrap().into(),
            points_mm: serde_json::from_value(s["points_mm"].clone()).unwrap(),
            reference_values: serde_json::from_value(s["reference_values"].clone()).unwrap(),
        };
        let identity = (
            s["scanner"].as_str().unwrap().to_owned(),
            s["driver"].as_str().unwrap().to_owned(),
            board.serial.clone(),
            board.points_mm.clone(),
            board.reference_values,
            cal.clone(),
        );
        assert!(reference.get_or_insert_with(|| identity.clone()) == &identity);
        let decode = |r: &scan_io::raw_recording::RawRecord| {
            scan_driver::rle::decode_mjpg_gray(&r.payload, r.width.into(), r.height.into()).unwrap()
        };
        let ev = evaluate_cbr1_stereo_frame(
            &decode(&left),
            &decode(&right),
            left.width.into(),
            left.height.into(),
            &cal,
            &board,
        );
        assert!(ev.board_to_ir1.is_some());
        let dots: Vec<_> = ev
            .stereo_dots
            .iter()
            .map(|d| Dot {
                id: d.dot_index,
                xy: d.board_mm,
                xyz: d.stereo_ir1_mm,
                clipped: dot_clipping([&ev.ir1.indexed_dots, &ev.ir2.indexed_dots], d.dot_index)
                    .contains(&true),
            })
            .collect();
        assert!(!views.contains(&dots), "duplicate observations");
        views.push(dots);
    }
    let rows = compare(&views);
    assert!(!rows.is_empty(), "no paired clipping contrast");
    for (ids, rms) in &rows {
        eprintln!("paired,{},{},{},{}", ids[0], ids[1], rms[0], rms[1]);
    }
}

#[test]
fn paired_lengths_match_ids_not_order_or_pose() {
    let dot = |id, x, clipped| Dot {
        id,
        xy: [id as f64 * 10., 0.],
        xyz: [x, 0., 200.],
        clipped,
    };
    let a = vec![dot(0, 5., false), dot(1, 15., false), dot(2, 25., true)];
    let b = vec![dot(3, 60., false), dot(1, 40.5, true), dot(0, 30., false)];
    let c = vec![dot(1, 21., false), dot(0, 10., false)];
    let result = compare(&[a, b, c]);
    assert_eq!(result.len(), 1);
    let (ids, rms) = result[0];
    assert_eq!(ids, [0, 1]);
    assert!((rms[0] - 0.5_f64.sqrt()).abs() < 1e-10);
    assert_eq!(rms[1], 0.5);
}
