use super::*;
use scan_backend::calibration_worker::CapturedPoseSummary;

fn verify(s: &CalibrationWizardSnapshot, expected: usize) {
    for (w, h) in [(760., 520.), (980., 680.), (1280., 800.)] {
        let ctx = egui::Context::default();
        crate::theme::apply_studio_theme(&ctx);
        let mut selected = None;
        let screen = Rect::from_min_size(Pos2::ZERO, Vec2::new(w, h));
        let mut frame = |events| {
            let mut action = None;
            let mut out = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(screen),
                    events,
                    ..Default::default()
                },
                |ui| {
                    egui::CentralPanel::default().show(ui, |ui| {
                        action = show(ui, s, &mut false, &mut selected, true);
                    });
                },
            );
            out.textures_delta.clear();
            let labels: Vec<_> = out
                .shapes
                .iter()
                .filter_map(|sh| match &sh.shape {
                    egui::Shape::Text(t) => Some((
                        t.galley.text().to_owned(),
                        t.visual_bounding_rect(),
                        sh.clip_rect,
                    )),
                    _ => None,
                })
                .collect();
            (action, labels)
        };
        for _ in 0..3 {
            frame(vec![]);
        }
        let (_, labels) = frame(vec![]);
        if let (Some(a), Some(b)) = (&s.original_holdout, s.solve_report.as_ref()
            .and_then(|r| r.holdout_calibrated_metrics.as_ref()))
            && b.laser_sample_count == a.laser_sample_count
            && b.laser_depth_rms_mm > a.laser_depth_rms_mm
        {
            assert!(labels.iter().any(|(l, _, _)| l.contains("RMS gestiegen")));
        }
        for p in s.captured_slots.iter().flatten() {
            assert!(labels.iter().any(|(l, _, _)| l.contains(&format!("n={}", p.frame_count))));
            if p.frame_count > 1 { assert!(labels.iter().any(|(l, _, _)| l.contains(&format!("± {:.2}", p.distance_std_mm)))); }
        }
        let buttons: Vec<_> = labels
            .iter()
            .filter(|(l, _, _)| l == "Neu aufnehmen")
            .collect();
        assert_eq!(buttons.len(), 9);
        for (l, r, clip) in &labels {
            assert!(
                r.right() <= w + 1. && r.left() >= -1.,
                "{l} outside {w}: {r:?}"
            );
            if l == "Neu aufnehmen" || l == "Fertig · Schließen" {
                assert!(
                    clip.expand(1.).contains_rect(*r),
                    "{l}: {r:?} clipped by {clip:?}"
                );
            }
        }
        let click = |pos, pressed| {
            vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: Default::default(),
                },
            ]
        };
        let pos = labels
            .iter()
            .find(|(l, _, _)| l == "Position wiederholen")
            .unwrap()
            .1
            .center();
        frame(click(pos, true));
        assert_eq!(frame(click(pos, false)).0, None);
        let (_, confirm) = frame(vec![]);
        let pos = confirm
            .iter()
            .find(|(l, _, _)| l == "Kamera und Laser starten")
            .unwrap()
            .1
            .center();
        frame(click(pos, true));
        assert_eq!(frame(click(pos, false)).0, Some(Action::Retake(expected)));
        eprintln!(
            "{w}x{h}: all nine retake actions visible; confirmed slot {}",
            expected + 1
        );
    }
}

#[test]
fn finish_layout_and_retake_confirmation() {
    let mut s = CalibrationWizardSnapshot::default();
    s.capture_complete = true;
    s.captured_slots = std::array::from_fn(|i| {
        Some(CapturedPoseSummary {
            slot_index: i,
            label: String::new(),
            dot_count: 38,
            laser_samples: 1200,
            frame_count: 16,
            distance_std_mm: 0.12,
            tilt_std_deg: 0.08,
            distance_mm: 405.,
            tilt_deg: 11.,
            factory_cmm_rms_mm: 0.1,
            clipped_pct: if i == 4 { 16.2 } else { 0. },
            laser_rms_mm: 0.3,
            solved_rms_mm: Some(if i == 4 { 0.6 } else { 0.2 }),
        })
    });
    verify(&s, 4);
}

#[test]
#[ignore = "set CBR1_SESSION and XDG_DATA_HOME to an archived wizard session and its data root"]
fn archived_finish_layout() {
    use scan_io::raw_recording::{CaptureConfig, RawReader};
    let dir = PathBuf::from(std::env::var_os("CBR1_SESSION").unwrap());
    let index: serde_json::Value =
        serde_json::from_slice(&std::fs::read(dir.join("current.json")).unwrap()).unwrap();
    let mut reader = RawReader::open(
        std::fs::File::open(dir.join(index["slots"][0].as_str().unwrap())).unwrap(),
    )
    .unwrap();
    let config = CaptureConfig::decode(&reader.next_record().unwrap().unwrap().payload).unwrap();
    let meta: serde_json::Value = serde_json::from_slice(&config.context).unwrap();
    let session = &meta["session"];
    let board = CalibrationBoard {
        serial: session["board"].as_str().unwrap().into(),
        points_mm: serde_json::from_value(session["points_mm"].clone()).unwrap(),
        reference_values: serde_json::from_value(session["reference_values"].clone()).unwrap(),
    };
    // The measured positions must land on the same display cells as the nominal plate.
    // Round only in this test, never in the marker renderer or solver.
    let cells = |markers: Vec<GuidanceMarker>| {
        let mut cells = markers.into_iter().map(|m| {
            let [x, y, _] = m.pos_mm;
            (((x + 75.) / 30.).round() as i32, ((90. - y) / 30.).round() as i32, m.diameter_mm as i32)
        }).collect::<Vec<_>>();
        cells.sort_unstable();
        cells
    };
    assert_eq!(cells(table::markers(Some(&board), None)), cells(table::markers(None, None)));
    let mut worker = CalibrationWorker::review_latest(
        board,
        scan_api::ScannerId(session["scanner"].as_str().unwrap().into()),
    );
    worker.stop();
    let s = worker.snapshot();
    assert!(s.review_only && s.capture_complete, "{:?}", s.last_error);
    assert_eq!(s.raw_directory.as_ref(), Some(&dir));
    assert_eq!(s.spatial.len(), 63);
    let lateral = s.spatial.iter().find(|v| v.position == 6 && v.line == 5).unwrap();
    eprintln!("CBR1 lateral {lateral:?} direction={:?}", lateral.direction());
    if lateral.outside > 0 && lateral.rows.is_some() {
        assert!(matches!(lateral.direction(), Some(8 | 9)));
    }
    assert!(s.spatial.iter().any(|v| v.inside > 0 && v.outside > 0));
    assert!(s.spatial.iter().any(|v| v.direction().is_some()));
    let worst = s
        .captured_slots
        .iter()
        .flatten()
        .max_by(|a, b| a.solved_rms_mm.partial_cmp(&b.solved_rms_mm).unwrap())
        .unwrap()
        .slot_index;
    verify(&s, worst);
    if let Some(extra) = std::env::var_os("CBR1_EXTRA") {
        let board = CalibrationBoard {
            serial: session["board"].as_str().unwrap().into(),
            points_mm: serde_json::from_value(session["points_mm"].clone()).unwrap(),
            reference_values: serde_json::from_value(session["reference_values"].clone()).unwrap(),
        };
        let mut worker = CalibrationWorker::review_with_extras(
            board,
            scan_api::ScannerId(session["scanner"].as_str().unwrap().into()),
            dir,
            vec![(5, extra.into())],
        );
        worker.stop();
        let augmented = worker.snapshot();
        assert_eq!(augmented.spatial.len(), 70, "{:?}", augmented.last_error);
        let base = s.solve_report.as_ref().unwrap();
        let fit = augmented.solve_report.as_ref().unwrap();
        assert_eq!(fit.calibrated_metrics.pose_count, base.calibrated_metrics.pose_count + 1);
        assert_ne!(fit.calibrated, base.calibrated);
        assert_eq!(fit.holdout_factory_metrics, base.holdout_factory_metrics);
        assert_eq!(augmented.original_holdout, base.holdout_calibrated_metrics);
        assert!(augmented.saved_override_path.is_none());
        eprintln!("poses=10 lateral={:?}", augmented.spatial.iter()
            .find(|v| v.position == 6 && v.line == 5 && v.extra == 0));
        for r in [base, fit] {
            let m = r.holdout_calibrated_metrics.as_ref().unwrap();
            eprintln!("gate={} planes={:?} ID5={:?}", r.safety_passed, r.planes_updated,
                m.per_plane.iter().find(|p| p.plane_index == 5));
            eprintln!("poses={} test={} rays={} rms={:.7} mm", r.calibrated_metrics.pose_count,
                m.pose_count, m.laser_sample_count, m.laser_depth_rms_mm);
        }
        verify(&augmented, worst);
        assert!(
            augmented.review_only
                && augmented
                    .spatial
                    .iter()
                    .any(|v| v.extra == 1 && v.position == 5)
        );
    }
    let mut live = s.clone();
    live.review_only = false;
    verify(&live, worst);
}
#[test]
fn spatial_review_click_starts_separate_target_not_retake() {
    verify_supplement(5, 6, [820, 950], 9);
    verify_supplement(6, 5, [50, 186], 8);
}

fn verify_supplement(position: usize, line: usize, rows: [usize; 2], direction: usize) {
    let mut s = CalibrationWizardSnapshot {
        review_only: true,
        capture_complete: true,
        ..Default::default()
    };
    s.spatial
        .push(scan_backend::calibration_worker::SheetSupport {
            position,
            line,
            inside: 7,
            outside: 3,
            unknown: 2,
            rows: Some(rows),
            ..Default::default()
        });
    s.spatial.insert(
        0,
        scan_backend::calibration_worker::SheetSupport {
            position: 3,
            line: 4,
            inside: 5,
            outside: 5,
            unknown: 1,
            rows: Some([10, 120]),
            ..Default::default()
        },
    );
    let ctx = egui::Context::default();
    let frame = |events| {
        let mut action = None;
        let mut out = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(760., 520.))),
                events,
                ..Default::default()
            },
            |ui| {
                egui::CentralPanel::default().show(ui, |ui| {
                    action = show(ui, &s, &mut false, &mut None, true);
                });
            },
        );
        out.textures_delta.clear();
        let labels = out
            .shapes
            .iter()
            .filter_map(|sh| match &sh.shape {
                egui::Shape::Text(t) => Some((
                    t.galley.text().to_owned(),
                    t.visual_bounding_rect(),
                    sh.clip_rect,
                )),
                _ => None,
            })
            .collect::<Vec<_>>();
        (action, labels)
    };
    for _ in 0..3 {
        frame(vec![]);
    }
    let (_, labels) = frame(vec![]);
    let click = |pos, pressed| {
        vec![
            egui::Event::PointerMoved(pos),
            egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed,
                modifiers: Default::default(),
            },
        ]
    };
    let open = labels
        .iter()
        .find(|(l, _, _)| l == "Y/Z · Zusatzaufnahme")
        .unwrap()
        .1
        .center();
    frame(click(open, true));
    assert_eq!(frame(click(open, false)).0, None);
    for _ in 0..3 {
        frame(vec![]);
    }
    let (_, labels) = frame(vec![]);
    for text in [
        &format!("Pos. {position}"),
        &format!("Laser-ID {line}"),
        &format!("{}–{}", rows[0], rows[1]),
        &format!("Neigung {direction}"),
        "Pos. 3 · Laser-ID 4",
        "10–120",
        "unbekannt 1",
    ] {
        assert!(labels.iter().any(|(l, _, _)| l.contains(text)), "{text}");
    }
    let (_, rect, clip) = labels
        .iter()
        .find(|(l, _, _)| l == "Zusatzaufnahme · Laser starten")
        .unwrap();
    assert!(clip.expand(1.).contains_rect(*rect));
    let pos = rect.center();
    assert_eq!(frame(click(pos, true)).0, None);
    assert_eq!(frame(click(pos, false)).0, Some(Action::Supplement(position, direction)));
}
