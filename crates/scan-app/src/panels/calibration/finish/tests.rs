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
                        action = show(ui, s, &mut false, &mut selected);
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
    let mut worker = CalibrationWorker::review_latest(
        board,
        scan_api::ScannerId(session["scanner"].as_str().unwrap().into()),
    );
    worker.stop();
    let s = worker.snapshot();
    assert!(s.review_only && s.capture_complete, "{:?}", s.last_error);
    assert_eq!(s.raw_directory.as_ref(), Some(&dir));
    let worst = s
        .captured_slots
        .iter()
        .flatten()
        .max_by(|a, b| a.solved_rms_mm.partial_cmp(&b.solved_rms_mm).unwrap())
        .unwrap()
        .slot_index;
    verify(&s, worst);
    let mut live = s.clone();
    live.review_only = false;
    verify(&live, worst);
}
