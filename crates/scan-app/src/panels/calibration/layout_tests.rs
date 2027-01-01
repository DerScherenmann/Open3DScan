use super::*;
use scan_backend::calibration_worker::CapturedPoseSummary;

#[test]
fn calibration_sidebar_fits_narrow_and_wide_panels() {
    let mut wizard = CalibrationWizard::default();
    let mut snap = CalibrationWizardSnapshot::default();
    snap.active_slot = 4;
    snap.captured_slots = std::array::from_fn(|i| {
        (i != 4).then(|| CapturedPoseSummary {
            frame_count: 12,
            distance_std_mm: 0.11,
            tilt_std_deg: 0.05,
            slot_index: i,
            label: String::new(),
            dot_count: 38,
            laser_samples: 17321,
            distance_mm: 331.4,
            tilt_deg: 18.3,
            factory_cmm_rms_mm: 0.1,
            clipped_pct: 0.,
            laser_rms_mm: 0.2,
            solved_rms_mm: None,
        })
    });
    assert!(!ready_to_solve(&snap));
    let mut full = snap.clone();
    full.captured_slots[4] = full.captured_slots[0].clone();
    full.captured_slots[4].as_mut().unwrap().slot_index = 4;
    assert!(ready_to_solve(&full));
    full.capturing_burst = true;
    assert!(!ready_to_solve(&full));
    snap.capturing_burst = true;
    snap.burst_count = 4;
    snap.target_hint = "Bild zu hell? Reflexion vermeiden oder Belichtung senken.".into();
    for (width, de) in [(228., true), (290., false), (390., true)] {
        let ctx = egui::Context::default();
        crate::theme::apply_studio_theme(&ctx);
        let mut out = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(width, 1800.))),
                ..Default::default()
            },
            |ui| {
                wizard.capture_controls(ui, &snap, de);
                wizard.checklist(ui, Some(&snap), de);
            },
        );
        out.textures_delta.clear();
        let mut seen = Vec::new();
        for sh in &out.shapes {
            if let egui::Shape::Text(t) = &sh.shape {
                let rect = t.visual_bounding_rect();
                assert!(
                    sh.clip_rect.expand(2.).contains_rect(rect),
                    "{width}: clipped {} {rect:?}",
                    t.galley.text()
                );
                for (other, prev) in &seen {
                    assert!(
                        !rect.shrink(1.).intersects(*prev),
                        "{width}: {} overlaps {other}",
                        t.galley.text()
                    );
                }
                seen.push((t.galley.text(), rect));
            }
        }
        for needle in [
            if de {
                "Jetzt aufnehmen"
            } else {
                "Capture pose now"
            },
            if de { "Bild zu hell" } else { "Too bright" },
            "n=12",
            "± 0.11",
            "± 0.05",
            "4/16",
        ] {
            assert!(
                seen.iter().any(|(text, _)| text.contains(needle)),
                "missing {needle}"
            );
        }
        assert!(seen.iter().any(|(label, _)| label.contains("8/9")));
    }
}
#[test]
fn calibration_camera_and_level_stay_visible() {
    for (width, height, de) in [(470., 350., true), (640., 470., false), (1184., 780., true)] {
        let ctx = egui::Context::default();
        crate::theme::apply_studio_theme(&ctx);
        let snap = CalibrationWizardSnapshot {
            live_locked: true,
            live_distance_mm: 239.,
            capturing_burst: true,
            burst_count: 4,
            active_slot: 6,
            ..Default::default()
        };
        let mut wizard = CalibrationWizard::default();
        let mut out = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(width, height))),
                ..Default::default()
            },
            |ui| {
                let mut view = ViewportWidget::new(None);
                view.german = de;
                view.frame_guidance_camera(GuidanceTargetMesh::Cbr1Board);
                wizard.render_snapshot(&mut view, ui, None, Some(snap.clone()));
            },
        );
        out.textures_delta.clear();
        let mut labels = Vec::new();
        for sh in &out.shapes {
            if let egui::Shape::Text(t) = &sh.shape {
                let rect = t.visual_bounding_rect();
                // Projected waypoints, scanner labels and cube faces move with the camera.
                if sh.clip_rect.bottom() <= height - 150.
                    && sh.clip_rect.right() < width * 0.8
                    && !t.galley.text().contains("Zoom")
                {
                    continue;
                }
                assert!(
                    sh.clip_rect.expand(2.).contains_rect(rect),
                    "{width}: clipped {} {rect:?}",
                    t.galley.text()
                );
                for (other, prev) in &labels {
                    assert!(
                        !rect.shrink(1.).intersects(*prev),
                        "{width}: {} overlaps {other}",
                        t.galley.text()
                    );
                }
                labels.push((t.galley.text(), rect));
            }
        }
        for key in ["270°", if de { "Spiegeln" } else { "Mirror" }] {
            assert!(
                labels
                    .iter()
                    .any(|(l, r)| l.contains(key) && r.left() > width * 0.5),
                "{key}"
            );
        }
        for key in ["239", "235–335", "4/16"] {
            assert!(
                labels
                    .iter()
                    .any(|(l, r)| l.contains(key) && r.top() > height * 0.5),
                "{key}"
            );
        }
    }
}
#[test]
fn calibration_narrow_results_and_single_frame() {
    let mut snap = CalibrationWizardSnapshot {
        capture_complete: true,
        ..Default::default()
    };
    snap.captured_slots[0] = Some(CapturedPoseSummary {
        slot_index: 0,
        label: String::new(),
        frame_count: 1,
        distance_std_mm: 0.,
        tilt_std_deg: 0.,
        dot_count: 38,
        laser_samples: 3240,
        distance_mm: 185.,
        tilt_deg: 3.,
        factory_cmm_rms_mm: 0.1,
        clipped_pct: 0.,
        laser_rms_mm: 0.2,
        solved_rms_mm: None,
    });
    for de in [true, false] {
        let ctx = egui::Context::default();
        crate::theme::apply_studio_theme(&ctx);
        let mut out = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(228., 1100.))),
                ..Default::default()
            },
            |ui| {
                finish::show(ui, &snap, &mut false, &mut None, de);
            },
        );
        out.textures_delta.clear();
        let mut found = false;
        for sh in &out.shapes {
            if let egui::Shape::Text(t) = &sh.shape {
                let rect = t.visual_bounding_rect();
                assert!(
                    sh.clip_rect.expand(2.).contains_rect(rect),
                    "clipped {} {rect:?}",
                    t.galley.text()
                );
                if t.galley.text().contains("185.00 mm") {
                    found = true;
                    assert!(!t.galley.text().contains('±'));
                }
            }
        }
        assert!(found);
    }
}
