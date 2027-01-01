use super::*;
use scan_api::AppStateSnapshot;

fn interact(
    panel: &mut ScanPanel,
    snap: &AppStateSnapshot,
    de: bool,
    buttons: &[&str],
) -> (Vec<String>, Vec<UiCommand>) {
    let eg = egui::Context::default();
    let mut commands = vec![];
    let mut profile = Default::default();
    let mut frame = |events| {
        let mut output = eg.run_ui(
            egui::RawInput {
                events,
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1500., 930.),
                )),
                ..Default::default()
            },
            |ui| {
                ui.set_width(300.);
                let mut ctx = PanelCtx {
                    snap,
                    commands: &mut commands,
                    fit_node: &mut None,
                    selected_points: 0,
                    interaction: &mut Default::default(),
                };
                panel.ui(
                    ui,
                    &mut ctx,
                    Tool::Exposure,
                    de,
                    &mut profile,
                    &mut Default::default(),
                );
            },
        );
        output.textures_delta.clear();
        output
            .shapes
            .iter()
            .filter_map(|s| match &s.shape {
                egui::Shape::Text(t) => Some((
                    t.galley.text().to_owned(),
                    t.visual_bounding_rect().center(),
                )),
                _ => None,
            })
            .collect::<Vec<_>>()
    };
    for &button in buttons {
        for _ in 0..10 {
            frame(vec![]);
        }
        let labels = frame(vec![]);
        let pos = labels
            .iter()
            .find(|(t, _)| t == button)
            .unwrap_or_else(|| panic!("missing {button}: {labels:?}"))
            .1;
        for pressed in [true, false] {
            frame(vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: Default::default(),
                },
            ]);
        }
    }
    for _ in 0..20 {
        frame(vec![]);
    }
    (
        frame(vec![]).into_iter().map(|(s, _)| s).collect(),
        commands,
    )
}

#[test]
fn recording_gallery_applies_only_on_confirmation() {
    let s = AppStateSnapshot::default();
    let mut panel = ScanPanel::default();
    let (labels, cmds) = interact(&mut panel, &s, true, &["Scan-Einstellungen"]);
    assert!(cmds.is_empty());
    assert!(labels.iter().any(|t| t == "Aufzeichnung und Leistung"));
    panel.close_gallery();
    let (_, commands) = interact(
        &mut panel,
        &s,
        true,
        &["Scan-Einstellungen", "Sensordaten zusätzlich archivieren (RAW)", "Übernehmen"],
    );
    assert!(commands.iter().any(|cmd| matches!(
        cmd,
        UiCommand::Capture(CaptureCmd::SetRecording(scan_api::RecordingSettings {
            mode: scan_api::RecordingMode::Full,
            buffer_mib: 0
        }))
    )));
    let (_, cmds) = interact(
        &mut panel,
        &s,
        false,
        &["Scan settings", "Archive sensor data (RAW)", "512 MiB", "Cancel"],
    );
    assert!(cmds.is_empty());
    let (_, cmds) = interact(
        &mut panel,
        &s,
        false,
        &["Scan settings", "Archive sensor data (RAW)", "Diagnostics", "2048 MiB", "Apply"],
    );
    assert!(cmds.iter().any(|cmd| matches!(
        cmd,
        UiCommand::Capture(CaptureCmd::SetRecording(scan_api::RecordingSettings {
            mode: scan_api::RecordingMode::Diagnostics,
            buffer_mib: 2048
        }))
    )));
}

#[test]
fn raw_controls_are_optional() {
    let s = AppStateSnapshot::default();
    let toggle = "Archive sensor data (RAW)";
    let (labels, _) = interact(&mut ScanPanel::default(), &s, false, &["Scan settings"]);
    assert!(labels.iter().any(|label| label == toggle));
    assert!(!labels.iter().any(|label| matches!(label.as_str(), "Laser+" | "High-End" | "Diagnostics" | "RAW buffer")));
    let (_, commands) = interact(&mut ScanPanel::default(), &s, false, &["Scan settings", toggle, toggle, "Apply"]);
    assert!(!commands.iter().any(|c| matches!(c, UiCommand::Capture(CaptureCmd::SetRecording(_)))));
    let mut raw = s;
    raw.recording.mode = scan_api::RecordingMode::Full;
    let (_, commands) = interact(&mut ScanPanel::default(), &raw, false, &["Scan settings", toggle, "Apply"]);
    assert!(commands.iter().any(|c| matches!(c, UiCommand::Capture(CaptureCmd::SetRecording(v)) if v.mode == scan_api::RecordingMode::Standard)));
}

#[test]
fn stereo_integrity_in_scan_with_performance_collapsed() {
    use scan_api::StereoIntegrity::*;

    let mut s = AppStateSnapshot::default();
    s.device.connected = true;
    s.device.session_state = ScanSessionState::Scanning;
    s.device.ir2_corrected = 17;
    s.device.stereo_blocked = 3;
    for de in [true, false] {
        for (state, german, english) in [
            (Stable, "Stereo stabil", "Stereo stable"),
            (
                Corrected,
                "IR2-Versatz kompensiert",
                "IR2 offset compensated",
            ),
            (
                Invalid,
                "Stereo ungültig · keine Integration",
                "Invalid stereo · no integration",
            ),
        ] {
            s.device.stereo_integrity = state;
            let (labels, commands) = interact(&mut ScanPanel::default(), &s, de, &[]);
            assert!(commands.is_empty());
            assert!(!labels.iter().any(|label| label.contains("FPS")));
            assert!(
                labels.iter().any(|label| label == tr(de, german, english)),
                "{labels:?}"
            );
            assert!(labels.iter().any(|label| label
                == tr(
                    de,
                    "Korrigiert: 17 · Blockiert: 3",
                    "Corrected: 17 · Blocked: 3"
                )));
        }
    }
    for (state, mode, driver, session) in [
        (
            Idle,
            ScanMode::BlueLaser7Line,
            "creality-raptor",
            ScanSessionState::Scanning,
        ),
        (
            Invalid,
            ScanMode::NirStructuredLight,
            "creality-raptor",
            ScanSessionState::Scanning,
        ),
        (
            Invalid,
            ScanMode::BlueLaser7Line,
            "other",
            ScanSessionState::Scanning,
        ),
        (
            Invalid,
            ScanMode::BlueLaser7Line,
            "creality-raptor",
            ScanSessionState::Ready,
        ),
    ] {
        s.device.stereo_integrity = state;
        s.device.scan_mode = mode;
        s.device.driver_id = driver.into();
        s.device.session_state = session;
        let (labels, _) = interact(&mut ScanPanel::default(), &s, false, &[]);
        assert!(
            !labels
                .iter()
                .any(|label| label.contains("Blocked:") || label.contains("Invalid stereo"))
        );
    }
}

#[test]
fn stereo_status_colors_and_hover_explanations() {
    use scan_api::StereoIntegrity::*;

    let mut device = AppStateSnapshot::default().device;
    device.connected = true;
    device.session_state = ScanSessionState::Paused;
    for (state, color, german, english) in [
        (
            Stable,
            STATUS_GREEN,
            "Messgenauigkeit",
            "measurement accuracy",
        ),
        (Corrected, STATUS_YELLOW, "8 Pixel", "8-pixel"),
        (Invalid, STATUS_RED, "nicht ins Modell", "not integrated"),
    ] {
        device.stereo_integrity = state;
        for de in [true, false] {
            let eg = egui::Context::default();
            let frame = |time, events| {
                let mut out = eg.run_ui(
                    egui::RawInput {
                        time: Some(time),
                        events,
                        ..Default::default()
                    },
                    |ui| {
                        ui.set_width(248.);
                        recording::stereo_status(ui, &device, de);
                    },
                );
                out.textures_delta.clear();
                out.shapes
                    .into_iter()
                    .filter_map(|s| match s.shape {
                        egui::Shape::Text(text) => Some(text),
                        _ => None,
                    })
                    .collect::<Vec<_>>()
            };
            let labels = frame(0., vec![]);
            assert_eq!(labels.len(), 2);
            assert_eq!(labels[0].galley.job.sections[0].format.color, color);
            let pos = labels[0].visual_bounding_rect().center();
            frame(0.1, vec![egui::Event::PointerMoved(pos)]);
            frame(1., vec![]);
            let hovered = frame(2., vec![]);
            assert!(
                hovered
                    .iter()
                    .any(|text| text.galley.text().contains(tr(de, german, english)))
            );
        }
    }
}

#[test]
fn recording_live_disclosure_is_available_when_paused() {
    let mut s = AppStateSnapshot::default();
    s.device.session_state = ScanSessionState::Paused;
    s.device.rejected_frames = 123;
    s.device.fps = 29.5;
    s.logs.push(scan_api::LogEntry {
        level: scan_api::LogLevel::Error,
        message: "test".into(),
    });
    s.recording_stats = scan_api::RecordingStats {
        queued_bytes: 3 << 19,
        peak_bytes: 4 << 20,
        budget_bytes: 512 << 20,
        write_mbps: 83.1,
        incomplete: true,
    };
    let mut panel = ScanPanel::default();
    panel.open_gallery(&s, Default::default());
    assert!(!panel.gallery_open());
    let (labels, _) = interact(&mut panel, &s, true, &[]);
    assert!(labels.iter().any(|t| t == "RAW-Archiv unvollständig"));
    assert!(!labels.iter().any(|t| t.contains("MB/s")));
    let (labels, cmds) = interact(&mut panel, &s, false, &["Live performance"]);
    assert!(cmds.is_empty());
    for text in [
        "29.5 FPS",
        "Log errors 1",
        "Rejected buffers 123",
        "Queue / limit 1.5 / 512 MiB",
        "Peak 4.0 MiB · 83.1 MB/s",
        "RAW archive incomplete",
    ] {
        assert!(
            labels.iter().any(|t| t.contains(text)),
            "{text}: {labels:?}"
        );
    }
}
