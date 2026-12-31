use super::*;

#[test]
fn scan_header_names_only_applied_preset() {
    let mut panel = ScanPanel::default();
    let ctx = egui::Context::default();
    let labels = frame(&mut panel, &ctx, vec![], true);
    assert!(labels.iter().any(|(s, _)| s == "Vorlage: Individuell"));
    panel.open_gallery(&Default::default(), Default::default());
    panel.close_gallery();
    assert!(frame(&mut panel, &ctx, vec![], false).iter().any(|(s, _)| s == "Preset: Custom"));
}

#[test]
fn gallery_apply_updates_scan_header() {
    let mut panel = ScanPanel::default();
    let ctx = egui::Context::default();
    panel.open_gallery(&Default::default(), Default::default());
    for label in ["Großes Autoteil", "Übernehmen"] {
        for _ in 0..6 { frame(&mut panel, &ctx, vec![], true); }
        let labels = frame(&mut panel, &ctx, vec![], true);
        let pos = labels.iter().find(|(s, _)| s == label).unwrap().1;
        for pressed in [true, false] {
            let events = vec![egui::Event::PointerMoved(pos), egui::Event::PointerButton {
                pos, button: egui::PointerButton::Primary, pressed, modifiers: Default::default(),
            }];
            let commands = render_frame(&mut panel, &ctx, events, true).1;
            assert_eq!(!commands.is_empty(), label == "Übernehmen" && !pressed);
        }
    }
    assert!(frame(&mut panel, &ctx, vec![], true).iter().any(|(s, _)| s == "Vorlage: Großes Autoteil"));
    assert!(frame(&mut panel, &ctx, vec![], false).iter().any(|(s, _)| s == "Preset: Large car part"));
}

#[test]
fn scan_workpiece_finish_targets() {
    let presets = ScanPreset::builtins();
    assert_eq!(presets.len(), 6);
    for (p, pitch) in presets.iter().zip([0.2, 0.1, 0.2, 0.2, 0.5, 0.05]) {
        assert_eq!(p.finish.voxel, pitch, "{}", p.name);
        assert!(p.finish.valid() && p.finish.supported && p.finish.mode == FinishMode::Auto);
    }
}

#[test]
fn scan_gallery_opens_without_device_commands() {
    let mut panel = ScanPanel::default();
    click(&mut panel, "Scan-Einstellungen", true);
    let context = egui::Context::default();
    for _ in 0..10 { frame(&mut panel, &context, vec![], true); }
    let labels = frame(&mut panel, &context, vec![], true);
    for text in ["Für den nächsten Scan", "Abbrechen", "Übernehmen"] {
        let pos = labels.iter().find(|(s, _)| s == text).unwrap().1;
        assert!((0.0..620.0).contains(&pos.y), "{text} at {pos:?}");
    }
    assert!(labels.iter().any(|(s, _)| s == "Expertenmodus"));
    assert!(labels.iter().any(|(s, _)| s == "Großes Autoteil"));
}

fn frame(
    panel: &mut ScanPanel,
    ctx: &egui::Context,
    events: Vec<egui::Event>,
    de: bool,
) -> Vec<(String, egui::Pos2)> {
    let (labels, commands) = render_frame(panel, ctx, events, de);
    assert!(commands.is_empty());
    labels
}

fn render_frame(
    panel: &mut ScanPanel,
    ctx: &egui::Context,
    events: Vec<egui::Event>,
    de: bool,
) -> (Vec<(String, egui::Pos2)>, Vec<UiCommand>) {
    let mut commands = Vec::new();
    let mut output = ctx.run_ui(
        egui::RawInput {
            events,
            screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(960.,620.))),
            ..Default::default()
        },
        |ui| {
            let mut panel_ctx = PanelCtx {
                snap: &Default::default(),
                commands: &mut commands,
                fit_node: &mut None,
                selected_points: 0,
                interaction: &mut Default::default(),
            };
            panel.gallery_button(ui, panel_ctx.snap, Default::default(), de);
            panel.device(ui, &mut panel_ctx, de);
            let mut profile = Default::default();
            panel.profiles(ui, &mut panel_ctx, de, profile);
            panel.show_gallery(ui.ctx(), &mut panel_ctx, &mut profile, de);
        },
    );
    output.textures_delta.clear();
    let labels = output
        .shapes
        .iter()
        .filter_map(|s| match &s.shape {
            egui::Shape::Text(t) => Some((
                t.galley.text().to_owned(),
                t.visual_bounding_rect().center(),
            )),
            _ => None,
        })
        .collect();
    (labels, commands)
}

fn click(panel: &mut ScanPanel, button: &str, de: bool) -> Vec<(String, egui::Pos2)> {
    let ctx = egui::Context::default();
    let mut labels = frame(panel, &ctx, vec![], de);
    let pos = labels.iter().find(|(text, _)| text == button).unwrap().1;
    for pressed in [true, false] {
        labels = frame(
            panel,
            &ctx,
            vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: Default::default(),
                },
            ],
            de,
        );
    }
    labels
}

#[test]
fn scanner_factory_calibration_follows_panel_language() {
    let mut panel = ScanPanel::default();
    for (de, expected) in [
        (true, "Kalibrierung · Werk"),
        (false, "Calibration · Factory"),
    ] {
        let labels = frame(&mut panel, &egui::Context::default(), vec![], de);
        assert!(
            labels.iter().any(|(text, _)| text == expected),
            "{expected}"
        );
    }
}

#[test]
fn failed_scan_preset_edits_keep_draft_and_selection_until_retry() {
    let dir = std::env::temp_dir().join(format!("scan-preset-ui-{}", std::process::id()));
    let path = dir.join("scan_presets.ini");
    std::fs::create_dir_all(&path).unwrap();
    let mut panel = ScanPanel {
        presets: PresetStore::load(path.clone()),
        selected_preset: 1,
        new_preset_name: " Prüfung ".into(),
        ..Default::default()
    };
    let labels = click(&mut panel, "Save", false);
    assert_eq!(panel.new_preset_name, " Prüfung ");
    assert_eq!(panel.selected_preset, 1);
    assert!(
        labels
            .iter()
            .any(|(text, _)| text.contains("Could not save preset"))
    );
    std::fs::remove_dir(&path).unwrap();
    let labels = click(&mut panel, "Save", false);
    assert!(
        !labels
            .iter()
            .any(|(text, _)| text.contains("Could not save preset"))
    );
    assert!(panel.new_preset_name.is_empty());
    let selected = panel.selected_preset;
    assert_eq!(
        PresetStore::load(path.clone()).presets[selected].name,
        "Prüfung"
    );
    let backup = dir.join("backup");
    std::fs::rename(&path, &backup).unwrap();
    std::fs::create_dir(&path).unwrap();
    panel.new_preset_name = "Entwurf".into();
    click(&mut panel, "Löschen", true);
    let labels = click(&mut panel, "Löschen bestätigen", true);
    assert_eq!(panel.selected_preset, selected);
    assert_eq!(panel.new_preset_name, "Entwurf");
    assert!(
        labels
            .iter()
            .any(|(text, _)| text.contains("Vorlage konnte nicht gelöscht werden"))
    );
    std::fs::remove_dir(&path).unwrap();
    std::fs::rename(backup, &path).unwrap();
    click(&mut panel, "Löschen", true);
    click(&mut panel, "Löschen bestätigen", true);
    assert_eq!(panel.selected_preset, 0);
    assert_eq!(PresetStore::load(path).presets, ScanPreset::builtins());
    std::fs::remove_dir_all(dir).unwrap();
}
