use super::*;

fn frame(
    panel: &mut ScanPanel,
    ctx: &egui::Context,
    events: Vec<egui::Event>,
    de: bool,
) -> Vec<(String, egui::Pos2)> {
    let mut commands = Vec::new();
    let mut output = ctx.run_ui(
        egui::RawInput {
            events,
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
            panel.device(ui, &mut panel_ctx, de);
            panel.profiles(ui, &mut panel_ctx, de);
        },
    );
    output.textures_delta.clear();
    assert!(commands.is_empty());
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
        .collect()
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
    let labels = click(&mut panel, "Löschen", true);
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
    assert_eq!(panel.selected_preset, 0);
    assert_eq!(PresetStore::load(path).presets, ScanPreset::builtins());
    std::fs::remove_dir_all(dir).unwrap();
}
