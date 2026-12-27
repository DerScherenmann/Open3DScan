//! Editing is local. Only a separate, explicit action can switch active devices.
use crate::theme::{STATUS_GREEN, STATUS_YELLOW};
use egui::Ui;
use scan_api::{
    AppStateSnapshot, ButtonMappingConfig, CaptureCmd, DiscoveredScannerInfo, ScanMode,
    ScanSessionState, ScannerButtonAction, ScannerId, TrackingMode, UiCommand,
    scanner_profile::ScannerProfile,
};

struct Entry {
    info: DiscoveredScannerInfo,
    draft: ScannerProfile,
    old: ScannerProfile,
    create: bool,
}
fn idle(s: &AppStateSnapshot) -> bool {
    matches!(
        s.device.session_state,
        ScanSessionState::Ready | ScanSessionState::Disconnected
    )
}
impl Entry {
    fn matches(&self, info: &DiscoveredScannerInfo) -> bool {
        self.info.driver_id == info.driver_id && self.info.id == info.id
    }
    fn connected<'a>(&self, s: &'a AppStateSnapshot) -> Option<&'a DiscoveredScannerInfo> {
        // Selection and reload commands address devices by ID alone.
        let mut devices = s.available_scanners.iter().filter(|d| d.id == self.info.id);
        let info = devices.next()?;
        (self.matches(info) && devices.next().is_none()).then_some(info)
    }
    fn dirty(&self) -> bool {
        self.create || self.draft != self.old
    }
    fn reload_target(&self, s: &AppStateSnapshot) -> Option<ScannerId> {
        (idle(s)
            && s.device.active_scanner_id.as_ref() == Some(&self.info.id)
            && self.connected(s).is_some())
        .then(|| self.info.id.clone())
    }
}
#[derive(Default)]
pub struct ScannerEditor {
    entries: Vec<Entry>,
    selected: Option<ScannerId>,
    buttons: bool,
}
impl ScannerEditor {
    fn push(&mut self, info: &DiscoveredScannerInfo, p: ScannerProfile, exists: bool) {
        self.entries.push(Entry {
            info: info.clone(),
            old: p.clone(),
            draft: p,
            create: !exists,
        });
    }
    pub fn dirty(&self) -> bool {
        self.entries.iter().any(Entry::dirty)
    }
    pub fn save(
        &mut self,
        s: &AppStateSnapshot,
        commands: &mut Vec<UiCommand>,
    ) -> Result<(), String> {
        if !self.dirty() {
            return Ok(());
        }
        if !idle(s)
            || self
                .entries
                .iter()
                .any(|e| e.dirty() && e.connected(s).is_none())
        {
            return Err("Scanner nicht mehr verfügbar oder aktiv. Profil nicht gespeichert. / Device unavailable or busy.".into());
        }
        for entry in self.entries.iter_mut().filter(|e| e.dirty()) {
            let info = entry.connected(s).expect("all dirty profiles checked above");
            let profile = entry.draft.validated(info);
            profile.save(info)?;
            entry.draft = profile;
            entry.old = entry.draft.clone();
            entry.create = false;
            if let Some(id) = entry.reload_target(s) {
                commands.push(UiCommand::Capture(CaptureCmd::ReloadScannerProfile(id)));
            }
        }
        Ok(())
    }
    pub fn show(
        &mut self,
        ui: &mut Ui,
        s: &AppStateSnapshot,
        commands: &mut Vec<UiCommand>,
        de: bool,
    ) {
        self.show_with_loader(ui, s, commands, de, ScannerProfile::load);
    }
    fn show_with_loader(
        &mut self,
        ui: &mut Ui,
        s: &AppStateSnapshot,
        commands: &mut Vec<UiCommand>,
        de: bool,
        load: impl FnOnce(&DiscoveredScannerInfo) -> Result<Option<ScannerProfile>, String>,
    ) {
        let t = |a: &'static str, b: &'static str| if de { a } else { b };
        let devices = &s.available_scanners;
        ui.horizontal_wrapped(|ui| {
            ui.label(format!("{} {}", devices.len(), t("verbunden", "connected")));
            if ui.button(t("USB aktualisieren", "Refresh USB")).clicked() {
                commands.push(UiCommand::Capture(CaptureCmd::RefreshPresence));
            }
        });
        self.entries.retain(|entry| {
            if entry.connected(s).is_some() {
                return true;
            }
            if !entry.dirty() {
                return false;
            }
            let info = &entry.info;
            ui.horizontal_wrapped(|ui| {
                ui.colored_label(STATUS_YELLOW, t("Nicht verfügbar", "Unavailable"));
                ui.small(format!("{} · {} · {}", info.product_name, info.driver_id, info.id));
                !ui.button(t("Entwurf verwerfen", "Discard draft")).clicked()
            }).inner
        });
        if devices.is_empty() {
            ui.weak(t(
                "Kein unterstützter Scanner verbunden.",
                "No supported scanner connected.",
            ));
            return;
        }
        if !devices
            .iter()
            .any(|d| Some(&d.id) == self.selected.as_ref())
        {
            self.selected = devices
                .iter()
                .find(|d| Some(&d.id) == s.device.active_scanner_id.as_ref())
                .or_else(|| devices.first())
                .map(|d| d.id.clone());
        }
        for info in devices {
            let active = Some(&info.id) == s.device.active_scanner_id.as_ref();
            let star = if self
                .entries
                .iter()
                .any(|e| e.matches(info) && e.dirty())
            {
                " *"
            } else {
                ""
            };
            ui.horizontal_wrapped(|ui| {
                if ui
                    .selectable_label(
                        Some(&info.id) == self.selected.as_ref(),
                        format!("{}{star}", info.product_name),
                    )
                    .clicked()
                {
                    self.selected = Some(info.id.clone());
                }
                ui.small(info.id.to_string());
                if active {
                    ui.colored_label(STATUS_GREEN, t("Aktiv", "Active"));
                }
            });
        }
        let Some(info) = devices
            .iter()
            .find(|d| Some(&d.id) == self.selected.as_ref())
        else {
            return;
        };
        if devices.iter().filter(|d| d.id == info.id).count() != 1 {
            ui.colored_label(
                STATUS_YELLOW,
                t("Geräte-ID nicht eindeutig.", "Ambiguous device ID."),
            );
            return;
        }
        let active = Some(&info.id) == s.device.active_scanner_id.as_ref();
        ui.horizontal_wrapped(|ui| {
            ui.small(format!(
                "{} · USB {} Mbit/s",
                info.driver_id, info.usb_speed_mbps
            ));
            if !info.verified {
                ui.colored_label(STATUS_YELLOW, t("Unverifiziert", "Unverified"));
            }
            if !active
                && ui
                    .add_enabled(
                        !self.dirty(),
                        egui::Button::new(t("Als aktiv auswählen", "Select as active")),
                    )
                    .clicked()
            {
                commands.push(UiCommand::Capture(CaptureCmd::SelectScanner(
                    info.id.clone(),
                )));
            }
        });
        if info.id.0.contains(":bus") && info.id.0.contains(":dev") {
            ui.colored_label(
                STATUS_YELLOW,
                t(
                    "Ohne Seriennummer kann sich die USB-ID nach erneutem Anschließen ändern.",
                    "Without a serial number the USB ID may change on reconnect.",
                ),
            );
        }
        if !self.entries.iter().any(|e| e.matches(info)) {
            match load(info) {
                Ok(Some(p)) => self.push(info, p.validated(info), true),
                Ok(None) => {
                    let p = if active {
                        ScannerProfile::from_device(&s.device).validated(info)
                    } else {
                        ScannerProfile::defaults(info)
                    };
                    self.push(info, p, true);
                }
                Err(e) => {
                    ui.colored_label(STATUS_YELLOW, e);
                    if ui.button(t("Geräteprofil zurücksetzen", "Reset device profile")).clicked() {
                        self.push(info, reset_profile(info), false);
                    }
                    return;
                }
            }
        }
        let entry = self.entries.iter_mut().find(|e| e.matches(info)).unwrap();
        let c = &info.capabilities;
        if !c.has_physical_buttons {
            self.buttons = false;
        }
        ui.separator();
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(
                &mut self.buttons,
                false,
                t("Grundeinstellungen", "Defaults"),
            );
            if c.has_physical_buttons {
                ui.selectable_value(&mut self.buttons, true, t("Tastenbelegung", "Buttons"));
            }
        });
        ui.add_space(5.);
        let p = &mut entry.draft;
        if self.buttons {
            bindings(ui, &mut p.buttons, de);
        } else {
            let mode = |m: ScanMode| match m {
                ScanMode::BlueLaser7Line => t("Blau · 7 Linien", "Blue · 7 lines"),
                ScanMode::BlueLaserCrossLines => t("Blau · Kreuzlinien", "Blue · cross lines"),
                ScanMode::NirStructuredLight => "NIR",
                ScanMode::NirBinned => "NIR · Binning",
            };
            let track = |m: TrackingMode| match m {
                TrackingMode::Marker => "Marker",
                TrackingMode::Geometry => t("Geometrie", "Geometry"),
                TrackingMode::Texture => t("Textur", "Texture"),
            };
            egui::Grid::new("device_defaults")
                .spacing([14., 7.])
                .show(ui, |ui| {
                    ui.label(t("Scanmodus", "Scan mode"));
                    egui::ComboBox::from_id_salt("mode")
                        .width(176.)
                        .selected_text(mode(p.mode))
                        .show_ui(ui, |ui| {
                            for &m in &c.supported_modes {
                                ui.selectable_value(&mut p.mode, m, mode(m));
                            }
                        });
                    ui.end_row();
                    ui.label("Tracking");
                    egui::ComboBox::from_id_salt("tracking")
                        .width(176.)
                        .selected_text(track(p.tracking))
                        .show_ui(ui, |ui| {
                            for &m in &c.supported_tracking {
                                ui.selectable_value(&mut p.tracking, m, track(m));
                            }
                        });
                    ui.end_row();
                    ui.label(t("Belichtung", "Exposure"));
                    ui.checkbox(&mut p.auto_exposure, t("Automatisch", "Automatic"));
                    ui.end_row();
                    ui.label(t("Startwert", "Initial exposure"));
                    ui.add(
                        egui::DragValue::new(&mut p.exposure_us)
                            .range(c.exposure_range_us.0..=c.exposure_range_us.1)
                            .suffix(" µs")
                            .speed(10.),
                    );
                    ui.end_row();
                    ui.label(t("Verstärkung", "Gain"));
                    ui.add(
                        egui::DragValue::new(&mut p.gain)
                            .range(c.gain_range.0..=c.gain_range.1)
                            .speed(10.),
                    );
                    ui.end_row();
                });
        }
        ui.separator();
        ui.horizontal_wrapped(|ui| {
            if active
                && ui
                    .button(t("Aktuelle Werte laden", "Use current values"))
                    .clicked()
            {
                *p = ScannerProfile::from_device(&s.device).validated(info);
                entry.create = true;
            }
            if ui
                .button(t("Geräteprofil zurücksetzen", "Reset device profile"))
                .clicked()
            {
                *p = reset_profile(info);
                entry.create = true;
            }
            if ui
                .button(t("Profil vormerken", "Include profile"))
                .on_hover_text(t(
                    "Auch unveränderte Werte beim Übernehmen als Startprofil speichern.",
                    "Save even unchanged values when applying.",
                ))
                .clicked()
            {
                entry.create = true;
            }
        });
        ui.small(t(
            "* Geänderte Profile werden mit Übernehmen oder OK lokal gespeichert.",
            "* Apply or OK saves changed device profiles locally.",
        ));
    }
}
fn reset_profile(info: &DiscoveredScannerInfo) -> ScannerProfile {
    let mut profile = ScannerProfile::from_device(&Default::default()).validated(info);
    profile.buttons = ButtonMappingConfig::default();
    profile
}
fn bindings(ui: &mut Ui, cfg: &mut ButtonMappingConfig, de: bool) {
    let t = |a: &'static str, b: &'static str| if de { a } else { b };
    egui::Grid::new("physical_mapping")
        .spacing([12., 6.])
        .show(ui, |ui| {
            for (label, action) in [
                (t("Mitte · kurz", "Center · short"), &mut cfg.center_short),
                (t("Mitte · lang", "Center · long"), &mut cfg.center_long),
                (t("Helligkeit +", "Brightness +"), &mut cfg.brightness_up),
                (t("Helligkeit −", "Brightness −"), &mut cfg.brightness_down),
                ("Zoom +", &mut cfg.zoom_in),
                ("Zoom −", &mut cfg.zoom_out),
            ] {
                ui.label(label);
                egui::ComboBox::from_id_salt(label)
                    .width(196.)
                    .selected_text(action.label())
                    .show_ui(ui, |ui| {
                        for a in ScannerButtonAction::ALL {
                            ui.selectable_value(action, a, a.label());
                        }
                    });
                ui.end_row();
            }
        });
    ui.label(t("Belichtungsschritt", "Exposure step"));
    ui.add(egui::Slider::new(&mut cfg.exposure_step_us, 50..=1000).suffix(" µs"));
    ui.checkbox(
        &mut cfg.center_double_press_stop,
        t(
            "Doppeldruck Mitte: Aufnahme beenden",
            "Double-press center to finish scan",
        ),
    );
    ui.add_enabled(
        cfg.center_double_press_stop,
        egui::Slider::new(&mut cfg.double_press_ms, 250..=1000).suffix(" ms"),
    );
    if ui
        .button(t("Tasten zurücksetzen", "Reset buttons"))
        .clicked()
    {
        *cfg = ButtonMappingConfig::default();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn info(id: &str) -> DiscoveredScannerInfo {
        DiscoveredScannerInfo {
            id: ScannerId(id.into()),
            driver_id: "fake".into(),
            product_name: "Scanner".into(),
            usb_speed_mbps: "5000".into(),
            verified: true,
            capabilities: Default::default(),
        }
    }
    #[test]
    fn reconnect_keeps_draft_for_same_driver_and_id_only() {
        let device = info("a");
        let mut snap = AppStateSnapshot::default();
        snap.device.active_scanner_id = Some(device.id.clone());
        snap.available_scanners.push(device.clone());
        let mut editor = ScannerEditor::default();
        editor.push(&device, ScannerProfile::from_device(&snap.device), false);
        editor.entries[0].draft.auto_exposure = !snap.device.auto_exposure;
        let draft = editor.entries[0].draft.clone();
        snap.available_scanners[0].usb_speed_mbps = "480".into();
        egui::Context::default().run_ui(Default::default(), |ui| {
            editor.show_with_loader(ui, &snap, &mut vec![], false, |_| panic!("draft reloaded"));
        }).textures_delta.clear();
        assert_eq!(editor.entries.len(), 1);
        assert_eq!(editor.entries[0].draft, draft);
        assert_eq!(editor.entries[0].reload_target(&snap), Some(device.id.clone()));
        snap.available_scanners[0].driver_id = "other".into();
        assert_eq!(editor.entries[0].reload_target(&snap), None);
    }

    #[test]
    fn detached_drafts_are_individually_discardable_without_connected_devices() {
        let snap = AppStateSnapshot::default();
        let mut editor = ScannerEditor::default();
        for id in ["a", "b"] {
            editor.push(&info(id), ScannerProfile::from_device(&snap.device), false);
        }
        click("Discard draft", |ui| editor.show(ui, &snap, &mut vec![], false));
        assert_eq!(editor.entries.len(), 1);
        assert!(editor.entries[0].matches(&info("b")));
        assert!(editor.dirty());
    }

    #[test]
    fn invalid_profile_can_be_reset_explicitly_without_writing() {
        let mut snap = AppStateSnapshot::default();
        snap.available_scanners.push(info("a"));
        let mut editor = ScannerEditor::default();
        click("Reset device profile", |ui| {
            editor.show_with_loader(ui, &snap, &mut vec![], false, |_| Err("Invalid profile".into()));
        });
        assert!(editor.dirty());
        assert_eq!(editor.entries[0].draft.buttons, ButtonMappingConfig::default());
    }

    fn click(label: &str, mut show: impl FnMut(&mut Ui)) {
        let ctx = egui::Context::default();
        let mut frame = |events| {
            let mut output = ctx.run_ui(egui::RawInput { events, ..Default::default() }, &mut show);
            output.textures_delta.clear();
            output
        };
        let pos = frame(vec![]).shapes.into_iter().find_map(|s| match s.shape {
            egui::Shape::Text(t) if t.galley.text() == label => {
                Some(t.pos + t.galley.size() * 0.5)
            }
            _ => None,
        }).expect(label);
        for pressed in [true, false] {
            frame(vec![egui::Event::PointerMoved(pos), egui::Event::PointerButton {
                pos, button: egui::PointerButton::Primary, pressed, modifiers: Default::default(),
            }]);
        }
    }

    #[test]
    fn scanner_drafts_are_isolated_and_stale_device_cannot_be_applied() {
        let a = info("a");
        let b = info("b");
        let mut snap = AppStateSnapshot {
            available_scanners: vec![a.clone(), b.clone()],
            ..Default::default()
        };
        snap.device.active_scanner_id = Some(a.id.clone());
        let mut editor = ScannerEditor::default();
        let base = ScannerProfile::from_device(&snap.device);
        for device in [&a, &b] {
            editor.push(device, base.clone(), true);
        }
        editor.entries[1].draft.exposure_us = 1735;
        assert!(editor.dirty());
        assert_eq!(editor.entries[0].draft, base);
        assert_eq!(editor.entries[1].reload_target(&snap), None);
        assert_eq!(editor.entries[0].reload_target(&snap), Some(a.id.clone()));
        editor.entries[0].create = true;
        snap.available_scanners.remove(1);
        let mut commands = vec![];
        assert!(editor.save(&snap, &mut commands).is_err());
        assert!(commands.is_empty());
        assert!(editor.entries.iter().all(Entry::dirty));
        snap.device.session_state = scan_api::ScanSessionState::Scanning;
        assert!(editor.entries[0].reload_target(&snap).is_none());
    }
}
