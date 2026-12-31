//! The inspection selection is intentionally independent of the live scan choice.
mod stamp;
use crate::panels::file_dialog::{AsyncFileDialog, DialogResult};
use crate::theme::{STATUS_GREEN, STATUS_RED};
use scan_api::{AppStateSnapshot, CaptureCmd, ScanMode, ScanSessionState, ScannerId, UiCommand};
use scan_cal::cal_store::{self, SavedCalibrationOverride};

fn unique(s: &AppStateSnapshot) -> bool {
    let d = &s.device;
    d.connected
        && d.active_scanner_id.as_ref().is_some_and(|id| {
            let mut matches = s.available_scanners.iter().filter(|i| i.id == *id);
            matches.next().is_some_and(|i| i.driver_id == d.driver_id) && matches.next().is_none()
        })
}
pub fn can_open(s: &AppStateSnapshot) -> bool {
    let d = &s.device;
    d.session_state == ScanSessionState::Ready
        && !d.laser_enabled
        && unique(s)
        && d.driver_id == "creality-raptor"
        && s.available_scanners.iter().any(|i| {
            Some(&i.id) == d.active_scanner_id.as_ref()
                && i.verified
                && i.id.0.starts_with("usb:")
                && !(i.id.0.contains(":bus") && i.id.0.contains(":dev"))
        })
}
#[derive(Default)]
pub struct Library {
    key: Option<(String, ScannerId)>,
    versions: Vec<(String, SavedCalibrationOverride)>,
    active: Option<String>,
    inspect: Option<String>,
    error: Option<String>,
    dialog: AsyncFileDialog<Transfer>,
    transfer_status: Option<Result<String, String>>,
    imported: bool,
}

struct Transfer {
    driver: String,
    scanner: ScannerId,
    export_id: Option<String>,
}

impl Library {
    pub fn invalidate(&mut self) {
        *self = Self::default();
    }
    pub fn cancel_transfer(&mut self) {
        if self.dialog.is_open() {
            self.dialog = AsyncFileDialog::default();
        }
    }
    pub fn take_imported(&mut self) -> bool {
        std::mem::take(&mut self.imported)
    }

    fn complete_transfer(
        &mut self,
        result: DialogResult<Transfer>,
        s: &AppStateSnapshot,
        de: bool,
        clean: bool,
    ) {
        let Some(path) = result.path else { return };
        let Transfer { driver, scanner, export_id } = result.payload;
        if !clean || !can_open(s) || s.device.driver_id != driver
            || s.device.active_scanner_id.as_ref() != Some(&scanner)
        {
            self.transfer_status = Some(Err(if de {
                "Transfer abgebrochen: Der ausgewählte Scanner ist nicht mehr bereit."
            } else {
                "Transfer cancelled: The selected scanner is no longer ready."
            }.into()));
            return;
        }
        self.transfer_status = Some(if let Some(id) = export_id {
            cal_store::export_version(&driver, &scanner.0, &id, &path).map(|()| {
                format!("{}: {}", if de { "Exportiert" } else { "Exported" }, path.display())
            })
        } else {
            cal_store::import_version(&driver, &scanner.0, &path).map(|id| {
                self.key = None;
                self.load(s);
                self.inspect = Some(id);
                self.imported = true;
                if de {
                    "Importiert. Die aktive Kalibrierung bleibt unverändert."
                } else {
                    "Imported. The active calibration is unchanged."
                }.into()
            })
        });
    }
    fn clear_versions(&mut self) {
        self.key = None;
        self.versions.clear();
        self.active = None;
        self.inspect = None;
        self.error = None;
    }

    fn load(&mut self, s: &AppStateSnapshot) {
        let d = &s.device;
        if !unique(s) {
            self.clear_versions();
            return;
        }
        let Some(id) = &d.active_scanner_id else {
            return;
        };
        if self
            .key
            .as_ref()
            .is_some_and(|(driver, scanner)| driver == &d.driver_id && scanner == id)
        {
            return;
        }
        self.clear_versions();
        self.key = Some((d.driver_id.clone(), id.clone()));
        if !id.0.starts_with("usb:") || (id.0.contains(":bus") && id.0.contains(":dev")) {
            return;
        }
        match cal_store::list_versions(&d.driver_id, &id.0)
            .and_then(|v| Ok((v, cal_store::selected_version(&d.driver_id, &id.0)?)))
        {
            Ok((versions, active)) => {
                self.versions = versions;
                self.inspect = active
                    .clone()
                    .or_else(|| self.versions.first().map(|v| v.0.clone()));
                self.active = active;
            }
            Err(e) => self.error = Some(e),
        }
    }
    pub fn picker(&mut self, ui: &mut egui::Ui, s: &AppStateSnapshot, cmd: &mut Vec<UiCommand>, de: bool) {
        let factory = if de { "Werk" } else { "Factory" };
        let d = &s.device;
        if d.scan_mode != ScanMode::BlueLaser7Line || !unique(s) {
            ui.small(if de { "Kalibrierung · Werk" } else { "Calibration · Factory" });
            self.invalidate();
            return;
        }
        self.load(s);
        let mut value = self.active.clone();
        let mut reset = false;
        ui.horizontal_wrapped(|ui| {
            ui.label(if de { "Kalibrierung" } else { "Calibration" });
            ui.add_enabled_ui(
                d.session_state == ScanSessionState::Ready && !d.laser_enabled,
                |ui| {
                    egui::ComboBox::from_id_salt("scan_cal")
                        .width(145.)
                        .selected_text(if self.error.is_some() {
                            (if de { "Prüfen" } else { "Check" }).to_owned()
                        } else if let Some((id, v)) =
                            self.versions.iter().find(|p| Some(&p.0) == value.as_ref())
                        {
                            stamp::label(id, v.created_unix_s)
                        } else {
                            factory.to_owned()
                        })
                        .show_ui(ui, |ui| {
                            reset = ui.selectable_value(&mut value, None, factory).clicked()
                                && self.error.is_some();
                            for (id, v) in &self.versions {
                                ui.selectable_value(
                                    &mut value,
                                    Some(id.clone()),
                                    format!(
                                        "{} · {:.3} mm RMS",
                                        stamp::label(id, v.created_unix_s),
                                        v.laser_depth_rms_mm
                                    ),
                                );
                            }
                        });
                },
            );
        });
        if (reset || value != self.active)
            && let Some((driver, scanner)) = &self.key
        {
            match cal_store::select_version(driver, &scanner.0, value.as_deref()) {
                Ok(()) => {
                    self.invalidate();
                    cmd.push(UiCommand::Capture(CaptureCmd::RefreshDevice));
                }
                Err(e) => self.error = Some(e),
            }
        }
        if let Some(e) = &self.error {
            ui.colored_label(STATUS_RED, e);
        }
    }
    pub fn page(&mut self, ui: &mut egui::Ui, s: &AppStateSnapshot, de: bool, clean: bool) -> bool {
        let t = |a: &'static str, b: &'static str| if de { a } else { b };
        let d = &s.device;
        if let Some(result) = self.dialog.poll(ui.ctx()) {
            self.complete_transfer(result, s, de, clean);
        }
        self.load(s);
        let mut open = false;
        if self.key.is_some() {
            ui.strong(&d.product_name);
            ui.small(format!(
                "{} · FW {}",
                d.active_scanner_id.as_ref().unwrap(),
                d.firmware_version
            ));
        } else {
            ui.weak(t(
                "Kein eindeutiger Scanner ausgewählt. Bitte unter Scanner ein Gerät aktivieren.",
                "Select a connected device under Scanners.",
            ));
        }
        ui.horizontal_wrapped(|ui| {
            open = ui
                .add_enabled(
                    clean && can_open(s) && !self.dialog.is_open(),
                    egui::Button::new(t("CBR1-Assistent öffnen …", "Open CBR1 wizard …")),
                )
                .clicked();
            if ui
                .add_enabled(!self.dialog.is_open(), egui::Button::new(t("Versionen neu laden", "Reload versions")))
                .clicked()
            {
                self.invalidate();
                self.load(s);
            }
        });
        if !clean {
            ui.small(t("Änderungen zuerst übernehmen.", "Apply changes first."));
        }
        ui.weak(t("CBR1: verifizierter Raptor mit Seriennummer im Ruhezustand. Nur für Blau · 7 Linien. Die Kamera startet erst im Assistenten.","CBR1 requires an idle verified Raptor with serial number. Blue · 7 lines only. The camera starts separately in the wizard."));
        ui.separator();
        ui.collapsing(
            t(
                "Werkswerte · Kamera und Geometrie",
                "Factory · cameras and geometry",
            ),
            |ui| {
                if d.factory_calibration_text.is_empty() {
                    ui.weak(t(
                        "Keine Werkswerte verfügbar.",
                        "Factory values unavailable.",
                    ));
                } else {
                    ui.monospace(&d.factory_calibration_text);
                }
            },
        );
        ui.separator();
        ui.strong(t("Lokale Versionen", "Local versions"));
        let can_transfer = clean && can_open(s) && !self.dialog.is_open();
        let selected = self.inspect.clone().filter(|id| self.versions.iter().any(|v| &v.0 == id));
        ui.horizontal_wrapped(|ui| {
            for (export, label) in [
                (false, t("Kalibrierung importieren …", "Import calibration …")),
                (true, t("Ausgewählte Version exportieren …", "Export selected version …")),
            ] {
                if ui.add_enabled(can_transfer && (!export || selected.is_some()), egui::Button::new(label)).clicked()
                    && let Some(scanner) = &d.active_scanner_id
                {
                    self.transfer_status = None;
                    let mut transfer = Transfer {
                        driver: d.driver_id.clone(),
                        scanner: scanner.clone(),
                        export_id: None,
                    };
                    if let Some(id) = selected.as_ref().filter(|_| export) {
                        let name = format!("cbr1-{id}.cal");
                        transfer.export_id = Some(id.clone());
                        self.dialog.pick_save(label, &name, "cal", "CBR1", transfer);
                    } else {
                        self.dialog.pick_open(label, "calibration.cal", "cal", "CBR1", transfer);
                    }
                }
            }
        });
        ui.small(t(
            "CBR1-Dateien (.cal) gelten nur für denselben Scanner. Import aktiviert nichts. Export überschreibt keine Dateien.",
            "CBR1 files (.cal) are bound to the same scanner. Import does not activate. Export never overwrites files.",
        ));
        if let Some(status) = &self.transfer_status {
            match status {
                Ok(text) => { ui.colored_label(STATUS_GREEN, text); }
                Err(text) => { ui.colored_label(STATUS_RED, text); }
            }
        }
        if let Some(e) = &self.error {
            ui.colored_label(STATUS_RED, e);
        } else if self.versions.is_empty() {
            ui.weak(t(
                "Noch keine gespeicherte Kalibrierung für dieses Gerät.",
                "No calibration saved for this device yet.",
            ));
        } else {
            ui.small(t(
                "Vorschau – die Auswahl für die Aufnahme erfolgt im Scan-Tab.",
                "Preview only – choose the capture version in Scan.",
            ));
            for (id, v) in &self.versions {
                ui.horizontal_wrapped(|ui| {
                    ui.selectable_value(
                        &mut self.inspect,
                        Some(id.clone()),
                        stamp::label(id, v.created_unix_s),
                    )
                    .on_hover_text(id);
                    ui.small(format!(
                        "CBR1 {} · {:.4} mm RMS",
                        v.board_serial, v.laser_depth_rms_mm
                    ));
                    if self.active.as_ref() == Some(id) {
                        ui.colored_label(
                            STATUS_GREEN,
                            t("Ausgewählt · 7 Linien", "Selected · 7 lines"),
                        );
                    }
                });
            }
            if let Some((_, v)) = self
                .versions
                .iter()
                .find(|v| Some(&v.0) == self.inspect.as_ref())
            {
                ui.separator();
                ui.label(format!(
                    "{} {} · {} {}",
                    v.pose_count,
                    t("Posen", "poses"),
                    t("Platte", "Board"),
                    v.board_serial
                ));
                egui::Grid::new("cal_metrics").striped(true).show(ui, |ui| {
                    ui.label("RMS · mm");
                    ui.label(t("Werk", "Factory"));
                    ui.label("CBR1");
                    ui.end_row();
                    for (name, f, c) in [
                        ("CMM 3D", v.factory_cmm_rms_3d_mm, v.cmm_rms_3d_mm),
                        (
                            "Laser Z",
                            v.factory_laser_depth_rms_mm,
                            v.laser_depth_rms_mm,
                        ),
                    ] {
                        ui.label(name);
                        ui.monospace(format!("{f:.5}"));
                        ui.monospace(format!("{c:.5}"));
                        ui.end_row();
                    }
                });
                ui.label(format!(
                    "{}: {:.5} mm",
                    t("Maßfehler bei 180 mm", "Scale error at 180 mm"),
                    v.scale_error_180mm_mm
                ));
                ui.collapsing(
                    t("Stereo und Laserebenen", "Stereo and laser planes"),
                    |ui| {
                        ui.label("IR1 → IR2 · R");
                        for row in v.ir1_to_ir2.rotation {
                            ui.monospace(format!("{row:.8?}"));
                        }
                        ui.monospace(format!("t (mm): {:.8?}", v.ir1_to_ir2.translation));
                        ui.label("# · a · b · c · d · cy²");
                        for p in &v.laser_planes {
                            ui.monospace(format!(
                                "{}  {:.7}  {:.7}  {:.7}  {:.7}  {:.7}",
                                p.index, p.a, p.b, p.c, p.d, p.cy2
                            ));
                        }
                    },
                );
            }
        }
        open
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn transfer_completion_rejects_stale_scanner_before_touching_file() {
        let s = AppStateSnapshot::default();
        let mut library = Library::default();
        library.complete_transfer(
            DialogResult {
                path: Some("nonexistent.cal".into()),
                payload: Transfer {
                    driver: "creality-raptor".into(),
                    scanner: ScannerId("usb:2bc5:06a8:sample".into()),
                    export_id: None,
                },
            },
            &s,
            false,
            true,
        );
        library.load(&s);
        assert_eq!(library.transfer_status.as_ref().unwrap().as_ref().unwrap_err(),
            "Transfer cancelled: The selected scanner is no longer ready.");
        assert!(!library.take_imported());
    }

    #[test]
    fn wizard_requires_one_unique_ready_real_raptor() {
        let mut s = AppStateSnapshot::default();
        let id = scan_api::ScannerId("usb:2bc5:06a8:sample".into());
        s.device.active_scanner_id = Some(id.clone());
        s.device.driver_id = "creality-raptor".into();
        s.device.connected = true;
        s.device.session_state = ScanSessionState::Ready;
        let info = scan_api::DiscoveredScannerInfo {
            id: id.clone(),
            driver_id: s.device.driver_id.clone(),
            verified: true,
            product_name: "Raptor".into(),
            usb_speed_mbps: "5000".into(),
            capabilities: s.device.capabilities.clone(),
        };
        assert!(!can_open(&s));
        s.available_scanners.push(info.clone());
        assert!(can_open(&s));
        s.device.session_state = ScanSessionState::Paused;
        assert!(!can_open(&s));
        s.device.session_state = ScanSessionState::Ready;
        s.available_scanners.push(info);
        assert!(!can_open(&s));
        s.available_scanners.pop();
        s.device.active_scanner_id = Some(scan_api::ScannerId("mock:raptor".into()));
        assert!(!can_open(&s));
    }
}
