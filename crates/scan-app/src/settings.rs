mod about;
mod storage;

use crate::{
    panels::WorkflowStage,
    preferences::{Design, Language, Preferences},
    settings_nav::Page,
    theme::*,
};
use egui::{Color32, RichText, Ui, vec2};
use scan_compute::gpu::{self, DeviceChoice, DeviceInfo};

pub struct Settings {
    pub saved: Preferences,
    pub launch_calibration: bool,
    library: crate::calibration_library::Library,
    scanners: crate::scanner_settings::ScannerEditor,
    setup: crate::hardware::Wizard,
    startup: Preferences,
    draft: Preferences,
    pub open: bool,
    page: Page,
    query: String,
    hardware: crate::performance_profile::Hardware,
    quick_test: crate::quick_test::QuickTest,
    cleanup: storage::Cleanup,
    devices: Vec<DeviceInfo>,
    render: Option<wgpu::AdapterInfo>,
    error: Option<String>,
}
fn apply(ctx: &egui::Context, p: &Preferences) {
    apply_studio_theme(ctx);
    crate::controls::apply(ctx, &p.controls);
    ctx.set_zoom_factor(p.scale);
    ctx.style_mut_of(egui::Theme::Dark, |s| {
        if p.compact {
            s.spacing.item_spacing = vec2(5., 3.);
            s.spacing.interact_size.y = 20.;
            s.spacing.button_padding = vec2(7., 3.);
        }
        let v = &mut s.visuals;
        match p.design {
            Design::Studio => {}
            Design::Graphite => {
                v.panel_fill = Color32::from_gray(34);
                v.window_fill = Color32::from_gray(40);
                v.widgets.inactive.bg_fill = Color32::from_gray(55);
                v.widgets.inactive.weak_bg_fill = Color32::from_gray(57);
                v.selection.bg_fill = Color32::from_rgb(73, 79, 119);
                v.extreme_bg_color = Color32::from_gray(24);
            }
            Design::Contrast => {
                v.override_text_color = Some(Color32::WHITE);
                v.panel_fill = Color32::BLACK;
                v.window_fill = Color32::BLACK;
                v.widgets.inactive.bg_stroke = egui::Stroke::new(1., Color32::LIGHT_GRAY);
                v.widgets.noninteractive.bg_stroke = egui::Stroke::new(1., Color32::GRAY);
                v.selection.bg_fill = Color32::from_rgb(0, 87, 144);
            }
        }
    });
}
impl Settings {
    pub fn new(ctx: &egui::Context, state: Option<&egui_wgpu::RenderState>) -> Self {
        let p = Preferences::load();
        apply(ctx, &p);
        let render=state.map(|s|s.adapter.get_info());
        let hardware=crate::performance_profile::Hardware::detect(render.as_ref());
        hardware.apply(p.performance);
        scan_backend::set_capture_profile(p.capture);
        let mut this = Self {
            saved: p.clone(),
            launch_calibration: false,
            library: Default::default(),
            scanners: Default::default(),
            setup: Default::default(),
            startup: p.clone(),
            draft: p,
            open: false,
            page: Page::Performance,
            query: String::new(),
            quick_test: Default::default(),
            cleanup: Default::default(),
            devices: vec![],
            render,
            hardware,
            error: None,
        };
        if std::env::args().any(|a| a == "--navigation-settings") {
            this.begin();
            this.page = Page::Navigation;
        } else if std::env::args().any(|a| a == "--hotkey-settings") {
            this.begin();
            this.page = Page::Hotkeys;
        } else if std::env::args().any(|a| a == "--calibration-settings") {
            this.begin();
            this.page = Page::Calibration;
        } else if std::env::args().any(|a| a == "--hardware-settings") {
            this.begin();
            this.page = Page::Hardware;
        } else if std::env::args().any(|a| a == "--scanner-settings") {
            this.begin_scanners();
        } else if std::env::args().any(|a| a == "--settings") {
            this.begin();
        } else if !cfg!(test) && !std::env::args().any(|a| matches!(a.as_str(), "--mock" | "--smoke-frames"))
            && this.setup.needs_setup() {
            this.begin();
            this.page = Page::Hardware;
        }
        this
    }
    pub(crate) fn save_capture(&mut self, profile: scan_backend::CaptureProfile, recording: scan_api::RecordingSettings) -> Result<(), String> {
        let mut next = self.saved.clone();
        next.capture = profile;
        next.recording = recording;
        next.save()?;
        self.saved = next;
        scan_backend::set_capture_profile(profile);
        Ok(())
    }

    pub fn begin_scanners(&mut self) {
        self.begin_page(Page::Scanner);
    }
    pub(crate) fn begin_page(&mut self, page: Page) {
        self.begin();
        self.page = page;
    }
    pub fn begin(&mut self) {
        self.library.invalidate();
        self.launch_calibration = false;
        self.scanners = Default::default();
        self.draft = self.saved.clone();
        self.open = true;
        self.error = None;
        self.query.clear();
        if self.devices.is_empty() {
            self.devices = gpu::devices();
        }
    }
    pub fn tr<'a>(&self, de: &'a str, en: &'a str) -> &'a str {
        self.saved.text(de, en)
    }
    pub fn stage(&self, s: WorkflowStage, full: bool) -> &'static str {
        use WorkflowStage::*;
        if self.saved.language == Language::English {
            return if full {
                s.full_title()
            } else {
                s.short_label()
            };
        }
        let (a, b) = match s {
            Scan => ("Scan", "Live-Aufnahme"),
            Edit => ("Cloud", "Punktwolken bearbeiten und fusionieren"),
            Align => ("Ausrichten", "Scans ausrichten"),
            Mesh => ("Netz", "Vernetzung & Reparatur"),
            Texture => ("Textur", "UV & Textur"),
            Metrology => ("Messen", "Messtechnik & CAD"),
            Export => ("Export", "Projekt & Export"),
        };
        if full { b } else { a }
    }
    pub fn show(
        &mut self,
        ctx: &egui::Context,
        snap: &scan_api::AppStateSnapshot,
        commands: &mut Vec<scan_api::UiCommand>,
    ) {
        self.cleanup.poll();
        self.setup.poll(ctx, snap, commands);
        if !self.open {
            return;
        }
        let modal = egui::Modal::new(egui::Id::unique("studio.preferences"))
            .show(ctx, |ui| {
                if self.cleanup.running() {
                    ui.disable();
                }
                self.contents(ctx, ui, snap, commands)
            });
        // Keep the settings modal above transport and job controls until the worker exits.
        if self.cleanup.running() {
            ctx.request_repaint_after(std::time::Duration::from_millis(100));
        } else if modal.inner || modal.should_close() {
            self.open = false;
        }
        if !self.open || self.page != Page::Calibration {
            self.library.cancel_transfer();
        }
    }

    pub fn take_calibration_imported(&mut self) -> bool {
        self.library.take_imported()
    }
    fn contents(
        &mut self,
        ctx: &egui::Context,
        ui: &mut Ui,
        snap: &scan_api::AppStateSnapshot,
        commands: &mut Vec<scan_api::UiCommand>,
    ) -> bool {
        let mut close = false;
        let size = ctx.content_rect().size();
        let w = (size.x - 108.).clamp(310., 760.);
        let h = (size.y - 162.).clamp(110., 406.);
        ui.set_width(w);
        let de = self.draft.language == Language::Deutsch;
        let t = |a: &'static str, b: &'static str| if de { a } else { b };
        ui.horizontal(|ui| {
            ui.label(
                RichText::new(t("Einstellungen", "Preferences"))
                    .strong()
                    .size(18.),
            );
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .button(" × ")
                    .on_hover_text(t("Schließen (Esc)", "Close (Esc)"))
                    .clicked()
                {
                    close = true;
                }
            });
        });
        ui.separator();
        let caption = |p: Page| p.caption(de);
        ui.allocate_ui_with_layout(vec2(w,h),egui::Layout::left_to_right(egui::Align::Min),|ui|{
            ui.set_max_height(h);
            let side=(w*0.25).clamp(110.,180.);
            ui.allocate_ui_with_layout(vec2(side,h),egui::Layout::top_down(egui::Align::Min),|ui|{
                ui.set_width(side);ui.set_min_height(h);
                egui::ScrollArea::vertical().id_salt("settings_nav").max_height(h).show(ui,|ui|{
                    ui.add(egui::TextEdit::singleline(&mut self.query).desired_width(side-12.).hint_text(t("Suchen …","Search …")));
                    let mut group=None;
                    for p in Page::ALL.into_iter().filter(|p|p.matches(&self.query)) {
                        if !self.page.matches(&self.query){self.page=p;}
                        let key = p.group(de);
                        if group!=Some(key){ui.add_space(12.);ui.small(key);group=Some(key);}
                        let active=p==self.page;
                        let entry = ui.add_sized([side-8.,29.], egui::Button::selectable(active, caption(p)));
                        if entry.on_hover_text(caption(p)).clicked() { self.page=p; }
                    }
                });
            });
            ui.separator();
            ui.vertical(|ui|{
                ui.set_width((w-side-26.).max(140.));
                egui::ScrollArea::vertical().max_height(h).id_salt(("settings_page",self.page as u8)).show(ui,|ui|{
                    if !self.page.matches(&self.query){ui.label(t("Keine Treffer","No results"));if ui.button(t("Suche löschen","Clear search")).clicked(){self.query.clear();}return;}
                    ui.heading(caption(self.page));ui.add_space(7.);
                    match self.page {
                    Page::Look=>{
                        ui.label(t("Farbschema","Color scheme"));
                        ui.horizontal_wrapped(|ui|{for (d,n) in [(Design::Studio,"Studio"),(Design::Graphite,t("Graphit","Graphite")),(Design::Contrast,t("Hoher Kontrast","High contrast"))]{ui.selectable_value(&mut self.draft.design,d,n);}});
                        ui.add_space(12.);ui.label(t("Größe der Oberfläche","Interface scale"));
                        let mut pct=(self.draft.scale*100.).round() as i32;
                        if ui.add(egui::Slider::new(&mut pct,80..=150).step_by(5.).suffix(" %")).changed(){self.draft.scale=pct as f32/100.;}
                        ui.checkbox(&mut self.draft.compact,t("Kompakte Abstände","Compact spacing"));
                        ui.add_space(12.);
                        ui.label(t("Werkzeugdarstellung", "Tool inspector"));
                        ui.radio_value(&mut self.draft.floating_tools, false, t("Links angedockt", "Docked on the left"));
                        ui.radio_value(&mut self.draft.floating_tools, true, t("Schwebendes Werkzeugfenster", "Floating tool window"));
                        ui.add_space(10.);ui.weak(t("Die Darstellung ändert sich beim Übernehmen. Die Messfarben bleiben erhalten.","Applied on save. Measurement colors remain unchanged."));
                    },
                    Page::Language=>{
                        ui.radio_value(&mut self.draft.language,Language::Deutsch,"Deutsch");ui.radio_value(&mut self.draft.language,Language::English,"English");
                        ui.add_space(10.);ui.weak(t("Gilt für Einstellungen und Hauptnavigation. Fachdialoge und Treiberprotokolle sind noch nicht vollständig übersetzt.","Applies to preferences and main navigation. Tool panels and driver logs are not fully translated yet."));
                    },
                    Page::Navigation=>crate::controls::navigation(ui,&mut self.draft.controls,de),
                    Page::Hotkeys=>crate::controls::hotkeys(ui,&mut self.draft.controls,de),
                    Page::Calibration=>{ if self.library.page(ui,snap,de,self.saved==self.draft && !self.scanners.dirty()){ self.launch_calibration=true;close=true;} },
                    Page::Scanner=>{
                        if ui.button(t("Scanner einrichten · USB, Video, HIDRAW", "Set up scanner · USB, video, HIDRAW")).clicked() {
                            self.query.clear();
                            self.page=Page::Hardware;
                        }
                        ui.separator();
                        self.scanners.show(ui,snap,commands,de);
                    },
                    Page::Hardware=>self.setup.show(ui,snap,commands,de),
                    Page::Storage => {
                        self.cleanup.show(ui, snap, de, scan_slam::ssd::usage());
                        ssd_options(ui, &mut self.draft);
                    }
                    Page::Performance=>{
                        ui.strong(t("Aufnahme ab nächster Sitzung", "Capture from next session"));
                        capture_options(ui, &mut self.draft.capture, de);
                        ui.separator();
                        ui.strong(t("Vorschauleistung", "Preview performance"));
                        self.hardware.show(ui,&mut self.draft.performance,de);
                    },
                    Page::Gpu=>{
                        let r=self.render.as_ref();
                        adapter(ui,"render",t("3D-Ansicht","3D viewport"),&mut self.draft.render,&self.devices,false,de);
                        if let Some(r)=r {ui.small(format!("{}: {}",t("Aktiv","Active"),r.name));
                          if let DeviceChoice::Adapter{vendor,device}=self.startup.render && (vendor,device)!=(r.vendor,r.device){ui.colored_label(STATUS_YELLOW,t("Auswahl nicht verfügbar – automatische Ersatzwahl aktiv.","Requested adapter unavailable – using fallback."));}}
                        ui.add_space(9.);ui.separator();ui.add_space(6.);
                        adapter(ui,"compute",t("Live-Berechnung","Live compute"),&mut self.draft.compute,&self.devices,true,de);
                        ui.small(gpu::compute_status().unwrap_or_else(||t("Wird beim Scharfschalten initialisiert.","Initialized when arming the scanner.").into()));
                        ui.add_space(8.);ui.weak(t("Vulkan für unterstützte Rechenschritte. USB, Bilddekodierung und adaptive TSDF laufen auf der CPU.","Vulkan for supported stages. USB, image decoding and adaptive TSDF run on CPU."));
                        ui.add_space(9.);
                        if self.draft.render!=self.startup.render || self.draft.compute!=self.startup.compute {ui.colored_label(STATUS_YELLOW,t("GPU-Wechsel nach Speichern und Neustart.","Save and restart to switch GPUs."));}else{ui.small(t("GPU-Änderungen erfordern einen Neustart.","GPU changes require a restart."));}
                        self.quick_test.show(ui,&self.devices,snap,&mut self.draft,de);
                    },
                    Page::About=>about::show(ui,de),
                    Page::System=>{
                        ui.label(crate::launch::version());
                        if ui.button(t("Systembericht kopieren", "Copy system report"))
                            .on_hover_text(t("Nur App-Version und Grafikgeräte", "App version and graphics devices only")).clicked() {
                            let mut report = vec![crate::launch::version()];
                            report.extend(self.devices.iter().map(|d| format!("{} · {}", d.name, d.driver)));
                            ui.ctx().copy_text(report.join("\n"));
                        }
                        ui.separator();
                        ui.strong(t("Verfügbare Vulkan-Geräte","Available Vulkan devices"));
                        if self.devices.is_empty(){ui.label(t("Keine Hardware-GPU gefunden.","No hardware GPU detected."));}
                        for d in &self.devices {ui.add_space(6.);ui.label(&d.name);if let DeviceChoice::Adapter{vendor,device}=d.choice{ui.monospace(format!("{:04x}:{:04x} · {}",vendor,device,d.driver));}}
                        if let Some(r)=&self.render{ui.separator();ui.label(format!("Viewport · {} · {}",r.name,r.driver_info));}
                        ui.small(t("Nur vom Vulkan-Treiber gemeldete Geräte sind auswählbar.","Only devices exposed by Vulkan can be selected."));
                    }}
                });
            });
        });
        ui.separator();
        if let Some(err) = &self.error {
            ui.colored_label(STATUS_RED, err);
        }
        ui.horizontal(|ui| {
            if self.page == Page::Scanner {
                ui.small(t("Lokal pro Gerät", "Local to each device"));
            }
            if matches!(self.page, Page::Look | Page::Gpu | Page::Performance | Page::Storage | Page::Language)
                && ui.button(t("Standardwerte", "Defaults")).clicked()
            {
                let defaults = Preferences::default();
                match self.page {
                    Page::Language => self.draft.language = defaults.language,
                    Page::Look => {
                        self.draft.design = defaults.design;
                        self.draft.scale = defaults.scale;
                        self.draft.compact = defaults.compact;
                        self.draft.floating_tools = defaults.floating_tools;
                    }
                    Page::Storage => {
                        self.draft.ssd_mode = defaults.ssd_mode;
                        self.draft.ssd_gib = defaults.ssd_gib;
                    }
                    Page::Performance => {
                        self.draft.performance = defaults.performance;
                        self.draft.capture = defaults.capture;
                    }
                    Page::Gpu => {
                        self.draft.render = defaults.render;
                        self.draft.compute = defaults.compute;
                    }
                    _ => {}
                }
                self.error = None;
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let ok = ui
                    .add_sized(
                        [84., 28.],
                        egui::Button::new(RichText::new("OK").color(Color32::WHITE))
                            .fill(Color32::from_rgb(0, 104, 161)),
                    )
                    .clicked();
                let save = ui
                    .add_enabled(
                        self.saved != self.draft || self.scanners.dirty(),
                        egui::Button::new(t("Übernehmen", "Apply")).min_size(vec2(96., 28.)),
                    )
                    .clicked();
                if ui
                    .add_sized([90., 28.], egui::Button::new(t("Abbrechen", "Cancel")))
                    .clicked()
                {
                    close = true;
                }
                if save || ok {
                    let result = self.scanners.save(snap, commands);
                    match result.and_then(|_| {
                        if self.saved != self.draft {
                            self.draft.save()
                        } else {
                            Ok(())
                        }
                    }) {
                        Ok(()) => {
                            self.saved = self.draft.clone();
                            apply(ctx, &self.saved);
                            self.hardware.apply(self.saved.performance);
                            scan_backend::set_capture_profile(self.saved.capture);
                            self.error = None;
                            close = ok;
                        }
                        Err(e) => self.error = Some(e),
                    }
                }
            });
        });
        close
    }
}

fn ssd_options(ui: &mut Ui, draft: &mut Preferences) {
    use crate::preferences::{SSD_GIB_RANGE, SsdMode};

    let de = draft.language == Language::Deutsch;
    let t = |a: &'static str, b: &'static str| if de { a } else { b };
    ui.strong(t("SSD-Auslagerung & Wiederherstellung", "SSD offload & recovery"));
    ui.label(t(
        "Änderungen gelten nach dem Neustart von Open3DScan.",
        "Changes take effect after restarting Open3DScan.",
    ));
    if let Some(mib) = std::env::var("OPEN3DSCAN_SSD_MIB")
        .ok()
        .and_then(|v| v.parse::<u64>().ok())
    {
        let note = t("hat Vorrang vor dieser Einstellung.", "overrides this setting.");
        ui.colored_label(STATUS_YELLOW, format!("OPEN3DSCAN_SSD_MIB={mib} {note}"));
    }
    ui.add_space(10.);
    ui.radio_value(&mut draft.ssd_mode, SsdMode::Auto, t("Automatisch", "Automatic"));
    ui.weak(t(
        "Nutzt den verfügbaren Speicherplatz bis auf 8 GiB Sicherheitsreserve.",
        "Uses available space but keeps 8 GiB free as a safety reserve.",
    ));
    ui.add_space(8.);
    ui.horizontal_wrapped(|ui| {
        ui.radio_value(&mut draft.ssd_mode, SsdMode::Fixed, t("Feste Obergrenze", "Fixed limit"));
        ui.add_enabled(
            draft.ssd_mode == SsdMode::Fixed,
            egui::DragValue::new(&mut draft.ssd_gib).range(SSD_GIB_RANGE).suffix(" GiB"),
        )
        .on_hover_text(t("Zum Eingeben klicken (1–65536 GiB)", "Click to enter a value (1–65536 GiB)"));
    });
    ui.weak(t(
        "Vorhandene Sicherungen zählen mit. Auch hier gilt die Reserve von 8 GiB.",
        "Existing backups count toward this limit. The 8 GiB reserve still applies.",
    ));
    ui.add_space(8.);
    ui.radio_value(&mut draft.ssd_mode, SsdMode::Disabled, t("Deaktiviert", "Disabled"));
    ui.weak(t(
        "Keine neuen Schreibvorgänge für die Auslagerung oder Wiederherstellung. Vorhandene Sicherungen bleiben lesbar.",
        "No new offload or recovery writes. Existing backups remain readable.",
    ));
}

pub(crate) fn capture_options(ui: &mut Ui, profile: &mut scan_backend::CaptureProfile, de: bool) {
    use scan_backend::CaptureProfile;
    let t = |a: &'static str, b: &'static str| if de { a } else { b };
    ui.horizontal_wrapped(|ui| {
        ui.selectable_value(profile, CaptureProfile::Classic, t("Klassisch", "Classic"));
        ui.selectable_value(profile, CaptureProfile::LaserPlus, "Laser+");
        ui.selectable_value(profile, CaptureProfile::HighEnd, "High-End");
    });
    if *profile == CaptureProfile::LaserPlus {
        ui.small(t("Bei 7 Linien, Markern und festem Raster speichert das Projekt Linien-ID, Pose und verfügbaren Marker-RMS. Sonst wie Klassisch. Kein automatisches RAW-Archiv.",
            "With 7 lines, markers and a fixed grid, the project stores line IDs, pose and available marker RMS. Otherwise Classic. No automatic RAW archive."));
    } else if *profile == CaptureProfile::Classic {
        ui.small(t("Live-Punktwolke ohne automatisches Archiv. Ohne manuelle RAW-Aufnahme ist keine Neuberechnung aus Einzelbildern möglich.",
            "Live point cloud without automatic archiving. Record RAW manually to enable reprocessing from individual frames."));
    } else {
        ui.small(t("Alle Modi speichern Linien-ID und Pose bei 7 Linien, Markern und festem Raster. Kamera-RAW je nach Aufzeichnungsmodus in den Scan-Einstellungen.",
            "All modes retain line IDs and poses with 7 lines, markers and a fixed grid. Camera RAW depends on the recording mode in Scan settings."));
    }
}

fn adapter(
    ui: &mut Ui,
    id: &str,
    label: &str,
    value: &mut DeviceChoice,
    devices: &[DeviceInfo],
    cpu: bool,
    de: bool,
) {
    let auto = if de { "Automatisch" } else { "Automatic" };
    let reference = if de {
        "CPU · Referenz"
    } else {
        "CPU · Reference"
    };
    let name = match *value {
        DeviceChoice::Auto => auto,
        DeviceChoice::Cpu => reference,
        _ => devices
            .iter()
            .find(|d| d.choice == *value)
            .map(|d| d.name.as_str())
            .unwrap_or(if de {
                "Nicht verfügbar"
            } else {
                "Unavailable"
            }),
    };
    ui.strong(label);
    egui::ComboBox::from_id_salt(id)
        .width(ui.available_width().min(430.))
        .selected_text(name)
        .show_ui(ui, |ui| {
            ui.selectable_value(value, DeviceChoice::Auto, auto);
            for d in devices {
                ui.selectable_value(value, d.choice.clone(), &d.name)
                    .on_hover_text(&d.driver);
            }
            if cpu {
                ui.selectable_value(value, DeviceChoice::Cpu, reference);
            }
        });
}
#[cfg(test)]
mod layout_tests {
    use super::*;
    #[test]
    fn ssd_cleanup_is_visible_in_both_languages_without_changing_preferences() {
        for (language, label) in [
            (Language::Deutsch, "Nicht mehr benötigte Daten bereinigen"),
            (Language::English, "Clean up unused data"),
        ] {
            let ctx = egui::Context::default();
            let mut settings = Settings::new(&ctx, None);
            settings.open = true;
            settings.page = Page::Storage;
            settings.draft.language = language;
            settings.draft.ssd_gib = 37;
            for width in [960., 640.] {
                for i in 0..4 {
                    let mut out = ctx.run_ui(egui::RawInput {
                        screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, vec2(width, 620.))),
                        ..Default::default()
                    }, |ui| settings.show(ui.ctx(), &Default::default(), &mut vec![]));
                    out.textures_delta.clear();
                    if i == 3 {
                        assert!(out.shapes.iter().any(|s| matches!(&s.shape,
                            egui::epaint::Shape::Text(t) if t.galley.text() == label
                                && s.clip_rect.contains_rect(t.visual_bounding_rect())
                        )), "{label} missing or clipped at {width}");
                    }
                }
                assert_eq!(settings.draft.ssd_gib, 37);
            }
        }
    }

    #[test]
    fn preferences_fit_viewport() {
        for (w, h) in [(1280., 800.), (640., 413.)] {
            let ctx = egui::Context::default();
            let mut panel = Settings::new(&ctx, None);
            for page in Page::ALL {
                panel.page = page;
                let mut bounds = egui::Rect::NOTHING;
                for _ in 0..3 {
                    let mut output = ctx.run_ui(
                        egui::RawInput {
                            screen_rect: Some(egui::Rect::from_min_size(
                                egui::Pos2::ZERO,
                                vec2(w, h),
                            )),
                            ..Default::default()
                        },
                        |ui| {
                            let c = ui.ctx();
                            bounds = egui::Modal::new(egui::Id::unique("studio.preferences"))
                                .show(c, |ui| {
                                    panel.contents(c, ui, &Default::default(), &mut vec![])
                                })
                                .response
                                .rect;
                        },
                    );
                    output.textures_delta.clear();
                }
                assert!(
                    bounds.height() <= h && bounds.width() <= w,
                    "{page:?} {w} {h} {bounds:?}"
                );
            }
        }
    }
}
