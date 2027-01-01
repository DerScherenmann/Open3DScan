//! Scan-only draft editor. Selecting or saving a tile never dispatches commands.
use super::*;
use crate::panels::presets::{Recipe, SIZE};
use crate::theme::{
    ACCENT_ACTIVE_BG, ACCENT_CYAN, BORDER_CRISP, CARD_BG, SURFACE_BG, SURFACE_HOVER, TEXT_PRIMARY,
};
use egui::{Color32, Rect, Stroke, Ui, vec2};
use scan_api::{AppStateSnapshot, MarkerMode, NoiseFilter, ResolutionMode};
use scan_backend::CaptureProfile;
mod artwork;
mod expert;

pub(super) struct Gallery {
    epoch: u64,
    scanner: Option<scan_api::ScannerId>,
    draft: ScanPreset,
    selected: Option<usize>,
    textures: std::collections::HashMap<String, egui::TextureHandle>,
    picker: Option<std::thread::JoinHandle<Result<Option<Vec<u8>>, ()>>>,
    name: String,
    message: Option<(Color32, String)>,
}

pub(super) fn current(s: &AppStateSnapshot, profile: CaptureProfile, finish: FinishSettings) -> ScanPreset {
    let d = &s.device;
    ScanPreset {
        finish,
        name: String::new(),
        builtin: false,
        preview: vec![],
        recipe: Some(Recipe::current(s, profile)),
        recording: Some(s.recording),
        auto_exposure: d.auto_exposure,
        exposure_us: d.exposure_us,
        gain: d.gain,
        noise_filter: d.noise_filter,
        ram: if d.fusion_ram_auto {
            PresetRam::Auto
        } else {
            PresetRam::Manual(d.fusion_ram_mb)
        },
        reserve_pct: d.reserve_pct,
        tuning: d.tuning,
        mesh_resolution: s.mesh_resolution,
    }
}

fn resolved(p: &ScanPreset, s: &AppStateSnapshot, profile: CaptureProfile) -> ScanPreset {
    let mut draft = p.clone();
    let r = draft.recipe.get_or_insert_with(|| Recipe::current(s, profile));
    // Older non-RAW recipes could still contain the inactive Full default.
    if !p.builtin && p.recipe.is_some() && r.profile == CaptureProfile::Standard {
        draft.recording.get_or_insert(s.recording).mode = scan_api::RecordingMode::Standard;
    }
    r.profile = CaptureProfile::from_recording(draft.recording.unwrap_or(s.recording));
    if p.recipe.is_none() {
        r.adaptive = None;
    }
    if p.builtin && p.name == "Präzisionsteil · Drehteller" && s.reference_count >= 4 {
        r.markers = MarkerMode::Hybrid;
    }
    draft
}

impl ScanPanel {
    pub(crate) fn gallery_open(&self) -> bool {
        self.gallery.is_some()
    }
    pub(crate) fn close_gallery(&mut self) {
        self.gallery = None;
    }
    pub(super) fn gallery_button(
        &mut self,
        ui: &mut Ui,
        s: &AppStateSnapshot,
        profile: CaptureProfile,
        de: bool,
    ) {
        let b = egui::Button::new(
            RichText::new(tr(de, "Scan-Einstellungen", "Scan settings")).size(16.)
                .strong()
                .color(ACCENT_CYAN),
        )
        .min_size(vec2(ui.available_width(), 44.))
        .fill(ACCENT_ACTIVE_BG)
        .corner_radius(6);
        if ui
            .add_enabled(!crate::app::capture_active(s), b)
            .on_hover_text(tr(
                de,
                "Vorlagen, Expertenmodus und Eignung",
                "Presets, expert mode and suitability",
            ))
            .on_disabled_hover_text(tr(de, "Aufnahme zuerst beenden", "Stop capture first"))
            .clicked()
        {
            self.open_gallery(s, profile);
        }
        let name = self.applied_preset.as_ref()
            .and_then(|name| self.presets.presets.iter().find(|p| &p.name == name))
            .map(|p| preset_name(p, de))
            .unwrap_or_else(|| tr(de, "Individuell", "Custom"));
        let label = format!("{}: {name}", tr(de, "Vorlage", "Preset"));
        ui.add(egui::Label::new(RichText::new(&label).strong()).truncate())
            .on_hover_text(label);
    }

    pub(crate) fn open_gallery(&mut self, s: &AppStateSnapshot, profile: CaptureProfile) {
        if crate::app::capture_active(s) || self.gallery.is_some() {
            return;
        }
        let mut draft = current(s, profile, self.finish);
        draft.preview = self.applied_preview.clone();
        self.confirm_delete = None;
        self.gallery = Some(Gallery {
            epoch: s.project_epoch,
            scanner: s.device.active_scanner_id.clone(),
            draft,
            selected: None,
            textures: Default::default(),
            picker: None,
            name: String::new(),
            message: None,
        });
    }
    pub(super) fn show_gallery(
        &mut self,
        eg: &egui::Context,
        ctx: &mut PanelCtx<'_>,
        profile: &mut CaptureProfile,
        de: bool,
    ) {
        let Some(mut g) = self.gallery.take() else {
            return;
        };
        let s = ctx.snap;
        if crate::app::capture_active(s)
            || g.epoch != s.project_epoch
            || g.scanner != s.device.active_scanner_id
        {
            return;
        }
        let mut apply = false;
        let mut cancel = false;
        g.poll(eg, de);
        let modal = egui::Modal::new(egui::Id::unique("scan.gallery")).show(eg, |ui| {
            let t = |a,b| tr(de,a,b);
            let w=(eg.content_rect().width()-54.).clamp(300.,1110.);
            let h=(eg.content_rect().height()-158.).clamp(130.,650.);
            ui.set_width(w);
            ui.horizontal_wrapped(|ui|{
                ui.heading(tr(de,"Scan-Einstellungen","Scan settings"));
                ui.label(RichText::new(tr(de,"Für den nächsten Scan","For the next scan")).color(TEXT_MUTED));
            });
            ui.separator();
            let wide=w>=680.;
            let right=(w*0.29).clamp(226.,300.);
            let layout = egui::Layout::top_down(egui::Align::Min);
            let left = if wide { w-right-18. } else { w };
            ui.horizontal_top(|ui| {
                ui.allocate_ui_with_layout(vec2(left,h),layout,|ui| {
                    let scroll=egui::ScrollArea::vertical().id_salt("recipe")
                        .max_height(h).auto_shrink([false,false]);
                    scroll.show(ui,|ui| {
                        g.tiles(ui,&self.presets,s,*profile,self.finish,de);
                        ui.add_space(10.);
                        if !wide { g.rating(ui,de); }
                        let mut policy = g.draft.recording.unwrap_or(s.recording);
                        recording::options(ui, &mut policy, de);
                        g.draft.recipe.as_mut().unwrap().profile = CaptureProfile::from_recording(policy);
                        if policy != s.recording || g.draft.recording.is_some() {
                            g.draft.recording = Some(policy);
                        }
                        ui.separator();
                        let label=RichText::new(t("Expertenmodus","Expert mode")).strong().size(16.);
                        egui::CollapsingHeader::new(label).default_open(true)
                            .show_unindented(ui,|ui|expert::fields(ui,&mut g.draft,s,de));
                        ui.add_space(8.);
                    });
                });
                if wide {
                    // A vertical separator here grows the modal on every frame.
                    ui.add_space(2.);
                    ui.allocate_ui_with_layout(vec2(right,h),layout,|ui| {
                        egui::ScrollArea::vertical().id_salt("rating").max_height(h)
                            .auto_shrink([false,false]).show(ui,|ui|g.rating(ui,de));
                    });
                }
            });
            ui.separator();
            if let Some(i) = g.selected && resolved(&self.presets.presets[i], s, *profile) != g.draft {
                g.selected = None;
                g.draft.name.clear();
                g.message = None;
            }
            let valid=expert::valid(&g.draft);
            let supported=s.active_job.is_none() && g.draft.recipe.as_ref().is_some_and(|r|r.supported(s));
            let ready=g.picker.is_none() && valid;
            ui.horizontal_wrapped(|ui| {
                let name_field = egui::TextEdit::singleline(&mut g.name)
                    .desired_width((w-480.).clamp(120.,300.)).char_limit(80)
                    .hint_text(t("Name der neuen Vorlage","New preset name"));
                ui.add(name_field);
                let save = egui::Button::new(t("+ Als Vorlage speichern","+ Save as preset"));
                if ui.add_enabled(ready && !g.name.trim().is_empty(), save).clicked() {
                    let mut p=g.draft.clone();
                    p.recording.get_or_insert(s.recording);
                    p.name=g.name.trim().to_owned();
                    match self.presets.save_custom(p) {
                        Ok(i)=>{
                            g.selected=Some(i);
                            g.draft=self.presets.presets[i].clone();
                            g.name.clear();
                            g.message=Some((STATUS_GREEN,t("Vorlage gespeichert","Preset saved").into()));
                        },
                        Err(e)=>{
                            let message=if e.kind()==std::io::ErrorKind::AlreadyExists {
                                t("Name bereits vergeben","Name already exists").into()
                            } else {
                                format!("{}: {e}",t("Speichern fehlgeschlagen","Save failed"))
                            };
                            g.message=Some((STATUS_RED,message));
                        }
                    }
                }
                cancel=ui.button(t("Abbrechen","Cancel")).clicked();
                let ok=RichText::new(t("Übernehmen","Apply")).strong().color(ACCENT_CYAN);
                apply=ui.add_enabled(ready&&supported,egui::Button::new(ok).fill(ACCENT_ACTIVE_BG)).clicked();
            });
            if let Some((c,m))=&g.message{ui.colored_label(*c,m);}
            if !valid {
                ui.colored_label(STATUS_RED,t("Raster und Speichergrenzen prüfen.","Check resolution and memory limits."));
            } else if s.active_job.is_some() {
                ui.small(t("Laufenden Vorgang abwarten.","Wait for the current job to finish."));
            } else if !supported {
                ui.colored_label(STATUS_YELLOW,t(
                    "Modus prüfen. Für Referenz oder Hybrid zuerst mindestens vier Referenzmarker laden.",
                    "Check mode. Load at least four reference markers for reference or hybrid tracking."));
            } else if g.draft.needs_confirmation(&s.device) {
                ui.small(t("Übernehmen aktiviert RAM-Automatik.","Apply enables automatic RAM management."));
            }
        });
        if cancel || modal.should_close() {
            return;
        }
        if apply {
            let r = g.draft.recipe.as_ref().unwrap();
            *profile = r.profile;
            if let Some(value) = g.draft.recording && value != s.recording {
                ctx.commands.push(UiCommand::Capture(CaptureCmd::SetRecording(value)));
            }
            ctx.commands.extend(
                r.commands(s, g.draft.tuning.live_voxel_mm)
                    .into_iter()
                    .map(UiCommand::Capture),
            );
            Self::apply_preset(&g.draft, &s.device, ctx.commands);
            self.finish = g.draft.finish;
            self.live_resolution_draft = None;
            self.applied_preview = g.draft.preview;
            self.applied_preset = g.selected.map(|i| self.presets.presets[i].name.clone());
            if let Some(i) = g.selected {
                self.selected_preset = i;
            }
        } else {
            self.gallery = Some(g);
        }
    }
}

impl Gallery {
    fn tiles(
        &mut self,
        ui: &mut Ui,
        store: &PresetStore,
        s: &AppStateSnapshot,
        profile: CaptureProfile,
        finish: FinishSettings,
        de: bool,
    ) {
        ui.horizontal_wrapped(|ui| {
            ui.strong(tr(de, "Vorlagen", "Presets"));
            if ui
                .button(tr(de, "Aktuelle Werte", "Current settings"))
                .clicked()
            {
                self.draft = current(s, profile, finish);
                self.selected = None;
                self.message = None;
            }
        });
        let cols = ((ui.available_width() + 8.) / 175.).floor().clamp(1., 3.) as usize;
        let width = (ui.available_width() + ui.spacing().item_spacing.x) / cols as f32
            - ui.spacing().item_spacing.x
            - 1.;
        let mut order: Vec<_> = (0..store.presets.len()).collect();
        order.sort_by_key(|&i| match i {
            4 => 0,
            5 => 1,
            0 => 2,
            _ => i + 2,
        });
        for row in order.chunks(cols) {
            ui.horizontal(|ui| {
                for &i in row {
                    let p = &store.presets[i];
                    let selected = self.selected == Some(i);
                    let (rect, response) =
                        ui.allocate_exact_size(vec2(width, 108.), egui::Sense::click());
                    let paint = ui.painter();
                    paint.rect_filled(
                        rect,
                        8,
                        if selected {
                            ACCENT_ACTIVE_BG
                        } else if response.hovered() {
                            SURFACE_HOVER
                        } else {
                            CARD_BG
                        },
                    );
                    paint.rect_stroke(
                        rect,
                        8,
                        Stroke::new(1., if selected { ACCENT_CYAN } else { BORDER_CRISP }),
                        egui::StrokeKind::Inside,
                    );
                    let image =
                        Rect::from_center_size(rect.center_top() + vec2(0., 33.), vec2(116., 58.));
                    self.art(ui, p, image);
                    let title = preset_name(p, de);
                    let font = egui::FontId::proportional(13.);
                    let galley = paint.layout(title.into(), font, TEXT_PRIMARY, width - 10.);
                    if galley.size().y <= 20. {
                        paint.galley(
                            rect.center_top() + vec2(-galley.size().x / 2., 63.),
                            galley,
                            TEXT_PRIMARY,
                        );
                    } else {
                        let mut job = egui::text::LayoutJob::simple_singleline(
                            title.into(),
                            egui::FontId::proportional(12.),
                            TEXT_PRIMARY,
                        );
                        job.wrap.max_width = width - 10.;
                        job.wrap.max_rows = 1;
                        let galley = paint.layout_job(job);
                        paint.galley(
                            rect.center_top() + vec2(-galley.size().x / 2., 63.),
                            galley,
                            TEXT_PRIMARY,
                        );
                    }
                    paint.text(
                        rect.center_top() + vec2(0., 92.),
                        egui::Align2::CENTER_CENTER,
                        format!(
                            "{}  ·  {} mm",
                            if p.builtin {
                                tr(de, "Netz", "Mesh")
                            } else {
                                tr(de, "Eigene", "Custom")
                            },
                            expert::pitch(p)
                        ),
                        egui::FontId::proportional(11.),
                        if selected {
                            ACCENT_CYAN
                        } else {
                            TEXT_SECONDARY
                        },
                    );
                    if response.on_hover_text(title).clicked() && self.picker.is_none() {
                        self.selected = Some(i);
                        self.draft = resolved(p, s, profile);
                        self.message = None;
                    }
                }
            });
        }
    }
}
