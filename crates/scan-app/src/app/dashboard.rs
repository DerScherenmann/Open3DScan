//! Start screen and reversible project picker. No scanner transport.
mod library;
#[cfg(test)]
mod new_project_tests;
mod thumbnail;

use super::*;
use crate::controls::Action;
use crate::preferences::Preferences;
use crate::theme::{CANVAS_BG, SURFACE_BG};
use egui::{Align, FontId, Layout, TextureHandle, Ui, vec2};
use scan_api::AppStateSnapshot;
use std::sync::mpsc::{Receiver, TryRecvError};

#[derive(Default)]
pub(super) struct Dashboard {
    reader: Option<Receiver<(library::Entry, Option<library::Preview>)>>,
    cards: Vec<Card>,
    ready: bool,
    query: String,
    opening: Option<u64>,
    origin: Option<(WorkflowStage, u64)>,
    current: Option<PathBuf>,
    confirm: Option<Confirmation>,
}

enum Confirmation {
    Switch(PathBuf),
    Discard { epoch: u64 },
}
struct Card {
    file: library::Entry,
    preview: Option<(TextureHandle, usize, bool)>,
}
enum Intent {
    New,
    Scan,
    Back,
    Browse,
    Open(PathBuf),
}

impl RaptorStudioApp {
    pub(super) fn can_open_switcher(&self, snap: &AppStateSnapshot) -> bool {
        !capture_active(snap)
            && snap.active_job.is_none()
            && self.dashboard.is_none()
            && self.project_dialog.is_none()
            && !self.export_panel.dialog_open()
            && !self.settings.open
            && !self.wizard.open
            && !self.benchmark_panel.open
            && !self.preset_modal()
    }

    pub(super) fn open_switcher(&mut self, snap: &AppStateSnapshot, commands: &mut Vec<UiCommand>) {
        if !self.can_open_switcher(snap) {
            return;
        }
        let origin = self.stage;
        // Keep Studio and Export intact behind the picker. Only Scan needs
        // a real transition to suspend physical Start before showing it.
        if origin == WorkflowStage::Scan {
            self.set_stage(WorkflowStage::Export, snap, commands);
            if self.stage == WorkflowStage::Scan {
                return;
            }
        }
        self.dashboard = Some(Dashboard {
            origin: Some((origin, snap.project_epoch)),
            current: snap.project_path.as_deref().map(library::document_path),
            ..Default::default()
        });
    }

    fn return_to_project(&mut self, snap: &AppStateSnapshot) {
        if let Some((stage, _)) = self.dashboard.as_ref().and_then(|d| d.origin) {
            if stage == WorkflowStage::Scan {
                self.enter_scan(snap);
            } else {
                self.dashboard = None;
            }
        }
    }

    /// Paired with WorkerBackend::for_dashboard in native startup. Use a
    /// non-Scan destination under the start screen until the user navigates.
    pub fn with_dashboard(mut self) -> Self {
        self.stage = WorkflowStage::Export;
        self.dashboard = Some(Dashboard::default());
        self.track_projects = self.smoke_frames_remaining.is_none();
        self
    }

    pub(super) fn observe_project(&mut self, snap: &AppStateSnapshot) {
        if !self.track_projects || self.recent_path == snap.project_path {
            return;
        }
        self.recent_path.clone_from(&snap.project_path);
        if let Some(path) = &self.recent_path
            && let Err(e) = library::remember(path)
        {
            self.toasts.push(Toast {
                level: LogLevel::Warn,
                created: Instant::now(),
                message: format!(
                    "{}: {e}",
                    self.settings.tr(
                        "Projektliste konnte nicht gespeichert werden",
                        "Could not save recent projects"
                    )
                ),
            });
        }
    }

    pub(super) fn enter_scan(&mut self, snap: &AppStateSnapshot) {
        self.set_stage(WorkflowStage::Scan, snap, &mut Vec::new());
        if self.stage == WorkflowStage::Scan {
            self.dashboard = None;
        }
    }

    pub(super) fn show_dashboard(&mut self, ui: &mut Ui, snap: &AppStateSnapshot) -> bool {
        if capture_active(snap) {
            self.project_dialog = None;
            self.dashboard = None;
            self.stage = WorkflowStage::Scan;
            return false;
        }
        let home = self.dashboard.as_mut().unwrap();
        // Never dismiss on mere enqueue, or on a failed open. An externally
        // replaced document also invalidates any pending confirmation.
        let epoch = home.opening.or(home.origin.map(|(_, epoch)| epoch)).or_else(|| {
            match &home.confirm {
                Some(Confirmation::Discard { epoch }) => Some(*epoch),
                _ => None,
            }
        });
        if snap.active_job.is_none() && epoch.is_some_and(|epoch| snap.project_epoch != epoch) {
            self.dashboard = None;
            self.project_dialog = None;
            let editable = snap.scene.iter().any(|n| {
                (n.kind == SceneNodeKind::PointCloud && n.vertex_count > 0)
                    || (n.kind == SceneNodeKind::Mesh && n.triangle_count > 0)
            });
            let stage = if editable { WorkflowStage::Edit } else { WorkflowStage::Export };
            self.set_stage(stage, snap, &mut Vec::new());
            if editable && let Some(id) = snap.active_node {
                self.viewport.fit_node(snap, id);
            }
            return false;
        }
        if snap.active_job.is_none() {
            home.opening = None;
        }
        let switching = home.origin.is_some();
        let idle = snap.active_job.is_none() && self.project_dialog.is_none() && home.confirm.is_none();
        let prefs = &self.settings.saved;
        let key = if idle && !ui.ctx().egui_wants_keyboard_input() {
            ui.input(|i| i.events.iter().find_map(|e| prefs.controls.action(e)))
        } else {
            None
        };
        let intent = home.draw(ui, prefs, &self.brand, idle, snap.active_job.is_some());
        let mut commands = Vec::new();
        let has_document = snap.project_path.is_some()
            || !snap.scene.is_empty()
            || snap.capture_integrity_report.is_some();
        if idle && switching && ui.input(|i| i.key_pressed(Key::Escape)) {
            self.return_to_project(snap);
            return true;
        }
        if idle {
            match intent.or(match key {
                Some(Action::Scan) if !switching => Some(Intent::Scan),
                Some(Action::Cancel) if switching => Some(Intent::Back),
                Some(Action::Open) => Some(Intent::Browse),
                _ => None,
            }) {
                Some(Intent::New) => commands.push(UiCommand::Project(ProjectCmd::NewProject)),
                Some(Intent::Back) => {
                    self.return_to_project(snap);
                    return true;
                }
                Some(Intent::Scan) => {
                    self.enter_scan(snap);
                    return true;
                }
                Some(Intent::Browse) => self.open_project_dialog(ProjectDialogMode::Open, snap),
                Some(Intent::Open(path)) => {
                    commands.push(UiCommand::Project(ProjectCmd::OpenProject(path)))
                }
                None => {}
            }
        }
        self.ui_project_dialog(ui.ctx(), &mut commands);
        let home = self.dashboard.as_mut().unwrap();
        let mut target = home.confirm_switch(ui.ctx(), &self.settings.saved, snap.active_job.is_none());
        let request = commands.pop();
        if let Some(UiCommand::Project(ProjectCmd::NewProject)) = request {
            // Even an empty switcher document may have undo history or recovery files.
            if switching || has_document {
                home.confirm = Some(Confirmation::Discard { epoch: snap.project_epoch });
                ui.ctx().request_repaint();
            } else {
                target = Some(ProjectCmd::NewProject);
            }
        } else if let Some(UiCommand::Project(ProjectCmd::OpenProject(path))) = request {
            if switching && home.current.as_ref().is_some_and(|p| *p == library::document_path(&path)) {
                self.return_to_project(snap);
                return true;
            }
            if switching && has_document {
                home.confirm = Some(Confirmation::Switch(path));
                ui.ctx().request_repaint();
            } else {
                target = Some(ProjectCmd::OpenProject(path));
            }
        }
        if let Some(command) = target {
            let current = self.backend.snapshot();
            if current.project_epoch == snap.project_epoch
                && !capture_active(&current)
                && current.active_job.is_none()
            {
                match self.backend.send(UiCommand::Project(command)) {
                    Ok(()) => {
                        self.dashboard.as_mut().unwrap().opening = Some(current.project_epoch)
                    }
                    Err(message) => self.toasts.push(Toast {
                        level: LogLevel::Error,
                        message,
                        created: Instant::now(),
                    }),
                }
            }
        }
        true
    }
}

impl Dashboard {
    fn confirm_switch(&mut self, ctx: &egui::Context, p: &Preferences, enabled: bool) -> Option<ProjectCmd> {
        let pending = self.confirm.as_ref()?;
        let mut accept = false;
        let mut cancel = ctx.input(|i| i.key_pressed(Key::Escape));
        egui::Modal::new(egui::Id::unique(("switch-project", self.origin))).show(ctx, |ui| {
            ui.set_width(400.);
            let action = match pending {
                Confirmation::Switch(path) => {
                    ui.heading(p.text("Projekt wechseln?", "Switch project?"));
                    ui.label(RichText::new(path.file_name().unwrap_or_default().to_string_lossy()).strong())
                        .on_hover_text(path.display().to_string());
                    ui.label(p.text(
                        "Nicht gespeicherte Änderungen am aktuellen Projekt gehen beim Wechsel verloren.",
                        "Unsaved changes to the current project will be lost when you switch.",
                    ));
                    p.text("Projekt wechseln", "Switch project")
                }
                Confirmation::Discard { .. } => {
                    ui.heading(p.text("Aktuelles Projekt verwerfen?", "Discard current project?"));
                    ui.label(p.text(
                        "Ungespeicherte Änderungen gehen verloren. Automatische Sicherungen des aktuellen Projekts werden gelöscht. Gespeicherte Projekte und RAW-Aufnahmen bleiben erhalten.",
                        "Unsaved changes will be lost. Automatic backups for the current project will be deleted. Saved projects and RAW recordings are kept.",
                    ));
                    p.text("Projekt verwerfen", "Discard project")
                }
            };
            ui.add_space(8.);
            ui.columns(2, |cols| {
                cancel |= secondary_button(&mut cols[0], p.text("Abbrechen", "Cancel"), true).clicked();
                accept = primary_button(&mut cols[1], action, enabled).clicked();
            });
        });
        if cancel {
            self.confirm = None;
        }
        if !accept {
            return None;
        }
        Some(match self.confirm.take()? {
            Confirmation::Switch(path) => ProjectCmd::OpenProject(path),
            Confirmation::Discard { epoch } => ProjectCmd::DiscardProject { epoch },
        })
    }

    #[cfg(test)]
    pub(super) fn fixture(path: PathBuf) -> Self {
        Self {
            ready: true,
            cards: vec![Card {
                file: library::Entry {
                    path,
                    modified: std::time::SystemTime::now(),
                    bytes: 42,
                },
                preview: None,
            }],
            ..Default::default()
        }
    }

    fn poll(&mut self, ctx: &egui::Context) {
        if self.ready {
            return;
        }
        let reader = self
            .reader
            .get_or_insert_with(|| library::start(ctx.clone()));
        for _ in 0..3 {
            match reader.try_recv() {
                Ok((file, image)) => {
                    let preview = image.map(|p| {
                        (
                            ctx.load_texture("part", p.image, egui::TextureOptions::LINEAR),
                            p.count,
                            p.mesh,
                        )
                    });
                    self.cards.push(Card { file, preview });
                }
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    self.ready = true;
                    break;
                }
            }
        }
        ctx.request_repaint_after(Duration::from_millis(40));
    }

    fn draw(
        &mut self,
        ui: &mut Ui,
        p: &Preferences,
        brand: &TextureHandle,
        idle: bool,
        busy: bool,
    ) -> Option<Intent> {
        self.poll(ui.ctx());
        let mut intent = None;
        let pad = (ui.available_width() * 0.045).clamp(16., 80.) as i8;
        egui::Panel::top("home.actions")
            .exact_size(62.)
            .frame(
                Frame::new()
                    .fill(PANEL_BG)
                    .inner_margin(Margin::symmetric(pad, 0)),
            )
            .show(ui, |ui| {
                ui.horizontal_centered(|ui| {
                    ui.image((brand.id(), Vec2::splat(30.)));
                    ui.label(
                        RichText::new("Open3DScan")
                            .size(18.)
                            .strong()
                            .color(TEXT_PRIMARY),
                    );
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let w = ((ui.available_width() - 2. * ui.spacing().item_spacing.x) / 3.).clamp(0., 154.);
                        ui.allocate_ui_with_layout(
                            vec2(w, 34.),
                            Layout::top_down(Align::Center),
                            |ui| {
                                if self.origin.is_some() {
                                    if primary_button(ui, p.text("Zurück zum Projekt", "Back to project"), idle)
                                        .on_hover_text(p.text("Ohne Neuladen zurück (Esc)", "Return without reloading (Esc)"))
                                        .clicked()
                                    {
                                        intent = Some(Intent::Back);
                                    }
                                } else if primary_button(ui, p.text("Neuer Scan", "New scan"), idle)
                                    .on_hover_text(p.text(
                                        "Zum Scanbereich wechseln, ohne die Aufnahme zu starten.",
                                        "Go to Scan without starting acquisition.",
                                    ))
                                    .clicked()
                                {
                                    intent = Some(Intent::Scan);
                                }
                            },
                        );
                        ui.allocate_ui_with_layout(
                            vec2(w, 34.),
                            Layout::top_down(Align::Center),
                            |ui| {
                                if secondary_button(ui, p.text("Neues Projekt", "New project"), idle)
                                    .on_hover_text(p.text("Ein leeres Projekt erstellen", "Create an empty project"))
                                    .clicked()
                                {
                                    intent = Some(Intent::New);
                                }
                            },
                        );
                        ui.allocate_ui_with_layout(
                            vec2(w, 34.),
                            Layout::top_down(Align::Center),
                            |ui| {
                                if secondary_button(
                                    ui,
                                    p.text("Projekt öffnen …", "Open project…"),
                                    idle,
                                )
                                .clicked()
                                {
                                    intent = Some(Intent::Browse);
                                }
                            },
                        );
                    });
                });
            });
        egui::CentralPanel::default()
            .frame(
                Frame::new()
                    .fill(CANVAS_BG)
                    .inner_margin(Margin::symmetric(pad, 20)),
            )
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(p.text("Meine Scans", "My scans"))
                            .strong()
                            .size(27.)
                            .color(TEXT_PRIMARY),
                    );
                    if !self.ready || busy {
                        ui.spinner();
                    }
                    if busy {
                        ui.label(p.text("Projekt wird geöffnet …", "Opening project…"));
                    }
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.add_enabled(
                            idle,
                            egui::TextEdit::singleline(&mut self.query)
                                .desired_width(ui.available_width().min(255.))
                                .hint_text(p.text("Projekte suchen …", "Search projects…")),
                        );
                    });
                });
                let query = self.query.trim().to_lowercase();
                let results: Vec<_> = self
                    .cards
                    .iter()
                    .filter(|c| c.title().to_lowercase().contains(&query))
                    .collect();
                ui.label(
                    RichText::new(format!(
                        "{}   ·   {}",
                        p.text("Zuletzt gespeichert", "Last saved"),
                        results.len()
                    ))
                    .color(TEXT_MUTED),
                );
                ui.add_space(14.);
                if self.ready && results.is_empty() {
                    ui.vertical_centered(|ui| {
                        ui.add_space(ui.available_height() * 0.23);
                        let (rect, _) = ui.allocate_exact_size(Vec2::splat(50.), Sense::hover());
                        paint_icon(ui.painter(), rect, Icon::FolderOpen, ACCENT_CYAN);
                        ui.heading(if query.is_empty() {
                            p.text("Noch keine gespeicherten Scans", "No saved scans yet")
                        } else {
                            p.text("Keine passenden Projekte", "No matching projects")
                        });
                        if query.is_empty() {
                            ui.label(p.text(
                                "Öffne eine .raptor-proj-Datei oder speichere deinen ersten Scan.",
                                "Open a .raptor-proj file or save your first scan.",
                            ));
                        } else if ui.button(p.text("Suche löschen", "Clear search")).clicked() {
                            self.query.clear();
                        }
                    });
                }
                egui::ScrollArea::vertical()
                    .id_salt("home.cards")
                    .show(ui, |ui| {
                        let gap = 16.;
                        ui.spacing_mut().item_spacing = Vec2::splat(gap);
                        let cols =
                            ((ui.available_width() + gap) / 292.).floor().clamp(1., 6.) as usize;
                        let w = ((ui.available_width() + gap) / cols as f32 - gap).floor();
                        for row in results.chunks(cols) {
                            ui.horizontal(|ui| {
                                for card in row {
                                    let current = self.current.as_ref() == Some(&card.file.path);
                                    if card.draw(ui, w, p, idle, current) {
                                        intent = Some(if current { Intent::Back } else { Intent::Open(card.file.path.clone()) });
                                    }
                                }
                            });
                        }
                    });
            });
        intent
    }
}

impl Card {
    fn title(&self) -> std::borrow::Cow<'_, str> {
        self.file
            .path
            .file_stem()
            .unwrap_or_default()
            .to_string_lossy()
    }
    fn draw(&self, ui: &mut Ui, w: f32, p: &Preferences, idle: bool, current: bool) -> bool {
        let h = w * 0.51;
        let (_, rect) = ui.allocate_space(vec2(w, h + 68.));
        let response = ui.interact(
            rect,
            ui.make_persistent_id(&self.file.path),
            if idle { Sense::click() } else { Sense::hover() },
        );
        let focus = idle && (response.hovered() || response.has_focus());
        let paint = ui.painter();
        paint.rect_filled(rect, 9., if focus { SURFACE_HOVER } else { CARD_BG });
        let top = Rect::from_min_size(rect.min, vec2(w, h));
        paint.rect_filled(
            top.shrink(1.),
            egui::CornerRadius {
                nw: 8,
                ne: 8,
                sw: 0,
                se: 0,
            },
            WELL_BG,
        );
        let center = top.center();
        let font = FontId::proportional(12.);
        if let Some((image, count, mesh)) = &self.preview {
            let size = vec2(h * 1.8, h);
            paint.image(
                image.id(),
                Rect::from_center_size(center, size),
                Rect::from_min_max(Pos2::ZERO, Pos2::new(1., 1.)),
                Color32::WHITE,
            );
            let label = if *mesh {
                p.text("Netzpunkte", "vertices")
            } else {
                p.text("Punkte", "points")
            };
            let text = format!("{} {}", format_count(*count), label);
            let galley = paint.layout_no_wrap(text, font.clone(), TEXT_SECONDARY);
            let pos = top.left_bottom() + vec2(16., -27.);
            paint.rect_filled(
                Rect::from_min_size(pos, galley.size()).expand2(vec2(6., 3.)),
                4.,
                SURFACE_BG,
            );
            paint.galley(pos, galley, TEXT_SECONDARY);
        } else {
            paint.text(
                center,
                Align2::CENTER_CENTER,
                p.text("Keine Vorschau verfügbar", "No preview available"),
                font.clone(),
                TEXT_MUTED,
            );
        }
        if current {
            let badge = paint.layout_no_wrap(p.text("Geöffnet", "Open now").into(), font.clone(), ACCENT_CYAN);
            let at = top.left_top() + vec2(16., 12.);
            paint.rect_filled(Rect::from_min_size(at, badge.size()).expand2(vec2(6., 3.)), 4., SURFACE_BG);
            paint.galley(at, badge, ACCENT_CYAN);
        }
        let pos = top.left_bottom() + vec2(15., 10.);
        let title = paint.layout_no_wrap(
            self.title().into_owned(),
            FontId::proportional(16.),
            TEXT_PRIMARY,
        );
        let max = w - 56.;
        let clipped = title.size().x > max;
        paint
            .with_clip_rect(Rect::from_min_size(pos, vec2(max, 24.)))
            .galley(pos, title, TEXT_PRIMARY);
        if clipped {
            paint.text(
                pos + vec2(max, 0.),
                Align2::LEFT_TOP,
                "…",
                FontId::proportional(16.),
                TEXT_PRIMARY,
            );
        }
        let secs = self.file.modified.elapsed().unwrap_or_default().as_secs();
        let modified = match secs {
            0..60 => p.text("Gerade eben", "Just now").to_owned(),
            60..3600 => format!(
                "{}{}{}",
                p.text("vor ", ""),
                secs / 60,
                p.text(" Min.", " min ago")
            ),
            3600..86400 => format!(
                "{}{}{}",
                p.text("vor ", ""),
                secs / 3600,
                p.text(" Std.", " h ago")
            ),
            86400..172800 => p.text("vor einem Tag", "1 day ago").to_owned(),
            _ => format!(
                "{}{}{}",
                p.text("vor ", ""),
                secs / 86400,
                p.text(" Tagen", " days ago")
            ),
        };
        paint.text(
            pos + vec2(0., 26.),
            Align2::LEFT_TOP,
            format!("{modified}    ·    {}", project_size_label(self.file.bytes)),
            font,
            TEXT_SECONDARY,
        );
        paint_icon(
            paint,
            Rect::from_center_size(rect.right_bottom() - vec2(21., 34.), Vec2::splat(15.)),
            Icon::ChevronRight,
            if focus { ACCENT_CYAN } else { TEXT_MUTED },
        );
        paint.rect_stroke(
            rect,
            9.,
            Stroke::new(1., if focus { ACCENT_CYAN } else { BORDER_SUBTLE }),
            StrokeKind::Inside,
        );
        idle && response
            .on_hover_cursor(egui::CursorIcon::PointingHand)
            .on_hover_text(self.file.path.display().to_string())
            .clicked()
    }
}