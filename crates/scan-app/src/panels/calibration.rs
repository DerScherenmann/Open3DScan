//! Guided CBR1 Calibration & Factory Health Check Wizard window for `scan-app`.
//!
//! Strictly read-only with respect to scanner SPI flash: saves verified custom calibrations
//! locally under `~/.config/open3dscan/calibrations/` and lets the user toggle instantly between
//! `Factory (Flash)` and `Custom (CBR1)`.

mod finish;
#[cfg(test)]
mod layout_tests;
mod qr;
mod table;
use std::path::PathBuf;
use std::time::Duration;

use egui::{
    Color32, ColorImage, CornerRadius, Pos2, ProgressBar, Rect, RichText, Stroke, TextureHandle,
    TextureOptions, Vec2,
};
use scan_api::{CaptureCmd, ScanSessionState, UiCommand};
use scan_backend::calibration_worker::{
    CalibrationWorker, CalibrationWorkerCmd, CalibrationWizardSnapshot, GUIDED_POSES,
};
use scan_cal::board::CalibrationBoard;
use scan_cal::cal_store::default_cbr1_qr_path;
use scan_slam::Pose3;

use crate::theme::{
    ACCENT_CYAN, BORDER_CRISP, STATUS_GREEN, STATUS_RED, STATUS_YELLOW, TEXT_MUTED, TEXT_SECONDARY,
    WELL_BG,
};
use crate::ui_kit::{
    card, primary_button, secondary_button, section_title, status_pill,
};
use crate::viewport::{
    ViewportWidget,
    guidance::{GuidanceMarker, GuidanceScene, GuidanceTargetMesh, GuidanceWaypoint},
};

pub struct CalibrationWizard {
    pub open: bool,
    qr_text: String,
    qr_editor_open: bool,
    qr_reader: qr::QrReader,
    parsed_board: Option<CalibrationBoard>,
    qr_error: Option<String>,
    worker: Option<CalibrationWorker>,
    preview_tex: Option<TextureHandle>,
    preview_rot_quarters: u8,
    preview_flip_h: bool,
    refine_stereo: bool,
    retake_slot: Option<usize>,
    review_base: Option<PathBuf>,
    review_extras: Vec<(usize, PathBuf)>,
    target: Option<scan_api::ScannerId>,
}

impl Default for CalibrationWizard {
    fn default() -> Self {
        let qr_text = load_initial_qr_text();
        let (parsed_board, qr_error) = if qr_text.trim().is_empty() {
            (None, None)
        } else {
            match CalibrationBoard::from_qr_payload(qr_text.trim()) {
                Ok(b) => (Some(b), None),
                Err(e) => (None, Some(e)),
            }
        };
        Self {
            open: false,
            qr_text,
            qr_editor_open: parsed_board.is_none(),
            qr_reader: qr::QrReader::default(),
            parsed_board,
            qr_error,
            worker: None,
            preview_tex: None,
            preview_rot_quarters: 3,
            preview_flip_h: true,
            refine_stereo: false,
            retake_slot: None,
            review_base: None,
            review_extras: Vec::new(),
            target:None,
        }
    }
}

fn load_initial_qr_text() -> String {
    let mut candidates = Vec::new();
    if let Some(p) = default_cbr1_qr_path() {
        candidates.push(p);
    }
    candidates.push(PathBuf::from("captures/calib/cbr1_qr.txt"));
    for path in candidates {
        if let Ok(raw) = std::fs::read_to_string(&path) {
            let trimmed = raw.trim();
            if !trimmed.is_empty() {
                return trimmed.to_string();
            }
        }
    }
    String::new()
}

fn save_qr_text_to_config(payload: &str) -> std::io::Result<()> {
    let path = default_cbr1_qr_path().ok_or_else(|| std::io::Error::other("No QR config path"))?;
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)?;
    }
    std::fs::write(path, payload.trim())
}

impl CalibrationWizard {
    pub fn begin(&mut self, s: &scan_api::AppStateSnapshot) {
        self.retake_slot = None;
        self.review_base = None;
        self.review_extras.clear();
        if crate::calibration_library::can_open(s) {
            self.target = s.device.active_scanner_id.clone();
            self.open = true;
        }
    }

    pub fn close(&mut self) {
        self.qr_reader = qr::QrReader::default();
        if let Some(mut w) = self.worker.take() {
            w.stop();
        }
        self.open = false;
    }

    /// Render CBR1 Calibration controls inline inside the unified main window's left sidebar.
    pub fn show_inline(
        &mut self,
        ui: &mut egui::Ui,
        state: &scan_api::AppStateSnapshot,
        commands: &mut Vec<UiCommand>,
        de: bool,
    ) {
        let tr = |de_text: &'static str, en_text: &'static str| if de { de_text } else { en_text };
        if self.open
            && (self.target != state.device.active_scanner_id
                || !crate::calibration_library::can_open(state))
        {
            self.open = false;
        }
        if !self.open {
            self.close();
            return;
        }

        let mut open = self.open;
        let is_idle = !matches!(
            state.device.session_state,
            ScanSessionState::Scanning | ScanSessionState::Paused
        );

        let snap: Option<CalibrationWizardSnapshot> = self.worker.as_ref().map(|w| w.snapshot());
        if self.worker.is_some() {
            ui.ctx().request_repaint_after(Duration::from_millis(33));
        }

        // Progress indicator strip
        let phase = match snap.as_ref() {
            Some(s) if s.solve_report.is_some() => 3,
            Some(s) if s.capture_complete || s.solving => 2,
            Some(_) => 1,
            None => 0,
        };
        ui.horizontal_wrapped(|ui| {
            for (i, label) in [
                tr("Prüfplatte", "Board"),
                tr("Positionen", "Poses"),
                tr("Berechnung", "Solve"),
                tr("Ergebnis", "Result"),
            ]
            .iter()
            .enumerate()
            {
                let color = if phase == i { ACCENT_CYAN } else { TEXT_SECONDARY };
                ui.colored_label(color, format!("{} · {label}", i + 1));
            }
        });
        ui.separator();

        egui::ScrollArea::vertical()
            .id_salt("calibration.inline.scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                if let Some(s) = &snap && s.capture_complete {
                    if !open { return; }
                    match finish::show(ui, s, &mut self.refine_stereo, &mut self.retake_slot, de) {
                        Some(finish::Action::Supplement(position, direction)) if is_idle && !s.solving
                            && self.retake_slot.is_none() && s.supplemental_direction.is_none()
                            && s.spatial.iter().any(|v| v.position == position && v.direction().is_some()) => {
                            if let (Some(board), Some(id), Some(dir)) = (&self.parsed_board, &self.target, &s.raw_directory) {
                                if self.review_base.as_ref() != Some(dir) { self.review_extras.clear(); }
                                self.review_base = Some(dir.clone());
                                if let Some(mut old) = self.worker.take() { old.stop(); }
                                self.worker = Some(CalibrationWorker::capture_supplemental(
                                    board.clone(), id.clone(), position, direction,
                                ).expect("validated supplemental target"));
                            }
                        }
                        Some(finish::Action::ReviewExtras) if s.supplemental_direction.is_some() && s.last_error.is_none() => {
                            if let (Some(board), Some(id), Some(base), Some(dir)) = (&self.parsed_board, &self.target, &self.review_base, &s.raw_directory) {
                                if let Some(mut old) = self.worker.take() { old.stop(); }
                                self.review_extras.push((s.active_slot + 1, dir.clone()));
                                self.worker = Some(CalibrationWorker::review_with_extras(
                                    board.clone(), id.clone(), base.clone(), self.review_extras.clone(),
                                ));
                            }
                        }
                        Some(finish::Action::Close) => open = false,
                        Some(finish::Action::Retake(slot)) if is_idle => {
                            if let (Some(board),Some(id),Some(dir)) = (&self.parsed_board,&self.target,&s.raw_directory) {
                                if let Some(mut old) = self.worker.take() { old.stop(); }
                                self.retake_slot = None;
                                let w = CalibrationWorker::retake(board.clone(),id.clone(),dir.clone(),slot);
                                w.send(CalibrationWorkerCmd::SetRefineStereo(self.refine_stereo));
                                self.worker = Some(w);
                            }
                        }
                        Some(finish::Action::Activate) => {
                            if let Some(w)=&self.worker {w.send(CalibrationWorkerCmd::SaveAndActivateOverride);}
                        }
                        Some(finish::Action::Solve) if ready_to_solve(s) => {
                            self.retake_slot = None;
                            if let Some(w)=&self.worker {w.send(CalibrationWorkerCmd::Solve {refine_stereo:self.refine_stereo});}
                        }
                        _ => {}
                    }
                    return;
                }
                // Header: Board QR & Safety Notice
                ui.horizontal_wrapped(|ui| {
                    if let Some(ref b) = self.parsed_board {
                        status_pill(
                            ui,
                            &format!("{} {} · 38 CMM", tr("Platte", "Board"), b.serial),
                            STATUS_GREEN,
                        );
                    } else {
                        status_pill(ui, tr("CBR1-QR erforderlich", "CBR1 QR required"), STATUS_YELLOW);
                    }
                    if ui
                        .add_enabled(self.worker.is_none() && !self.qr_reader.busy() && !self.qr_reader.awaiting_decision(), egui::Button::new(if self.qr_editor_open { tr("QR ausblenden", "Hide QR") } else { tr("QR bearbeiten", "Edit QR") }).small())
                        .clicked()
                    {
                        self.qr_editor_open = !self.qr_editor_open;
                    }
                    ui.vertical(|ui| {
                        ui.label(
                            RichText::new(
                                tr("Flash nur lesen · Kalibrierung lokal speichern", "Flash read-only · Save calibration locally"),
                            )
                            .size(10.5)
                            .color(TEXT_MUTED),
                        );
                    });
                });

                if self.qr_editor_open && self.worker.is_none() {
                    ui.add_space(4.0);
                    card(ui, |ui| {
                        let accepted = self.qr_reader.show(
                            ui, de, is_idle && open, self.target.as_ref().expect("bound wizard"),
                        );
                        let changed = accepted.is_some();
                        if let Some(payload) = accepted {
                            self.qr_text = payload;
                        }
                        ui.label(
                            RichText::new(tr("CBR1-QR-Daten (81 Werte) von der Rückseite der Glasplatte einfügen:", "Paste the 81-token CBR1 QR payload from the back of your glass plate:"))
                                .size(11.0)
                                .color(TEXT_SECONDARY),
                        );
                        let resp = ui.add_enabled(
                            !self.qr_reader.busy() && !self.qr_reader.awaiting_decision(),
                            egui::TextEdit::multiline(&mut self.qr_text)
                                .desired_rows(2)
                                .desired_width(f32::INFINITY)
                                .font(egui::TextStyle::Monospace),
                        );
                        if changed || resp.changed() {
                            match CalibrationBoard::from_qr_payload(self.qr_text.trim()) {
                                Ok(b) => {
                                    self.parsed_board = Some(b);
                                    self.qr_error = save_qr_text_to_config(&self.qr_text).err().map(|e| {
                                        format!("{}: {e}", tr("QR nur für diese Sitzung", "QR for this session only"))
                                    });
                                }
                                Err(e) => {
                                    self.parsed_board = None;
                                    self.qr_error = Some(e);
                                }
                            }
                        }
                        if let Some(ref err) = self.qr_error {
                            ui.label(RichText::new(err).size(10.5).color(STATUS_RED));
                        }
                    });
                }

                ui.add_space(6.0);

                ui.small(format!("{} · {}",state.device.product_name,self.target.as_ref().unwrap()));
                // Connection / Session Control Strip
                ui.horizontal_wrapped(|ui| {
                    if self.worker.is_none() {
                        let can_start = open && self.parsed_board.is_some() && is_idle
                            && !self.qr_reader.busy() && !self.qr_reader.awaiting_decision();
                        if ui.add_enabled(can_start,egui::Button::new(tr("Neue Kalibrierung · Laser starten", "New calibration · Start laser"))).clicked() {
                            if let Some(ref board) = self.parsed_board {
                                let worker = CalibrationWorker::start(board.clone(),self.target.clone().expect("bound wizard"));
                                worker.send(CalibrationWorkerCmd::SetRefineStereo(self.refine_stereo));
                                self.worker = Some(worker);
                            }
                        }
                        if ui.add_enabled(can_start,egui::Button::new(tr("Letzten RAW-Satz prüfen", "Review last RAW set"))).clicked()
                            && let (Some(board),Some(id))=(&self.parsed_board,&self.target) {
                            self.review_extras.clear();
                            self.worker=Some(CalibrationWorker::review_latest(board.clone(),id.clone()));
                        }
                        if !is_idle {
                            ui.label(
                                RichText::new(tr("Scanner zuerst im Scanmodus stoppen.", "Disarm scanner in Scan mode first."))
                                    .size(11.0)
                                    .color(STATUS_YELLOW),
                            );
                        }
                    } else {
                        let stop_label = if snap.as_ref().is_some_and(|s|s.review_only) { tr("Zurück", "Back") } else { tr("Kamera stoppen", "Stop camera") };
                        if ui.button(stop_label).clicked() {
                            if let Some(mut w) = self.worker.take() {
                                w.stop();
                            }
                        }
                        if let Some(ref s) = snap {
                            ui.label(RichText::new(&s.status_message).size(11.5).color(TEXT_SECONDARY));
                        }
                    }
                });

                if let Some(s) = &snap && let Some(dir) = &s.raw_directory {
                    let count = s.captured_slots.iter().flatten().count();
                    ui.small(format!("RAW · {count}/{} · {}", s.captured_slots.len(), dir.display()));
                } else {
                    ui.small(tr("RAW: Beide IR-Originale werden lokal gespeichert. Reset behält die Dateien.",
                        "RAW: Both IR originals are saved locally. Reset keeps the files."));
                }
                if let Some(ref s) = snap
                    && let Some(ref err) = s.last_error
                {
                    ui.add_space(4.0);
                    ui.label(RichText::new(format!("{}: {err}",tr("Fehler","Error"))).size(11.0).color(STATUS_RED));
                }

                ui.add_space(6.0);
                ui.separator();
                ui.add_space(6.0);

                if let Some(s) = &snap {
                    if s.review_only { return; }
                    if let Some(direction) = s.supplemental_direction {
                        let spec = active_target(s);
                        ui.strong(format!("{} · Pos. {} · {} {direction} · {:.0}–{:.0} mm",
                            tr("Automatische Zusatzaufnahme", "Automatic supplemental view"), s.active_slot + 1,
                            tr("Neigung", "Tilt"), spec.dist_min_mm, spec.dist_max_mm));
                        ui.small(burst_label(s,de));
                        self.capture_controls(ui, s, de);
                        return;
                    }
                }
                if let Some(s) = &snap { self.capture_controls(ui, s, de); }
                self.checklist(ui, snap.as_ref(), de);
            });

        if !open {
            self.close();
        }
        self.open = open;

        // A queued Save is not a successful write. Refresh after closing the worker only.
        if !open && state.device.active_scanner_id == self.target {
            commands.push(UiCommand::Capture(CaptureCmd::RefreshDevice));
        }
    }

    /// Render the 3D CBR1 board, dots, 9 guided pose slots, and 6-DoF rotated Target & Live Scanner Models.
    pub fn render_viewport(
        &mut self,
        viewport: &mut ViewportWidget,
        ui: &mut egui::Ui,
        render_state: Option<&egui_wgpu::RenderState>,
    ) {
        let snap = self.worker.as_ref().map(CalibrationWorker::snapshot);
        self.render_snapshot(viewport, ui, render_state, snap);
    }

    fn render_snapshot(
        &mut self,
        viewport: &mut ViewportWidget,
        ui: &mut egui::Ui,
        render_state: Option<&egui_wgpu::RenderState>,
        snap: Option<CalibrationWizardSnapshot>,
    ) {
        let active_slot = snap
            .as_ref()
            .map_or(0, |s| s.active_slot.min(GUIDED_POSES.len() - 1));
        let markers = table::markers(
            self.parsed_board.as_ref(),
            snap.as_ref().and_then(|s| s.preview.as_ref()),
        );

        let pose_for_slot = |slot_idx: usize| -> Pose3 {
            let spec = if let Some(s) = &snap
                && slot_idx == active_slot
            {
                active_target(s)
            } else {
                GUIDED_POSES[slot_idx]
            };
            let dist = 0.5 * (spec.dist_min_mm + spec.dist_max_mm);
            let (tx_deg, ty_deg) = match spec.target_tilt_axis {
                Some((0, sign, min_d, max_d)) => (sign * 0.5 * (min_d + max_d), 0.0),
                Some((1, sign, min_d, max_d)) => (0.0, sign * 0.5 * (min_d + max_d)),
                _ => (0.0, 0.0),
            };
            table::target(dist, tx_deg, ty_deg)
        };

        let waypoints: Vec<GuidanceWaypoint> = GUIDED_POSES
            .iter()
            .enumerate()
            .map(|(idx, _)| {
                let p = pose_for_slot(idx);
                let done = snap
                    .as_ref()
                    .is_some_and(|s| s.captured_slots[idx].is_some());
                GuidanceWaypoint {
                    id: (idx + 1) as u32,
                    pos_mm: [p.t[0] as f32, p.t[1] as f32, p.t[2] as f32],
                    done,
                    active: idx == active_slot,
                }
            })
            .collect();

        let target_scanner = Some(pose_for_slot(active_slot));
        let live_scanner = snap
            .as_ref()
            .filter(|s| s.live_locked)
            .and_then(|s| s.scanner_in_board.as_ref())
            .map(table::live);

        let live = snap
            .as_ref()
            .filter(|s| !s.capture_complete && !s.review_only);
        let banner = live.is_none().then_some("XY · +Y / UP · +X → · +Z ↑");
        let scene = GuidanceScene {
            target_mesh: GuidanceTargetMesh::Cbr1Board,
            markers,
            waypoints,
            target_scanner,
            live_scanner,
            laser_hits_3d: &[],
            banner_text: banner,
        };
        if let Some(s) = live {
            let board = self.live_layout(ui, s, viewport.german);
            let mut view = ui.new_child(egui::UiBuilder::new().max_rect(board));
            view.shrink_clip_rect(board);
            viewport.ui_guidance(&mut view, render_state, &scene);
        } else {
            viewport.ui_guidance(ui, render_state, &scene);
        }
    }

    // Reserve real space for the instruments so neither steals orbit/zoom from the board.
    fn live_layout(&mut self, ui: &mut egui::Ui, s: &CalibrationWizardSnapshot, de: bool) -> Rect {
        let area = ui.available_rect_before_wrap();
        let panel_width = (area.width() * 0.30)
            .clamp(174., 340.)
            .min(area.width() * 0.45);
        let mut board = area;
        board.max.y -= 154.;
        board.max.x -= panel_width + 6.;
        let preview = Rect::from_min_max(
            Pos2::new(board.right() + 6., area.top()),
            Pos2::new(area.right(), board.bottom()),
        );
        let bottom = Rect::from_min_max(Pos2::new(area.left(), board.bottom() + 4.), area.max);
        let hud = Rect::from_center_size(
            bottom.center(),
            Vec2::new(bottom.width().min(650.), bottom.height()),
        );
        let mut camera = ui.new_child(egui::UiBuilder::new().max_rect(preview));
        camera.shrink_clip_rect(preview);
        self.preview(&mut camera, s, de);
        let mut instruments = ui.new_child(egui::UiBuilder::new().max_rect(hud));
        instruments.shrink_clip_rect(hud);
        self.level(&mut instruments, s, de);
        board
    }

    fn preview(&mut self, ui: &mut egui::Ui, s: &CalibrationWizardSnapshot, de: bool) {
        ui.horizontal_wrapped(|ui| {
            if ui
                .small_button(format!("↻ {}°", u16::from(self.preview_rot_quarters) * 90))
                .on_hover_text(if de {
                    "90° im Uhrzeigersinn drehen"
                } else {
                    "Rotate 90° clockwise"
                })
                .clicked()
            {
                self.preview_rot_quarters = (self.preview_rot_quarters + 1) % 4;
            }
            ui.toggle_value(
                &mut self.preview_flip_h,
                if de { "Spiegeln" } else { "Mirror" },
            )
            .on_hover_text(if de {
                "IR1 horizontal spiegeln"
            } else {
                "Mirror IR1 horizontally"
            });
        });
        let avail_w = ui.available_width();
        let view_h = ui.available_height().max(1.);
        let (outer_rect, _) =
            ui.allocate_exact_size(Vec2::new(avail_w, view_h), egui::Sense::hover());
        let painter = ui.painter_at(outer_rect);
        painter.rect_filled(outer_rect, CornerRadius::same(4), WELL_BG);
        painter.rect_stroke(
            outer_rect,
            CornerRadius::same(4),
            Stroke::new(1.0, BORDER_CRISP),
            egui::StrokeKind::Inside,
        );

        if let Some(ref prev) = s.preview
            && prev.width > 0
            && prev.height > 0
            && prev.gray8.len() == (prev.width * prev.height) as usize
        {
            let (out_w, out_h, rgba) = transform_gray_preview(
                &prev.gray8,
                prev.width as usize,
                prev.height as usize,
                self.preview_rot_quarters,
                self.preview_flip_h,
            );
            let img = ColorImage::from_rgba_unmultiplied([out_w, out_h], &rgba);
            match &mut self.preview_tex {
                Some(tex) => tex.set(img, TextureOptions::LINEAR),
                None => {
                    self.preview_tex = Some(ui.ctx().load_texture(
                        "cbr1_calib_preview",
                        img,
                        TextureOptions::LINEAR,
                    ));
                }
            }
            // Fit transformed image cleanly inside `outer_rect` preserving exact aspect ratio.
            let img_aspect = out_w as f32 / out_h.max(1) as f32;
            let box_aspect = outer_rect.width() / outer_rect.height().max(1.0);
            let draw_size = if img_aspect > box_aspect {
                Vec2::new(outer_rect.width(), outer_rect.width() / img_aspect)
            } else {
                Vec2::new(outer_rect.height() * img_aspect, outer_rect.height())
            };
            let rect = Rect::from_center_size(outer_rect.center(), draw_size);

            if let Some(ref tex) = self.preview_tex {
                painter.image(
                    tex.id(),
                    rect,
                    Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)),
                    Color32::WHITE,
                );
            }

            let map_norm = |uv: [f32; 2]| -> Pos2 {
                let [tx, ty] =
                    transform_norm_uv(uv, self.preview_rot_quarters, self.preview_flip_h);
                Pos2::new(
                    rect.min.x + tx * rect.width(),
                    rect.min.y + ty * rect.height(),
                )
            };

            // Draw 4 large 10 mm orientation fiducials (Cyan diamonds)
            if let Some(big) = prev.large_fiducials_norm {
                for uv in big {
                    let c = map_norm(uv);
                    let r = 7.0;
                    let pts = vec![
                        Pos2::new(c.x, c.y - r),
                        Pos2::new(c.x + r, c.y),
                        Pos2::new(c.x, c.y + r),
                        Pos2::new(c.x - r, c.y),
                    ];
                    painter.add(egui::Shape::closed_line(pts, Stroke::new(1.8, ACCENT_CYAN)));
                }
            }

            // Draw stereo-matched CMM small dots (Green = clean, Orange = clipped/saturated)
            for dot in &prev.stereo_dots_norm {
                let c = map_norm([dot[0], dot[1]]);
                let color = if dot[2] > 0.5 {
                    STATUS_YELLOW
                } else {
                    STATUS_GREEN
                };
                painter.circle_stroke(c, 4.0, Stroke::new(1.6, color));
            }
        } else {
            painter.text(
                outer_rect.center(),
                egui::Align2::CENTER_CENTER,
                if de {
                    "IR1 · Warte auf Bild"
                } else {
                    "IR1 · Waiting for image"
                },
                egui::FontId::proportional(12.0),
                TEXT_MUTED,
            );
        }
    }

    fn level(&self, ui: &mut egui::Ui, s: &CalibrationWizardSnapshot, de: bool) {
        card(ui, |ui| {
            ui.horizontal(|ui| {
                let bull_size = Vec2::splat(120.0);
                let (brect, _) = ui.allocate_exact_size(bull_size, egui::Sense::hover());
                let bp = ui.painter_at(brect);
                let bc = brect.center();
                let br = brect.width() * 0.44;
                bp.circle_filled(bc, br, WELL_BG);
                bp.circle_stroke(bc, br, Stroke::new(1.0, BORDER_CRISP));
                bp.line_segment(
                    [Pos2::new(bc.x - br, bc.y), Pos2::new(bc.x + br, bc.y)],
                    Stroke::new(0.7, BORDER_CRISP),
                );
                bp.line_segment(
                    [Pos2::new(bc.x, bc.y - br), Pos2::new(bc.x, bc.y + br)],
                    Stroke::new(0.7, BORDER_CRISP),
                );

                // Active target zone on the bullseye (center green ring for flat, cyan target ring for tilt!)
                // Transform both the target ring and live bubble by `preview_rot_quarters` + `preview_flip_h`
                // so the Wasserwaage always matches the rotated/mirrored live camera preview.
                let active_spec = &active_target(s);
                let (target_center, target_r, tilt_in_zone) =
                    if let Some((axis, sign, min_d, max_d)) = active_spec.target_tilt_axis {
                        let mid_d = 0.5 * (min_d + max_d);
                        let half_d = 0.5 * (max_d - min_d);
                        let raw_t = if axis == 0 {
                            [(sign * mid_d / 32.0) as f32, 0.0]
                        } else {
                            [0.0, (sign * mid_d / 32.0) as f32]
                        };
                        let [tx, ty] = transform_tilt_vec(
                            preview_axes(raw_t, s.preview_flip_x),
                            self.preview_rot_quarters,
                            self.preview_flip_h,
                        );
                        let tc = Pos2::new(bc.x + tx * br, bc.y + ty * br);
                        let tr = ((half_d / 32.0) as f32 * br).max(9.0);
                        bp.circle_filled(tc, tr, ACCENT_CYAN.linear_multiply(0.28));
                        bp.circle_stroke(tc, tr, Stroke::new(1.6, ACCENT_CYAN));
                        (
                            tc,
                            tr,
                            scan_backend::calibration_worker::tilt_matches(
                                active_spec,
                                s.live_tilt_xy_deg,
                            ),
                        )
                    } else {
                        let flat_r = br * (11.0 / 32.0);
                        bp.circle_filled(bc, flat_r, STATUS_GREEN.linear_multiply(0.18));
                        bp.circle_stroke(bc, flat_r, Stroke::new(1.5, STATUS_GREEN));
                        (bc, flat_r, s.live_tilt_deg <= 11.0)
                    };
                let _ = target_r;

                if s.live_locked {
                    let raw_xy = [
                        (s.live_tilt_xy_deg[0] as f32 / 32.0).clamp(-1.0, 1.0),
                        (s.live_tilt_xy_deg[1] as f32 / 32.0).clamp(-1.0, 1.0),
                    ];
                    let [nx, ny] = transform_tilt_vec(
                        preview_axes(raw_xy, s.preview_flip_x),
                        self.preview_rot_quarters,
                        self.preview_flip_h,
                    );
                    let dot_pos = Pos2::new(bc.x + nx * br, bc.y + ny * br);
                    // Guide line from current tilt dot -> target ring center
                    if !tilt_in_zone {
                        bp.line_segment(
                            [dot_pos, target_center],
                            Stroke::new(1.4, STATUS_YELLOW.linear_multiply(0.8)),
                        );
                    }
                    let col = if tilt_in_zone {
                        STATUS_GREEN
                    } else {
                        STATUS_YELLOW
                    };
                    bp.circle_filled(dot_pos, 5.5, col);
                    bp.circle_stroke(dot_pos, 5.5, Stroke::new(1.0, Color32::WHITE));
                }

                ui.add_space(6.0);

                // Right: Distance Ladder (5 Height Zones 160..440 mm) + Live Needle
                ui.vertical(|ui| {
                    let spec = active_spec;
                    let distance = if s.live_locked {
                        format!("{:.1} mm", s.live_distance_mm)
                    } else {
                        "— mm".into()
                    };
                    let in_range =
                        (spec.dist_min_mm..=spec.dist_max_mm).contains(&s.live_distance_mm);
                    let color = if !s.live_locked {
                        TEXT_MUTED
                    } else if in_range {
                        STATUS_GREEN
                    } else {
                        STATUS_YELLOW
                    };
                    ui.horizontal_wrapped(|ui| {
                        ui.label(RichText::new(distance).size(20.).strong().color(color));
                        ui.label(format!(
                            "{} {:.0}–{:.0} mm",
                            if de { "Ziel" } else { "Target" },
                            spec.dist_min_mm,
                            spec.dist_max_mm
                        ));
                    });
                    let bar_w = ui.available_width();
                    let (drect, _) =
                        ui.allocate_exact_size(Vec2::new(bar_w, 26.0), egui::Sense::hover());
                    let dp = ui.painter_at(drect);
                    dp.rect_filled(drect, CornerRadius::same(4), WELL_BG);
                    let z_lo = 155.0f32;
                    let z_hi = 440.0f32;
                    let map_z = |z: f64| -> f32 {
                        let t = ((z as f32 - z_lo) / (z_hi - z_lo)).clamp(0.0, 1.0);
                        drect.min.x + t * drect.width()
                    };
                    // Draw 5 flat height zone bands
                    for idx in 0..5 {
                        let sp = &GUIDED_POSES[idx];
                        let x0 = map_z(sp.dist_min_mm);
                        let x1 = map_z(sp.dist_max_mm);
                        let zrect = Rect::from_min_max(
                            Pos2::new(x0 + 1.0, drect.min.y + 2.0),
                            Pos2::new(x1 - 1.0, drect.max.y - 2.0),
                        );
                        let done = s.captured_slots[idx].is_some();
                        let fill = if done {
                            STATUS_GREEN.linear_multiply(0.55)
                        } else if s.active_slot == idx {
                            ACCENT_CYAN.linear_multiply(0.35)
                        } else {
                            Color32::from_gray(42)
                        };
                        dp.rect_filled(zrect, CornerRadius::same(3), fill);
                        dp.text(
                            zrect.center(),
                            egui::Align2::CENTER_CENTER,
                            if done {
                                "✓"
                            } else {
                                match idx {
                                    0 => "185",
                                    1 => "230",
                                    2 => "280",
                                    3 => "335",
                                    _ => "390",
                                }
                            },
                            egui::FontId::monospace(9.5),
                            Color32::WHITE,
                        );
                    }
                    // Live distance needle
                    if s.live_locked && s.live_distance_mm > 50.0 {
                        let nx = map_z(s.live_distance_mm);
                        dp.line_segment(
                            [Pos2::new(nx, drect.min.y), Pos2::new(nx, drect.max.y)],
                            Stroke::new(2.5, Color32::WHITE),
                        );
                    }
                    dp.rect_stroke(
                        drect,
                        CornerRadius::same(4),
                        Stroke::new(1.0, BORDER_CRISP),
                        egui::StrokeKind::Inside,
                    );

                    let slot = s.supplemental_direction.map_or(s.active_slot, |d| d - 1);
                    let direction = tilt_direction(
                        slot,
                        self.preview_rot_quarters,
                        self.preview_flip_h,
                        s.preview_flip_x,
                        de,
                    );
                    let angle = match spec.target_tilt_axis {
                        Some((axis, sign, lo, hi)) => {
                            (s.live_tilt_xy_deg[axis] * sign, format!("{lo:.0}–{hi:.0}°"))
                        }
                        None => (
                            s.live_tilt_deg,
                            format!("≤ {:.0}°", spec.max_flat_tilt_deg.unwrap_or(11.)),
                        ),
                    };
                    let actual = if s.live_locked {
                        format!("{:.1}° / ", angle.0)
                    } else {
                        String::new()
                    };
                    ui.label(format!(
                        "{}. {} {direction} · {actual}{}",
                        s.active_slot + 1,
                        if de { "Kugel" } else { "Bubble" },
                        angle.1
                    ));
                    let burst = s.capturing_burst && s.supplemental_direction.is_none();
                    let progress = if burst {
                        s.burst_count as f32 / 16.
                    } else {
                        s.stability_progress
                    };
                    let text = if burst || s.supplemental_direction.is_some() {
                        burst_label(s, de)
                    } else if !s.live_locked {
                        if de {
                            "Platte zentrieren"
                        } else {
                            "Center board"
                        }
                        .into()
                    } else if de {
                        "Ruhig halten".into()
                    } else {
                        "Hold steady".into()
                    };
                    ui.add(ProgressBar::new(progress).text(text).fill(STATUS_GREEN));
                });
            });
        });
    }

    fn capture_controls(&mut self, ui: &mut egui::Ui, s: &CalibrationWizardSnapshot, de: bool) {
        let tr = |a: &'static str, b: &'static str| if de { a } else { b };
        card(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.colored_label(
                    if s.live_locked {
                        STATUS_GREEN
                    } else {
                        TEXT_MUTED
                    },
                    format!("Stereo: {}/38", s.live_stereo_dots),
                );
                if s.live_locked {
                    ui.small(format!(
                        "CMM {:.3} mm · {:.1}°",
                        s.live_cmm_rms_mm, s.live_tilt_deg
                    ));
                }
            });
            if !s.target_hint.is_empty() {
                ui.add(egui::Label::new(localized_hint(&s.target_hint, de)).wrap());
            }
            ui.small(tr("Belichtung fix (µs)", "Fixed exposure (µs)"));
            let mut exp = s.exposure_us;
            ui.horizontal_wrapped(|ui| {
                for (lbl, preset_us) in [("1800", 1800u32), ("2700", 2700u32), ("4000", 4000u32)] {
                    let sel = exp.abs_diff(preset_us) <= 100;
                    if ui
                        .selectable_label(sel, RichText::new(lbl).monospace().size(10.5))
                        .clicked()
                    {
                        if let Some(ref w) = self.worker {
                            w.send(CalibrationWorkerCmd::SetExposureUs(preset_us));
                        }
                    }
                }
            });
            ui.scope(|ui| {
                ui.spacing_mut().slider_width = (ui.available_width() - 86.).max(60.);
                if ui
                    .add(
                        egui::Slider::new(&mut exp, 400..=7500)
                            .suffix(" µs")
                            .logarithmic(true),
                    )
                    .changed()
                {
                    if let Some(ref w) = self.worker {
                        w.send(CalibrationWorkerCmd::SetExposureUs(exp));
                    }
                }
            });

            ui.add_space(4.0);
            ui.vertical(|ui| {
                ui.colored_label(
                    if s.live_clipped_pct > 10. {
                        STATUS_YELLOW
                    } else {
                        TEXT_SECONDARY
                    },
                    format!(
                        "{}: {:.1} %",
                        tr("Überstrahlte Punkte", "Clipped dots"),
                        s.live_clipped_pct
                    ),
                );
                if s.supplemental_direction.is_some() {
                    return;
                }
                let mut auto_cap = s.auto_capture;
                if ui
                    .checkbox(&mut auto_cap, tr("Automatisch auslösen", "Auto capture"))
                    .changed()
                {
                    if let Some(ref w) = self.worker {
                        w.send(CalibrationWorkerCmd::SetAutoCapture(auto_cap));
                    }
                }
            });

            ui.add_space(4.0);
            ui.vertical(|ui| {
                if s.supplemental_direction.is_some() {
                    return;
                }
                let busy = s.capturing_burst || s.solving;
                if primary_button(
                    ui,
                    tr("Jetzt aufnehmen", "Capture pose now"),
                    s.live_locked && !busy,
                )
                .clicked()
                {
                    if let Some(ref w) = self.worker {
                        w.send(CalibrationWorkerCmd::CaptureActiveSlotNow);
                    }
                }
                if secondary_button(
                    ui,
                    tr("Schnellprüfung", "Quick health check"),
                    s.live_locked && !busy,
                )
                .clicked()
                {
                    if let Some(ref w) = self.worker {
                        w.send(CalibrationWorkerCmd::RunQuickHealthCheck);
                    }
                }
            });
        });
    }

    fn checklist(&mut self, ui: &mut egui::Ui, snap: Option<&CalibrationWizardSnapshot>, de: bool) {
        let count = snap.map_or(0, |s| s.captured_slots.iter().flatten().count());
        let busy = snap.is_some_and(|s| s.capturing_burst || s.solving);
        let done = snap.is_some_and(|s| s.capture_complete);
        let tr = |a: &'static str, b: &'static str| if de { a } else { b };
        section_title(ui, &format!("{} · {count}/9", tr("Positionen", "Poses")));
        ui.small(tr(
            "5 Abstände, 4 Neigungen. Automatische Prüfung nach 9/9.",
            "5 distances, 4 tilts. Automatic review at 9/9.",
        ));
        card(ui, |ui| {
            for spec in &GUIDED_POSES {
                let i = spec.index;
                let summary = snap.and_then(|s| s.captured_slots[i].as_ref());
                let active = snap.is_some_and(|s| !done && s.active_slot == i);
                let target = if spec.target_tilt_axis.is_some() {
                    let dir = tilt_direction(
                        i,
                        self.preview_rot_quarters,
                        self.preview_flip_h,
                        snap.is_none_or(|s| s.preview_flip_x),
                        de,
                    );
                    format!("{} {dir}", tr("Kugel", "Bubble"))
                } else {
                    format!(
                        "{} · {} mm",
                        tr("Flach", "Flat"),
                        [185, 230, 280, 335, 390][i]
                    )
                };
                let (icon, color) = if summary.is_some() {
                    ("✓", STATUS_GREEN)
                } else if active {
                    ("▶", ACCENT_CYAN)
                } else {
                    ("○", TEXT_MUTED)
                };
                ui.horizontal_wrapped(|ui| {
                    if done || busy {
                        ui.disable();
                    }
                    let label = RichText::new(format!("{icon} {}. {target}", i + 1))
                        .size(12.)
                        .color(color);
                    if ui.selectable_label(active, label).clicked()
                        && let Some(w) = &self.worker
                    {
                        w.send(CalibrationWorkerCmd::SelectSlot(i));
                    }
                    if summary.is_some()
                        && ui
                            .small_button("×")
                            .on_hover_text(tr("Position löschen", "Clear pose"))
                            .clicked()
                        && let Some(w) = &self.worker
                    {
                        w.send(CalibrationWorkerCmd::ClearSlot(i));
                    }
                });
                if active
                    && let Some(s) = snap
                    && s.capturing_burst
                {
                    ui.colored_label(ACCENT_CYAN, burst_label(s, de));
                }
                if let Some(p) = summary {
                    ui.small(pose_stats(p));
                    ui.small(format!(
                        "n={} · {} {} · {} Laser",
                        p.frame_count,
                        p.dot_count,
                        tr("Punkte", "dots"),
                        p.laser_samples
                    ));
                }
            }
            ui.separator();
            if ui
                .checkbox(
                    &mut self.refine_stereo,
                    tr("Stereo IR1↔IR2 mitoptimieren", "Also refine stereo IR1↔IR2"),
                )
                .changed()
                && let Some(w) = &self.worker
            {
                w.send(CalibrationWorkerCmd::SetRefineStereo(self.refine_stereo));
            }
            ui.small(tr(
                "Aus: Werkstereo behalten, 7 Laserebenen kalibrieren.",
                "Off: keep factory stereo and calibrate 7 laser planes.",
            ));
            let can_solve = self.worker.is_some() && snap.is_some_and(ready_to_solve);
            if primary_button(
                ui,
                &format!("{} ({count}/9)", tr("Berechnen", "Solve")),
                can_solve,
            )
            .clicked()
                && let Some(w) = &self.worker
            {
                w.send(CalibrationWorkerCmd::Solve {
                    refine_stereo: self.refine_stereo,
                });
            }
            if secondary_button(
                ui,
                tr("Alle zurücksetzen", "Reset all"),
                count > 0 && !busy && !done,
            )
            .clicked()
                && let Some(w) = &self.worker
            {
                w.send(CalibrationWorkerCmd::ClearAllSlots);
            }
        });
         ui.scope(|ui| {
                // Section 2: Quick Health Check Result (if run)
                if let Some(s) = snap
                    && let Some(ref qh) = s.quick_health
                {
                    ui.add_space(8.0);
                    section_title(ui, tr("Werkprüfung", "Quick factory check"));
                    card(ui, |ui| {
                        ui.label(
                            RichText::new(format!(
                                "Stereo CMM RMS: {:.4} mm ({} {} @ {:.0} mm, {:.1}°)",
                                qh.cmm_rms_3d_mm, qh.dot_count, tr("Punkte", "dots"), qh.distance_mm, qh.tilt_deg
                            ))
                            .monospace()
                            .size(11.0),
                        );
                        ui.label(
                            RichText::new(format!(
                                "{}: {:.4} mm ({} {})", tr("Lasertiefe RMS · 7 Ebenen", "7-plane laser depth RMS"),
                                qh.laser.overall_rms_depth_mm,
                                qh.laser.samples.len(),tr("Glaspunkte", "glass pts")
                            ))
                            .monospace()
                            .size(11.0)
                            .color(if qh.laser.overall_rms_depth_mm > 0.12 {
                                STATUS_YELLOW
                            } else {
                                STATUS_GREEN
                            }),
                        );
                        ui.add_space(4.0);
                        for p in &qh.laser.per_plane {
                            ui.label(
                                RichText::new(format!(
                                    "{} {} : n={:4} | Offset {:+.4} mm | dZ {:+.4} mm (RMS {:.4} mm)",tr("Ebene", "Plane"),
                                    p.plane_index,
                                    p.sample_count,
                                    p.mean_signed_offset_mm,
                                    p.mean_depth_error_mm,
                                    p.rms_depth_error_mm
                                ))
                                .monospace()
                                .size(10.0)
                                .color(TEXT_SECONDARY),
                            );
                        }
                    });
                }

                // Section 3: Before vs. After Validation Report & Hard Safety Gate
                if let Some(s) = snap
                    && let Some(ref rep) = s.solve_report
                {
                    ui.add_space(8.0);
                    section_title(ui, "Validation Report (Factory vs. New)");
                    card(ui, |ui| {
                        if rep.safety_passed {
                            status_pill(ui, "✓ ALL SAFETY GATES PASSED", STATUS_GREEN);
                        } else {
                            status_pill(ui, "✗ SAFETY GATE BLOCKED ACTIVATION", STATUS_RED);
                            for f in &rep.gate_failures {
                                ui.label(
                                    RichText::new(format!("• {f}"))
                                        .size(10.5)
                                        .color(STATUS_RED),
                                );
                            }
                        }
                        for w in &rep.warnings {
                            ui.label(
                                RichText::new(format!("⚠ {w}"))
                                    .size(10.5)
                                    .color(STATUS_YELLOW),
                            );
                        }

                        ui.add_space(6.0);
                        egui::Grid::new("cbr1_before_after_grid")
                            .striped(true)
                            .spacing([12.0, 4.0])
                            .show(ui, |ui| {
                                ui.label(RichText::new("Metric").strong().size(11.0));
                                ui.label(RichText::new("Factory").strong().size(11.0));
                                ui.label(RichText::new("New (CBR1)").strong().size(11.0));
                                ui.label(RichText::new("Hold-Out").strong().size(11.0));
                                ui.end_row();

                                let ho_cmm = rep
                                    .holdout_calibrated_metrics
                                    .as_ref()
                                    .map(|m| format!("{:.4} mm", m.cmm_rms_3d_mm))
                                    .unwrap_or_else(|| "—".into());
                                ui.label("3D CMM RMS");
                                ui.label(format!("{:.4} mm", rep.factory_metrics.cmm_rms_3d_mm));
                                ui.label(
                                    RichText::new(format!(
                                        "{:.4} mm",
                                        rep.calibrated_metrics.cmm_rms_3d_mm
                                    ))
                                    .color(STATUS_GREEN),
                                );
                                ui.label(ho_cmm);
                                ui.end_row();

                                ui.label("Scale / 180 mm");
                                ui.label(format!(
                                    "{:+.3} mm",
                                    rep.factory_metrics.mean_scale_error_180mm_mm
                                ));
                                ui.label(format!(
                                    "{:+.3} mm",
                                    rep.calibrated_metrics.mean_scale_error_180mm_mm
                                ));
                                ui.label("—");
                                ui.end_row();

                                ui.label("Stereo Reproj");
                                ui.label(format!(
                                    "{:.3} px",
                                    rep.factory_metrics.stereo_reproj_rms_px
                                ));
                                ui.label(format!(
                                    "{:.3} px",
                                    rep.calibrated_metrics.stereo_reproj_rms_px
                                ));
                                ui.label("—");
                                ui.end_row();

                                let ho_lz = rep
                                    .holdout_calibrated_metrics
                                    .as_ref()
                                    .map(|m| format!("{:.4} mm", m.laser_depth_rms_mm))
                                    .unwrap_or_else(|| "—".into());
                                ui.label("7-Laser Z RMS");
                                ui.label(format!(
                                    "{:.4} mm",
                                    rep.factory_metrics.laser_depth_rms_mm
                                ));
                                ui.label(
                                    RichText::new(format!(
                                        "{:.4} mm",
                                        rep.calibrated_metrics.laser_depth_rms_mm
                                    ))
                                    .strong()
                                    .color(STATUS_GREEN),
                                );
                                ui.label(ho_lz);
                                ui.end_row();
                            });

                        ui.add_space(4.0);
                        ui.label(
                            RichText::new(format!(
                                "Baseline Δ: {:+.3} mm ({:.2} → {:.2} mm)  ·  Stereo Rot Δ: {:.3}°  ·  Depth Span: {:.0} mm",
                                rep.baseline_delta_mm,
                                rep.baseline_factory_mm,
                                rep.baseline_calibrated_mm,
                                rep.stereo_rotation_delta_deg,
                                rep.calibrated_metrics.depth_span_mm
                            ))
                            .monospace()
                            .size(10.0)
                            .color(TEXT_MUTED),
                        );

                        ui.add_space(4.0);
                        for (fp, cp) in rep
                            .factory_metrics
                            .per_plane
                            .iter()
                            .zip(rep.calibrated_metrics.per_plane.iter())
                        {
                            ui.label(
                                RichText::new(format!(
                                    "  Plane {} : dZ RMS {:.4} mm → {:.4} mm ({} pts)",
                                    cp.plane_index,
                                    fp.rms_depth_error_mm,
                                    cp.rms_depth_error_mm,
                                    cp.sample_count
                                ))
                                .monospace()
                                .size(10.0)
                                .color(TEXT_SECONDARY),
                            );
                        }

                        ui.add_space(8.0);
                        if primary_button(
                            ui,
                            "Save & Activate Custom Calibration",
                            rep.safety_passed && s.saved_override_path.is_none(),
                        )
                        .clicked()
                        {
                            if let Some(ref w) = self.worker {
                                w.send(CalibrationWorkerCmd::SaveAndActivateOverride);
                            }

                        }
                        if let Some(ref saved) = s.saved_override_path {
                            ui.add_space(4.0);
                            ui.label(
                                RichText::new(format!("✓ Active override saved: {saved}"))
                                    .size(10.5)
                                    .color(STATUS_GREEN),
                            );
                        }
                    });
                }
            });
    }
}

/// Rotate an 8-bit grayscale preview by `rot_quarters * 90°` CW + optional horizontal mirror,
/// returning `(out_w, out_h, rgba8)`.
fn transform_gray_preview(
    gray: &[u8],
    w: usize,
    h: usize,
    rot_quarters: u8,
    flip_h: bool,
) -> (usize, usize, Vec<u8>) {
    let q = rot_quarters % 4;
    let (out_w, out_h) = if q % 2 == 1 { (h, w) } else { (w, h) };
    let mut rgba = vec![0u8; out_w * out_h * 4];
    for sy in 0..h {
        let src_row = sy * w;
        for sx in 0..w {
            let g = gray[src_row + sx];
            let (mut dx, dy) = match q {
                1 => (h - 1 - sy, sx),
                2 => (w - 1 - sx, h - 1 - sy),
                3 => (sy, w - 1 - sx),
                _ => (sx, sy),
            };
            if flip_h {
                dx = out_w - 1 - dx;
            }
            let off = (dy * out_w + dx) * 4;
            rgba[off] = g;
            rgba[off + 1] = g;
            rgba[off + 2] = g;
            rgba[off + 3] = 255;
        }
    }
    (out_w, out_h, rgba)
}

/// Apply the exact same rotation + horizontal mirror to normalized `[u, v]` overlay coordinates.
fn transform_norm_uv(uv: [f32; 2], rot_quarters: u8, flip_h: bool) -> [f32; 2] {
    let [u, v] = uv;
    let [mut tx, ty] = match rot_quarters % 4 {
        1 => [1.0 - v, u],
        2 => [1.0 - u, 1.0 - v],
        3 => [v, 1.0 - u],
        _ => [u, v],
    };
    if flip_h {
        tx = 1.0 - tx;
    }
    [tx, ty]
}

fn preview_axes([x,y]: [f32;2], flip_x: bool) -> [f32;2] {
    [if flip_x { -x } else { x }, y]
}

// Worker diagnostics can include a position prefix and measured values. Keep both,
// and pass unknown device messages through rather than guessing a translation.
fn localized_hint(hint: &str, de: bool) -> String {
    if de {
        hint.replace(
            "Aim scanner at CBR1 board (center 4 large dots)",
            "Platte anvisieren, vier große Punkte zentrieren",
        )
        .replace("Move BACK", "Abstand erhöhen")
        .replace("Move CLOSER", "Abstand verringern")
        .replace("Need >= ", "Mindestens ")
        .replace(" stereo dots (currently ", " Stereopunkte (aktuell ")
        .replace("Hold flatter (tilt", "Flacher halten (Neigung")
        .replace("Tilt more", "Stärker neigen")
        .replace("Tilt slightly less", "Weniger neigen")
        .replace("In target! Hold steady…", "Im Zielbereich. Ruhig halten …")
    } else {
        hint.replace(
            "Bild zu hell? Reflexion vermeiden oder Belichtung senken.",
            "Too bright? Avoid reflections or reduce exposure.",
        )
        .replace("Messfehler:", "Measurement error:")
        .replace(
            "Seitliche Neigung reduzieren – Kugel zum Zielring bewegen",
            "Reduce sideways tilt – move the bubble into the ring",
        )
        .replace("Bewegung IR1/IR2", "Motion IR1/IR2")
        .replace("beide unter 12 px halten", "keep both below 12 px")
        .replace(
            "Zu wenige gemeinsame Punkte – Platte zentrieren",
            "Too few matching dots – center the board",
        )
    }
}

fn pose_stats(p: &scan_backend::calibration_worker::CapturedPoseSummary) -> String {
    if p.frame_count > 1 {
        format!(
            "{:.2} ± {:.2} mm · {:.2} ± {:.2}°",
            p.distance_mm, p.distance_std_mm, p.tilt_deg, p.tilt_std_deg
        )
    } else {
        format!("{:.2} mm · {:.2}°", p.distance_mm, p.tilt_deg)
    }
}

fn burst_label(s: &CalibrationWizardSnapshot, de: bool) -> String {
    if s.supplemental_direction.is_some() {
        return if de {
            "Zusatzaufnahme · Einzelbild"
        } else {
            "Supplement · single frame"
        }
        .into();
    }
    format!(
        "{} {}/16",
        if de { "Serie" } else { "Burst" },
        s.burst_count
    )
}

fn ready_to_solve(s: &CalibrationWizardSnapshot) -> bool {
    !s.capturing_burst
        && !s.solving
        && !s.review_only
        && s.supplemental_direction.is_none()
        && s.captured_slots.iter().all(Option::is_some)
}

fn active_target(
    s: &CalibrationWizardSnapshot,
) -> scan_backend::calibration_worker::GuidedPoseSpec {
    s.supplemental_direction
        .and_then(|d| {
            scan_backend::calibration_worker::supplemental_target(s.active_slot + 1, d).ok()
        })
        .unwrap_or(GUIDED_POSES[s.active_slot.min(GUIDED_POSES.len() - 1)])
}

fn tilt_direction(slot: usize, rotation: u8, mirror: bool, flip_x: bool, de: bool) -> &'static str {
    let Some((axis, sign, _, _)) = GUIDED_POSES[slot].target_tilt_axis else {
        return if de { "Mitte" } else { "Center" };
    };
    let mut v = [0.; 2];
    v[axis] = sign as f32;
    let [x, y] = transform_tilt_vec(preview_axes(v, flip_x), rotation, mirror);
    if !de {
        return if x < 0. {
            "← left"
        } else if x > 0. {
            "→ right"
        } else if y < 0. {
            "↑ up"
        } else {
            "↓ down"
        };
    }
    if x < 0. {
        "← links"
    } else if x > 0. {
        "→ rechts"
    } else if y < 0. {
        "↑ oben"
    } else {
        "↓ unten"
    }
}

#[test]
fn tilt_guidance_matches_preview_orientation() {
    let wizard = CalibrationWizard::default();
    let rot = wizard.preview_rot_quarters;
    let mirror = wizard.preview_flip_h;
    assert_eq!((rot, mirror), (3, true));
    assert_eq!(
        [5, 6, 7, 8].map(|i| tilt_direction(i, rot, mirror, true, true)),
        ["↑ oben", "↓ unten", "→ rechts", "← links"]
    );
    assert_eq!(tilt_direction(7, 0, false, false, true), "↑ oben");
    assert_eq!(tilt_direction(8, 0, false, false, true), "↓ unten");
    assert_eq!(tilt_direction(7, 1, false, true, true), "→ rechts");
    assert_eq!(tilt_direction(8, 1, false, true, true), "← links");
    assert_eq!(tilt_direction(7, 1, true, true, true), "← links");
    assert_eq!(tilt_direction(5, 1, false, true, true), "↓ unten");
}

/// Apply the exact same rotation + horizontal mirror to a centered 2D vector `[-1..1, -1..1]`
/// (used for the 2D Tilt Bullseye / Wasserwaage).
fn transform_tilt_vec(v: [f32; 2], rot_quarters: u8, flip_h: bool) -> [f32; 2] {
    let [x, y] = v;
    let [mut tx, ty] = match rot_quarters % 4 {
        1 => [-y, x],
        2 => [-x, -y],
        3 => [y, -x],
        _ => [x, y],
    };
    if flip_h {
        tx = -tx;
    }
    [tx, ty]
}
