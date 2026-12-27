//! Collapsible bottom Console / Log drawer with level filtering, selectable/copyable text,
//! and active job progress.

use egui::RichText;
use scan_api::{AppStateSnapshot, LogLevel};

use crate::icons::Icon;
use crate::theme::{ACCENT_CYAN, TEXT_MUTED};
use crate::ui_kit::{section_title_with_icon, segmented_pills};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum LogFilter {
    #[default]
    All,
    Info,
    Warn,
    Error,
}

#[derive(Default)]
pub struct StatusConsolePanel {
    filter: LogFilter,
    cached_len: usize,
    cached_filter: LogFilter,
    cached_text: String,
    status_hint: Option<String>,
}

impl StatusConsolePanel {
    pub fn ui(&mut self, ui: &mut egui::Ui, snap: &AppStateSnapshot) {
        if self.cached_len != snap.logs.len() || self.cached_filter != self.filter {
            self.cached_text.clear();
            for entry in &snap.logs {
                let visible = match self.filter {
                    LogFilter::All => true,
                    LogFilter::Info => entry.level == LogLevel::Info,
                    LogFilter::Warn => entry.level == LogLevel::Warn,
                    LogFilter::Error => entry.level == LogLevel::Error,
                };
                if !visible {
                    continue;
                }
                let tag = match entry.level {
                    LogLevel::Info => "INFO",
                    LogLevel::Warn => "WARN",
                    LogLevel::Error => "ERR ",
                };
                if !self.cached_text.is_empty() {
                    self.cached_text.push('\n');
                }
                self.cached_text.push('[');
                self.cached_text.push_str(tag);
                self.cached_text.push_str("] ");
                self.cached_text.push_str(&entry.message);
            }
            self.cached_len = snap.logs.len();
            self.cached_filter = self.filter;
        }
        let visible_count = if self.cached_text.is_empty() {
            0
        } else {
            self.cached_text.lines().count()
        };

        ui.horizontal(|ui| {
            section_title_with_icon(ui, Icon::Terminal, "Console Output");
            ui.add_space(6.0);
            let opts = [
                (LogFilter::All, "All"),
                (LogFilter::Info, "Info"),
                (LogFilter::Warn, "Warn"),
                (LogFilter::Error, "Error"),
            ];
            if let Some(f) = segmented_pills(ui, self.filter, &opts) {
                self.filter = f;
            }

            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .small_button(RichText::new("Save Log").size(10.5))
                    .on_hover_text("Write filtered console output to captures/console.log")
                    .clicked()
                {
                    let _ = std::fs::create_dir_all("captures");
                    match std::fs::write("captures/console.log", &self.cached_text) {
                        Ok(()) => self.status_hint = Some("Saved captures/console.log".into()),
                        Err(e) => self.status_hint = Some(format!("Save failed: {e}")),
                    }
                }
                if ui
                    .small_button(RichText::new("Copy All").size(10.5))
                    .on_hover_text("Copy filtered console output to clipboard")
                    .clicked()
                {
                    ui.ctx().copy_text(self.cached_text.clone());
                    copy_to_linux_clipboard(&self.cached_text);
                    self.status_hint = Some("Copied".into());
                }
                if let Some(hint) = &self.status_hint {
                    ui.add_space(4.0);
                    ui.label(RichText::new(hint).size(10.0).color(ACCENT_CYAN));
                }
                ui.add_space(6.0);
                ui.label(
                    RichText::new(format!("{visible_count} entries"))
                        .monospace()
                        .size(10.5)
                        .color(TEXT_MUTED),
                );
            });
        });

        if let Some(report) = &snap.capture_integrity_report {
            egui::CollapsingHeader::new("Capture Integrity Report")
                .id_salt("console_capture_integrity")
                .default_open(true)
                .show(ui, |ui| {
                    egui::ScrollArea::vertical()
                        .id_salt("console_capture_report_scroll")
                        .max_height(160.0)
                        .show(ui, |ui| {
                            ui.label(RichText::new(report).monospace().size(11.0));
                        });
                    if ui.small_button("Copy Integrity Report").clicked() {
                        ui.ctx().copy_text(report.clone());
                    }
                });
        }

        if let Some(job) = &snap.active_job {
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(&job.label)
                        .size(11.5)
                        .strong()
                        .color(ACCENT_CYAN),
                );
                if let Some(frac) = job.fraction {
                    ui.add(
                        egui::ProgressBar::new(frac)
                            .desired_height(14.0)
                            .show_percentage(),
                    );
                } else {
                    ui.spinner();
                }
            });
        }

        ui.add_space(4.0);
        egui::ScrollArea::vertical()
            .id_salt("console_log_scroll")
            .stick_to_bottom(true)
            .auto_shrink([false, false])
            .show(ui, |ui| {
                let mut text_view = self.cached_text.as_str();
                let resp = ui.add(
                    egui::TextEdit::multiline(&mut text_view)
                        .id_salt("console_log_text")
                        .font(egui::TextStyle::Monospace)
                        .desired_width(f32::INFINITY)
                        .frame(egui::Frame::NONE),
                );
                resp.context_menu(|ui| {
                    if ui.button("Copy All").clicked() {
                        ui.ctx().copy_text(self.cached_text.clone());
                        copy_to_linux_clipboard(&self.cached_text);
                        self.status_hint = Some("Copied".into());
                        ui.close();
                    }
                    if ui.button("Save to captures/console.log").clicked() {
                        let _ = std::fs::create_dir_all("captures");
                        let _ = std::fs::write("captures/console.log", &self.cached_text);
                        self.status_hint = Some("Saved captures/console.log".into());
                        ui.close();
                    }
                });
            });
    }
}

/// Fallback clipboard helper for Linux Wayland (`wl-copy`) and X11 (`xclip`/`xsel`)
/// in case winit/arboard clipboard integration is unavailable in the current session.
fn copy_to_linux_clipboard(text: &str) {
    use std::io::Write;
    use std::process::{Command, Stdio};

    let candidates: &[(&str, &[&str])] = &[
        ("wl-copy", &[]),
        ("xclip", &["-selection", "clipboard"]),
        ("xsel", &["--clipboard", "--input"]),
    ];
    for &(bin, args) in candidates {
        if let Ok(mut child) = Command::new(bin)
            .args(args)
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
        {
            if let Some(mut stdin) = child.stdin.take() {
                let _ = stdin.write_all(text.as_bytes());
            }
            let _ = child.wait();
            return;
        }
    }
}
#[cfg(test)]
mod capture_report_tests {
    use super::*;
    #[test]
    fn headless_console_exposes_capture_integrity_report() {
        let mut panel = StatusConsolePanel::default();
        let ctx = egui::Context::default();
        let snap = AppStateSnapshot {
            capture_integrity_report: Some("RawRecordReplay: PASS; RGB: MISSING".into()),
            ..Default::default()
        };
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| panel.ui(ui, &snap));
        output.textures_delta.clear();
        assert!(output.shapes.iter().any(|s|matches!(&s.shape,egui::epaint::Shape::Text(t) if t.galley.text().contains("RawRecordReplay: PASS; RGB: MISSING"))));
    }
}
