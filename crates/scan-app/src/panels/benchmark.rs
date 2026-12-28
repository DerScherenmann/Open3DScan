//! Standalone Hardware & Compute Benchmark panel rendered inside the unified main window
//! alongside the live 3D Vulkan guidance viewport.

use std::time::{Duration, SystemTime, UNIX_EPOCH};

use egui::{Color32, CornerRadius, ProgressBar, RichText, Stroke, Vec2};
use scan_api::{AppStateSnapshot, ScanSessionState, ScannerId};
use scan_backend::benchmark_worker::{
    BenchmarkPhase, BenchmarkSnapshot, BenchmarkTargetSpec, BenchmarkWorker, ComputeBenchSnapshot,
    ComputeBenchWorker, TargetVariant, look_at_pose,
};

use crate::panels::file_dialog::AsyncFileDialog;
use crate::theme::{
    ACCENT_CYAN, BORDER_CRISP, STATUS_GREEN, STATUS_RED, STATUS_YELLOW, TEXT_MUTED, TEXT_PRIMARY,
    TEXT_SECONDARY, WELL_BG,
};
use crate::ui_kit::{card, section_title, status_pill};
use crate::viewport::{
    ViewportWidget,
    guidance::{GuidanceMarker, GuidanceScene, GuidanceTargetMesh, GuidanceWaypoint},
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SaveKind {
    Guided,
    Compute,
}

pub struct BenchmarkPanel {
    pub open: bool,
    pub variant: TargetVariant,
    target_scanner: Option<ScannerId>,
    worker: Option<BenchmarkWorker>,
    compute_worker: Option<ComputeBenchWorker>,
    save_dialog: AsyncFileDialog<SaveKind>,
    last_saved: Option<String>,
    save_error: Option<String>,
    preview_target: BenchmarkTargetSpec,
}

impl Default for BenchmarkPanel {
    fn default() -> Self {
        let variant = TargetVariant::Mm6;
        Self {
            open: false,
            variant,
            target_scanner: None,
            worker: None,
            compute_worker: None,
            save_dialog: AsyncFileDialog::default(),
            last_saved: None,
            save_error: None,
            preview_target: variant
                .load_spec()
                .expect("embedded target spec must be valid"),
        }
    }
}

impl BenchmarkPanel {
    pub fn begin(&mut self, state: &AppStateSnapshot) {
        self.target_scanner = crate::calibration_library::can_open(state)
            .then(|| state.device.active_scanner_id.clone())
            .flatten();
        self.open = true;
    }

    pub fn close(&mut self) {
        self.stop_all();
        self.open = false;
    }

    pub fn stop_all(&mut self) {
        if let Some(mut w) = self.worker.take() {
            w.stop();
        }
        if let Some(mut w) = self.compute_worker.take() {
            w.stop();
        }
    }

    pub fn is_running(&self) -> bool {
        let guided = self.worker.as_ref().is_some_and(|w| {
            matches!(
                w.snapshot().phase,
                BenchmarkPhase::WaitingForLock | BenchmarkPhase::Running
            )
        });
        let compute = self
            .compute_worker
            .as_ref()
            .is_some_and(|w| w.snapshot().running);
        guided || compute
    }

    /// Render the left sidebar controls for Hardware & Compute Benchmark inside the unified UI.
    pub fn show_sidebar(
        &mut self,
        ui: &mut egui::Ui,
        state: &AppStateSnapshot,
        de: bool,
    ) {
        let tr = |de_text: &'static str, en_text: &'static str| if de { de_text } else { en_text };
        self.target_scanner = crate::calibration_library::can_open(state)
            .then(|| state.device.active_scanner_id.clone())
            .flatten();
        let is_idle = !matches!(
            state.device.session_state,
            ScanSessionState::Scanning | ScanSessionState::Paused
        );
        let snap: Option<BenchmarkSnapshot> = self.worker.as_ref().map(BenchmarkWorker::snapshot);
        let comp_snap: Option<ComputeBenchSnapshot> =
            self.compute_worker.as_ref().map(ComputeBenchWorker::snapshot);
        let guided_running = snap.as_ref().is_some_and(|s| {
            matches!(s.phase, BenchmarkPhase::WaitingForLock | BenchmarkPhase::Running)
        });
        let compute_running = comp_snap.as_ref().is_some_and(|s| s.running);
        let any_running = guided_running || compute_running;

        if any_running {
            ui.ctx().request_repaint_after(Duration::from_millis(33));
        }

        // Poll native save dialog (kdialog/Dolphin on KDE, zenity fallback)
        if let Some(res) = self.save_dialog.poll(ui.ctx())
            && let Some(path) = res.path
        {
            let write_res = match res.payload {
                SaveKind::Guided => self
                    .worker
                    .as_ref()
                    .ok_or_else(|| "No guided benchmark report available".to_owned())
                    .and_then(|w| w.save_report(&path)),
                SaveKind::Compute => self
                    .compute_worker
                    .as_ref()
                    .ok_or_else(|| "No compute benchmark report available".to_owned())
                    .and_then(|w| w.save_report(&path)),
            };
            match write_res {
                Ok(()) => {
                    self.last_saved = Some(path.display().to_string());
                    self.save_error = None;
                }
                Err(e) => self.save_error = Some(e),
            }
        }

        egui::ScrollArea::vertical()
            .id_salt("benchmark.sidebar.scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                // Status pills
                ui.horizontal_wrapped(|ui| {
                    status_pill(
                        ui,
                        &format!(
                            "{} · {} markers · {} poses",
                            self.preview_target.target_id,
                            self.preview_target.markers.len(),
                            self.preview_target.waypoints.len()
                        ),
                        ACCENT_CYAN,
                    );
                    if let Some(ref s) = snap {
                        let (label, color) = match s.phase {
                            BenchmarkPhase::WaitingForLock => {
                                (tr("Warte auf Pos 1", "Waiting for Pos 1"), STATUS_YELLOW)
                            }
                            BenchmarkPhase::Running => (tr("Aktiv", "Running"), ACCENT_CYAN),
                            BenchmarkPhase::Completed => (tr("Fertig", "Completed"), STATUS_GREEN),
                            BenchmarkPhase::Stopped => (tr("Gestoppt", "Stopped"), TEXT_MUTED),
                            BenchmarkPhase::Error => (tr("Fehler", "Error"), STATUS_RED),
                        };
                        status_pill(ui, label, color);
                    }
                });

                ui.add_space(6.0);

                // Target variant selector (6 mm | 3 mm | Mixed 3+6 mm)
                card(ui, |ui| {
                    section_title(ui, tr("STL-Zielvariante", "STL Target Variant"));
                    ui.add_enabled_ui(!any_running, |ui| {
                        ui.horizontal_wrapped(|ui| {
                            for v in [TargetVariant::Mm6, TargetVariant::Mm3, TargetVariant::Mixed] {
                                if ui.selectable_label(self.variant == v, v.label()).clicked()
                                    && self.variant != v
                                {
                                    self.variant = v;
                                    self.worker = None;
                                    self.last_saved = None;
                                    self.save_error = None;
                                    if let Ok(spec) = v.load_spec() {
                                        self.preview_target = spec;
                                    }
                                }
                            }
                        });
                    });
                });

                ui.add_space(6.0);

                // Action buttons
                card(ui, |ui| {
                    section_title(ui, tr("Benchmark starten", "Run Benchmark"));
                    let can_live = is_idle && self.target_scanner.is_some();
                    if !any_running {
                        let live_btn = egui::Button::new(
                            RichText::new(tr("Live-Benchmark starten", "Start Live Benchmark"))
                                .color(if can_live { Color32::BLACK } else { TEXT_MUTED })
                                .strong(),
                        )
                        .fill(if can_live { ACCENT_CYAN } else { WELL_BG })
                        .corner_radius(CornerRadius::same(4))
                        .min_size(Vec2::new(ui.available_width(), 28.0));
                        if ui.add_enabled(can_live, live_btn).clicked()
                            && let Some(id) = self.target_scanner.clone()
                        {
                            self.stop_all();
                            self.last_saved = None;
                            self.save_error = None;
                            self.worker = Some(BenchmarkWorker::start_live_variant(id, self.variant));
                        }

                        ui.add_space(4.0);
                        let mock_btn = egui::Button::new(
                            RichText::new(tr("Pfad simulieren (STL Mock)", "Simulate Path (STL Mock)"))
                                .color(if !can_live { Color32::BLACK } else { TEXT_PRIMARY })
                                .strong(),
                        )
                        .fill(if !can_live { ACCENT_CYAN } else { WELL_BG })
                        .stroke(Stroke::new(1.0, BORDER_CRISP))
                        .corner_radius(CornerRadius::same(4))
                        .min_size(Vec2::new(ui.available_width(), 28.0));
                        if ui.add(mock_btn).clicked() {
                            self.stop_all();
                            self.last_saved = None;
                            self.save_error = None;
                            self.worker = Some(BenchmarkWorker::start_mock_variant(self.variant));
                        }

                        ui.add_space(4.0);
                        let comp_btn = egui::Button::new(
                            RichText::new(tr(
                                "Compute-Benchmark (30s CPU/Vulkan)",
                                "Compute Benchmark (30s CPU/Vulkan)",
                            ))
                            .color(TEXT_PRIMARY)
                            .strong(),
                        )
                        .fill(WELL_BG)
                        .stroke(Stroke::new(1.0, BORDER_CRISP))
                        .corner_radius(CornerRadius::same(4))
                        .min_size(Vec2::new(ui.available_width(), 28.0));
                        if ui.add(comp_btn).clicked() {
                            self.last_saved = None;
                            self.save_error = None;
                            self.compute_worker = Some(ComputeBenchWorker::start(28.0));
                        }
                    } else {
                        let stop_btn = egui::Button::new(
                            RichText::new(tr("Benchmark stoppen", "Stop Benchmark"))
                                .color(TEXT_PRIMARY)
                                .strong(),
                        )
                        .fill(WELL_BG)
                        .stroke(Stroke::new(1.0, STATUS_RED))
                        .corner_radius(CornerRadius::same(4))
                        .min_size(Vec2::new(ui.available_width(), 28.0));
                        if ui.add(stop_btn).clicked() {
                            self.stop_all();
                        }
                    }

                    ui.add_space(6.0);
                    ui.horizontal_wrapped(|ui| {
                        let dialog_busy = self.save_dialog.is_open();
                        let has_guided = snap.as_ref().is_some_and(|s| s.report_json.is_some());
                        let save_p = egui::Button::new(
                            RichText::new(tr("Pfad-JSON speichern...", "Save Path JSON..."))
                                .color(if has_guided && !dialog_busy { Color32::BLACK } else { TEXT_MUTED })
                                .strong(),
                        )
                        .fill(if has_guided && !dialog_busy { STATUS_GREEN } else { WELL_BG })
                        .stroke(Stroke::new(1.0, BORDER_CRISP))
                        .corner_radius(CornerRadius::same(4))
                        .min_size(Vec2::new(145.0, 26.0));
                        if ui.add_enabled(has_guided && !dialog_busy, save_p).clicked() {
                            self.save_dialog.pick_save(
                                tr("Pfad-Benchmark als JSON speichern", "Save Path Benchmark JSON"),
                                &suggested_report_name(&self.preview_target.target_id),
                                "json",
                                "Open3DScan Benchmark JSON",
                                SaveKind::Guided,
                            );
                        }

                        let has_comp = comp_snap.as_ref().is_some_and(|s| s.report_json.is_some());
                        let save_c = egui::Button::new(
                            RichText::new(tr("Compute-JSON speichern...", "Save Compute JSON..."))
                                .color(if has_comp && !dialog_busy { Color32::BLACK } else { TEXT_MUTED })
                                .strong(),
                        )
                        .fill(if has_comp && !dialog_busy { STATUS_GREEN } else { WELL_BG })
                        .stroke(Stroke::new(1.0, BORDER_CRISP))
                        .corner_radius(CornerRadius::same(4))
                        .min_size(Vec2::new(165.0, 26.0));
                        if ui.add_enabled(has_comp && !dialog_busy, save_c).clicked() {
                            self.save_dialog.pick_save(
                                tr("Compute-Benchmark als JSON speichern", "Save Compute Benchmark JSON"),
                                &suggested_report_name("compute-v1"),
                                "json",
                                "Open3DScan Benchmark JSON",
                                SaveKind::Compute,
                            );
                        }
                    });

                    if let Some(ref path) = self.last_saved {
                        ui.add_space(4.0);
                        ui.label(
                            RichText::new(format!("{}: {path}", tr("Gespeichert", "Saved")))
                                .size(10.5)
                                .color(STATUS_GREEN),
                        );
                    }
                    if let Some(ref err) = self.save_error {
                        ui.add_space(4.0);
                        ui.label(RichText::new(err).size(10.5).color(STATUS_RED));
                    }
                });

                ui.add_space(6.0);

                // Waypoints progress card
                card(ui, |ui| {
                    let total_wps = self.preview_target.waypoints.len();
                    let done_wps = snap.as_ref().map_or(0, |s| s.hits.len());
                    section_title(
                        ui,
                        &format!("{} ({done_wps}/{total_wps})", tr("Wegpunkte", "Waypoints")),
                    );
                    ui.add(
                        ProgressBar::new(done_wps as f32 / total_wps.max(1) as f32)
                            .desired_height(6.0),
                    );
                    ui.add_space(4.0);
                    for (idx, wp) in self.preview_target.waypoints.iter().enumerate() {
                        let hit = snap.as_ref().and_then(|s| s.hits.get(idx));
                        let is_active = snap.as_ref().is_some_and(|s| {
                            matches!(s.phase, BenchmarkPhase::WaitingForLock | BenchmarkPhase::Running)
                                && s.active_waypoint == idx
                        });
                        let (dot, color) = if hit.is_some() {
                            ("●", STATUS_GREEN)
                        } else if is_active {
                            ("▶", ACCENT_CYAN)
                        } else {
                            ("○", TEXT_MUTED)
                        };
                        ui.horizontal(|ui| {
                            ui.colored_label(color, format!("{dot} {}. {}", wp.id, wp.label));
                            if let Some(h) = hit {
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    ui.weak(format!("{:.1}s · {:.1}mm", h.elapsed_secs, h.pos_err_mm));
                                });
                            }
                        });
                    }
                });

                ui.add_space(6.0);

                // Live Telemetry card
                card(ui, |ui| {
                    section_title(ui, tr("Live-Telemetrie", "Live Telemetry"));
                    if let Some(ref s) = snap {
                        let lock_pct = if s.frames_total > 0 {
                            s.frames_locked as f64 * 100.0 / s.frames_total as f64
                        } else {
                            0.0
                        };
                        let drop_pct = if s.frames_total + s.frames_dropped > 0 {
                            s.frames_dropped as f64 * 100.0 / (s.frames_total + s.frames_dropped) as f64
                        } else {
                            0.0
                        };
                        egui::Grid::new("bench.telemetry.grid")
                            .num_columns(2)
                            .spacing([12.0, 3.0])
                            .show(ui, |ui| {
                                ui.label(tr("Laufzeit", "Elapsed"));
                                ui.monospace(format!("{:.1} s", s.elapsed_secs));
                                ui.end_row();

                                ui.label("FPS");
                                ui.monospace(format!("{:.1} Hz ({} frames)", s.live_fps, s.frames_total));
                                ui.end_row();

                                ui.label(tr("Marker-Lock", "Marker Lock"));
                                ui.monospace(format!(
                                    "{:.1}% ({}/{})",
                                    lock_pct,
                                    s.matched_marker_indices.len(),
                                    s.target.markers.len()
                                ));
                                ui.end_row();

                                ui.label(tr("Verlust", "Drops"));
                                ui.monospace(format!("{:.1}%", drop_pct));
                                ui.end_row();

                                ui.label(tr("Punkte", "Points"));
                                ui.monospace(format!("{} ({:.0}/s)", s.total_points, s.points_per_sec));
                                ui.end_row();

                                ui.label("p50");
                                ui.monospace(format!("{:.2} ms", s.compute_p50_ms));
                                ui.end_row();

                                if let Some(pe) = s.pos_err_mm {
                                    ui.label(tr("Zielabstand", "To target"));
                                    ui.monospace(format!("{pe:.1} mm"));
                                    ui.end_row();
                                }
                                if let Some(ae) = s.angle_err_deg {
                                    ui.label(tr("Winkel", "Aim error"));
                                    ui.monospace(format!("{ae:.1}°"));
                                    ui.end_row();
                                }
                                if s.fused_voxels > 0 {
                                    ui.label("TSDF Voxels");
                                    ui.monospace(format!("{}", s.fused_voxels));
                                    ui.end_row();
                                }
                                if let Some(ref acc) = s.accuracy {
                                    ui.label(tr("Scan↔STL RMS", "Scan↔STL RMS"));
                                    ui.colored_label(
                                        STATUS_GREEN,
                                        format!("{:.3} mm (p95 {:.3})", acc.stl_rms_mm, acc.stl_p95_mm),
                                    );
                                    ui.end_row();

                                    ui.label(tr("Marker RMS", "Marker RMS"));
                                    ui.monospace(format!("{:.3} mm", acc.mean_marker_rms_mm));
                                    ui.end_row();

                                    ui.label(tr("Schleifenschluss", "Loop Closure"));
                                    ui.monospace(format!("{:.2} mm", acc.loop_closure_err_mm));
                                    ui.end_row();
                                }
                            });
                    } else {
                        ui.label(
                            RichText::new(tr(
                                "STL: benchmarks/targets/bench-target-v1.stl (45×39×18 mm, 9× 6 mm Marker).",
                                "STL: benchmarks/targets/bench-target-v1.stl (45×39×18 mm, 9× 6 mm markers).",
                            ))
                            .size(11.0)
                            .color(TEXT_SECONDARY),
                        );
                    }
                });

                // Sustained Compute Benchmark card (~30s)
                if let Some(ref cs) = comp_snap {
                    ui.add_space(6.0);
                    card(ui, |ui| {
                        section_title(ui, tr("Compute-Benchmark (~30s)", "Compute Benchmark (~30s)"));
                        ui.add(
                            ProgressBar::new(cs.progress)
                                .show_percentage()
                                .animate(cs.running)
                                .desired_height(14.0),
                        );
                        ui.add_space(4.0);
                        ui.small(&cs.status);
                        if let Some(ref err) = cs.error {
                            ui.label(RichText::new(err).size(10.5).color(STATUS_RED));
                        }
                        if !cs.stages.is_empty() {
                            ui.add_space(4.0);
                            egui::Grid::new("bench.compute.grid")
                                .num_columns(4)
                                .striped(true)
                                .spacing([8.0, 3.0])
                                .show(ui, |ui| {
                                    ui.strong("Stage");
                                    ui.strong("Dev");
                                    ui.strong("Iters");
                                    ui.strong("p50");
                                    ui.end_row();
                                    for row in &cs.stages {
                                        let short = row
                                            .name
                                            .replace("_1920x1200", "")
                                            .replace("_medium", "");
                                        ui.monospace(short);
                                        ui.monospace(&row.backend);
                                        ui.monospace(format!("{}", row.iters));
                                        ui.monospace(format!("{:.2}ms", row.p50_ms));
                                        ui.end_row();
                                    }
                                });
                        }
                    });
                }
            });
    }

    /// Render the live 3D benchmark target, markers, path, and 6-DoF scanner models in the main Vulkan viewport.
    pub fn render_viewport(
        &self,
        viewport: &mut ViewportWidget,
        ui: &mut egui::Ui,
        render_state: Option<&egui_wgpu::RenderState>,
    ) {
        let snap = self.worker.as_ref().map(BenchmarkWorker::snapshot);
        let markers: Vec<GuidanceMarker> = self
            .preview_target
            .markers
            .iter()
            .enumerate()
            .map(|(idx, m)| GuidanceMarker {
                pos_mm: [m.center_mm[0] as f32, m.center_mm[1] as f32, m.center_mm[2] as f32],
                normal: [m.normal[0] as f32, m.normal[1] as f32, m.normal[2] as f32],
                diameter_mm: m.diameter_mm as f32,
                locked: snap
                    .as_ref()
                    .is_some_and(|s| s.matched_marker_indices.contains(&idx)),
            })
            .collect();

        let hits_len = snap.as_ref().map_or(0, |s| s.hits.len());
        let active_idx = snap.as_ref().map_or(0, |s| s.active_waypoint);
        let waypoints: Vec<GuidanceWaypoint> = self
            .preview_target
            .waypoints
            .iter()
            .enumerate()
            .map(|(idx, wp)| GuidanceWaypoint {
                id: wp.id,
                pos_mm: [
                    wp.camera_pos_mm[0] as f32,
                    wp.camera_pos_mm[1] as f32,
                    wp.camera_pos_mm[2] as f32,
                ],
                done: idx < hits_len,
                active: idx == active_idx,
            })
            .collect();

        let default_target_pose = {
            let wp0 = &self.preview_target.waypoints[0];
            look_at_pose(wp0.camera_pos_mm, wp0.look_at_mm)
        };
        let target_scanner = Some(
            snap.as_ref()
                .map_or(default_target_pose, |s| s.target_pose),
        );
        let live_scanner = snap.as_ref().and_then(|s| s.camera_pose);
        let empty_hits: &[[f32; 3]] = &[];
        let laser_hits = snap
            .as_ref()
            .map_or(empty_hits, |s| s.sim_hit_points_3d.as_slice());
        let banner = snap.as_ref().map(|s| s.status_message.as_str());

        let scene = GuidanceScene {
            target_mesh: GuidanceTargetMesh::Triangle(self.variant),
            markers,
            waypoints,
            target_scanner,
            live_scanner,
            laser_hits_3d: laser_hits,
            banner_text: banner,
        };
        viewport.ui_guidance(ui, render_state, &scene);
    }
}

fn suggested_report_name(target_id: &str) -> String {
    let ts = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    format!("bench-{target_id}-{ts}")
}
