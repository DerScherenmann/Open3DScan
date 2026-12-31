//! Hybrid Neutral Dark Studio shell for CrealityRaptorReverse:
//! - Top header bar with brand emblem, icon workflow stepper, hardware pill, and panel toggles
//! - Left sidebar cleanly split: anchored Scene Outliner (top) + scrollable Workflow Inspector (bottom)
//! - Right sidebar: camera while scanning, otherwise geometry features only.
//! - Full-bleed center Vulkan 3D viewport with unobscured tracking banner & bottom glass toolbar
//! - Always-visible slim bottom Status Bar + collapsible Console drawer with log filtering

use std::path::PathBuf;
use std::process::Command;
use std::time::{Duration, Instant};

use egui::{
    Align2, Color32, Frame, Key, Margin, Pos2, Rect, RichText, Sense, Stroke,
    StrokeKind, Vec2,
};
use scan_api::{
    BackendEvent, CaptureCmd, EditCmd, LogLevel, ProjectCmd, ScanSessionState, ScannerBackend,
    SceneCmd, SceneNodeKind, SelectionTool, ShadingMode, UiCommand,
};

use crate::icons::{Icon, paint_icon};
use crate::interaction::{SinglePickMode, ViewportInteraction};
use crate::panels::align::AlignPanel;
use crate::panels::camera_pip::CameraPipPanel;
use crate::panels::edit::EditPanel;
use crate::panels::export::ExportPanel;
use crate::panels::mesh::MeshPanel;
use crate::panels::metrology::MetrologyPanel;
use crate::panels::scan::ScanPanel;
use crate::panels::scene_tree::SceneTreePanel;
use crate::panels::status_console::StatusConsolePanel;
use crate::panels::texture::TexturePanel;
use crate::panels::{PanelCtx, WorkflowStage};
use crate::theme::{
    ACCENT_ACTIVE_BG, ACCENT_CYAN, BORDER_CRISP, BORDER_SUBTLE, CARD_BG, PANEL_BG, STATUS_GREEN,
    STATUS_RED, STATUS_YELLOW, SURFACE_HOVER, TEXT_DISABLED, TEXT_MUTED, TEXT_PRIMARY,
    TEXT_SECONDARY, WELL_BG,
};
use crate::ui_kit::{
    format_count, icon_toggle_button, primary_button, secondary_button, status_pill,
};
use crate::viewport::ViewportWidget;
use crate::window_state::WindowState;
#[cfg(test)]
#[path = "app_variant_tests.rs"]
mod app_variant_tests;
mod dashboard;
pub(crate) mod ribbon;

pub(crate) fn capture_active(s: &scan_api::AppStateSnapshot) -> bool {
    s.recording_raw || matches!(s.device.session_state, ScanSessionState::Scanning | ScanSessionState::Paused)
}

/// The backend also accepts calibration and profile commands. Only scan transport
/// belongs exclusively to Scan. Keep this final boundary independent of widgets.
fn transport(cmd: &UiCommand) -> bool {
    matches!(cmd, UiCommand::Capture(
        CaptureCmd::StartScan | CaptureCmd::ContinueScan { .. } | CaptureCmd::PauseScan
        | CaptureCmd::ToggleScan | CaptureCmd::StopScan | CaptureCmd::SeekScan { .. }
        | CaptureCmd::ToggleRawRecording(_) | CaptureCmd::ListenForStart(_)
        | CaptureCmd::SetQuietFan { .. }
        | CaptureCmd::DeleteScanMarkers { .. } | CaptureCmd::SetMarkerRole { .. }
        | CaptureCmd::SetRecording(_) | CaptureCmd::SetMarkerMode(_) | CaptureCmd::SaveGlobalMarkers(_)
        | CaptureCmd::LoadGlobalMarkers(_) | CaptureCmd::ClearGlobalMarkers
        | CaptureCmd::SetTurntablePlane(_)
    ))
}

struct Toast {
    level: LogLevel,
    message: String,
    created: Instant,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum ProjectDialogMode {
    Save,
    Open,
}

struct ProjectDialog {
    recovery: Vec<PathBuf>,
    mode: ProjectDialogMode,
    path: String,
    epoch: u64,
    request: u64,
    compact: bool,
    suggested_full_path: String,
    suggested_compact_path: String,
    path_edited: bool,
}

fn project_size_label(bytes: u64) -> String {
    for (unit, divisor) in [("GiB", 1_u64 << 30), ("MiB", 1_u64 << 20), ("KiB", 1_u64 << 10)] {
        if bytes >= divisor { return format!("{:.1} {unit}", bytes as f64 / divisor as f64); }
    }
    format!("{bytes} B")
}

pub struct RaptorStudioApp {
    settings: crate::settings::Settings,
    ribbon: ribbon::Ribbon,
    egui_ctx: egui::Context,
    brand: egui::TextureHandle,
    backend: Box<dyn ScannerBackend>,
    render_state: Option<egui_wgpu::RenderState>,
    stage: WorkflowStage,
    show_camera_hud: bool,
    show_console: bool,
    project_dialog: Option<ProjectDialog>,
    dashboard: Option<dashboard::Dashboard>,
    recent_path: Option<PathBuf>,
    track_projects: bool,
    viewport: ViewportWidget,
    interaction: ViewportInteraction,
    scene_tree: SceneTreePanel,
    scan_panel: ScanPanel,
    wizard: crate::panels::calibration::CalibrationWizard,
    benchmark_panel: crate::panels::benchmark::BenchmarkPanel,
    calibration_release_pending: bool,
    edit_panel: EditPanel,
    align_panel: AlignPanel,
    mesh_panel: MeshPanel,
    texture_panel: TexturePanel,
    metrology_panel: MetrologyPanel,
    export_panel: ExportPanel,
    camera_pip: CameraPipPanel,
    console: StatusConsolePanel,
    toasts: Vec<Toast>,
    start_time: Instant,
    last_frame: Instant,
    window_state: WindowState,
    smoke_frames_remaining: Option<u32>,
}

impl RaptorStudioApp {
    pub fn new(
        cc: &eframe::CreationContext<'_>,
        mut backend: Box<dyn ScannerBackend>,
        window_state: WindowState,
        smoke_frames: Option<u32>,
    ) -> Self {
        let settings = crate::settings::Settings::new(&cc.egui_ctx, cc.wgpu_render_state.as_ref());

        let mut toasts = Vec::new();
        if settings.saved.recording != Default::default()
            && let Err(message) = backend.send(UiCommand::Capture(CaptureCmd::SetRecording(settings.saved.recording)))
        {
            toasts.push(Toast { level: LogLevel::Error, message, created: Instant::now() });
        }
        let render_state = cc.wgpu_render_state.clone();
        let viewport = ViewportWidget::new(render_state.as_ref());

        let now = Instant::now();
        Self {
            settings,
            ribbon: ribbon::Ribbon::default(),
            egui_ctx: cc.egui_ctx.clone(),
            brand: crate::icons::brand_texture(&cc.egui_ctx),
            backend,
            render_state,
            stage: WorkflowStage::Scan,
            show_camera_hud: true,
            show_console: false,
            project_dialog: None,
            dashboard: None,
            recent_path: None,
            track_projects: false,
            viewport,
            interaction: ViewportInteraction::default(),
            scene_tree: SceneTreePanel::default(),
            scan_panel: ScanPanel::default(),
            wizard: Default::default(),
            benchmark_panel: Default::default(),
            calibration_release_pending: false,
            edit_panel: EditPanel::default(),
            align_panel: AlignPanel::default(),
            mesh_panel: MeshPanel::default(),
            texture_panel: TexturePanel,
            metrology_panel: MetrologyPanel::default(),
            export_panel: ExportPanel::default(),
            camera_pip: CameraPipPanel::default(),
            console: StatusConsolePanel::default(),
            toasts,
            start_time: now,
            last_frame: now,
            window_state,
            smoke_frames_remaining: smoke_frames,
        }
    }

    fn drain_events(&mut self) {
        let now = Instant::now();
        for ev in self.backend.poll_events() {
            match ev {
                BackendEvent::ScanFinalized { epoch, node, revision, cursor } => {
                    if !self.scan_panel.scan_finalized(epoch, node, revision, cursor) {
                        self.toasts.push(Toast {
                            level: LogLevel::Warn,
                            message: self.settings.tr("Keine geeignete Messzeitleiste für die Qualitätsfusion. Live-Wolke bleibt erhalten.", "No suitable measurement timeline for quality fusion. Live cloud retained.").into(),
                            created: now,
                        });
                    }
                }
                BackendEvent::ToastInfo(m) => {
                    eprintln!("[INFO] {m}");
                }
                BackendEvent::ToastWarning(m) => {
                    eprintln!("[WARN] {m}");
                    self.toasts.push(Toast {
                        level: LogLevel::Warn,
                        message: m,
                        created: now,
                    });
                }
                BackendEvent::ToastError(m) => {
                    self.mesh_panel.backend_error(&m);
                    eprintln!("[ERROR] {m}");
                    self.toasts.push(Toast {
                        level: LogLevel::Error,
                        message: m,
                        created: now,
                    });
                }
                BackendEvent::ViewportZoom(delta) => {
                    self.viewport.zoom_camera(delta);
                }
                BackendEvent::NodeCreated(_)
                | BackendEvent::NodeUpdated(_)
                | BackendEvent::CameraFrameUpdated => {}
            }
        }
        self.toasts
            .retain(|t| t.created.elapsed().as_secs_f32() < 4.5);
        if self.toasts.len() > 5 {
            let drain = self.toasts.len() - 5;
            self.toasts.drain(..drain);
        }
    }

    /// If the worker queue refuses the transition, do not switch workspaces.
    fn set_idle_suspended(&mut self, suspended: bool) -> bool {
        let cmd = CaptureCmd::SetIdleButtonsSuspended(suspended);
        if let Err(message) = self.backend.send(UiCommand::Capture(cmd)) {
            if suspended || !self.calibration_release_pending {
                self.toasts.push(Toast { level: LogLevel::Error, message, created: Instant::now() });
            }
            return false;
        }
        // A new suspension supersedes any pending release from the old wizard.
        self.calibration_release_pending = false;
        true
    }

    fn open_calibration(&mut self, snap: &scan_api::AppStateSnapshot, commands: &mut Vec<UiCommand>) {
        if capture_active(snap) || !crate::calibration_library::can_open(snap) { return; }
        if self.stage == WorkflowStage::Scan && !self.set_idle_suspended(true) { return; }
        self.finish_operation(snap, commands, false);
        self.benchmark_panel.close();
        self.wizard.begin(snap);
        self.viewport.frame_guidance_camera(crate::viewport::guidance::GuidanceTargetMesh::Cbr1Board);
    }

    fn open_benchmark(&mut self, snap: &scan_api::AppStateSnapshot, commands: &mut Vec<UiCommand>) {
        if capture_active(snap) { return; }
        if self.stage == WorkflowStage::Scan && !self.set_idle_suspended(true) { return; }
        self.finish_operation(snap, commands, false);
        self.wizard.close();
        self.benchmark_panel.begin(snap);
        self.viewport.frame_guidance_camera(
            crate::viewport::guidance::GuidanceTargetMesh::Triangle(self.benchmark_panel.variant),
        );
    }

    fn close_focused_workspace(&mut self, next: WorkflowStage) {
        if self.wizard.open {
            self.wizard.close();
        }
        if self.benchmark_panel.open {
            self.benchmark_panel.close();
        }
        self.calibration_release_pending =
            next == WorkflowStage::Scan && !self.set_idle_suspended(false);
        self.scan_panel.calibrations.invalidate();
    }

    fn stage_enabled(stage: WorkflowStage, has_cloud: bool, has_mesh: bool, has_any: bool) -> bool {
        match stage {
            WorkflowStage::Scan => true,
            WorkflowStage::Edit => has_cloud || has_mesh,
            WorkflowStage::Mesh => has_cloud || has_mesh,
            WorkflowStage::Align => has_cloud || has_mesh,
            WorkflowStage::Texture => has_mesh,
            WorkflowStage::Metrology => has_any,
            WorkflowStage::Export => true,
        }
    }

    fn stage_disabled_reason(stage: WorkflowStage) -> &'static str {
        match stage {
            WorkflowStage::Scan => "",
            WorkflowStage::Edit => "Eine Punktwolke oder ein Netz mit Geometrie laden.",
            WorkflowStage::Align => {
                "Requires at least one non-empty point cloud"
            }
            WorkflowStage::Texture => "Requires a generated mesh",
            WorkflowStage::Mesh => "Requires a point cloud or a saved result mesh",
            WorkflowStage::Metrology | WorkflowStage::Export => "Requires at least one scene node",
        }
    }

    fn set_stage(
        &mut self,
        next: WorkflowStage,
        snap: &scan_api::AppStateSnapshot,
        commands: &mut Vec<UiCommand>,
    ) {
        if next != WorkflowStage::Scan && capture_active(snap) {
            return;
        }
        // Both guided views already own the suspension, regardless of the underlying stage.
        let focused = self.wizard.open || self.benchmark_panel.open;
        if focused {
            self.close_focused_workspace(next);
        }
        if self.stage == next { return; }
        let leaving_scan = self.stage == WorkflowStage::Scan;
        if !focused && leaving_scan != (next == WorkflowStage::Scan) && !self.set_idle_suspended(leaving_scan) {
            return;
        }
        self.finish_operation(snap, commands, false);
        self.interaction.scan_markers = Default::default();
        self.stage = next;
        if next == WorkflowStage::Scan {
            self.select_scan_section(ribbon::catalog::Tool::CaptureMode);
        }
        self.interaction.hole_tool.close();
        self.interaction.precision_overlay = None;
        self.interaction.feature_overlay = None;
        self.interaction.single_pick_mode = SinglePickMode::None;
        self.interaction.preview_transform = None;
        self.interaction.force_grid = false;
        self.interaction.split_align.active = false;
    }

    fn handle_shortcuts(
        &mut self,
        ctx: &egui::Context,
        snap: &scan_api::AppStateSnapshot,
        selected_points: usize,
        commands: &mut Vec<UiCommand>,
        fit_node: &mut Option<scan_api::SceneNodeId>,
    ) {
        // The popup processes Escape later in this frame, after global shortcuts.
        if ctx.egui_wants_keyboard_input() || egui::Popup::is_any_open(ctx) {
            return;
        }
        let has_cloud = snap
            .scene
            .iter()
            .any(|n| n.kind == SceneNodeKind::PointCloud && n.vertex_count > 0);
        let has_mesh = snap
            .scene
            .iter()
            .any(|n| n.kind == SceneNodeKind::Mesh && n.triangle_count > 0);
        let has_any = !snap.scene.is_empty();
        let mut next_stage = None;
        let mut open_project_dialog = None;
        let mut quick_save = false;
        use crate::controls::Action as A;
        ctx.input(|input| {
            for event in &input.events {
                let Some(action) = self.settings.saved.controls.action(event) else {
                    continue;
                };
                let stage = match action {
                    A::Scan => Some(WorkflowStage::Scan),
                    A::Edit => Some(WorkflowStage::Edit),
                    A::Align => Some(WorkflowStage::Align),
                    A::Mesh => Some(WorkflowStage::Mesh),
                    A::Texture => Some(WorkflowStage::Texture),
                    A::Metrology => Some(WorkflowStage::Metrology),
                    A::Export => Some(WorkflowStage::Export),
                    _ => None,
                };
                if let Some(st) = stage
                    && Self::stage_enabled(st, has_cloud, has_mesh, has_any)
                {
                    next_stage = Some(st);
                }
                match action {
                    A::Save | A::SaveAs if !capture_active(snap) && snap.active_job.is_none() => {
                        if action == A::SaveAs || snap.project_path.is_none() {
                            open_project_dialog = Some(ProjectDialogMode::Save);
                        } else {
                            quick_save = true;
                        }
                    }
                    A::Open => open_project_dialog = Some(ProjectDialogMode::Open),
                    A::Fit => *fit_node = snap.active_node,
                    A::Reset => self.viewport.reset_camera(snap),
                    A::Follow if self.stage == WorkflowStage::Scan => self.viewport.follow_scan = !self.viewport.follow_scan,
                    A::Grid => self.viewport.show_grid = !self.viewport.show_grid,
                    A::Hud => self.show_camera_hud = !self.show_camera_hud,
                    A::Console => self.show_console = !self.show_console,
                    A::Cancel if self.stage == WorkflowStage::Scan && self.interaction.scan_markers.confirming => {
                        self.interaction.scan_markers.confirming = false;
                    }
                    A::Cancel if self.viewport.cancel_seam() => {}
                    A::Undo if self.viewport.undo_seam() => {}
                    A::Cancel => {
                        self.finish_operation(snap, commands, true);
                        if self.interaction.single_pick_mode != SinglePickMode::None {
                            self.interaction.cancel_single_pick();
                        }
                        if snap.selection_tool != SelectionTool::None {
                            commands.push(UiCommand::Scene(SceneCmd::SetSelectionTool(
                                SelectionTool::None,
                            )));
                        }
                    }
                    A::Delete | A::DeleteAlt
                        if self.stage != WorkflowStage::Scan && selected_points > 0 =>
                    {
                        self.viewport.request_delete = true;
                    }
                    A::Undo if snap.can_undo && !capture_active(snap) => commands.push(UiCommand::Scene(SceneCmd::Undo)),
                    A::Redo | A::RedoAlt if snap.can_redo && !capture_active(snap) => {
                        commands.push(UiCommand::Scene(SceneCmd::Redo));
                    }
                    _ => {}
                }
            }
        });
        if quick_save && let Some(path) = &snap.project_path {
            commands.push(UiCommand::Project(ProjectCmd::SaveProject(path.clone())));
        } else if open_project_dialog == Some(ProjectDialogMode::Open) {
            self.open_switcher(snap, commands);
            return;
        } else if let Some(mode) = open_project_dialog {
            self.open_project_dialog(mode, snap);
        }
        if let Some(st) = next_stage {
            self.set_stage(st, snap, commands);
        }
    }

    fn open_project_dialog(&mut self, mode: ProjectDialogMode, snap: &scan_api::AppStateSnapshot) {
        let default_path = snap
            .project_path
            .as_ref()
            .map(|p| p.display().to_string())
            .unwrap_or_else(|| "scan_session.raptor-proj".to_string());
        if capture_active(snap) || snap.active_job.is_some() { return; }
        static REQUEST: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
        let request = REQUEST.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        if mode == ProjectDialogMode::Save
            && let Err(message) = self.backend.send(UiCommand::Project(ProjectCmd::EstimateProject {
                request, epoch: snap.project_epoch,
            }))
        {
            self.toasts.push(Toast { level: LogLevel::Error, message, created: Instant::now() });
            return;
        }
        self.project_dialog = Some(ProjectDialog {
            recovery: if mode == ProjectDialogMode::Open {
                let mut entries: Vec<_> = scan_slam::ssd::recovery_directory()
                    .and_then(|dir| std::fs::read_dir(dir).ok()).into_iter().flatten()
                    .filter_map(|entry| {
                        let entry = entry.ok()?;
                        let path = entry.path();
                        if !matches!(path.extension()?.to_str()?, "o3dp" | "o3dt") || !entry.file_type().ok()?.is_file() { return None; }
                        Some((entry.metadata().ok()?.modified().ok()?, path))
                    }).collect();
                entries.sort_unstable_by(|a,b| b.cmp(a));
                entries.into_iter().map(|(_,path)| path).collect()
            } else { Vec::new() },
            suggested_full_path: default_path.clone(),
            suggested_compact_path: {
                let mut path = PathBuf::from(&default_path);
                let stem = path.file_stem().unwrap_or_default().to_string_lossy();
                let extension = path.extension().map(|e| format!(".{}", e.to_string_lossy())).unwrap_or_default();
                path.set_file_name(format!("{stem}-compact{extension}"));
                path.display().to_string()
            },
            path_edited: false,
            mode, path: default_path, epoch: snap.project_epoch, request, compact: false,
        });
    }

    fn job_cancel_button(&self, ui: &mut egui::Ui, cancel: &std::sync::Arc<std::sync::atomic::AtomicBool>) {
        use std::sync::{Arc, atomic::Ordering};

        // Reserve the first slot even for long job names. Keep just
        // this control above floating tools and modal backdrops.
        let size = egui::vec2(156.0, 18.0);
        let (slot, _) = ui.allocate_exact_size(size, Sense::hover());
        let area = egui::Area::new(egui::Id::unique("studio.job_cancel"))
            .order(egui::Order::Foreground)
            .fixed_pos(slot.min)
            .default_size(size)
            .fade_in(false);
        ui.ctx().move_to_top(area.layer());
        area.show(ui.ctx(), |ui| {
            // A release after a job change must not target its successor.
            // Retain a weak reference to prevent address reuse between frames.
            ui.data_mut(|d| d.insert_temp(ui.scope_id(), Arc::downgrade(cancel)));
            ui.push_id(Arc::as_ptr(cancel), |ui| {
                let pending = cancel.load(Ordering::Acquire);
                let label = if pending {
                    self.settings.tr("Abbruch angefordert…", "Cancelling…")
                } else {
                    self.settings.tr("Berechnung abbrechen", "Cancel calculation")
                };
                let button = egui::Button::new(RichText::new(label).size(12.0))
                    .min_size(size);
                if ui.add_enabled(!pending, button)
                    .on_hover_text(self.settings.tr(
                        "Nur die laufende Berechnung abbrechen.",
                        "Cancel only the current calculation.",
                    ))
                    .on_disabled_hover_text(self.settings.tr(
                        "Warten auf das Ende der Berechnung.",
                        "Waiting for the calculation to stop.",
                    ))
                    .clicked()
                {
                    cancel.store(true, Ordering::Release);
                    ui.ctx().request_repaint();
                }
            });
        });
    }

    fn ui_project_dialog(&mut self, ctx: &egui::Context, commands: &mut Vec<UiCommand>) {
        if self.project_dialog.is_none() { return; }
        let snap = self.backend.snapshot();
        if self.project_dialog.as_ref().is_some_and(|d| d.epoch != snap.project_epoch) || capture_active(&snap) {
            self.project_dialog = None;
        }
        let de = self.settings.saved.language == crate::preferences::Language::Deutsch;
        let tr = |de_text, en_text| if de { de_text } else { en_text };
        let Some(dlg) = &mut self.project_dialog else {
            return;
        };
        let is_save = dlg.mode == ProjectDialogMode::Save;
        let title = if is_save { tr("Projekt speichern", "Save Project") } else { tr("Projekt öffnen", "Open Project") };
        let mut close = false;
        let mut submit = false;

        egui::Modal::new(egui::Id::unique(("project-dialog", dlg.epoch, dlg.request)))
            .show(ctx, |ui| {
                ui.set_width(440.0);
                ui.heading(title);
                if is_save {
                    let was_compact = dlg.compact;
                    let previous_suggestion = if was_compact { &dlg.suggested_compact_path } else { &dlg.suggested_full_path };
                    dlg.path_edited |= dlg.path != *previous_suggestion;
                    ui.radio_value(&mut dlg.compact, false, tr("Vollständig", "Full project"));
                    ui.label(tr("Inklusive Originalpunktwolken, TSDF und Messverlauf; externe Kameradateien werden nicht eingebettet.", "Includes original clouds, TSDF and measurement history; external camera files are not embedded."));
                    ui.add_enabled_ui(!snap.scene.is_empty(), |ui| {
                        ui.radio_value(&mut dlg.compact, true, tr("Nur aktueller Stand als neue Datei", "Current state only as a new file"));
                    });
                    if dlg.compact != was_compact && !dlg.path_edited {
                        dlg.path = if dlg.compact { dlg.suggested_compact_path.clone() } else { dlg.suggested_full_path.clone() };
                    }
                    if snap.scene.is_empty() {
                        ui.label(tr("Leere Szene: Nur vollständiges Speichern möglich.", "Empty scene: only full project saving is available."));
                    }
                    ui.label(tr("Ohne Originale, TSDF, Zeitleiste, Iterationsarchive und Aufnahmeverweise. Bestehende Dateien werden nie überschrieben; der Projektpfad bleibt unverändert.", "Without originals, TSDF, timeline, iteration archives or recording references. Existing files are never overwritten; the project path stays unchanged."));
                    if let Some(sizes) = snap.project_sizes.filter(|s| s.request == dlg.request) {
                        ui.label(tr("Schätzung (Stand bei Dialogöffnung)", "Estimate (state when dialog opened)"));
                        ui.label(format!("{}: {} · {}: {}", tr("Vollständig", "Full"), project_size_label(sizes.full_bytes), tr("Aktueller Stand", "Current state"), project_size_label(sizes.compact_bytes)));
                    } else if snap.active_job.is_some() {
                        ui.label(tr("Größen werden einmalig ermittelt …", "Estimating sizes once …"));
                    } else {
                        ui.label(tr("Größenschätzung nicht verfügbar. Zum erneuten Ermitteln Dialog neu öffnen.", "Size estimate unavailable. Reopen the dialog to estimate again."));
                    }
                } else {
                    ui.label(tr("Gespeichertes .raptor-proj-Projekt öffnen.", "Open a saved .raptor-proj project."));
                    if !dlg.recovery.is_empty() {
                        ui.separator();
                        ui.strong(tr("Wiederherstellung · Neueste zuerst", "Recovery · Newest first"));
                        ui.small(tr("Sicherung auswählen und als neues Projekt speichern.", "Choose a backup, then save as a new project."));
                        egui::ScrollArea::vertical().max_height(120.).show(ui, |ui| {
                            for path in &dlg.recovery {
                                let kind = if path.extension().is_some_and(|s| s == "o3dt") { tr("Scan", "Scan") } else { tr("Projekt", "Project") };
                                let label = format!("{kind} · {}", path.file_name().unwrap_or_default().to_string_lossy());
                                if ui.selectable_label(std::path::Path::new(&dlg.path) == path, label).on_hover_text(path.display().to_string()).clicked() {
                                    dlg.path = path.display().to_string();
                                    dlg.path_edited = true;
                                }
                            }
                        });
                    }
                }
                ui.add_space(8.0);
                ui.horizontal(|ui| {
                    let resp = ui.add(
                        egui::TextEdit::singleline(&mut dlg.path)
                            .desired_width(ui.available_width() - 82.0)
                            .hint_text("scan_session.raptor-proj"),
                    );
                    dlg.path_edited |= resp.changed();
                    if resp.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter)) {
                        submit = true;
                    }
                    if ui.button(tr("Durchsuchen …", "Browse…")).clicked()
                        && let Some(chosen) = native_project_file_dialog(is_save, &dlg.path)
                    {
                        dlg.path = chosen;
                        dlg.path_edited = true;
                    }
                });
                ui.add_space(10.0);
                ui.columns(2, |cols| {
                    if secondary_button(&mut cols[0], tr("Abbrechen", "Cancel"), true).clicked() {
                        close = true;
                    }
                    let ok_label = title;
                    if primary_button(&mut cols[1], ok_label, !dlg.path.trim().is_empty() && snap.active_job.is_none() && !(is_save && dlg.compact && snap.scene.is_empty())).clicked()
                    {
                        submit = true;
                    }
                });
            });

        if ctx.input(|i| i.key_pressed(Key::Escape)) {
            close = true;
        }
        let current = self.backend.snapshot();
        if current.project_epoch != dlg.epoch || capture_active(&current) { close = true; }
        if submit && !close && current.active_job.is_none() && !(is_save && dlg.compact && current.scene.is_empty()) {
            let trimmed = dlg.path.trim();
            if !trimmed.is_empty() {
                let path = PathBuf::from(trimmed);
                if is_save && dlg.compact {
                    commands.push(UiCommand::Project(ProjectCmd::SaveCompactCopy { path, epoch: dlg.epoch }));
                } else if is_save {
                    commands.push(UiCommand::Project(ProjectCmd::SaveProject(path)));
                } else {
                    commands.push(UiCommand::Project(ProjectCmd::OpenProject(path)));
                }
                close = true;
            }
        }
        if close {
            self.project_dialog = None;
        }
    }
}

impl eframe::App for RaptorStudioApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.window_state.update_from_ctx(ui.ctx());
        let now = Instant::now();
        let dt = (now - self.last_frame).as_secs_f32().clamp(0.0, 0.1);
        self.last_frame = now;
        let time_secs = self.start_time.elapsed().as_secs_f64();

        self.backend.tick(dt);
        self.drain_events();
        let mut snap = self.backend.snapshot();
        self.observe_project(&snap);
        if self.dashboard.is_some() && self.show_dashboard(ui, &snap) {
            paint_toasts(ui.ctx(), &self.toasts);
            self.pace_frame(ui, &snap);
            return;
        }
        self.mesh_panel.sync_snapshot(&snap);
        let in_focused = self.wizard.open || self.benchmark_panel.open;
        if self.calibration_release_pending && !in_focused && self.stage == WorkflowStage::Scan {
            self.set_idle_suspended(false);
        }

        let active_cloud_id = snap.active_node.filter(|id| {
            snap.scene
                .iter()
                .any(|n| n.id == *id && n.kind == SceneNodeKind::PointCloud)
        });
        let selected_points = self.viewport.selected_point_count(snap.project_epoch, active_cloud_id, self.backend.as_ref());

        let mut commands = Vec::new();
        self.scan_panel.advance_finish(&snap, &mut commands);
        let mut fit_node = None;

        if capture_active(&snap) {
            self.set_stage(WorkflowStage::Scan, &snap, &mut commands);
        }
        let export_dialog = self.export_panel.dialog_open();
        self.export_panel.poll_dialog(ui.ctx(), &snap, &mut commands);
        self.sync_operation(&snap, &mut commands);
        let allow_settings = !in_focused && !self.scene_tree.cut_open() && !export_dialog && !self.preset_modal() && !capture_active(&snap)
            && self.project_dialog.is_none();
        if !allow_settings { self.settings.open = false; }
        if self.stage != WorkflowStage::Scan || !allow_settings || self.settings.open || self.wizard.open {
            self.scan_panel.close_gallery();
        }
        let gallery_open = self.scan_panel.gallery_open();
        if !gallery_open && allow_settings && !self.settings.open && ui.ctx().input_mut(|i| i.consume_key(egui::Modifiers::COMMAND, Key::Comma)) {
            self.settings.begin();
        }
        if !in_focused && !gallery_open && !self.scene_tree.cut_open() && !export_dialog && !self.settings.open && !self.preset_modal() && self.project_dialog.is_none() {
            self.handle_shortcuts(ui.ctx(), &snap, selected_points, &mut commands, &mut fit_node);
        }

        let header_frame = Frame::new()
            .fill(PANEL_BG)
            .stroke(Stroke::new(1.0, BORDER_SUBTLE))
            .inner_margin(Margin::symmetric(12, 3));
        egui::Panel::top("studio_header")
            .frame(header_frame)
            .exact_size(36.0)
            .show(ui, |ui| {
                ui.horizontal_centered(|ui| {
                    let narrow = ui.available_width() < 1130.;
                    let gear = self.settings.tr("Einstellungen (Strg+,)", "Preferences (Ctrl+,)");
                    let tip = if allow_settings { gear } else { self.settings.tr("Zuerst Aufnahme beenden und Dialoge schließen", "Stop capture and close dialogs first") };
                    if icon_toggle_button(ui, Icon::Settings, "", self.settings.open, ACCENT_CYAN)
                        .on_hover_text(tip).clicked() && allow_settings { self.settings.begin(); }
                    ui.image((self.brand.id(), Vec2::splat(26.0)))
                        .on_hover_text("Open3DScan");
                    ui.label(RichText::new("Open3DScan").strong().size(14.0).color(TEXT_PRIMARY));
                    ui.add_space(10.0);
                    ui.add_space(6.0);
                    ui.add_enabled_ui(self.can_open_switcher(&snap), |ui| {
                        if icon_toggle_button(ui, Icon::FolderOpen, if narrow { "" } else { self.settings.tr("Öffnen", "Open") }, false, ACCENT_CYAN)
                            .on_hover_text(self.settings.tr("Meine Scans – Projekt öffnen (Strg+O)", "My scans – open project (Ctrl+O)"))
                            .on_disabled_hover_text(self.settings.tr("Zuerst Aufnahme, Aufgabe oder Dialog beenden.", "Finish capture, job or dialog first."))
                            .clicked()
                        {
                            self.open_switcher(&snap, &mut commands);
                        }
                    });
                    let save_tip = self.settings.tr("Speicherumfang und Größen wählen (Strg+Shift+S); Strg+S speichert vollständig am bekannten Pfad.", "Choose save scope and sizes (Ctrl+Shift+S); Ctrl+S saves the full project at its known path.");
                    ui.add_enabled_ui(!capture_active(&snap) && snap.active_job.is_none(), |ui| {
                        let resp = icon_toggle_button(ui, Icon::Save, if narrow { "" } else { self.settings.tr("Speichern", "Save") }, false, ACCENT_CYAN)
                            .on_hover_text(save_tip);
                        if resp.clicked() {
                            self.open_project_dialog(ProjectDialogMode::Save, &snap);
                        }
                    });

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 6.0;

                        let warn_err_count = snap
                            .logs
                            .iter()
                            .filter(|l| matches!(l.level, LogLevel::Warn | LogLevel::Error))
                            .count();
                        let console = self.settings.tr("Konsole", "Console");
                        let console_label = if warn_err_count > 0 {
                            format!("{console} ({warn_err_count})")
                        } else {
                            console.to_owned()
                        };
                        if icon_toggle_button(
                            ui,
                            Icon::Terminal,
                            if narrow { "" } else { &console_label },
                            self.show_console,
                            if warn_err_count > 0 {
                                STATUS_YELLOW
                            } else {
                                ACCENT_CYAN
                            },
                        )
                        .on_hover_text("Toggle Console Drawer (`)")
                        .clicked()
                        {
                            self.show_console = !self.show_console;
                        }

                        if icon_toggle_button(
                            ui,
                            if self.stage == WorkflowStage::Scan { Icon::Camera } else { Icon::FolderOpen },
                            if narrow { "" } else if self.stage == WorkflowStage::Scan {
                                self.settings.tr("Kamera", "Camera HUD")
                            } else { self.settings.tr("Projektbaum", "Features") },
                            self.show_camera_hud,
                            ACCENT_CYAN,
                        )
                        .on_hover_text(self.settings.tr("Rechte Seitenleiste (H)", "Right sidebar (H)"))
                        .clicked()
                        {
                            self.show_camera_hud = !self.show_camera_hud;
                        }

                        if self.stage == WorkflowStage::Scan && !in_focused && !narrow {
                            ui.add_space(2.0);
                            let (col, txt) = if snap.device.connected {
                                (
                                    STATUS_GREEN,
                                    format!(
                                        "{} · {:.0} fps",
                                        snap.device.product_name, snap.device.fps
                                    ),
                                )
                            } else {
                                (STATUS_RED, "Scanner Offline".into())
                            };
                            status_pill(ui, &txt, col);
                        }
                    });
                });
            });

        self.workspace_ribbon(ui, &snap, &mut commands, &mut fit_node);
        if self.stage == WorkflowStage::Mesh {
            let mesh = crate::hole_tool::HoleTool::target(&snap)
                .and_then(|node| self.backend.mesh_buffer(node.id));
            self.interaction.hole_tool.sync(ui.ctx(), &snap, mesh);
        }

        // 2. Always-Visible Slim Bottom Status Strip
        let status_frame = Frame::new()
            .fill(PANEL_BG)
            .stroke(Stroke::new(1.0, BORDER_SUBTLE))
            .inner_margin(Margin::symmetric(12, 3));
        egui::Panel::bottom("studio_status_bar")
            .frame(status_frame)
            .exact_size(26.0)
            .show(ui, |ui| {
                ui.horizontal_centered(|ui| {
                    // Left: active job progress OR latest log line (clickable to open console)
                    if let Some(job) = &snap.active_job {
                        if let Some(cancel) = &snap.job_cancel {
                            self.job_cancel_button(ui, cancel);
                        }
                        ui.label(
                            RichText::new(&job.label)
                                .size(11.0)
                                .strong()
                                .color(ACCENT_CYAN),
                        );
                        if let Some(frac) = job.fraction {
                            ui.add(
                                egui::ProgressBar::new(frac)
                                    .desired_width(140.0)
                                    .desired_height(13.0)
                                    .show_percentage(),
                            );
                        } else {
                            ui.spinner();
                        }
                    } else if let Some(last) = snap.logs.last() {
                        let dot_col = match last.level {
                            LogLevel::Info => ACCENT_CYAN,
                            LogLevel::Warn => STATUS_YELLOW,
                            LogLevel::Error => STATUS_RED,
                        };
                        let (dot_r, _) = ui.allocate_exact_size(Vec2::splat(8.0), Sense::hover());
                        ui.painter().circle_filled(dot_r.center(), 3.0, dot_col);
                        // Width is in characters, not UTF-8 bytes (e.g. „Fläche“).
                        let preview = match last.message.char_indices().nth(72) {
                            Some((end, _)) => format!("{}…", &last.message[..end]),
                            None => last.message.clone(),
                        };
                        if ui
                            .add(
                                egui::Label::new(
                                    RichText::new(preview)
                                        .monospace()
                                        .size(11.0)
                                        .color(TEXT_SECONDARY),
                                )
                                .sense(Sense::click()),
                            )
                            .on_hover_text("Click to toggle Console")
                            .clicked()
                        {
                            self.show_console = !self.show_console;
                        }
                    } else {
                        ui.label(RichText::new("Ready").size(11.0).color(TEXT_MUTED));
                    }

                    // Right: active node metrics + camera navigation hint
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(
                            RichText::new(
                                if self.stage == WorkflowStage::Scan { "MMB Orbit · RMB Pan · Scroll Zoom · F Fit · C Detach Cam" }
                                else { "MMB Orbit · RMB Pan · Scroll Zoom · F Fit" },
                            )
                            .size(10.5)
                            .color(TEXT_DISABLED),
                        );
                        if let Some(active) = snap
                            .active_node
                            .and_then(|id| snap.scene.iter().find(|n| n.id == id))
                        {
                            ui.separator();
                            let dx = (active.bounds_mm[1][0] - active.bounds_mm[0][0]).max(0.0);
                            let dy = (active.bounds_mm[1][1] - active.bounds_mm[0][1]).max(0.0);
                            let dz = (active.bounds_mm[1][2] - active.bounds_mm[0][2]).max(0.0);
                            ui.label(
                                RichText::new(format!(
                                    "{} · {} pts · {} tris · {dx:.0}×{dy:.0}×{dz:.0} mm",
                                    active.name,
                                    format_count(active.vertex_count),
                                    format_count(active.triangle_count),
                                ))
                                .monospace()
                                .size(10.8)
                                .color(TEXT_MUTED),
                            );
                        }
                    });
                });
            });

        // 3. Collapsible Console Drawer (above Status Bar)
        if self.show_console {
            let console_frame = Frame::new()
                .fill(WELL_BG)
                .stroke(Stroke::new(1.0, BORDER_SUBTLE))
                .inner_margin(Margin::symmetric(12, 8));
            egui::Panel::bottom("studio_console_drawer")
                .frame(console_frame)
                .resizable(true)
                .default_size(150.0)
                .min_size(90.0)
                .max_size(340.0)
                .show(ui, |ui| {
                    self.console.ui(ui, &snap);
                });
        }

        // 4. Left Studio Sidebar: Anchored Scene Outliner (top) + Scrollable Stage Inspector (bottom)
        use ribbon::catalog::Tool::{FusionCloud, Generate, Reconstruct, SmoothFusion};
        let compact_sidebar = matches!(self.inspected_tool(), Some(FusionCloud | Generate | Reconstruct | SmoothFusion | ribbon::catalog::Tool::Paint));
        let sidebar_frame = Frame::new()
            .fill(PANEL_BG)
            .stroke(Stroke::new(1.0, BORDER_SUBTLE))
            .inner_margin(Margin::symmetric(10, 10));
        self.scene_tree.set_cut_context(
            self.stage.workspace() == crate::panels::Workspace::Studio,
            self.inspected_tool().is_some() || self.viewport.seam_open() || self.settings.open
                || self.project_dialog.is_some() || export_dialog || self.preset_modal(),
        );
        egui::Panel::left("studio_left_sidebar")
            .frame(sidebar_frame)
            .resizable(true)
            .default_size(316.0)
            .min_size(268.0)
            .max_size(420.0)
            .show(ui, |ui| {
                let section = self.scan_section();
                let mut pctx = PanelCtx {
                    snap: &snap,
                    commands: &mut commands,
                    fit_node: &mut fit_node,
                    selected_points,
                    interaction: &mut self.interaction,
                };

                let de = self.settings.saved.language == crate::preferences::Language::Deutsch;
                if self.wizard.open {
                    self.wizard.show_inline(ui, &snap, &mut commands, de);
                    if !self.wizard.open {
                        self.close_focused_workspace(self.stage);
                    }
                } else if self.benchmark_panel.open {
                    self.benchmark_panel.show_sidebar(ui, &snap, de);
                    if !self.benchmark_panel.open {
                        self.close_focused_workspace(self.stage);
                    }
                } else if self.stage == WorkflowStage::Scan {
                    let mut profile = self.settings.saved.capture;
                    self.scan_panel.ui(ui, &mut pctx, section, de, &mut profile, &mut self.scene_tree);
                    let recording = pctx.commands.iter().find_map(|cmd| match cmd {
                        UiCommand::Capture(CaptureCmd::SetRecording(value)) => Some(*value),
                        _ => None,
                    }).unwrap_or(self.settings.saved.recording);
                    if (profile != self.settings.saved.capture || recording != self.settings.saved.recording)
                        && allow_settings && !self.settings.open
                        && let Err(error) = self.settings.save_capture(profile, recording)
                    {
                        let label = self.settings.tr("Aufnahmeprofil nicht gespeichert", "Capture profile not saved");
                        self.toasts.push(Toast { level: LogLevel::Error, message: format!("{label}: {error}"), created: Instant::now() });
                    }
                } else {
                    if compact_sidebar && !self.settings.saved.floating_tools && ui.available_height() < 600. {
                        ui.collapsing(self.settings.tr("Szenenobjekte", "Scene objects"), |ui| self.scene_tree.ui(ui, &mut pctx, de));
                    } else {
                        self.scene_tree.ui(ui, &mut pctx, de);
                    }
                    if let Some(index) = self.scene_tree.paint_request.take() {
                        self.execute_tool(ribbon::catalog::Tool::Paint, &snap, &mut commands, &mut fit_node);
                        if let Some(mut editor) = crate::paint::get(ui.ctx()) {
                            editor.active = index;
                            crate::paint::put(ui.ctx(), editor);
                        }
                    }
                    self.inspector_ui(ui, &snap, &mut commands, &mut fit_node, selected_points);
                }
            });

        if self.scene_tree.take_export_request(&snap) {
            self.execute_tool(ribbon::catalog::Tool::ExportObject, &snap, &mut commands, &mut fit_node);
        }

        // 5. Acquisition and inspection have separate panel widths and scroll positions.
        if self.show_camera_hud && !self.wizard.open && !self.benchmark_panel.open {
            let scanning = self.stage == WorkflowStage::Scan;
            let right_frame = Frame::new()
                .fill(PANEL_BG)
                .stroke(Stroke::new(1.0, BORDER_SUBTLE))
                .inner_margin(Margin::symmetric(10, 10));
            egui::Panel::right(if scanning { "studio_right_camera_hud" } else { "studio_feature_tree" })
                .frame(right_frame)
                .resizable(true)
                .default_size(296.0)
                .min_size(250.0)
                .max_size(400.0)
                .show(ui, |ui| {
                    egui::ScrollArea::vertical()
                        .id_salt(("right_hud_scroll", scanning))
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            if scanning {
                                self.camera_pip.ui(ui, self.backend.as_ref(), &snap.device, &snap.markers);
                            } else {
                                crate::panels::scene_tree::feature_tree(ui, &snap, &mut commands,
                                    self.settings.saved.language == crate::preferences::Language::Deutsch);
                            }
                        });
                });
        }

        // 6. Full-Bleed Center 3D Vulkan Viewport
        self.viewport.export_preview = self.stage == WorkflowStage::Export;
        self.viewport.german = self.settings.saved.language == crate::preferences::Language::Deutsch;
        let tool = self.inspected_tool();
        self.viewport.whole_cloud_tool = matches!(tool, Some(FusionCloud | Generate | Reconstruct | SmoothFusion));
        let viewport_commands = commands.len();
        let show_selection_tools = self.stage != WorkflowStage::Scan;
        // Only replace the display buffer, never the source used by commands.
        self.viewport.offline_preview = match tool {
            Some(SmoothFusion) => self.mesh_panel.smoothing_source(&snap),
            Some(FusionCloud) => self.edit_panel.fusion_source(&snap),
            _ => None,
        }.filter(|&source| Some(source) != snap.active_node || selected_points == 0);
        if self.viewport.offline_preview.is_none() || tool != Some(FusionCloud) || !self.edit_panel.show_fusion(&snap) {
            snap.fusion_preview = None;
        }
        if self.viewport.offline_preview.is_some() {
            if tool == Some(SmoothFusion) { self.mesh_panel.show_smoothing(&mut snap); }
            snap.selection_tool = SelectionTool::None;
        }
        if !show_selection_tools { self.scan_panel.preview_timeline(&mut snap); }
        egui::CentralPanel::default()
            .frame(Frame::NONE)
            .show(ui, |ui| {
                if self.wizard.open {
                    self.wizard
                        .render_viewport(&mut self.viewport, ui, self.render_state.as_ref());
                } else if self.benchmark_panel.open {
                    self.benchmark_panel
                        .render_viewport(&mut self.viewport, ui, self.render_state.as_ref());
                } else {
                    self.viewport.ui(
                        ui,
                        self.render_state.as_ref(),
                        self.backend.as_ref(),
                        &snap,
                        &mut commands,
                        time_secs,
                        show_selection_tools,
                        &mut self.interaction,
                        &self.settings.saved,
                    );
                }
            });

        if matches!(self.inspected_tool(), Some(ribbon::catalog::Tool::Quality | ribbon::catalog::Tool::Outliers | ribbon::catalog::Tool::Islands))
            && commands[viewport_commands..].iter().any(|cmd| matches!(cmd,
                UiCommand::Edit(EditCmd::InvertSelection { .. } | EditCmd::SelectBody { .. } | EditCmd::SelectPoints { .. } | EditCmd::ClearSelection { .. })
                | UiCommand::Scene(SceneCmd::SetSelectionTool(SelectionTool::Box | SelectionTool::Brush { .. } | SelectionTool::ConnectedBody | SelectionTool::Lasso))))
        {
            self.edit_panel.keep_selection();
            self.finish_operation(&snap, &mut commands, false);
        }
        if std::mem::take(&mut self.viewport.request_delete) && selected_points > 0 {
            self.execute_tool(ribbon::catalog::Tool::DeletePoints, &snap, &mut commands, &mut fit_node);
        }
        if std::mem::take(&mut self.export_panel.request_dashboard) {
            self.open_switcher(&snap, &mut commands);
        }
        self.ui_project_dialog(ui.ctx(), &mut commands);
        if std::mem::take(&mut self.scan_panel.request_settings) && allow_settings {
            self.settings.begin_scanners();
        }
        self.settings.show(ui.ctx(), &snap, &mut commands);
        if self.stage != WorkflowStage::Scan || self.settings.open || self.wizard.open || self.benchmark_panel.open || self.scan_panel.gallery_open() {
            commands.retain(|c| !matches!(c, UiCommand::Capture(CaptureCmd::ListenForStart(_))));
            if snap.device.idle_start_enabled {
                commands.push(UiCommand::Capture(CaptureCmd::CancelStartListener));
            }
        }
        if self.settings.take_calibration_imported() {
            self.scan_panel.calibrations.invalidate();
        }
        if std::mem::take(&mut self.settings.launch_calibration) {
            self.open_calibration(&snap, &mut commands);
            ui.ctx().request_repaint();
        }

        if let Some(id) = fit_node {
            self.viewport.fit_node(&snap, id);
        }

        for cmd in commands {
            if matches!(cmd, UiCommand::Capture(CaptureCmd::SetRecording(_))) && capture_active(&snap) {
                continue;
            }
            if transport(&cmd) && (self.stage != WorkflowStage::Scan || self.wizard.open || self.benchmark_panel.open) {
                continue;
            }
            let show = match &cmd {
                UiCommand::Scene(SceneCmd::ShowArchivedVariant(request)) => Some(*request),
                _ => None,
            };
            let paint_apply = self.inspected_tool() == Some(ribbon::catalog::Tool::Paint)
                && matches!(&cmd, UiCommand::Mesh(scan_api::MeshCmd::Rebuild {
                    action: scan_api::RebuildAction::Apply, ..
                }));
            let result = self.backend.send(cmd);
            if paint_apply && result.is_ok() {
                crate::paint::applied(ui.ctx());
                self.finish_operation(&snap, &mut Vec::new(), false);
            }
            self.mesh_panel.show_send_result(show, &result);
            if let Err(err) = result {
                eprintln!("[ERROR] {err}");
                self.toasts.push(Toast {
                    level: LogLevel::Error,
                    message: err,
                    created: Instant::now(),
                });
            }
        }

        // 7. Non-blocking floating toast notifications
        paint_toasts(ui.ctx(), &self.toasts);
        self.pace_frame(ui, &snap);
    }

    fn on_exit(&mut self) {
        if self.smoke_frames_remaining.is_none() {
            self.window_state.save();
        }
        if self.stage == WorkflowStage::Scan {
            let _ = self.backend.send(UiCommand::Capture(CaptureCmd::StopScan));
        }
    }
}

impl RaptorStudioApp {
    fn pace_frame(&mut self, ui: &egui::Ui, snap: &scan_api::AppStateSnapshot) {
        // Profile-paced live UI; input and notifications remain responsive; 4 Hz background polling when idle
        if matches!(
            snap.device.session_state,
            ScanSessionState::Scanning | ScanSessionState::Paused
        ) || !self.toasts.is_empty()
        {
            let delay = scan_backend::current_preview_profile().delay_ms;
            if delay == 0 || !self.toasts.is_empty() {
                ui.ctx().request_repaint();
            } else {
                ui.ctx().request_repaint_after(Duration::from_millis(delay));
            }
        } else {
            ui.ctx().request_repaint_after(Duration::from_millis(250));
        }

        if let Some(rem) = &mut self.smoke_frames_remaining {
            if *rem == 0 {
                ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
            } else {
                *rem -= 1;
                ui.ctx().request_repaint();
            }
        }
    }

}

fn native_project_file_dialog(save: bool, current: &str) -> Option<String> {
    let mut zenity = Command::new("zenity");
    zenity.arg("--file-selection");
    if save {
        zenity
            .arg("--save")
            .arg("--confirm-overwrite")
            .arg("--title=Save Raptor Project");
    } else {
        zenity.arg("--title=Open Raptor Project");
    }
    if !current.trim().is_empty() {
        zenity.arg(format!("--filename={}", current.trim()));
    }
    zenity.arg("--file-filter=Raptor Project (*.raptor-proj) | *.raptor-proj");
    if !save { zenity.arg("--file-filter=Open3DScan Recovery | *.o3dp *.o3dt"); }
    zenity.arg("--file-filter=All files | *");
    if let Ok(out) = zenity.output()
        && out.status.success()
    {
        let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
        if !s.is_empty() {
            return Some(s);
        }
    }

    let mut kdialog = Command::new("kdialog");
    if save {
        kdialog.arg("--getsavefilename");
    } else {
        kdialog.arg("--getopenfilename");
    }
    kdialog.arg(if current.trim().is_empty() {
        "scan_session.raptor-proj"
    } else {
        current.trim()
    });
    kdialog.arg(if save { "*.raptor-proj|Raptor Project" } else { "*.raptor-proj *.o3dp *.o3dt|Open3DScan" });
    if let Ok(out) = kdialog.output()
        && out.status.success()
    {
        let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
        if !s.is_empty() {
            return Some(s);
        }
    }
    None
}

fn paint_stage_tab(
    ui: &mut egui::Ui,
    stage: WorkflowStage,
    active: bool,
    enabled: bool,
    label: &str,
) -> egui::Response {

    let text_col = if active {
        Color32::WHITE
    } else if enabled {
        TEXT_SECONDARY
    } else {
        TEXT_DISABLED
    };
    let galley = ui.painter().layout_no_wrap(
        label.to_string(),
        egui::FontId::proportional(11.8),
        text_col,
    );
    let width = 8.0 + 13.0 + 5.0 + galley.size().x + 9.0;
    let sense = if enabled {
        Sense::click()
    } else {
        Sense::hover()
    };
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(width, 25.0), sense);

    let fill = if active {
        ACCENT_ACTIVE_BG
    } else if enabled && resp.hovered() {
        SURFACE_HOVER
    } else {
        Color32::TRANSPARENT
    };
    let stroke = if active {
        Stroke::new(1.0, ACCENT_CYAN)
    } else {
        Stroke::NONE
    };

    ui.painter().rect_filled(rect, 5.0, fill);
    if stroke != Stroke::NONE {
        ui.painter()
            .rect_stroke(rect, 5.0, stroke, StrokeKind::Inside);
    }

    let icon_col = if active {
        ACCENT_CYAN
    } else if enabled && resp.hovered() {
        Color32::WHITE
    } else if enabled {
        TEXT_MUTED
    } else {
        TEXT_DISABLED
    };
    let icon_rect = Rect::from_center_size(
        Pos2::new(rect.left() + 14.5, rect.center().y),
        Vec2::splat(13.0),
    );
    paint_icon(ui.painter(), icon_rect, stage.icon(), icon_col);

    ui.painter().galley(
        Pos2::new(rect.left() + 25.0, rect.center().y - galley.size().y * 0.5),
        galley,
        text_col,
    );

    resp
}

fn paint_toasts(ctx: &egui::Context, toasts: &[Toast]) {
    if toasts.is_empty() {
        return;
    }
    let screen = ctx.content_rect();
    let painter = ctx.layer_painter(egui::LayerId::new(
        egui::Order::Foreground,
        egui::Id::unique("raptor_toasts"),
    ));

    let mut y = screen.bottom() - 36.0;
    for toast in toasts.iter().rev() {
        let (accent, tag) = match toast.level {
            LogLevel::Info => (ACCENT_CYAN, "INFO"),
            LogLevel::Warn => (STATUS_YELLOW, "WARN"),
            LogLevel::Error => (STATUS_RED, "ERROR"),
        };
        let galley = painter.layout(
            toast.message.clone(),
            egui::FontId::proportional(12.0),
            TEXT_PRIMARY,
            320.0,
        );
        let pad_x = 12.0;
        let pad_y = 8.0;
        let w = (galley.size().x + pad_x * 2.0 + 46.0).clamp(220.0, 380.0);
        let h = (galley.size().y + pad_y * 2.0).max(34.0);
        let rect = Rect::from_min_max(
            Pos2::new(screen.right() - w - 16.0, y - h),
            Pos2::new(screen.right() - 16.0, y),
        );

        painter.rect_filled(rect, 7.0, CARD_BG);
        painter.rect_stroke(
            rect,
            7.0,
            Stroke::new(1.0, BORDER_CRISP),
            StrokeKind::Inside,
        );
        // Left accent bar
        let bar = Rect::from_min_max(rect.min, Pos2::new(rect.left() + 3.5, rect.bottom()));
        painter.rect_filled(bar, 2.0, accent);

        painter.text(
            Pos2::new(rect.left() + 12.0, rect.center().y),
            Align2::LEFT_CENTER,
            tag,
            egui::FontId::monospace(10.0),
            accent,
        );
        painter.galley(
            Pos2::new(rect.left() + 52.0, rect.center().y - galley.size().y * 0.5),
            galley,
            TEXT_PRIMARY,
        );
        y -= h + 8.0;
    }
}
