//! Hybrid Neutral Dark Studio shell for CrealityRaptorReverse:
//! - Top header bar with brand emblem, icon workflow stepper, hardware pill, and panel toggles
//! - Left sidebar cleanly split: anchored Scene Outliner (top) + scrollable Workflow Inspector (bottom)
//! - Right collapsible Camera HUD panel (Live IR/RGB preview, Working Distance gauge, Live Telemetry)
//! - Full-bleed center Vulkan 3D viewport with unobscured tracking banner & bottom glass toolbar
//! - Always-visible slim bottom Status Bar + collapsible Console drawer with log filtering

use std::time::{Duration, Instant};

use egui::{
    Align2, Color32, CornerRadius, Frame, Key, Margin, Pos2, Rect, RichText, Sense, Stroke,
    StrokeKind, Vec2,
};
use scan_api::{
    BackendEvent, CaptureCmd, EditCmd, LogLevel, ScannerBackend, ScanSessionState, SceneCmd,
    SceneNodeKind, SelectionTool, ShadingMode, UiCommand,
};

use crate::icons::{Icon, paint_icon};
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
    TEXT_SECONDARY, WELL_BG, apply_studio_theme,
};
use crate::ui_kit::{format_count, icon_toggle_button, status_pill};
use crate::viewport::ViewportWidget;
use crate::window_state::WindowState;

struct Toast {
    level: LogLevel,
    message: String,
    created: Instant,
}

pub struct RaptorStudioApp {
    backend: Box<dyn ScannerBackend>,
    render_state: Option<egui_wgpu::RenderState>,
    stage: WorkflowStage,
    show_camera_hud: bool,
    show_console: bool,
    viewport: ViewportWidget,
    scene_tree: SceneTreePanel,
    scan_panel: ScanPanel,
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
        backend: Box<dyn ScannerBackend>,
        window_state: WindowState,
        smoke_frames: Option<u32>,
    ) -> Self {
        apply_studio_theme(&cc.egui_ctx);

        let render_state = cc.wgpu_render_state.clone();
        let viewport = ViewportWidget::new(render_state.as_ref());

        let now = Instant::now();
        Self {
            backend,
            render_state,
            stage: WorkflowStage::Scan,
            show_camera_hud: true,
            show_console: false,
            viewport,
            scene_tree: SceneTreePanel::default(),
            scan_panel: ScanPanel::default(),
            edit_panel: EditPanel::default(),
            align_panel: AlignPanel::default(),
            mesh_panel: MeshPanel::default(),
            texture_panel: TexturePanel,
            metrology_panel: MetrologyPanel::default(),
            export_panel: ExportPanel::default(),
            camera_pip: CameraPipPanel::default(),
            console: StatusConsolePanel::default(),
            toasts: Vec::new(),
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
                    eprintln!("[ERROR] {m}");
                    self.toasts.push(Toast {
                        level: LogLevel::Error,
                        message: m,
                        created: now,
                    });
                }
                BackendEvent::NodeCreated(_)
                | BackendEvent::NodeUpdated(_)
                | BackendEvent::CameraFrameUpdated => {}
            }
        }
        self.toasts.retain(|t| t.created.elapsed().as_secs_f32() < 4.5);
        if self.toasts.len() > 5 {
            let drain = self.toasts.len() - 5;
            self.toasts.drain(..drain);
        }
    }

    fn stage_enabled(stage: WorkflowStage, has_cloud: bool, has_mesh: bool, has_any: bool) -> bool {
        match stage {
            WorkflowStage::Scan => true,
            WorkflowStage::Edit | WorkflowStage::Align | WorkflowStage::Mesh => has_cloud,
            WorkflowStage::Texture => has_mesh,
            WorkflowStage::Metrology | WorkflowStage::Export => has_any,
        }
    }

    fn stage_disabled_reason(stage: WorkflowStage) -> &'static str {
        match stage {
            WorkflowStage::Scan => "",
            WorkflowStage::Edit | WorkflowStage::Align | WorkflowStage::Mesh => {
                "Requires at least one non-empty point cloud"
            }
            WorkflowStage::Texture => "Requires a generated mesh",
            WorkflowStage::Metrology | WorkflowStage::Export => "Requires at least one scene node",
        }
    }

    fn set_stage(
        &mut self,
        next: WorkflowStage,
        snap: &scan_api::AppStateSnapshot,
        commands: &mut Vec<UiCommand>,
    ) {
        if self.stage == next {
            return;
        }
        self.stage = next;
        if next != WorkflowStage::Scan && snap.shading_mode == ShadingMode::ScanQuality {
            commands.push(UiCommand::Scene(SceneCmd::SetShadingMode(
                ShadingMode::Solid,
            )));
        }
    }

    fn handle_shortcuts(
        &mut self,
        ctx: &egui::Context,
        snap: &scan_api::AppStateSnapshot,
        selected_points: usize,
        commands: &mut Vec<UiCommand>,
        fit_node: &mut Option<scan_api::SceneNodeId>,
    ) {
        if ctx.egui_wants_keyboard_input() {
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
        ctx.input(|i| {
            let stage_keys = [
                (Key::Num1, WorkflowStage::Scan),
                (Key::Num2, WorkflowStage::Edit),
                (Key::Num3, WorkflowStage::Align),
                (Key::Num4, WorkflowStage::Mesh),
                (Key::Num5, WorkflowStage::Texture),
                (Key::Num6, WorkflowStage::Metrology),
                (Key::Num7, WorkflowStage::Export),
            ];
            for (k, st) in stage_keys {
                if i.key_pressed(k) && Self::stage_enabled(st, has_cloud, has_mesh, has_any) {
                    next_stage = Some(st);
                }
            }
            if i.key_pressed(Key::F) {
                *fit_node = snap.active_node;
            }
            if i.key_pressed(Key::R) {
                self.viewport.reset_camera(snap);
            }
            if i.key_pressed(Key::C) {
                self.viewport.follow_scan = !self.viewport.follow_scan;
            }
            if i.key_pressed(Key::G) {
                self.viewport.show_grid = !self.viewport.show_grid;
            }
            if i.key_pressed(Key::H) {
                self.show_camera_hud = !self.show_camera_hud;
            }
            if i.key_pressed(Key::Backtick) {
                self.show_console = !self.show_console;
            }
            if i.key_pressed(Key::Escape) && snap.selection_tool != SelectionTool::None {
                commands.push(UiCommand::Scene(SceneCmd::SetSelectionTool(
                    SelectionTool::None,
                )));
            }
            if (i.key_pressed(Key::Delete) || i.key_pressed(Key::Backspace))
                && self.stage != WorkflowStage::Scan
                && selected_points > 0
            {
                commands.push(UiCommand::Edit(EditCmd::DeleteSelectedPoints));
            }
        });
        if let Some(st) = next_stage {
            self.set_stage(st, snap, commands);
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
        let snap = self.backend.snapshot();

        let has_cloud = snap
            .scene
            .iter()
            .any(|n| n.kind == SceneNodeKind::PointCloud && n.vertex_count > 0);
        let has_mesh = snap
            .scene
            .iter()
            .any(|n| n.kind == SceneNodeKind::Mesh && n.triangle_count > 0);
        let has_any = !snap.scene.is_empty();

        let active_cloud_id = snap.active_node.filter(|id| {
            snap.scene
                .iter()
                .any(|n| n.id == *id && n.kind == SceneNodeKind::PointCloud)
        });
        let selected_points = active_cloud_id
            .and_then(|id| self.backend.point_cloud_buffer(id))
            .map(|b| b.selected.iter().filter(|&&s| s).count())
            .unwrap_or(0);

        let mut commands = Vec::new();
        let mut fit_node = None;

        self.handle_shortcuts(
            ui.ctx(),
            &snap,
            selected_points,
            &mut commands,
            &mut fit_node,
        );

        // 1. Sleek Top Studio Header Bar
        let header_frame = Frame::new()
            .fill(PANEL_BG)
            .stroke(Stroke::new(1.0, BORDER_SUBTLE))
            .inner_margin(Margin::symmetric(12, 6));
        egui::Panel::top("studio_header")
            .frame(header_frame)
            .exact_size(44.0)
            .show(ui, |ui| {
                ui.horizontal_centered(|ui| {
                    // Brand mark
                    let (logo_rect, _) =
                        ui.allocate_exact_size(Vec2::splat(20.0), Sense::hover());
                    paint_icon(ui.painter(), logo_rect, Icon::RaptorLogo, ACCENT_CYAN);
                    ui.label(
                        RichText::new("RAPTOR")
                            .strong()
                            .size(14.0)
                            .color(TEXT_PRIMARY),
                    );
                    ui.label(RichText::new("STUDIO").size(10.5).color(TEXT_MUTED));
                    ui.add_space(10.0);

                    // Segmented icon workflow pipeline bar
                    Frame::new()
                        .fill(WELL_BG)
                        .stroke(Stroke::new(1.0, BORDER_SUBTLE))
                        .corner_radius(CornerRadius::same(7))
                        .inner_margin(Margin::same(2))
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = 2.0;
                                for stage in WorkflowStage::ALL {
                                    let enabled =
                                        Self::stage_enabled(stage, has_cloud, has_mesh, has_any);
                                    let active = self.stage == stage;
                                    let resp = paint_stage_tab(ui, stage, active, enabled);
                                    if enabled && resp.clicked() {
                                        self.set_stage(stage, &snap, &mut commands);
                                    } else if !enabled {
                                        resp.on_hover_text(Self::stage_disabled_reason(stage));
                                    } else {
                                        resp.on_hover_text(format!(
                                            "{} (Shortcut: {})",
                                            stage.full_title(),
                                            stage.step_number()
                                        ));
                                    }
                                }
                            });
                        });

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 6.0;

                        let warn_err_count = snap
                            .logs
                            .iter()
                            .filter(|l| matches!(l.level, LogLevel::Warn | LogLevel::Error))
                            .count();
                        let console_label = if warn_err_count > 0 {
                            format!("Console ({warn_err_count})")
                        } else {
                            "Console".into()
                        };
                        if icon_toggle_button(
                            ui,
                            Icon::Terminal,
                            &console_label,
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
                            Icon::Camera,
                            "Camera HUD",
                            self.show_camera_hud,
                            ACCENT_CYAN,
                        )
                        .on_hover_text("Toggle Right Camera & Distance HUD Panel (H)")
                        .clicked()
                        {
                            self.show_camera_hud = !self.show_camera_hud;
                        }

                        ui.add_space(2.0);
                        let (col, txt) = if snap.device.connected {
                            (
                                STATUS_GREEN,
                                format!("{} · {:.0} fps", snap.device.product_name, snap.device.fps),
                            )
                        } else {
                            (STATUS_RED, "Scanner Offline".into())
                        };
                        status_pill(ui, &txt, col);
                    });
                });
            });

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
                        ui.label(
                            RichText::new(&job.label)
                                .size(11.0)
                                .strong()
                                .color(ACCENT_CYAN),
                        );
                        let frac = job.fraction.unwrap_or(0.5);
                        ui.add(
                            egui::ProgressBar::new(frac)
                                .desired_width(140.0)
                                .desired_height(13.0)
                                .show_percentage(),
                        );
                    } else if let Some(last) = snap.logs.last() {
                        let dot_col = match last.level {
                            LogLevel::Info => ACCENT_CYAN,
                            LogLevel::Warn => STATUS_YELLOW,
                            LogLevel::Error => STATUS_RED,
                        };
                        let (dot_r, _) = ui.allocate_exact_size(Vec2::splat(8.0), Sense::hover());
                        ui.painter().circle_filled(dot_r.center(), 3.0, dot_col);
                        let preview = if last.message.len() > 72 {
                            format!("{}…", &last.message[..72])
                        } else {
                            last.message.clone()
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
                            RichText::new("MMB Orbit · RMB Pan · Scroll Zoom · F Fit · C Detach Cam")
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
        let sidebar_frame = Frame::new()
            .fill(PANEL_BG)
            .stroke(Stroke::new(1.0, BORDER_SUBTLE))
            .inner_margin(Margin::symmetric(10, 10));
        egui::Panel::left("studio_left_sidebar")
            .frame(sidebar_frame)
            .resizable(true)
            .default_size(316.0)
            .min_size(268.0)
            .max_size(420.0)
            .show(ui, |ui| {
                let mut pctx = PanelCtx {
                    snap: &snap,
                    commands: &mut commands,
                    fit_node: &mut fit_node,
                    selected_points,
                };

                // Anchored Scene Outliner at top
                self.scene_tree.ui(ui, &mut pctx);

                ui.add_space(8.0);
                // Stage header strip separating Outliner from Contextual Inspector
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 6.0;
                    let (ir, _) = ui.allocate_exact_size(Vec2::splat(14.0), Sense::hover());
                    paint_icon(ui.painter(), ir, self.stage.icon(), ACCENT_CYAN);
                    ui.label(
                        RichText::new(self.stage.full_title())
                            .strong()
                            .size(12.5)
                            .color(TEXT_PRIMARY),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(
                            RichText::new(format!("STEP {}/7", self.stage.step_number()))
                                .monospace()
                                .size(10.0)
                                .color(TEXT_MUTED),
                        );
                    });
                });
                ui.add_space(4.0);

                // Dedicated scroll area for the active workflow inspector
                egui::ScrollArea::vertical()
                    .id_salt("left_inspector_scroll")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        match self.stage {
                            WorkflowStage::Scan => self.scan_panel.ui(ui, &mut pctx),
                            WorkflowStage::Edit => self.edit_panel.ui(ui, &mut pctx),
                            WorkflowStage::Align => self.align_panel.ui(ui, &mut pctx),
                            WorkflowStage::Mesh => self.mesh_panel.ui(ui, &mut pctx),
                            WorkflowStage::Texture => self.texture_panel.ui(ui, &mut pctx),
                            WorkflowStage::Metrology => self.metrology_panel.ui(ui, &mut pctx),
                            WorkflowStage::Export => self.export_panel.ui(ui, &mut pctx),
                        }
                        ui.add_space(8.0);
                    });
            });

        // 5. Right Collapsible Camera HUD Panel (never overlaps the 3D viewport)
        if self.show_camera_hud {
            let right_frame = Frame::new()
                .fill(PANEL_BG)
                .stroke(Stroke::new(1.0, BORDER_SUBTLE))
                .inner_margin(Margin::symmetric(10, 10));
            egui::Panel::right("studio_right_camera_hud")
                .frame(right_frame)
                .resizable(true)
                .default_size(296.0)
                .min_size(250.0)
                .max_size(400.0)
                .show(ui, |ui| {
                    egui::ScrollArea::vertical()
                        .id_salt("right_hud_scroll")
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            self.camera_pip.ui(
                                ui,
                                self.backend.as_ref(),
                                &snap.device,
                                &snap.markers,
                            );
                        });
                });
        }

        // 6. Full-Bleed Center 3D Vulkan Viewport
        let show_selection_tools = self.stage != WorkflowStage::Scan;
        egui::CentralPanel::default()
            .frame(Frame::NONE)
            .show(ui, |ui| {
                self.viewport.ui(
                    ui,
                    self.render_state.as_ref(),
                    self.backend.as_ref(),
                    &snap,
                    &mut commands,
                    time_secs,
                    show_selection_tools,
                )
            });

        if let Some(id) = fit_node {
            self.viewport.fit_node(&snap, id);
        }

        for cmd in commands {
            if let Err(err) = self.backend.send(cmd) {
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

        // Full-rate polling while scanning/armed/toasting; 4 Hz background polling when idle
        if matches!(
            snap.device.session_state,
            ScanSessionState::Scanning | ScanSessionState::Paused
        ) || !self.toasts.is_empty()
        {
            ui.ctx().request_repaint();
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

    fn on_exit(&mut self) {
        if self.smoke_frames_remaining.is_none() {
            self.window_state.save();
        }
        let _ = self.backend.send(UiCommand::Capture(CaptureCmd::StopScan));
    }
}

fn paint_stage_tab(
    ui: &mut egui::Ui,
    stage: WorkflowStage,
    active: bool,
    enabled: bool,
) -> egui::Response {
    let label = stage.short_label();
    let text_col = if active {
        Color32::WHITE
    } else if enabled {
        TEXT_SECONDARY
    } else {
        TEXT_DISABLED
    };
    let galley = ui
        .painter()
        .layout_no_wrap(label.to_string(), egui::FontId::proportional(11.8), text_col);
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
        painter.rect_stroke(rect, 7.0, Stroke::new(1.0, BORDER_CRISP), StrokeKind::Inside);
        // Left accent bar
        let bar = Rect::from_min_max(
            rect.min,
            Pos2::new(rect.left() + 3.5, rect.bottom()),
        );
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
