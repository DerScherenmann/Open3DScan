//! Studio scope: work mode → workflow → groups. Popup content never participates in layout.
use super::*;
use egui::{Button, FontId, Popup, PopupCloseBehavior, Response, ScrollArea, Ui, pos2, vec2};
use scan_api::{AppStateSnapshot, SceneNodeId};
mod actions;
pub(crate) mod catalog;
mod favorites;
mod inspector;
mod presets;
use crate::panels::Workspace;
use catalog::{ALL, Group, Interaction, Owner, Tool, groups};

#[derive(Default)]
pub(super) struct Ribbon {
    query: String,
    scan_tool: Option<Tool>,
    export_tool: Option<Tool>,
    last_studio: Option<WorkflowStage>,
    pins: favorites::Pins,
    editing: bool,
    inspector: inspector::Inspector,
}
const TILE: f32 = 104.;
const ROW: f32 = 80.;
const TABS: f32 = 32.;
const ANCHOR: f32 = 104.;
const DEFAULT: &[Tool] = &[Tool::Fit, Tool::Grid, Tool::Undo];

impl RaptorStudioApp {
    fn text(&self, (de, en): (&'static str, &'static str)) -> &'static str {
        self.settings.tr(de, en)
    }
    pub(super) fn object_tabs(
        &self,
        ui: &mut Ui,
        s: &AppStateSnapshot,
        commands: &mut Vec<UiCommand>,
        narrow: bool,
    ) {
        let width = (ui.available_width() - if narrow { 86. } else { 440. }).max(90.);
        ui.allocate_ui(vec2(width, 26.), |ui| {
            ScrollArea::horizontal()
                .id_salt("objects")
                .auto_shrink([false, true])
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        for n in &s.scene {
                            let active = s.active_node == Some(n.id);
                            let tab = ui
                                .push_id((s.project_epoch, n.id), |ui| {
                                    ui.add_sized(
                                        [146., 24.],
                                        Button::new(&n.name).truncate().selected(active),
                                    )
                                })
                                .inner;
                            if tab.on_hover_text(&n.name).clicked() {
                                commands.push(UiCommand::Scene(SceneCmd::SelectNode(Some(n.id))))
                            }
                        }
                    });
                });
        });
    }
    pub(super) fn scan_section(&self) -> Tool {
        self.ribbon.scan_tool.unwrap_or(Tool::CaptureMode)
    }

    pub(super) fn select_scan_section(&mut self, tool: Tool) {
        self.ribbon.scan_tool = Some(tool);
        self.scan_panel.jump_to = Some(tool);
    }

    pub(super) fn workspace_ribbon(
        &mut self,
        ui: &mut Ui,
        s: &AppStateSnapshot,
        commands: &mut Vec<UiCommand>,
        fit: &mut Option<SceneNodeId>,
    ) {
        let mut action = None;
        let mut next = None;
        let cloud = s
            .scene
            .iter()
            .any(|n| n.kind == SceneNodeKind::PointCloud && n.vertex_count > 0);
        let mesh = s
            .scene
            .iter()
            .any(|n| n.kind == SceneNodeKind::Mesh && n.triangle_count > 0);
        let workspace = self.stage.workspace();
        let available = |st| {
            (st == WorkflowStage::Scan || !capture_active(s))
                && Self::stage_enabled(st, cloud, mesh, !s.scene.is_empty())
        };
        if workspace == Workspace::Studio {
            self.ribbon.last_studio = Some(self.stage);
        }
        let studio = self
            .ribbon
            .last_studio
            .filter(|st| available(*st))
            .unwrap_or(if cloud || mesh || s.scene.is_empty() {
                WorkflowStage::Edit
            } else {
                WorkflowStage::Metrology
            });
        egui::Panel::top("studio_tools")
            .frame(Frame::new().fill(PANEL_BG))
            .exact_size(TABS + ROW)
            .show(ui, |ui| {
                let (bounds, _) =
                    ui.allocate_exact_size(vec2(ui.available_width(), ROW + TABS), Sense::hover());
                let anchor = Rect::from_min_size(bounds.min, vec2(ANCHOR, bounds.height()));
                let mode = ui.interact(anchor, ui.scope_id().with("mode"), Sense::click());
                if mode.hovered() {
                    ui.painter()
                        .rect_filled(anchor.shrink(4.), 4., SURFACE_HOVER);
                }
                ui.painter().image(
                    self.brand.id(),
                    Rect::from_center_size(anchor.center() - vec2(0., 14.), Vec2::splat(42.)),
                    Rect::from_min_max(pos2(0., 0.), pos2(1., 1.)),
                    egui::Color32::WHITE,
                );
                ui.painter().text(
                    anchor.center() + vec2(0., 17.),
                    Align2::CENTER_CENTER,
                    match self.stage {
                        WorkflowStage::Scan => "Scan  ▾",
                        WorkflowStage::Export => "Export  ▾",
                        _ => "Studio  ▾",
                    },
                    FontId::proportional(14.),
                    TEXT_PRIMARY,
                );
                Popup::menu(&mode).show(|ui| {
                    for (st, label) in [
                        (WorkflowStage::Scan, "Scan"),
                        (studio, "Studio"),
                        (WorkflowStage::Export, "Export"),
                    ] {
                        if ui
                            .add_enabled(
                                available(st),
                                Button::new(label).selected(st == self.stage),
                            )
                            .clicked()
                        {
                            next = Some(st);
                            ui.close();
                        }
                    }
                    ui.separator();
                    let wizard = Tool::CalibrationWizard;
                    let reason = self.missing(wizard, s);
                    let button = ui.add_enabled(
                        reason.is_none(),
                        Button::new(self.text(wizard.item().label)),
                    );
                    if button.clicked() {
                        action = Some(wizard);
                        ui.close();
                    }
                    if let Some(reason) = reason {
                        button.on_disabled_hover_text(reason);
                    }
                });
                mode.on_hover_text(
                    self.settings
                        .tr("Arbeitsbereich wechseln", "Switch workspace"),
                );
                let left = anchor.right();
                let y = bounds.top() + TABS;
                ui.painter()
                    .vline(left, bounds.y_range(), Stroke::new(1., BORDER_CRISP));
                ui.painter()
                    .hline(left..=bounds.right(), y, Stroke::new(1., BORDER_SUBTLE));
                ui.painter().hline(
                    bounds.x_range(),
                    bounds.bottom() - 1.,
                    Stroke::new(1., BORDER_CRISP),
                );
                let search = Rect::from_min_size(
                    pos2(bounds.right() - 174., bounds.top() + 4.),
                    vec2(162., 24.),
                );
                let tabs = Rect::from_min_max(
                    pos2(left + 8., bounds.top() + 3.),
                    pos2(search.left() - 6., y),
                );
                ui.scope_builder(egui::UiBuilder::new().max_rect(tabs), |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 3.;
                        if workspace != Workspace::Studio {
                            let section = if workspace == Workspace::Scan {
                                self.scan_section()
                            } else {
                                self.ribbon.export_tool.unwrap_or(Tool::ExportObject)
                            };
                            for Group(label, tiles, _) in groups(self.stage) {
                                if ui
                                    .selectable_label(tiles.contains(&section), self.text(*label))
                                    .clicked()
                                {
                                    if workspace == Workspace::Scan {
                                        self.select_scan_section(tiles[0]);
                                    } else if !tiles.contains(&section) {
                                        self.finish_operation(s, commands, false);
                                        self.ribbon.export_tool = Some(tiles[0]);
                                    }
                                }
                            }
                            return;
                        }
                        for st in WorkflowStage::ALL
                            .into_iter()
                            .filter(|&st| st.workspace() == Workspace::Studio)
                        {
                            let title = if tabs.width() < 460. {
                                ""
                            } else {
                                self.settings.stage(st, false)
                            };
                            let resp =
                                paint_stage_tab(ui, st, st == self.stage, available(st), title);
                            if resp.clicked() {
                                next = Some(st);
                            }
                            resp.on_hover_text(if available(st) {
                                self.settings.stage(st, true)
                            } else {
                                Self::stage_disabled_reason(st)
                            });
                        }
                    });
                });
                let response = ui.put(
                    search,
                    Button::new(self.settings.tr("Werkzeuge suchen", "Find tools")).fill(WELL_BG),
                );
                self.menu(&response, ALL, s, &mut action);
                let strip = Rect::from_min_max(pos2(left + 5., y), bounds.max);
                self.action_strip(ui, strip, s, &mut action);
            });
        self.edit_favorites(ui.ctx());
        if let Some(stage) = next {
            self.set_stage(stage, s, commands);
        }
        if let Some(t) = action {
            self.execute_tool(t, s, commands, fit);
        }
    }
    fn action_strip(
        &mut self,
        ui: &mut Ui,
        strip: Rect,
        s: &AppStateSnapshot,
        action: &mut Option<Tool>,
    ) {
        // Independent scroll regions keep favorites reachable even with many pins or a narrow window.
        let pins = self.ribbon.pins.trailing(self.stage.workspace());
        let width = (pins.len().max(1) as f32 * TILE + 14.).min(strip.width() * 0.43);
        let split = strip.right() - width;
        let cursor = s
            .timelines
            .iter()
            .find(|v| Some(v.node) == s.active_node)
            .map(|v| v.cursor);
        for favorites in [false, true] {
            let mut region = strip;
            if favorites {
                region.min.x = split;
            } else {
                region.max.x = split;
            }
            // Cancel a held gesture when the target or its history cursor changes.
            let id = (
                favorites,
                self.stage,
                s.project_epoch,
                s.active_node,
                cursor,
            );
            ui.scope_builder(egui::UiBuilder::new().max_rect(region).id_salt(id), |ui| {
                let scope = if favorites {
                    0
                } else {
                    self.stage.step_number()
                };
                ScrollArea::horizontal()
                    .id_salt(scope)
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 0.;
                            if favorites {
                                self.group(
                                    ui,
                                    s,
                                    self.settings.tr("Favoriten", "Favorites"),
                                    &pins,
                                    ALL,
                                    action,
                                );
                            } else {
                                self.workflow_groups(ui, s, action);
                            }
                        });
                    });
            });
        }
    }

    fn workflow_groups(&mut self, ui: &mut Ui, s: &AppStateSnapshot, action: &mut Option<Tool>) {
        let section = match self.stage {
            WorkflowStage::Scan => Some(self.scan_section()),
            WorkflowStage::Export => Some(self.ribbon.export_tool.unwrap_or(Tool::ExportObject)),
            _ => None,
        };
        let pins = self.ribbon.pins.visible(self.stage.workspace());
        for group in groups(self.stage) {
            if section.is_some_and(|id| !group.1.contains(&id)) {
                continue;
            }
            let (tiles, items) = group.contents(&pins);
            self.group(ui, s, self.text(group.0), &tiles, &items, action);
        }
        let reason = match self.stage {
            WorkflowStage::Edit => self.missing(Tool::FusionCloud, s),
            WorkflowStage::Mesh => self.mesh_panel.smooth_target(s).err()
                .map(|why| format!("{} · {why}", self.text(Tool::Smooth.item().label))),
            _ => None,
        };
        if let Some(reason) = reason {
            ui.add_space(12.);
            ui.label(RichText::new(reason).small().color(TEXT_MUTED));
        }
    }

    fn group(
        &mut self,
        ui: &mut Ui,
        s: &AppStateSnapshot,
        title: &str,
        tiles: &[Tool],
        items: &[Tool],
        action: &mut Option<Tool>,
    ) {
        let (rect, _) = ui.allocate_exact_size(
            vec2(tiles.len().max(1) as f32 * TILE + 14., ROW),
            Sense::hover(),
        );
        ui.painter().vline(
            if items == ALL {
                rect.left() + 1.
            } else {
                rect.right()
            },
            rect.shrink(7.).y_range(),
            Stroke::new(1., BORDER_CRISP),
        );
        for (i, &t) in tiles.iter().enumerate() {
            let r = Rect::from_min_size(rect.min + vec2(7. + i as f32 * TILE, 2.), vec2(TILE, 59.));
            let item = t.item();
            let reason = self.missing(t, s);
            let resp = ui.interact(
                r,
                ui.scope_id().with((title, t)),
                if reason.is_some() {
                    Sense::hover()
                } else {
                    Sense::click()
                },
            );
            let enabled = reason.is_none();
            let active = self.inspected_tool() == Some(t)
                || (self.stage == WorkflowStage::Scan && t == self.scan_section())
                || match t {
                    Tool::Grid => self.viewport.show_grid,
                    Tool::Manual => self.interaction.hole_tool.active,
                    Tool::Base => {
                        self.interaction.single_pick_mode == SinglePickMode::CoordThreePoint
                    }
                    Tool::BoxPick => matches!(s.selection_tool, SelectionTool::Box),
                    Tool::Lasso => matches!(s.selection_tool, SelectionTool::Lasso),
                    Tool::Brush => matches!(s.selection_tool, SelectionTool::Brush { .. }),
                    Tool::UV => s.shading_mode == ShadingMode::Textured,
                    Tool::Matcap => s.shading_mode == ShadingMode::Matcap,
                    Tool::Color => s.shading_mode == ShadingMode::VertexColor,
                    Tool::Solid => s.shading_mode == ShadingMode::Solid,
                    _ => false,
                };
            if enabled && (active || resp.hovered()) {
                ui.painter().rect_filled(
                    r.shrink(1.),
                    4.,
                    if resp.hovered() {
                        SURFACE_HOVER
                    } else {
                        ACCENT_ACTIVE_BG
                    },
                );
            }
            paint_icon(
                ui.painter(),
                Rect::from_center_size(pos2(r.center().x, r.top() + 15.), Vec2::splat(21.)),
                item.icon,
                if enabled { ACCENT_CYAN } else { TEXT_DISABLED },
            );
            let col = if enabled { TEXT_PRIMARY } else { TEXT_DISABLED };
            let label = self.text(item.label);
            let mut job = egui::text::LayoutJob::simple(
                label.into(),
                FontId::proportional(if label.len() > 24 { 10. } else { 11.5 }),
                col,
                TILE - 3.,
            );
            job.halign = egui::Align::Center;
            job.wrap.max_rows = 2;
            let galley = ui.painter().layout_job(job);
            ui.painter()
                .galley(pos2(r.center().x, r.top() + 29.), galley, col);
            if resp.clicked() {
                *action = Some(item.id);
            }
            egui::Tooltip::for_enabled(&resp).gap(23.).show(|ui| {
                ui.label(self.text(item.tip));
                if let Some(reason) = reason
                    && reason != self.text(item.tip)
                {
                    ui.small(reason);
                }
            });
            if !t.variants().is_empty() {
                let arrow = Rect::from_min_size(r.right_top() - vec2(22., 0.), vec2(22., 27.));
                let resp = ui.interact(
                    arrow,
                    ui.scope_id().with((title, t, "more")),
                    Sense::click(),
                );
                paint_icon(
                    ui.painter(),
                    arrow.shrink(5.),
                    Icon::ChevronDown,
                    if resp.hovered() {
                        ACCENT_CYAN
                    } else {
                        TEXT_SECONDARY
                    },
                );
                self.menu(&resp, t.variants(), s, action);
            }
        }
        let footer = Rect::from_min_max(
            pos2(rect.left() + 4., rect.bottom() - 19.),
            rect.right_bottom() - vec2(4., 1.),
        );
        let resp = ui.interact(footer, ui.scope_id().with(("group", title)), Sense::click());
        let col = if resp.hovered() {
            ACCENT_CYAN
        } else {
            TEXT_MUTED
        };
        let text = ui.painter().text(
            footer.center() - vec2(7., 0.),
            Align2::CENTER_CENTER,
            title,
            FontId::proportional(11.),
            col,
        );
        paint_icon(
            ui.painter(),
            Rect::from_center_size(text.right_center() + vec2(9., 0.), Vec2::splat(11.)),
            Icon::ChevronDown,
            col,
        );
        self.menu(&resp, items, s, action);
    }
}
