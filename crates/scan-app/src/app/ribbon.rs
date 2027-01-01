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
fn group_width(tiles: &[Tool]) -> f32 {
    tiles.len().max(1) as f32 * TILE + 14.
}
const ROW: f32 = 80.;
const TABS: f32 = 32.;
const ANCHOR: f32 = 104.;
const DEFAULT: &[Tool] = &[Tool::Fit, Tool::Grid, Tool::Undo];

impl RaptorStudioApp {
    fn text(&self, (de, en): (&'static str, &'static str)) -> &'static str {
        self.settings.tr(de, en)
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
        let mut open_bench = false;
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
                let in_cal = self.wizard.open;
                let in_bench = self.benchmark_panel.open;
                let in_focused = in_cal || in_bench;
                ui.painter().text(
                    anchor.center() + vec2(0., 17.),
                    Align2::CENTER_CENTER,
                    if in_cal {
                        "Calib  ▾"
                    } else if in_bench {
                        "Bench  ▾"
                    } else {
                        match self.stage {
                            WorkflowStage::Scan => "Scan  ▾",
                            WorkflowStage::Export => "Export  ▾",
                            _ => "Studio  ▾",
                        }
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
                                Button::new(label).selected(!in_focused && st == self.stage),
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
                        Button::new(self.text(wizard.item().label)).selected(in_cal),
                    );
                    if button.clicked() {
                        action = Some(wizard);
                        ui.close();
                    }
                    if let Some(reason) = reason {
                        button.on_disabled_hover_text(reason);
                    }
                    let bench_enabled = !super::capture_active(s);
                    if ui
                        .add_enabled(
                            bench_enabled,
                            Button::new(self.settings.tr("Hardware-Benchmark", "Hardware Benchmark"))
                                .selected(in_bench),
                        )
                        .clicked()
                    {
                        open_bench = true;
                        ui.close();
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
                if in_focused {
                    let info_rect = Rect::from_min_max(
                        pos2(left + 16., bounds.top() + 8.),
                        pos2(bounds.right() - 16., bounds.bottom() - 8.),
                    );
                    ui.scope_builder(egui::UiBuilder::new().max_rect(info_rect), |ui| {
                        ui.vertical(|ui| {
                            let title = if in_cal {
                                self.settings.tr("CBR1 · Geführte Kalibrierung", "CBR1 · Guided Calibration")
                            } else {
                                self.settings.tr("Hardware- & Compute-Benchmark", "Hardware & Compute Benchmark")
                            };
                            let subtitle = if in_cal {
                                self.settings.tr(
                                    "Scanner-Modell (Gelb) auf Zielpose (Cyan) ausrichten · Arbeitsbereich über das Menü links wechseln",
                                    "Align live scanner model (yellow) onto target pose (cyan) · Switch workspace via the anchor menu on the left",
                                )
                            } else {
                                self.settings.tr(
                                    "Geführter 3D-Pfad (triangle-v1) & 30s CPU/Vulkan-Benchmark · Arbeitsbereich über das Menü links wechseln",
                                    "Guided 3D path (triangle-v1) & 30s CPU/Vulkan benchmark · Switch workspace via the anchor menu on the left",
                                )
                            };
                            ui.add_space(12.);
                            ui.label(RichText::new(title).strong().size(15.).color(TEXT_PRIMARY));
                            ui.add_space(4.);
                            ui.label(RichText::new(subtitle).size(11.5).color(TEXT_SECONDARY));
                        });
                    });
                    return;
                }
                let search = Rect::from_min_size(
                    pos2(bounds.right() - 174., bounds.top() + 4.),
                    vec2(162., 24.),
                );
                let tabs = Rect::from_min_max(
                    pos2(left + 8., bounds.top() + 3.),
                    pos2(search.left() - 6., y),
                );
                let mut tab_gap = Rect::NOTHING;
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
                        tab_gap =
                            Rect::from_min_max(pos2(ui.cursor().left(), tabs.top()), tabs.max);
                    });
                });
                let response = ui.put(
                    search,
                    Button::new(self.settings.tr("Werkzeuge suchen", "Find tools")).fill(WELL_BG),
                );
                self.menu(&response, ALL, s, &mut action);
                let strip = Rect::from_min_max(pos2(left + 5., y), bounds.max);
                let action_gap = self.action_strip(ui, strip, s, &mut action);
                self.workflow_hint(ui, s, [action_gap, tab_gap]);
            });
        self.edit_favorites(ui.ctx());
        if let Some(stage) = next {
            self.set_stage(stage, s, commands);
        }
        if let Some(t) = action {
            self.execute_tool(t, s, commands, fit);
        }
        if open_bench {
            self.open_benchmark(s, commands);
        }
    }
    fn action_strip(
        &mut self,
        ui: &mut Ui,
        strip: Rect,
        s: &AppStateSnapshot,
        action: &mut Option<Tool>,
    ) -> Rect {
        // Independent scroll regions keep favorites reachable even with many pins or a narrow window.
        let pins = self.ribbon.pins.trailing(self.stage.workspace());
        let section = match self.stage {
            WorkflowStage::Scan => Some(self.scan_section()),
            WorkflowStage::Export => Some(self.ribbon.export_tool.unwrap_or(Tool::ExportObject)),
            _ => None,
        };
        let visible = self.ribbon.pins.visible(self.stage.workspace());
        let workflow = groups(self.stage)
            .iter()
            .filter(|group| section.is_none_or(|id| group.1.contains(&id)))
            .map(|group| {
                let (mut tiles, mut items) = group.contents(&visible);
                if self.stage == WorkflowStage::Scan && capture_active(s) {
                    let live = |t: &Tool| matches!(t, Tool::Exposure | Tool::ScanDiagnostics);
                    tiles.retain(live);
                    items.retain(live);
                }
                (self.text(group.0), (tiles, items))
            })
            .collect::<Vec<_>>();
        let workflow_width = workflow
            .iter()
            .map(|(_, (tiles, _))| group_width(tiles))
            .sum::<f32>();
        let width = group_width(&pins).min(strip.width() * 0.43);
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
            let content = if favorites {
                group_width(&pins)
            } else {
                workflow_width
            };
            let overflow = content > region.width();
            let viewport = if overflow {
                region.shrink2(vec2(22., 0.))
            } else {
                region
            };
            // Cancel a held gesture when the target or its history cursor changes.
            let id = (
                favorites,
                self.stage,
                s.project_epoch,
                s.active_node,
                cursor,
            );
            ui.scope_builder(
                egui::UiBuilder::new().max_rect(viewport).id_salt(id),
                |ui| {
                    let scope = if favorites {
                        0
                    } else {
                        self.stage.step_number()
                    };
                    let jump = ui.scope_id().with((scope, "jump"));
                    let mut area = ScrollArea::horizontal().id_salt(scope);
                    if let Some(offset) = ui.data_mut(|d| d.remove_temp::<f32>(jump)) {
                        area = area.horizontal_scroll_offset(offset);
                    }
                    let scroll = area.auto_shrink([false, false]).show(ui, |ui| {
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
                                for (title, (tiles, items)) in &workflow {
                                    self.group(ui, s, title, tiles, items, action);
                                }
                            }
                        });
                    });
                    if overflow {
                        let end = (content - viewport.width()).max(0.);
                        for (left, glyph, hint, delta) in [
                            (
                                region.left(),
                                "‹",
                                self.settings.tr("Zurück", "Previous"),
                                -TILE,
                            ),
                            (
                                viewport.right(),
                                "›",
                                self.settings.tr("Weiter", "Next"),
                                TILE,
                            ),
                        ] {
                            let rect =
                                Rect::from_min_size(pos2(left, region.top()), vec2(22., ROW));
                            let next = (scroll.state.clamped_offset().x + delta).clamp(0., end);
                            let enabled = next != scroll.state.clamped_offset().x;
                            let resp = ui.interact(
                                rect,
                                ui.scope_id().with(glyph),
                                if enabled {
                                    Sense::click()
                                } else {
                                    Sense::hover()
                                },
                            );
                            let color = if !enabled {
                                TEXT_DISABLED
                            } else if resp.hovered() {
                                ACCENT_CYAN
                            } else {
                                TEXT_SECONDARY
                            };
                            ui.painter().text(
                                rect.center(),
                                Align2::CENTER_CENTER,
                                glyph,
                                FontId::proportional(24.),
                                color,
                            );
                            if resp.on_hover_text(hint).clicked() {
                                ui.data_mut(|d| d.insert_temp(jump, next));
                                ui.ctx().request_repaint();
                            }
                        }
                    }
                },
            );
        }
        Rect::from_min_max(
            strip.min + vec2(workflow_width, 0.),
            pos2(split, strip.bottom()),
        )
    }

    fn workflow_hint(&self, ui: &Ui, s: &AppStateSnapshot, gaps: [Rect; 2]) {
        let reason = match self.stage {
            WorkflowStage::Edit => self.missing(Tool::FusionCloud, s),
            WorkflowStage::Mesh => self
                .missing(Tool::Smooth, s)
                .or_else(|| {
                    self.mesh_panel.smooth_target(s).err().map(|why| {
                        if self.settings.saved.language == crate::preferences::Language::English {
                            "Smoothing off – choose a strength under Mesh.".to_owned()
                        } else {
                            why
                        }
                    })
                })
                .map(|why| format!("{} · {why}", self.text(Tool::Smooth.item().label))),
            _ => None,
        };
        if let Some(reason) = reason {
            // The disabled tile already explains this on hover. Never scroll for a hint.
            let font = egui::TextStyle::Small.resolve(ui.style());
            let hint = ui.painter().layout_no_wrap(reason, font, TEXT_MUTED);
            // Prefer the original slot, then the gap between the tabs and search.
            if let Some(gap) = gaps.into_iter().find(|r| r.width() >= hint.size().x + 24.) {
                let pos = gap.left_center() + vec2(12., -hint.size().y / 2.);
                ui.painter().galley(pos, hint, TEXT_MUTED);
            }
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
        let (rect, _) = ui.allocate_exact_size(vec2(group_width(tiles), ROW), Sense::hover());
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
            // Do not expose a partial label or clickable sliver at the scroll boundary.
            if !ui.clip_rect().expand(0.5).contains_rect(r) {
                continue;
            }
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
                    Tool::ConnectedBody => s.selection_tool == SelectionTool::ConnectedBody,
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
        )
        .intersect(ui.clip_rect());
        if footer.width() < TILE {
            return;
        }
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

#[cfg(test)]
mod layout_tests {
    use super::*;
    use scan_api::ScannerBackend;

    #[test]
    fn ui114_overflow_arrow_reveals_next_tile_without_moving_favorites() {
        let snap = scan_backend::MockScannerBackend::new().snapshot();
        let mut app = super::super::app_variant_tests::mesh_test_app(&snap);
        app.stage = WorkflowStage::Edit;
        let grid = app.text(Tool::Grid.item().label);
        let outliers = app.text(Tool::Outliers.item().label);
        let ctx = egui::Context::default();
        let mut frame = |events| {
            let mut out = ctx.run_ui(
                egui::RawInput {
                    events,
                    ..Default::default()
                },
                |ui| {
                    let strip = Rect::from_min_size(Pos2::ZERO, vec2(850., ROW));
                    let mut action = None;
                    app.action_strip(ui, strip, &snap, &mut action);
                    assert_eq!(action, None);
                },
            );
            out.textures_delta.clear();
            out.shapes
                .iter()
                .filter_map(|s| match &s.shape {
                    egui::Shape::Text(t) => Some((
                        t.galley.text().to_owned(),
                        t.galley.rect.center() + t.pos.to_vec2(),
                    )),
                    _ => None,
                })
                .collect::<std::collections::HashMap<_, _>>()
        };
        let before = frame(vec![]);
        assert!(!before.contains_key(outliers));
        let pos = before["›"];
        for pressed in [true, false] {
            frame(vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: egui::Modifiers::NONE,
                },
            ]);
        }
        let after = frame(vec![]);
        assert!(after.contains_key(outliers), "{after:?}");
        assert_eq!(before[grid], after[grid]);
    }

    #[test]
    fn ui114_mesh_hint_uses_tab_gap_and_matches_localized_tile_reason() {
        let snap = scan_backend::MockScannerBackend::new().snapshot();
        let mut app = super::super::app_variant_tests::mesh_test_app(&snap);
        app.stage = WorkflowStage::Mesh;
        app.settings.saved.language = crate::preferences::Language::English;
        let reason = app.missing(Tool::Smooth, &snap).unwrap();
        let tabs = Rect::from_min_size(pos2(600., 0.), vec2(580., TABS));
        let mut out = egui::Context::default().run_ui(Default::default(), |ui| {
            let strip = Rect::from_min_size(pos2(0., TABS), vec2(1390., ROW));
            let gap = app.action_strip(ui, strip, &snap, &mut None);
            app.workflow_hint(ui, &snap, [gap, tabs]);
        });
        out.textures_delta.clear();
        assert!(out.shapes.iter().any(|s| matches!(&s.shape, egui::Shape::Text(t)
            if t.galley.text().contains(&reason) && tabs.contains_rect(t.galley.rect.translate(t.pos.to_vec2())))));
    }

    #[test]
    fn ui114_ribbon_keeps_labels_inside_their_scroll_regions() {
        let snap = scan_backend::MockScannerBackend::new().snapshot();
        let mut app = super::super::app_variant_tests::mesh_test_app(&snap);
        for (stage, width) in [(WorkflowStage::Mesh, 1390.), (WorkflowStage::Edit, 850.)] {
            app.stage = stage;
            let ctx = egui::Context::default();
            let mut out = ctx.run_ui(Default::default(), |ui| {
                let strip = Rect::from_min_size(Pos2::ZERO, vec2(width, ROW));
                let gap = app.action_strip(ui, strip, &snap, &mut None);
                app.workflow_hint(ui, &snap, [gap, Rect::NOTHING]);
            });
            out.textures_delta.clear();
            let mut labels = vec![];
            for shape in &out.shapes {
                if let egui::Shape::Text(t) = &shape.shape {
                    let bounds = t.galley.rect.translate(t.pos.to_vec2());
                    if bounds.intersects(shape.clip_rect) {
                        assert!(
                            shape.clip_rect.expand(1.).contains_rect(bounds),
                            "{}: {:?} clipped by {:?}",
                            t.galley.text(),
                            bounds,
                            shape.clip_rect
                        );
                        labels.push(t.galley.text());
                    }
                }
            }
            assert!(labels.contains(&app.text(Tool::Grid.item().label)));
            assert!(labels.contains(&app.text(groups(stage)[0].1[0].item().label)));
        }
    }
}
