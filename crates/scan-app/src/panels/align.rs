//! Multi-scan registration & alignment panel.

use std::collections::HashSet;

use egui::RichText;
use scan_api::{AlignMethod, EditCmd, SceneNodeId, SceneNodeKind, UiCommand};

use super::PanelCtx;
use crate::theme::{ACCENT_CYAN, TEXT_MUTED};
use crate::ui_kit::{card, format_count, primary_button, section_title, segmented_pills};

pub struct AlignPanel {
    selected_sources: HashSet<SceneNodeId>,
    method: AlignMethod,
}

impl Default for AlignPanel {
    fn default() -> Self {
        Self {
            selected_sources: HashSet::new(),
            method: AlignMethod::AutoFeature,
        }
    }
}

impl AlignPanel {
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>) {
        let clouds: Vec<(SceneNodeId, String, usize)> = ctx
            .snap
            .scene
            .iter()
            .filter(|n| n.kind == SceneNodeKind::PointCloud)
            .map(|n| (n.id, n.name.clone(), n.vertex_count))
            .collect();

        // Prune deleted nodes from selection set
        self.selected_sources
            .retain(|id| clouds.iter().any(|(cid, _, _)| cid == id));

        card(ui, |ui| {
            ui.horizontal(|ui| {
                section_title(ui, "Scans to Align");
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.small_button("Clear").clicked() {
                        self.selected_sources.clear();
                    }
                    if ui.small_button("All").clicked() {
                        for (id, _, _) in &clouds {
                            self.selected_sources.insert(*id);
                        }
                    }
                });
            });

            ui.add_space(4.0);
            if clouds.is_empty() {
                ui.label(
                    RichText::new("No point clouds in scene.")
                        .size(11.5)
                        .color(TEXT_MUTED),
                );
            } else {
                for (id, name, count) in &clouds {
                    let mut checked = self.selected_sources.contains(id);
                    ui.horizontal(|ui| {
                        if ui.checkbox(&mut checked, name).changed() {
                            if checked {
                                self.selected_sources.insert(*id);
                            } else {
                                self.selected_sources.remove(id);
                            }
                        }
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.label(
                                RichText::new(format!("{} pts", format_count(*count)))
                                    .monospace()
                                    .size(10.5)
                                    .color(TEXT_MUTED),
                            );
                        });
                    });
                }
            }
        });

        ui.add_space(8.0);

        card(ui, |ui| {
            section_title(ui, "Registration Method");
            ui.add_space(3.0);
            let methods = [
                (AlignMethod::AutoFeature, "Auto ICP"),
                (AlignMethod::MarkerBased, "Markers"),
                (AlignMethod::ManualThreePoint, "3-Point"),
                (AlignMethod::GlobalBundleRefine, "Global"),
            ];
            if let Some(m) = segmented_pills(ui, self.method, &methods) {
                self.method = m;
            }

            ui.add_space(8.0);
            let count = self.selected_sources.len();
            let ready = count >= 2;
            let btn_label = if ready {
                format!("Align {count} Selected Scans")
            } else {
                "Select at least 2 scans".into()
            };
            if primary_button(ui, &btn_label, ready).clicked() {
                let sources: Vec<SceneNodeId> = self.selected_sources.iter().copied().collect();
                ctx.commands.push(UiCommand::Edit(EditCmd::AlignScans {
                    sources,
                    method: self.method,
                }));
            }
            if ready {
                ui.add_space(2.0);
                ui.label(
                    RichText::new("First selected scan acts as fixed reference frame.")
                        .size(10.8)
                        .color(ACCENT_CYAN),
                );
            }
        });
    }
}
