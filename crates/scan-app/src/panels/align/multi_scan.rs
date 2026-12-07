//! Multi-Scan Registration & Merge tool:
//! - Split-Screen 2-Scan Marker / Point-Pair alignment (click Left -> click Right)
//! - Automatic Multi-Scan ICP / Auto-Marker / Global registration
//! - Unified Voxel Merge into a single point cloud ready for Meshing

use std::collections::HashSet;

use egui::RichText;
use scan_api::{AlignMethod, EditCmd, SceneNodeId, SceneNodeKind, UiCommand};

use crate::interaction::pair_color;
use crate::panels::PanelCtx;
use crate::theme::{ACCENT_CYAN, STATUS_GREEN, STATUS_YELLOW, TEXT_MUTED};
use crate::ui_kit::{
    card, format_count, labeled_slider, primary_button, secondary_button, section_title,
    segmented_pills,
};

pub struct MultiScanTool {
    selected_sources: HashSet<SceneNodeId>,
    method: AlignMethod,
    refine_icp_after_pairs: bool,
    merge_voxel_mm: f32,
}

impl Default for MultiScanTool {
    fn default() -> Self {
        Self {
            selected_sources: HashSet::new(),
            method: AlignMethod::AutoFeature,
            refine_icp_after_pairs: true,
            merge_voxel_mm: 0.30,
        }
    }
}

impl MultiScanTool {
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>) {
        ctx.interaction.force_grid = false;
        ctx.interaction.preview_transform = None;

        let clouds: Vec<(SceneNodeId, String, usize)> = ctx
            .snap
            .scene
            .iter()
            .filter(|n| n.kind == SceneNodeKind::PointCloud)
            .map(|n| (n.id, n.name.clone(), n.vertex_count))
            .collect();

        // Prune deleted nodes from selection & split-screen references
        self.selected_sources
            .retain(|id| clouds.iter().any(|(cid, _, _)| cid == id));
        if let Some(lid) = ctx.interaction.split_align.left_node
            && !clouds.iter().any(|(cid, _, _)| *cid == lid)
        {
            ctx.interaction.split_align.left_node = None;
            ctx.interaction.split_align.clear_picks();
        }
        if let Some(rid) = ctx.interaction.split_align.right_node
            && !clouds.iter().any(|(cid, _, _)| *cid == rid)
        {
            ctx.interaction.split_align.right_node = None;
            ctx.interaction.split_align.clear_picks();
        }

        // Card 1: Split-Screen Marker / Point-Pair Alignment
        card(ui, |ui| {
            section_title(ui, "Split-Screen Marker / Point Align");
            ui.label(
                RichText::new("View two scans side-by-side and click matching markers (1st left, 1st right, 2nd left, 2nd right...).")
                    .size(10.8)
                    .color(TEXT_MUTED),
            );
            ui.add_space(5.0);

            let can_split = clouds.len() >= 2;
            let split_active = ctx.interaction.split_align.active;
            let split_btn_label = if split_active {
                "Exit Split-Screen View"
            } else if can_split {
                "Open Split-Screen Pair Align"
            } else {
                "Need at least 2 scans"
            };
            if primary_button(ui, split_btn_label, can_split || split_active).clicked() {
                if split_active {
                    ctx.interaction.split_align.active = false;
                } else {
                    ctx.interaction.split_align.active = true;
                    if ctx.interaction.split_align.left_node.is_none()
                        || ctx.interaction.split_align.right_node.is_none()
                    {
                        ctx.interaction.split_align.left_node = clouds.first().map(|c| c.0);
                        ctx.interaction.split_align.right_node = clouds.get(1).map(|c| c.0);
                        ctx.interaction.split_align.clear_picks();
                    }
                    ctx.interaction.split_align.fit_left_pending = true;
                    ctx.interaction.split_align.fit_right_pending = true;
                }
            }

            if can_split {
                ui.add_space(6.0);
                let left_name = ctx
                    .interaction
                    .split_align
                    .left_node
                    .and_then(|id| clouds.iter().find(|c| c.0 == id).map(|c| c.1.as_str()))
                    .unwrap_or("Select Reference");
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Left (Ref):").size(11.0).color(ACCENT_CYAN));
                    egui::ComboBox::from_id_salt("split_left_scan_combo")
                        .selected_text(left_name)
                        .width(ui.available_width())
                        .show_ui(ui, |ui| {
                            for (id, name, _) in &clouds {
                                if ui
                                    .selectable_label(
                                        ctx.interaction.split_align.left_node == Some(*id),
                                        name,
                                    )
                                    .clicked()
                                {
                                    ctx.interaction.split_align.left_node = Some(*id);
                                    ctx.interaction.split_align.clear_picks();
                                    ctx.interaction.split_align.fit_left_pending = true;
                                }
                            }
                        });
                });

                let right_name = ctx
                    .interaction
                    .split_align
                    .right_node
                    .and_then(|id| clouds.iter().find(|c| c.0 == id).map(|c| c.1.as_str()))
                    .unwrap_or("Select Moving");
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("Right (Mov):")
                            .size(11.0)
                            .color(STATUS_YELLOW),
                    );
                    egui::ComboBox::from_id_salt("split_right_scan_combo")
                        .selected_text(right_name)
                        .width(ui.available_width())
                        .show_ui(ui, |ui| {
                            for (id, name, _) in &clouds {
                                if ui
                                    .selectable_label(
                                        ctx.interaction.split_align.right_node == Some(*id),
                                        name,
                                    )
                                    .clicked()
                                {
                                    ctx.interaction.split_align.right_node = Some(*id);
                                    ctx.interaction.split_align.clear_picks();
                                    ctx.interaction.split_align.fit_right_pending = true;
                                }
                            }
                        });
                });

                ui.add_space(4.0);
                ui.checkbox(
                    &mut ctx.interaction.split_align.snap_to_markers,
                    "Snap clicks to 3D markers",
                );
                ui.checkbox(
                    &mut self.refine_icp_after_pairs,
                    "Refine alignment with ICP",
                );

                let mut remove_idx = None;
                if !ctx.interaction.split_align.pairs.is_empty() {
                    ui.add_space(4.0);
                    for (i, (lp, rp)) in ctx.interaction.split_align.pairs.iter().enumerate() {
                        let col = pair_color(i);
                        let l_tag = lp
                            .marker_index
                            .map(|m| format!("M#{}", m + 1))
                            .unwrap_or_else(|| "Pt".into());
                        let r_tag = rp
                            .marker_index
                            .map(|m| format!("M#{}", m + 1))
                            .unwrap_or_else(|| "Pt".into());
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(format!("#{}", i + 1))
                                    .monospace()
                                    .strong()
                                    .size(11.0)
                                    .color(col),
                            );
                            ui.label(
                                RichText::new(format!("L:{l_tag}  <->  R:{r_tag}"))
                                    .monospace()
                                    .size(10.5),
                            );
                            ui.with_layout(
                                egui::Layout::right_to_left(egui::Align::Center),
                                |ui| {
                                    if ui.small_button("×").clicked() {
                                        remove_idx = Some(i);
                                    }
                                },
                            );
                        });
                    }
                }
                if let Some(idx) = remove_idx {
                    ctx.interaction.split_align.pairs.remove(idx);
                }

                if ctx.interaction.split_align.pending_left.is_some() {
                    ui.label(
                        RichText::new("Waiting for matching click on RIGHT scan...")
                            .size(10.8)
                            .color(STATUS_YELLOW),
                    );
                } else if ctx.interaction.split_align.pending_right.is_some() {
                    ui.label(
                        RichText::new("Waiting for matching click on LEFT scan...")
                            .size(10.8)
                            .color(ACCENT_CYAN),
                    );
                }

                ui.add_space(5.0);
                let pair_count = ctx.interaction.split_align.pairs.len();
                let valid_pair_nodes = match (
                    ctx.interaction.split_align.left_node,
                    ctx.interaction.split_align.right_node,
                ) {
                    (Some(l), Some(r)) => l != r,
                    _ => false,
                };
                let can_align_pairs = valid_pair_nodes && pair_count >= 3;
                ui.columns(2, |cols| {
                    if primary_button(
                        &mut cols[0],
                        &format!("Align ({pair_count}/3+)"),
                        can_align_pairs,
                    )
                    .clicked()
                        && let (Some(reference), Some(moving)) = (
                            ctx.interaction.split_align.left_node,
                            ctx.interaction.split_align.right_node,
                        )
                    {
                        let pairs: Vec<([f32; 3], [f32; 3])> = ctx
                            .interaction
                            .split_align
                            .pairs
                            .iter()
                            .map(|(l, r)| (l.pos_mm, r.pos_mm))
                            .collect();
                        ctx.commands
                            .push(UiCommand::Edit(EditCmd::AlignPairByPoints {
                                reference,
                                moving,
                                pairs,
                                refine_icp: self.refine_icp_after_pairs,
                            }));
                        ctx.interaction.split_align.clear_picks();
                        ctx.interaction.split_align.active = false;
                        *ctx.fit_node = Some(reference);
                    }
                    let has_any_pick = pair_count > 0
                        || ctx.interaction.split_align.pending_left.is_some()
                        || ctx.interaction.split_align.pending_right.is_some();
                    if secondary_button(&mut cols[1], "Clear Pairs", has_any_pick).clicked() {
                        ctx.interaction.split_align.clear_picks();
                    }
                });
            }
        });

        ui.add_space(8.0);

        // Card 2: Multi-Scan Selection, Auto Registration & Merge
        card(ui, |ui| {
            ui.horizontal(|ui| {
                section_title(ui, "Scans to Align / Merge");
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

            ui.add_space(8.0);
            section_title(ui, "Auto Registration");
            ui.add_space(3.0);
            let methods = [
                (AlignMethod::AutoFeature, "Auto ICP"),
                (AlignMethod::MarkerBased, "Auto Markers"),
                (AlignMethod::GlobalBundleRefine, "Global"),
            ];
            if let Some(m) = segmented_pills(ui, self.method, &methods) {
                self.method = m;
            }

            ui.add_space(6.0);
            let ordered_sources: Vec<SceneNodeId> = clouds
                .iter()
                .filter(|(id, _, _)| self.selected_sources.contains(id))
                .map(|(id, _, _)| *id)
                .collect();
            let count = ordered_sources.len();
            let ready = count >= 2;
            let btn_label = if ready {
                format!("Auto Align {count} Selected Scans")
            } else {
                "Select at least 2 scans".into()
            };
            if secondary_button(ui, &btn_label, ready).clicked() {
                ctx.commands.push(UiCommand::Edit(EditCmd::AlignScans {
                    sources: ordered_sources.clone(),
                    method: self.method,
                }));
            }
            if ready {
                ui.label(
                    RichText::new("First selected scan acts as fixed reference frame.")
                        .size(10.4)
                        .color(TEXT_MUTED),
                );
            }

            ui.add_space(8.0);
            ui.separator();
            ui.add_space(4.0);
            section_title(ui, "Merge Aligned Scans");
            labeled_slider(
                ui,
                "Merge Voxel Size",
                &mut self.merge_voxel_mm,
                0.05..=2.0,
                |v| format!("{v:.2} mm"),
            );
            let merge_label = if ready {
                format!("Merge {count} Scans into Unified Cloud")
            } else {
                "Select 2+ aligned scans to merge".into()
            };
            if primary_button(ui, &merge_label, ready).clicked() {
                ctx.commands.push(UiCommand::Edit(EditCmd::MergeScans {
                    sources: ordered_sources,
                    voxel_mm: self.merge_voxel_mm,
                }));
                ctx.interaction.split_align.active = false;
            }
            if ready {
                ui.label(
                    RichText::new("Creates a combined cloud ready for Meshing (Step 4).")
                        .size(10.4)
                        .color(STATUS_GREEN),
                );
            }
        });
    }
}
