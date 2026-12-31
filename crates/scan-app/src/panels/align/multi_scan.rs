//! Multi-Scan Registration & Merge tool:
//! - Split-Screen 2-Scan Marker / Point-Pair alignment (click Left -> click Right)
//! - Automatic Multi-Scan ICP / Auto-Marker / Global registration
//! - Unified Voxel Merge into a single point cloud ready for Meshing

use std::collections::HashSet;

use super::{Tool, Value, json, text};
use egui::RichText;
use scan_api::resolution::{MAX_VOXEL_MM, MIN_VOXEL_MM};
use scan_api::{AlignMethod, EditCmd, SceneNodeId, SceneNodeKind, UiCommand};

use crate::interaction::pair_color;
use crate::panels::PanelCtx;
use crate::theme::{ACCENT_CYAN, STATUS_GREEN, STATUS_YELLOW, TEXT_MUTED};
use crate::ui_kit::{
    card, format_count, labeled_slider, primary_button, secondary_button, section_title,
    segmented_pills,
};

pub struct MultiScanTool {
    source_epoch: Option<u64>,
    merge_revisions: std::collections::HashMap<SceneNodeId, u64>,
    selected_sources: HashSet<SceneNodeId>,
    method: AlignMethod,
    snap_to_markers: bool,
    refine_icp_after_pairs: bool,
    merge_voxel_mm: f32,
}

impl Default for MultiScanTool {
    fn default() -> Self {
        Self {
            source_epoch: None,
            merge_revisions: Default::default(),
            selected_sources: HashSet::new(),
            method: AlignMethod::AutoFeature,
            snap_to_markers: true,
            refine_icp_after_pairs: true,
            merge_voxel_mm: 0.30,
        }
    }
}

impl MultiScanTool {
    pub(super) fn parameters(&self, tool: Tool) -> Value {
        match tool {
            Tool::Multi => {
                json!({"snap_to_markers":self.snap_to_markers,"refine_icp":self.refine_icp_after_pairs})
            }
            Tool::Register => {
                let method = match self.method {
                    AlignMethod::AutoFeature => "icp",
                    AlignMethod::MarkerBased => "markers",
                    AlignMethod::GlobalBundleRefine => "global",
                    AlignMethod::ManualThreePoint => return json!({}),
                };
                json!({"method":method})
            }
            Tool::Merge => json!({"voxel_mm":self.merge_voxel_mm}),
            _ => json!({}),
        }
    }

    pub(super) fn restore(&mut self, tool: Tool, v: &Value, len: usize) -> bool {
        match (tool, len) {
            (Tool::Multi, 2) => {
                let (Some(snap), Some(refine)) =
                    (v["snap_to_markers"].as_bool(), v["refine_icp"].as_bool())
                else {
                    return false;
                };
                self.snap_to_markers = snap;
                self.refine_icp_after_pairs = refine;
            }
            (Tool::Register, 1) => {
                self.method = match v["method"].as_str() {
                    Some("icp") => AlignMethod::AutoFeature,
                    Some("markers") => AlignMethod::MarkerBased,
                    Some("global") => AlignMethod::GlobalBundleRefine,
                    _ => return false,
                };
            }
            (Tool::Merge, 1) => {
                let Some(mm) = v["voxel_mm"].as_f64() else {
                    return false;
                };
                if !(f64::from(MIN_VOXEL_MM)..=f64::from(MAX_VOXEL_MM)).contains(&mm) {
                    return false;
                }
                self.merge_voxel_mm = mm as f32;
            }
            _ => return false,
        }
        true
    }

    pub(super) fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, tool: Tool, de: bool) {
        let tr = text(de);
        ctx.interaction.force_grid = false;
        ctx.interaction.preview_transform = None;

        let merge = tool == Tool::Merge;
        let revision = |id| {
            ctx.snap
                .cloud_sources
                .iter()
                .find(|c| c.node == id)
                .map(|c| c.revision)
        };
        if self.source_epoch != Some(ctx.snap.project_epoch) {
            self.selected_sources.clear();
            self.merge_revisions.clear();
            self.source_epoch = Some(ctx.snap.project_epoch);
        }
        let mut clouds: Vec<(SceneNodeId, String, usize)> = ctx
            .snap
            .scene
            .iter()
            .filter(|n| n.kind == SceneNodeKind::PointCloud && n.visible && !n.locked)
            .map(|n| (n.id, n.name.clone(), n.vertex_count))
            .collect();

        // Hidden parents never re-enter through bulk selection or the split pair.
        if merge {
            ui.small(tr("Auch ausgeblendete Quellen lassen sich einzeln wählen. Gesperrte bleiben ausgeschlossen.",
                "Select hidden sources individually. Locked sources are excluded."));
        } else if ctx
            .snap
            .scene
            .iter()
            .any(|n| n.kind == SceneNodeKind::PointCloud && !n.visible)
        {
            ui.small(tr(
                "Nur sichtbare Punktwolken. Weitere Wolken im Szenenbaum einblenden.",
                "Only visible point clouds. Show more clouds in the scene tree.",
            ));
        }
        self.selected_sources
            .retain(|id| clouds.iter().any(|(cid, _, _)| cid == id));
        if let Some(lid) = ctx.interaction.split_align.left_node
            && !clouds.iter().any(|(cid, _, _)| *cid == lid)
        {
            ctx.interaction.split_align.left_node = None;
            ctx.interaction.split_align.active = false;
            ctx.interaction.split_align.clear_picks();
        }
        if let Some(rid) = ctx.interaction.split_align.right_node
            && !clouds.iter().any(|(cid, _, _)| *cid == rid)
        {
            ctx.interaction.split_align.right_node = None;
            ctx.interaction.split_align.active = false;
            ctx.interaction.split_align.clear_picks();
        }

        if tool == Tool::Multi {
            card(ui, |ui| {
                section_title(
                    ui,
                    tr(
                        "Punktpaare im geteilten Bild",
                        "Split-Screen Marker / Point Align",
                    ),
                );
                ui.label(
                    RichText::new(tr(
                        "Punktpaare abwechselnd links und rechts anklicken.",
                        "Pick matching points or markers, alternating left and right.",
                    ))
                    .size(10.8)
                    .color(TEXT_MUTED),
                );
                ui.add_space(5.0);

                let can_split = clouds.len() >= 2;
                let split_active = ctx.interaction.split_align.active;
                let split_btn_label = if split_active {
                    tr("Geteilte Ansicht schließen", "Exit Split-Screen View")
                } else if can_split {
                    tr("Geteilte Ansicht öffnen", "Open Split-Screen Pair Align")
                } else {
                    tr(
                        "Mindestens zwei Scans erforderlich",
                        "Need at least 2 scans",
                    )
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
                        .unwrap_or(tr("Referenz wählen", "Select Reference"));
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(tr("Links (Ref.):", "Left (Ref):"))
                                .size(11.0)
                                .color(ACCENT_CYAN),
                        );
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
                        .unwrap_or(tr("Scan wählen", "Select Moving"));
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(tr("Rechts (bew.):", "Right (Mov):"))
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
                        &mut self.snap_to_markers,
                        tr("An 3D-Markern einrasten", "Snap clicks to 3D markers"),
                    );
                    ui.checkbox(
                        &mut self.refine_icp_after_pairs,
                        tr("Mit ICP verfeinern", "Refine alignment with ICP"),
                    );

                    let mut remove_idx = None;
                    if !ctx.interaction.split_align.pairs.is_empty() {
                        ui.add_space(4.0);
                        for (i, (lp, rp)) in ctx.interaction.split_align.pairs.iter().enumerate() {
                            let col = pair_color(i);
                            let l_tag = lp
                                .marker_index
                                .map(|m| format!("M#{}", m + 1))
                                .unwrap_or_else(|| tr("Pkt", "Pt").into());
                            let r_tag = rp
                                .marker_index
                                .map(|m| format!("M#{}", m + 1))
                                .unwrap_or_else(|| tr("Pkt", "Pt").into());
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
                            RichText::new(tr(
                                "Passenden Punkt RECHTS wählen …",
                                "Waiting for matching click on RIGHT scan...",
                            ))
                            .size(10.8)
                            .color(STATUS_YELLOW),
                        );
                    } else if ctx.interaction.split_align.pending_right.is_some() {
                        ui.label(
                            RichText::new(tr(
                                "Passenden Punkt LINKS wählen …",
                                "Waiting for matching click on LEFT scan...",
                            ))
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
                            &format!("{} ({pair_count}/3+)", tr("Ausrichten", "Align")),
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
                        if secondary_button(
                            &mut cols[1],
                            tr("Paare löschen", "Clear Pairs"),
                            has_any_pick,
                        )
                        .clicked()
                        {
                            ctx.interaction.split_align.clear_picks();
                        }
                    });
                }
            });

            ctx.interaction.split_align.snap_to_markers = self.snap_to_markers;
            return;
        }
        let visible_count = clouds.len();
        if merge {
            clouds.extend(
                ctx.snap
                    .scene
                    .iter()
                    .filter(|n| n.kind == SceneNodeKind::PointCloud && !n.visible && !n.locked)
                    .map(|n| {
                        (
                            n.id,
                            format!("{} · {}", n.name, tr("ausgeblendet", "hidden")),
                            n.vertex_count,
                        )
                    }),
            );
            self.merge_revisions
                .retain(|id, rev| revision(*id) == Some(*rev) && clouds.iter().any(|c| c.0 == *id));
        }
        ctx.interaction.split_align.active = false;
        card(ui, |ui| {
            ui.horizontal(|ui| {
                section_title(ui, tr("Scans auswählen", "Select scans"));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.small_button(tr("Leeren", "Clear")).clicked() {
                        if merge {
                            self.merge_revisions.clear();
                        } else {
                            self.selected_sources.clear();
                        }
                    }
                    let all = if merge {
                        tr("Alle sichtbaren", "All visible")
                    } else {
                        tr("Alle", "All")
                    };
                    if ui.small_button(all).clicked() {
                        for (id, _, _) in &clouds[..visible_count] {
                            if merge {
                                if let Some(rev) = revision(*id) {
                                    self.merge_revisions.insert(*id, rev);
                                }
                            } else {
                                self.selected_sources.insert(*id);
                            }
                        }
                    }
                });
            });

            ui.add_space(4.0);
            if clouds.is_empty() {
                ui.label(
                    RichText::new(tr(
                        "Keine sichtbaren Punktwolken.",
                        "No visible point clouds.",
                    ))
                    .size(11.5)
                    .color(TEXT_MUTED),
                );
            } else {
                for (id, name, count) in &clouds {
                    let mut checked = if merge {
                        self.merge_revisions.contains_key(id)
                    } else {
                        self.selected_sources.contains(id)
                    };
                    ui.push_id((*id, revision(*id)), |ui| {
                        ui.horizontal(|ui| {
                            if ui
                                .add_enabled(
                                    !merge || revision(*id).is_some(),
                                    egui::Checkbox::new(&mut checked, name),
                                )
                                .changed()
                            {
                                if merge {
                                    if let Some(rev) = revision(*id).filter(|_| checked) {
                                        self.merge_revisions.insert(*id, rev);
                                    } else {
                                        self.merge_revisions.remove(id);
                                    }
                                } else if checked {
                                    self.selected_sources.insert(*id);
                                } else {
                                    self.selected_sources.remove(id);
                                }
                            }
                            ui.with_layout(
                                egui::Layout::right_to_left(egui::Align::Center),
                                |ui| {
                                    ui.label(
                                        RichText::new(format!(
                                            "{} {}",
                                            format_count(*count),
                                            tr("Pkt.", "pts")
                                        ))
                                        .monospace()
                                        .size(10.5)
                                        .color(TEXT_MUTED),
                                    );
                                },
                            );
                        })
                    });
                }
            }

            ui.add_space(8.0);
            let ordered_sources: Vec<SceneNodeId> = clouds
                .iter()
                .filter(|(id, _, _)| {
                    if merge {
                        self.merge_revisions.contains_key(id)
                    } else {
                        self.selected_sources.contains(id)
                    }
                })
                .map(|(id, _, _)| *id)
                .collect();
            let count = ordered_sources.len();
            let ready = count >= 2;
            if tool == Tool::Register {
                section_title(ui, tr("Automatisch registrieren", "Auto Registration"));
                ui.add_space(3.0);
                let methods = [
                    (AlignMethod::AutoFeature, "Auto ICP"),
                    (AlignMethod::MarkerBased, tr("Marker", "Auto Markers")),
                    (AlignMethod::GlobalBundleRefine, "Global"),
                ];
                if let Some(m) = segmented_pills(ui, self.method, &methods) {
                    self.method = m;
                }

                ui.add_space(6.0);
                if self.method != AlignMethod::MarkerBased {
                    ui.label(RichText::new(tr(
                        "In beiden Richtungen müssen mindestens 15 % der Stichprobe einen Nachbarn unter 5 mm haben. Sonst bleibt alles unverändert. Unter Multi-Scan Punktpaare wählen. Keine Genauigkeitsangabe.",
                        "At least 15 % of samples in each direction need a neighbour closer than 5 mm. Otherwise nothing moves. Choose point pairs under Multi-scan. This is not an accuracy estimate.",
                    )).small().color(TEXT_MUTED));
                }
                let btn_label = if ready {
                    if de {
                        format!("{count} Scans ausrichten")
                    } else {
                        format!("Auto Align {count} Selected Scans")
                    }
                } else {
                    tr("Mindestens zwei Scans wählen", "Select at least 2 scans").into()
                };
                if secondary_button(ui, &btn_label, ready).clicked() {
                    ctx.commands.push(UiCommand::Edit(EditCmd::AlignScans {
                        sources: ordered_sources,
                        method: self.method,
                    }));
                }
                if ready {
                    ui.label(
                        RichText::new(tr(
                            "Der erste markierte Scan in der Liste bleibt fest.",
                            "First selected scan acts as fixed reference frame.",
                        ))
                        .size(10.4)
                        .color(TEXT_MUTED),
                    );
                }

                return;
            }
            section_title(
                ui,
                tr("Ausgerichtete Scans vereinen", "Merge Aligned Scans"),
            );
            labeled_slider(
                ui,
                tr("Voxelgröße", "Merge Voxel Size"),
                &mut self.merge_voxel_mm,
                MIN_VOXEL_MM..=MAX_VOXEL_MM,
                |v| format!("{v:.2} mm"),
            );
            let pending = ctx.snap.cuts.iter().filter(|h| {
                ordered_sources.contains(&h.target) && h.steps.iter().any(|step| {
                    step.enabled && step.registration.as_ref().is_some_and(|fit| fit.needs_review)
                })
            }).map(|h| format!("#{}", h.target.0)).collect::<Vec<_>>();
            if !pending.is_empty() {
                ui.colored_label(STATUS_YELLOW, format!("{}: {}", tr("Registrierung prüfen", "Review registration"), pending.join(", ")));
                ui.small(tr("Vereinen verwendet die gespeicherte Lage. Im Projektbaum unter Bearbeitung prüfen.","Merge uses the saved placement. Check Edits in the project tree."));
            }
            let merge_label = if ready {
                if de {
                    format!("{count} Scans vereinen")
                } else {
                    format!("Merge {count} Scans into Unified Cloud")
                }
            } else {
                tr(
                    "Mindestens zwei ausgerichtete Scans wählen",
                    "Select 2+ aligned scans to merge",
                )
                .into()
            };
            let sources: Vec<_> = ordered_sources
                .into_iter()
                .map(|id| (id, self.merge_revisions[&id]))
                .collect();
            if ui
                .push_id((ctx.snap.project_epoch, &sources), |ui| {
                    primary_button(ui, &merge_label, ready)
                })
                .inner
                .clicked()
            {
                ctx.commands
                    .push(UiCommand::Edit(EditCmd::MergeCloudInputs {
                        project_epoch: ctx.snap.project_epoch,
                        sources,
                        voxel_mm: self.merge_voxel_mm,
                    }));
                ctx.interaction.split_align.active = false;
            }
            if ready {
                ui.label(
                    RichText::new(tr(
                        "Erzeugt eine gemeinsame Punktwolke für die Vernetzung.",
                        "Creates a combined cloud ready for Meshing (Step 4).",
                    ))
                    .size(10.4)
                    .color(STATUS_GREEN),
                );
            }
        });
    }
}
