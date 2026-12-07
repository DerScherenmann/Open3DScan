//! Metrology & Reverse-Engineering inspector.

use std::path::PathBuf;

use scan_api::{MetrologyCmd, PrimitiveKind, UiCommand};

use super::PanelCtx;
use crate::ui_kit::{
    card, collapsible_card, labeled_slider, primary_button, secondary_button, section_title,
    segmented_pills, target_badge,
};

pub struct MetrologyPanel {
    primitive_kind: PrimitiveKind,
    slice_axis: usize,
    slice_offset_mm: f32,
    step_path: String,
}

impl Default for MetrologyPanel {
    fn default() -> Self {
        Self {
            primitive_kind: PrimitiveKind::Sphere,
            slice_axis: 1,
            slice_offset_mm: 20.0,
            step_path: "reference.step".into(),
        }
    }
}

impl MetrologyPanel {
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>) {
        let active_node = ctx
            .snap
            .active_node
            .and_then(|id| ctx.snap.scene.iter().find(|n| n.id == id));
        let active = active_node.map(|n| n.id);

        target_badge(ui, "Active Target", active_node.map(|n| n.name.as_str()));
        ui.add_space(8.0);

        // Card 1: Primitive Fitting
        card(ui, |ui| {
            section_title(ui, "Primitive Fitting");
            ui.add_space(3.0);
            let kinds = [
                (PrimitiveKind::Plane, "Plane"),
                (PrimitiveKind::Sphere, "Sphere"),
                (PrimitiveKind::Cylinder, "Cyl"),
                (PrimitiveKind::Cone, "Cone"),
            ];
            if let Some(k) = segmented_pills(ui, self.primitive_kind, &kinds) {
                self.primitive_kind = k;
            }
            ui.add_space(6.0);
            if primary_button(ui, "Fit Primitive", active.is_some()).clicked()
                && let Some(target) = active
            {
                ctx.commands
                    .push(UiCommand::Metrology(MetrologyCmd::FitPrimitive {
                        target,
                        kind: self.primitive_kind,
                    }));
            }
        });

        ui.add_space(8.0);

        // Card 2: Datum & Deviation
        card(ui, |ui| {
            section_title(ui, "Datum & Deviation");
            ui.add_space(3.0);
            if secondary_button(ui, "3-2-1 Datum Align", active.is_some()).clicked()
                && let Some(target) = active
            {
                ctx.commands
                    .push(UiCommand::Metrology(MetrologyCmd::DatumAlign321 { target }));
            }
            ui.add_space(4.0);
            if secondary_button(ui, "Compute Deviation Heatmap", active.is_some()).clicked()
                && let Some(scan) = active
            {
                ctx.commands
                    .push(UiCommand::Metrology(MetrologyCmd::ComputeDeviationMap {
                        scan,
                        reference: scan,
                    }));
            }
        });

        ui.add_space(8.0);

        // Card 3: 2D Cross-Section Slice
        card(ui, |ui| {
            section_title(ui, "2D Cross-Section Slice");
            ui.add_space(3.0);
            let axes = [(0usize, "X Plane"), (1, "Y Plane"), (2, "Z Plane")];
            if let Some(a) = segmented_pills(ui, self.slice_axis, &axes) {
                self.slice_axis = a;
            }
            ui.add_space(4.0);
            labeled_slider(
                ui,
                "Plane Offset",
                &mut self.slice_offset_mm,
                -200.0..=200.0,
                |v| format!("{v:.1} mm"),
            );
            ui.add_space(4.0);
            if secondary_button(ui, "Slice Cross-Section", active.is_some()).clicked()
                && let Some(target) = active
            {
                let plane_normal = match self.slice_axis {
                    0 => [1.0, 0.0, 0.0],
                    1 => [0.0, 1.0, 0.0],
                    _ => [0.0, 0.0, 1.0],
                };
                ctx.commands
                    .push(UiCommand::Metrology(MetrologyCmd::SliceCrossSection {
                        target,
                        plane_normal,
                        offset_mm: self.slice_offset_mm,
                    }));
            }
        });

        ui.add_space(8.0);

        // Card 4: Collapsible CAD Reference Import
        collapsible_card(
            ui,
            "metrology_cad_step",
            "CAD Reference (STEP)",
            true,
            |ui| {
                ui.horizontal(|ui| {
                    ui.add(
                        egui::TextEdit::singleline(&mut self.step_path)
                            .desired_width(ui.available_width() - 68.0),
                    );
                    if ui.button("Import").clicked() {
                        ctx.commands
                            .push(UiCommand::Metrology(MetrologyCmd::ImportCadStep(
                                PathBuf::from(&self.step_path),
                            )));
                    }
                });
            },
        );
    }
}
