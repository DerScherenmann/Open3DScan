//! Meshing & Surface Repair inspector: TSDF/Poisson reconstruction with resolution presets,
//! hole filling, Taubin smoothing, and QEM decimation.

use egui::RichText;
use scan_api::{DecimateParams, HoleFillParams, MeshCmd, MeshParams, SceneNodeKind, UiCommand};

use super::PanelCtx;
use crate::theme::TEXT_MUTED;
use crate::ui_kit::{
    card, format_count, labeled_slider, primary_button, secondary_button, section_title,
    segmented_pills, target_badge,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SmoothPreset {
    None,
    Low,
    Medium,
    High,
    Custom,
}

pub struct MeshPanel {
    resolution_mm: f32,
    watertight: bool,
    poisson_depth: u32,
    max_hole_perimeter_mm: f32,
    curvature_continuous: bool,
    smooth_preset: SmoothPreset,
    smooth_iterations: u32,
    smooth_lambda: f32,
    decimate_keep_ratio: f32,
    preserve_sharp_edges: bool,
}

impl Default for MeshPanel {
    fn default() -> Self {
        Self {
            resolution_mm: 0.5,
            watertight: true,
            poisson_depth: 9,
            max_hole_perimeter_mm: 40.0,
            curvature_continuous: true,
            smooth_preset: SmoothPreset::Medium,
            smooth_iterations: 5,
            smooth_lambda: 0.50,
            decimate_keep_ratio: 0.5,
            preserve_sharp_edges: true,
        }
    }
}

impl MeshPanel {
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>) {
        let active_cloud = ctx
            .snap
            .active_node
            .and_then(|id| {
                ctx.snap
                    .scene
                    .iter()
                    .find(|n| n.id == id && n.kind == SceneNodeKind::PointCloud)
            })
            .or_else(|| {
                ctx.snap
                    .scene
                    .iter()
                    .find(|n| n.kind == SceneNodeKind::PointCloud)
            });

        let active_mesh = ctx
            .snap
            .active_node
            .and_then(|id| {
                ctx.snap
                    .scene
                    .iter()
                    .find(|n| n.id == id && n.kind == SceneNodeKind::Mesh)
            })
            .or_else(|| {
                ctx.snap
                    .scene
                    .iter()
                    .find(|n| n.kind == SceneNodeKind::Mesh)
            });

        target_badge(ui, "Source Cloud", active_cloud.map(|n| n.name.as_str()));
        ui.add_space(8.0);

        // Card 1: Surface Reconstruction
        card(ui, |ui| {
            section_title(ui, "Surface Reconstruction");
            ui.add_space(3.0);
            ui.horizontal(|ui| {
                ui.label(RichText::new("Presets").size(10.5).color(TEXT_MUTED));
                for (label, res, depth) in [
                    ("Fine 0.2", 0.2f32, 10u32),
                    ("Std 0.5", 0.5, 9),
                    ("Fast 1.0", 1.0, 8),
                ] {
                    if ui
                        .small_button(RichText::new(label).monospace().size(10.5))
                        .clicked()
                    {
                        self.resolution_mm = res;
                        self.poisson_depth = depth;
                    }
                }
            });
            ui.add_space(4.0);
            labeled_slider(
                ui,
                "Voxel Resolution",
                &mut self.resolution_mm,
                0.05..=2.0,
                |v| format!("{v:.2} mm"),
            );
            labeled_slider(
                ui,
                "Octree Depth",
                &mut self.poisson_depth,
                6..=11,
                |v| format!("{v}"),
            );
            ui.checkbox(&mut self.watertight, "Watertight Surface");
            ui.add_space(5.0);
            if primary_button(ui, "Fuse & Generate Mesh", active_cloud.is_some()).clicked()
                && let Some(source) = active_cloud
            {
                ctx.commands.push(UiCommand::Mesh(MeshCmd::FuseAndMesh {
                    source: source.id,
                    params: MeshParams {
                        resolution_mm: self.resolution_mm,
                        watertight: self.watertight,
                        poisson_depth: self.poisson_depth,
                    },
                }));
            }
        });

        ui.add_space(8.0);

        // Card 2: Hole Filling & Smoothing
        card(ui, |ui| {
            section_title(ui, "Repair & Smooth");
            ui.add_space(3.0);
            labeled_slider(
                ui,
                "Max Hole Perimeter",
                &mut self.max_hole_perimeter_mm,
                2.0..=200.0,
                |v| format!("{v:.0} mm"),
            );
            ui.checkbox(&mut self.curvature_continuous, "Curvature-Continuous Fill");
            ui.add_space(3.0);
            if secondary_button(ui, "Fill Holes", active_mesh.is_some()).clicked()
                && let Some(m) = active_mesh
            {
                ctx.commands.push(UiCommand::Mesh(MeshCmd::FillHoles {
                    target: m.id,
                    params: HoleFillParams {
                        max_perimeter_mm: self.max_hole_perimeter_mm,
                        curvature_continuous: self.curvature_continuous,
                    },
                }));
            }

            ui.add_space(8.0);
            section_title(ui, "Taubin Smoothing");
            ui.add_space(2.0);
            let presets = [
                (SmoothPreset::None, "Off"),
                (SmoothPreset::Low, "Low"),
                (SmoothPreset::Medium, "Med"),
                (SmoothPreset::High, "High"),
                (SmoothPreset::Custom, "Custom"),
            ];
            if let Some(p) = segmented_pills(ui, self.smooth_preset, &presets) {
                self.smooth_preset = p;
                match p {
                    SmoothPreset::None => self.smooth_iterations = 0,
                    SmoothPreset::Low => {
                        self.smooth_iterations = 2;
                        self.smooth_lambda = 0.35;
                    }
                    SmoothPreset::Medium => {
                        self.smooth_iterations = 5;
                        self.smooth_lambda = 0.50;
                    }
                    SmoothPreset::High => {
                        self.smooth_iterations = 12;
                        self.smooth_lambda = 0.60;
                    }
                    SmoothPreset::Custom => {}
                }
            }
            if self.smooth_preset == SmoothPreset::Custom {
                labeled_slider(
                    ui,
                    "Iterations",
                    &mut self.smooth_iterations,
                    1..=30,
                    |v| format!("{v}"),
                );
                labeled_slider(
                    ui,
                    "Lambda",
                    &mut self.smooth_lambda,
                    0.1..=0.8,
                    |v| format!("{v:.2}"),
                );
            }
            ui.add_space(4.0);
            if secondary_button(
                ui,
                "Apply Taubin Smooth",
                active_mesh.is_some() && self.smooth_iterations > 0,
            )
            .clicked()
                && let Some(m) = active_mesh
            {
                ctx.commands.push(UiCommand::Mesh(MeshCmd::SmoothMesh {
                    target: m.id,
                    iterations: self.smooth_iterations,
                    lambda: self.smooth_lambda,
                }));
            }
        });

        ui.add_space(8.0);

        // Card 3: QEM Decimation
        card(ui, |ui| {
            section_title(ui, "Decimation (QEM)");
            ui.add_space(3.0);
            labeled_slider(
                ui,
                "Keep Ratio",
                &mut self.decimate_keep_ratio,
                0.01..=1.0,
                |v| format!("{:.0}%", v * 100.0),
            );
            if let Some(m) = active_mesh {
                let est = ((m.triangle_count as f32) * self.decimate_keep_ratio).round() as usize;
                ui.label(
                    RichText::new(format!(
                        "Target ~{} tris (current {})",
                        format_count(est),
                        format_count(m.triangle_count)
                    ))
                    .monospace()
                    .size(10.8)
                    .color(TEXT_MUTED),
                );
            }
            ui.checkbox(&mut self.preserve_sharp_edges, "Preserve Sharp Edges");
            ui.add_space(3.0);
            if secondary_button(ui, "Decimate Mesh", active_mesh.is_some()).clicked()
                && let Some(m) = active_mesh
            {
                ctx.commands.push(UiCommand::Mesh(MeshCmd::DecimateMesh {
                    target: m.id,
                    params: DecimateParams {
                        keep_ratio: self.decimate_keep_ratio,
                        preserve_sharp_edges: self.preserve_sharp_edges,
                    },
                }));
            }
        });
    }
}
