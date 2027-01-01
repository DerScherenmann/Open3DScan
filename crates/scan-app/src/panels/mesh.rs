//! Meshing & Surface Repair inspector — TSDF-first, goal-directed.
//!
//! Edge rounding, a perimeter cap and an opt-in solid audit are primary.
//! Advanced keeps the legacy radar diagram over eight target axes
//! (Kantenschärfe, Flächenglättung, Gratunterdrückung, Detailerhalt,
//! Maß-/Formtreue, Rundungen, Konturschließung, Vereinfachung). The goals derive
//! the concrete algorithm recipe (extraction method, quality-adaptive smoothing,
//! burr suppression, edge sharpening, hole filling, decimation). Reconstruction
//! runs directly on the retained scan-time TSDF volume, including an edit mask
//! for deleted point cloud regions, and produces a colored deviation analysis
//! against the original scan surface. The previous technical controls live on
//! in separate operation inspectors.

use egui::{Color32, Pos2, RichText, Sense, Stroke, Vec2};

use scan_api::resolution::{MAX_VOXEL_MM, MIN_VOXEL_MM, ResolutionMode, normalize_voxel_mm};
use scan_api::{
    DecimateParams, HoleFillParams, MeshCmd, MeshGoals, MeshOutputTopology, MeshParams,
    ReconstructionMethod, SceneNodeKind, UiCommand,
};

use super::PanelCtx;
mod comparison;
mod features;
mod smoothing;
mod solid_copy;
mod precision;
mod presets;
pub(crate) mod variants;
fn tr(de: bool, german: &'static str, english: &'static str) -> &'static str {
    if de { german } else { english }
}
use crate::app::ribbon::catalog::Tool;
use crate::theme::{
    ACCENT_CYAN, BORDER_SUBTLE, STATUS_GREEN, STATUS_RED, STATUS_YELLOW, TEXT_MUTED, TEXT_SECONDARY,
};
use crate::ui_kit::{
    card, format_count, labeled_slider, metric_tile_colored, primary_button, secondary_button,
    section_title, segmented_pills,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ResolutionModeTag {
    Fixed,
    Adaptive,
}

#[derive(Clone, Copy, PartialEq)]
enum GapMode {
    Profile,
    Off,
    Small,
}

fn reconstruction(command: MeshCmd, limit: Option<f32>) -> UiCommand {
    UiCommand::Mesh(match limit {
        Some(max_perimeter_mm) => MeshCmd::WithHoleLimit {
            max_perimeter_mm,
            command: Box::new(command),
        },
        None => command,
    })
}

#[cfg(feature = "experimental-t14")]
use scan_api::ReplayMethod;

#[cfg(feature = "experimental-t14")]
fn replay_label(method: ReplayMethod, de: bool) -> &'static str {
    match method {
        ReplayMethod::Ray => tr(de, "Referenz · Strahl", "Baseline · ray"),
        ReplayMethod::Surface => tr(de, "Referenz · Normale", "Baseline · normal"),
        ReplayMethod::Huber => tr(de, "Gewichtet · Huber", "Weighted · Huber"),
        ReplayMethod::Legacy => tr(de, "Altformat · gewichtet", "Legacy · weighted"),
        ReplayMethod::Restore(_) => tr(de, "Huber-Rezept wiederholen", "Repeat Huber recipe"),
    }
}

pub struct MeshPanel {
    pub(crate) comparison: comparison::Editor,
    smoothing: smoothing::Editor,
    solid_copy: solid_copy::Editor,
    gap_mode: GapMode,
    gap_mm: f32,
    main_only: bool,
    precision: precision::Editor,
    features: features::AutoEditor,
    #[cfg(feature = "experimental-t14")]
    measured_dialog: super::file_dialog::AsyncFileDialog<(
        u64,
        ResolutionMode,
        ReplayMethod,
        Option<scan_api::SceneNodeId>,
    )>,
    #[cfg(feature = "experimental-t14")]
    replay: ReplayMethod,
    variants: variants::SavedVariants,
    analysis_reference: Option<scan_api::SceneNodeId>,
    reference_epoch: Option<u64>,
    goals: MeshGoals,
    topology: MeshOutputTopology,
    method: ReconstructionMethod,
    /// Shared TSDF resolution mode (mirrors `AppStateSnapshot::mesh_resolution`,
    /// routed through `scan_api::resolution`).
    resolution_mode: ResolutionMode,
    /// Last `mesh_resolution` seen in a snapshot; lets externally applied changes
    /// (project load) override the local selector.
    last_seen_snap_resolution: Option<ResolutionMode>,
    // --- Expert mode (previous technical controls) ---
    conflict_mm: f32,
    watertight: bool,
    poisson_depth: u32,
    max_hole_perimeter_mm: f32,
    curvature_continuous: bool,
    smooth_iterations: u32,
    smooth_lambda: f32,
    decimate_keep_ratio: f32,
    preserve_sharp_edges: bool,
}

impl Default for MeshPanel {
    fn default() -> Self {
        Self {
            #[cfg(feature = "experimental-t14")]
            measured_dialog: Default::default(),
            #[cfg(feature = "experimental-t14")]
            replay: ReplayMethod::Ray,
            comparison: Default::default(),
            variants: variants::SavedVariants::default(),
            precision: Default::default(),
            features: Default::default(),
            smoothing: Default::default(),
            solid_copy: Default::default(),
            gap_mode: GapMode::Profile,
            gap_mm: 6.,
            main_only: false,
            analysis_reference: None,
            reference_epoch: None,
            goals: MeshGoals { edge_sharpness: 0.8, simplification: 0., ..MeshGoals::BALANCED },
            topology: MeshOutputTopology::Triangles,
            method: ReconstructionMethod::SurfaceNets,
            resolution_mode: ResolutionMode::Fixed { voxel_mm: 0.5 },
            last_seen_snap_resolution: None,
            conflict_mm: 0.25,
            watertight: false,
            poisson_depth: 9,
            max_hole_perimeter_mm: 40.0,
            curvature_continuous: true,
            smooth_iterations: 5,
            smooth_lambda: 0.50,
            decimate_keep_ratio: 0.5,
            preserve_sharp_edges: true,
        }
    }
}

/// Keep the numeric field editable for exact sub-millimetre sizes.
fn voxel_size_input(ui: &mut egui::Ui, label: &str, value: &mut f32) -> bool {
    ui.horizontal_wrapped(|ui| {
        ui.label(label);
        ui.spacing_mut().slider_width = 100.0;
        ui.add(
            egui::Slider::new(value, MIN_VOXEL_MM..=MAX_VOXEL_MM)
                .custom_parser(super::scan::parse_mm)
                .suffix(" mm")
                .fixed_decimals(3),
        )
        .changed()
    })
    .inner
}

/// Interactive eight-axis goal radar with draggable handles.
fn goal_radar(ui: &mut egui::Ui, goals: &mut MeshGoals, de: bool) {
    let size = Vec2::new(ui.available_width(), 224.0);
    let (rect, resp) = ui.allocate_exact_size(size, Sense::click_and_drag());
    let painter = ui.painter_at(rect);
    let center = Pos2::new(rect.center().x, rect.center().y + 4.0);
    let radius = (rect.height() * 0.5 - 30.0)
        .min(rect.width() * 0.5 - 40.)
        .max(20.0);
    let accent_dim =
        Color32::from_rgba_unmultiplied(ACCENT_CYAN.r(), ACCENT_CYAN.g(), ACCENT_CYAN.b(), 36);

    let axis_dir = |k: usize| -> Vec2 {
        let a = -std::f32::consts::FRAC_PI_2 + k as f32 * (std::f32::consts::TAU / 8.0);
        Vec2::new(a.cos(), a.sin())
    };
    let point_at =
        |k: usize, v: f32| -> Pos2 { center + axis_dir(k) * (radius * (0.10 + 0.90 * v)) };

    // Guide rings at 25/50/75/100 %.
    for &f in &[0.25_f32, 0.5, 0.75, 1.0] {
        let pts: Vec<Pos2> = (0..8)
            .map(|k| center + axis_dir(k) * (radius * f))
            .collect();
        painter.add(egui::Shape::convex_polygon(
            pts,
            Color32::TRANSPARENT,
            Stroke::new(1.0, BORDER_SUBTLE),
        ));
    }
    // Spokes + axis labels.
    for k in 0..8 {
        painter.line_segment(
            [center, center + axis_dir(k) * radius],
            Stroke::new(1.0, BORDER_SUBTLE),
        );
        let lp = center + axis_dir(k) * (radius + 15.0);
        painter.text(
            lp,
            egui::Align2::CENTER_CENTER,
            if de {
                MeshGoals::axis_short(k)
            } else {
                [
                    "Edge", "Surface", "Burr", "Detail", "Accuracy", "Curves", "Contour",
                    "Simplify",
                ][k]
            },
            egui::FontId::proportional(10.5),
            TEXT_SECONDARY,
        );
    }

    // Value polygon + draggable handles.
    let pts: Vec<Pos2> = (0..8).map(|k| point_at(k, goals.get(k))).collect();
    painter.add(egui::Shape::convex_polygon(
        pts.clone(),
        accent_dim,
        Stroke::new(1.6, ACCENT_CYAN),
    ));
    for hp in &pts {
        painter.circle_filled(*hp, 3.6, Color32::WHITE);
        painter.circle_stroke(*hp, 3.6, Stroke::new(1.2, ACCENT_CYAN));
    }

    // Drag: assign the pointer's radial value to the nearest axis.
    if let Some(p) = resp.interact_pointer_pos()
        && resp.dragged()
    {
        let d = p - center;
        let ang = d.angle();
        let mut best_k = 0usize;
        let mut best_diff = f32::MAX;
        for k in 0..8 {
            let a = -std::f32::consts::FRAC_PI_2 + k as f32 * (std::f32::consts::TAU / 8.0);
            let mut diff = (ang - a).abs();
            if diff > std::f32::consts::PI {
                diff = std::f32::consts::TAU - diff;
            }
            if diff < best_diff {
                best_diff = diff;
                best_k = k;
            }
        }
        let v = ((d.length() / radius) - 0.10) / 0.90;
        goals.set(best_k, v);
    }
    resp.on_hover_cursor(egui::CursorIcon::Crosshair)
        .on_hover_text(tr(
            de,
            "Zielprofil ziehen: Regler zur gewünschten Achse ziehen",
            "Drag a handle along its axis to adjust the goal",
        ));
}

fn dev_color(mm: f32) -> Color32 {
    let a = mm.abs();
    if a < 0.05 {
        STATUS_GREEN
    } else if a < 0.15 {
        STATUS_YELLOW
    } else {
        STATUS_RED
    }
}

fn source_cloud(snap: &scan_api::AppStateSnapshot) -> Option<&scan_api::SceneNode> {
    snap.active_node.and_then(|id| {
        snap.scene
            .iter()
            .find(|n| n.id == id && n.kind == SceneNodeKind::PointCloud)
    })
}

fn editable_mesh(snap: &scan_api::AppStateSnapshot) -> Option<&scan_api::SceneNode> {
    snap.active_node
        .and_then(|id| {
            snap.scene
                .iter()
                .find(|n| n.id == id && n.kind == SceneNodeKind::Mesh)
        })
        .filter(|mesh| {
            !snap
                .archived_variants
                .iter()
                .any(|v| v.result_node == mesh.id)
        })
        .filter(|mesh| {
            !snap
                .precision_history
                .iter()
                .any(|v| v.result == Some(mesh.id))
        })
        .filter(|mesh| !snap.feature_meshes.iter().any(|v| v.result == mesh.id))
}

impl MeshPanel {
    pub(crate) fn smooth_target<'a>(
        &self,
        snap: &'a scan_api::AppStateSnapshot,
    ) -> Result<&'a scan_api::SceneNode, String> {
        let node = super::edit::action_target(snap, SceneNodeKind::Mesh)?;
        if self.smooth_iterations == 0 {
            return Err("Glättung aus – unter Netz eine Stärke wählen.".into());
        }
        Ok(node)
    }

    pub(crate) fn smooth_command(&self, target: scan_api::SceneNodeId) -> UiCommand {
        UiCommand::Mesh(MeshCmd::SmoothMesh {
            target,
            iterations: self.smooth_iterations,
            lambda: self.smooth_lambda,
        })
    }

    pub(crate) fn precision_open(&self) -> bool {
        self.precision.open
    }

    fn gap_limit(&self) -> Option<f32> {
        match self.gap_mode {
            GapMode::Profile => None,
            GapMode::Off => Some(0.),
            GapMode::Small => Some(self.gap_mm),
        }
    }

    pub(crate) fn goal_mesh_command(&self, source: scan_api::SceneNodeId) -> UiCommand {
        UiCommand::Mesh(MeshCmd::PartMesh {
            source,
            goals: self.goals,
            topology: self.topology,
            method: self.method,
            max_perimeter_mm: self.gap_limit().unwrap_or(self.gap_mm),
            solid: self.watertight,
            main_only: self.main_only && !self.watertight,
        })
    }

    pub(crate) fn fill_holes_command(&self, target: scan_api::SceneNodeId) -> UiCommand {
        UiCommand::Mesh(MeshCmd::FillHoles {
            target,
            params: HoleFillParams {
                max_perimeter_mm: self.max_hole_perimeter_mm,
                curvature_continuous: self.curvature_continuous,
            },
        })
    }

    /// Called after every application snapshot, including while this panel is hidden.
    pub fn sync_snapshot(&mut self, snap: &scan_api::AppStateSnapshot) {
        self.variants.sync_snapshot(snap);
        if self.reference_epoch != Some(snap.project_epoch)
            || self.last_seen_snap_resolution != Some(snap.mesh_resolution)
        {
            self.resolution_mode = snap.mesh_resolution;
            self.last_seen_snap_resolution = Some(snap.mesh_resolution);
        }
        if self
            .reference_epoch
            .is_some_and(|epoch| epoch != snap.project_epoch)
            || self.analysis_reference.is_some_and(|id| {
                !snap
                    .scene
                    .iter()
                    .any(|n| n.id == id && n.kind == SceneNodeKind::PointCloud)
            })
        {
            self.analysis_reference = None;
        }
        self.reference_epoch = Some(snap.project_epoch);
    }

    pub fn backend_error(&mut self, message: &str) {
        self.variants.fail_pending(message);
    }

    pub fn show_send_result(
        &mut self,
        request: Option<scan_api::ArchivedVariantShow>,
        result: &Result<(), String>,
    ) {
        self.variants.send_result(request, result);
    }

    pub(crate) fn operation_ui(
        &mut self,
        ui: &mut egui::Ui,
        ctx: &mut PanelCtx<'_>,
        tool: Tool,
        de: bool,
    ) {
        self.cloud_ui(ui, ctx, tool, de, None);
    }

    pub(crate) fn cloud_ui(
        &mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, tool: Tool, de: bool,
        input: Option<scan_api::CloudSourceInfo>,
    ) {
        if tool == Tool::Variants {
            self.variants.ui(ui, ctx.snap, ctx.commands, de);
            self.repair_copy(ui, ctx, de);
            return;
        }
        if let Some(job) = &ctx.snap.active_job {
            ui.label(&job.label);
            ui.disable();
        }
        match tool {
            Tool::SmoothFusion => self.smoothing.ui(ui, ctx, de, input),
            Tool::SolidCopy => self.solid_copy.ui(ui, de),
            Tool::Generate => {
                if let Some(info) = input.filter(|i| i.retained_fields >= 2) {
                    ui.strong(tr(de, "Mehrfachfusion (Test)", "Multi-scan fusion (test)"));
                    labeled_slider(ui, tr(de, "Konfliktgrenze", "Conflict threshold"),
                        &mut self.conflict_mm, 0.02..=2., |v| format!("{v:.3} mm"));
                    ui.small(tr(de,
                        "Bei Widerspruch gewinnt die klar besser gestützte Messung. Unklare Stellen bleiben offen. Separate Kopie ohne Glättung oder Füllung. Zahlen in der Konsole.",
                        "A clearly stronger measurement wins. Ambiguous areas stay open. Separate copy without smoothing or filling. Counts in console."));
                    if ui.add_enabled(super::edit::offline_ready(ctx.snap, info),
                        egui::Button::new(tr(de, "Qualitätsnetz als Kopie", "Create quality mesh copy"))).clicked() {
                        ctx.commands.push(UiCommand::Mesh(MeshCmd::QualityMerge {
                            source: info.node, tolerance_mm: self.conflict_mm, seam: None,
                        }));
                    }
                    ui.separator();
                    ui.strong(tr(de, "Standardnetz · OK", "Standard mesh · OK"));
                }
                let mut rounding = 1. - self.goals.edge_sharpness;
                if labeled_slider(ui, tr(de, "Kantenverrundung", "Edge rounding"),
                    &mut rounding, 0.0..=1.0, |v| format!("{:.0} %", v * 100.)) {
                    self.goals.edge_sharpness = 1. - rounding;
                }
                if !self.watertight {
                    ui.checkbox(&mut self.main_only, tr(de, "Nur Hauptfläche", "Main surface only"))
                        .on_hover_text(tr(de, "Übernimmt nur den zusammenhängenden Teil mit mindestens 80 % der Netzflächen. Getrennte Teile bleiben in der Quelle.", "Keep only a connected part with at least 80% of mesh faces. Separate parts remain in the source."));
                }
                ui.separator();
                let mut fill = self.gap_mode != GapMode::Off;
                if ui.checkbox(&mut fill, tr(de, "Kleine Löcher schließen", "Close small holes")).changed() {
                    self.gap_mode = if fill { GapMode::Small } else { GapMode::Off };
                }
                if fill {
                    labeled_slider(ui, tr(de, "Max. Umfang", "Max. perimeter"),
                        &mut self.gap_mm, 0.5..=50., |v| format!("{v:.1} mm"));
                    ui.small(tr(de, "Lochumfang, nicht Punktabstand. Füllung geschätzt.", "Rim length, not point spacing. Fills are estimates."));
                }
                ui.separator();
                self.solid_ui(ui, de);
                if matches!(self.resolution_mode, ResolutionMode::Adaptive { .. }) {
                    self.resolution_ui(ui, de);
                }
                ui.collapsing(tr(de, "Erweitert", "Advanced"), |ui| {
                    if matches!(self.resolution_mode, ResolutionMode::Fixed { .. }) {
                        self.resolution_ui(ui, de);
                    }
                    self.goals_ui(ui, ctx, de, input);
                });
            }
            Tool::Reconstruct => {
                self.resolution_ui(ui, de);
                ui.small(tr(
                    de,
                    "Neue Fusion mit fester Voxelgröße. Das Scanraster bleibt erhalten.",
                    "Fuse again at a fixed voxel size. The original scan grid is preserved.",
                ));
                self.solid_ui(ui, de);
                if self.watertight {
                    ui.small(tr(de, "Max. Lochumfang: 6 mm", "Max. hole perimeter: 6 mm"));
                }
                #[cfg(feature = "experimental-t14")]
                self.measured_ui(ui, ctx, de);
            }
            Tool::Smooth => {
                section_title(ui, tr(de, "Taubin-Glättung", "Taubin smoothing"));
                ui.horizontal_wrapped(|ui| {
                    for (label, n, lambda) in [
                        (tr(de, "Glättung aus", "Off"), 0, 0.5),
                        (tr(de, "Leicht", "Low"), 2, 0.35),
                        (tr(de, "Mittel", "Medium"), 5, 0.5),
                        (tr(de, "Stark", "High"), 12, 0.6),
                    ] {
                        if ui
                            .selectable_label(
                                (self.smooth_iterations, self.smooth_lambda) == (n, lambda),
                                label,
                            )
                            .clicked()
                        {
                            (self.smooth_iterations, self.smooth_lambda) = (n, lambda);
                        }
                    }
                });
                labeled_slider(
                    ui,
                    tr(de, "Durchläufe", "Iterations"),
                    &mut self.smooth_iterations,
                    0..=30,
                    |v| v.to_string(),
                );
                labeled_slider(ui, "Lambda", &mut self.smooth_lambda, 0.1..=0.8, |v| {
                    format!("{v:.2}")
                });
            }
            Tool::Fill => {
                labeled_slider(
                    ui,
                    tr(de, "Max. Lochumfang", "Max. perimeter"),
                    &mut self.max_hole_perimeter_mm,
                    2.0..=200.0,
                    |v| format!("{v:.0} mm"),
                );
                ui.checkbox(
                    &mut self.curvature_continuous,
                    tr(
                        de,
                        "Krümmungsstetig schließen",
                        "Maintain curvature continuity",
                    ),
                );
                ui.small(tr(
                    de,
                    "Ergänzte Flächen sind geschätzt. Echte Öffnungen prüfen!",
                    "Filled surfaces are estimates. Check intentional openings.",
                ));
                self.repair_copy(ui, ctx, de);
            }
            Tool::Decimate => {
                labeled_slider(
                    ui,
                    tr(de, "Behalteanteil", "Keep ratio"),
                    &mut self.decimate_keep_ratio,
                    0.01..=1.,
                    |v| format!("{:.0}%", v * 100.),
                );
                if let Some(m) = editable_mesh(ctx.snap) {
                    let est = (m.triangle_count as f32 * self.decimate_keep_ratio).round() as usize;
                    ui.label(format!(
                        "{}: {} → ~{}",
                        tr(de, "Dreiecke", "Triangles"),
                        format_count(m.triangle_count),
                        format_count(est)
                    ));
                }
                ui.checkbox(
                    &mut self.preserve_sharp_edges,
                    tr(de, "Scharfe Kanten erhalten", "Preserve sharp edges"),
                );
            }
            Tool::Precision | Tool::Features => {
                self.gap_ui(ui, de);
                let limit = self.gap_limit();
                if tool == Tool::Precision {
                    self.precision.ui(ui, ctx, limit, de);
                } else {
                    self.features.ui(ui, ctx, limit, de);
                }
            }
            Tool::Deviation => self.deviation_ui(ui, ctx, de),
            _ => {}
        }
    }

    pub(crate) fn cancel_operation(&mut self, tool: Tool, ctx: &mut PanelCtx<'_>) {
        match tool {
            Tool::Deviation => self.comparison.close(),
            Tool::SmoothFusion => self.smoothing.cancel(ctx),
            Tool::Precision | Tool::Features => {
                self.precision.open = false;
                ctx.interaction.precision_overlay = None;
                ctx.interaction.feature_overlay = None;
                if ctx.interaction.single_pick_mode
                    == crate::interaction::SinglePickMode::PrecisionWall
                {
                    ctx.interaction.cancel_single_pick();
                }
            }
            #[cfg(feature = "experimental-t14")]
            Tool::Reconstruct => {
                use crate::interaction::VoxelDisplay;
                self.measured_dialog = Default::default();
                if matches!(
                    ctx.interaction.voxel_display,
                    VoxelDisplay::Reference | VoxelDisplay::Reconstructed
                ) {
                    ctx.interaction.voxel_display = VoxelDisplay::Off;
                    ctx.interaction.focus_voxels = false;
                }
            }
            _ => {}
        }
    }

    pub(crate) fn apply_operation(&mut self, ctx: &mut PanelCtx<'_>, tool: Tool) -> bool {
        self.apply_with_source(ctx, tool, None)
    }

    pub(crate) fn apply_with_source(&mut self, ctx: &mut PanelCtx<'_>, tool: Tool, input: Option<scan_api::CloudSourceInfo>) -> bool {
        if tool == Tool::SolidCopy {
            return self.solid_copy.apply(ctx);
        }
        let kind = match tool {
            Tool::Generate | Tool::Reconstruct if !self.precision_open() => {
                SceneNodeKind::PointCloud
            }
            Tool::Smooth | Tool::Fill | Tool::Decimate if editable_mesh(ctx.snap).is_some() => {
                SceneNodeKind::Mesh
            }
            _ => return false,
        };
        let target = if let Some(info) = input {
            if tool != Tool::Generate || !super::edit::offline_ready(ctx.snap, info) { return false; }
            info.node
        } else {
            let Ok(node) = super::edit::action_target(ctx.snap, kind) else { return false; };
            node.id
        };
        let command = match tool {
            Tool::Generate | Tool::Reconstruct => {
                let ResolutionMode::Fixed { voxel_mm } = self.resolution_mode else {
                    return false;
                };
                if !(MIN_VOXEL_MM..=MAX_VOXEL_MM).contains(&voxel_mm) {
                    return false;
                }
                let command = if tool == Tool::Generate {
                    if !(0.5..=50.).contains(&self.gap_mm)
                        || !(0..8).all(|i| (0.0..=1.0).contains(&self.goals.get(i)))
                    {
                        return false;
                    }
                    self.goal_mesh_command(target)
                } else {
                    if !(6..=11).contains(&self.poisson_depth) {
                        return false;
                    }
                    UiCommand::Mesh(MeshCmd::FuseAndMesh {
                        source: target,
                        params: MeshParams {
                            resolution: self.resolution_mode,
                            watertight: self.watertight,
                            poisson_depth: self.poisson_depth,
                        },
                    })
                };
                if self.resolution_mode != ctx.snap.mesh_resolution {
                    ctx.commands.push(UiCommand::Mesh(MeshCmd::SetResolution {
                        mode: self.resolution_mode,
                    }));
                }
                command
            }
            Tool::Fill
                if crate::hole_tool::HoleTool::target(ctx.snap).is_some()
                    && (2.0..=200.).contains(&self.max_hole_perimeter_mm) =>
            {
                self.fill_holes_command(target)
            }
            Tool::Smooth
                if (1..=30).contains(&self.smooth_iterations)
                    && (0.1..=0.8).contains(&self.smooth_lambda) =>
            {
                self.smooth_command(target)
            }
            Tool::Decimate if (0.01..=1.).contains(&self.decimate_keep_ratio) => {
                UiCommand::Mesh(MeshCmd::DecimateMesh {
                    target,
                    params: DecimateParams {
                        keep_ratio: self.decimate_keep_ratio,
                        preserve_sharp_edges: self.preserve_sharp_edges,
                    },
                })
            }
            _ => return false,
        };
        ctx.commands.push(command);
        true
    }

    fn repair_copy(&self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool) {
        if let Some(node) = ctx
            .snap
            .scene
            .iter()
            .find(|n| Some(n.id) == ctx.snap.active_node && n.kind == SceneNodeKind::Mesh)
        {
            if editable_mesh(ctx.snap).is_none() {
                ui.small(tr(
                    de,
                    "Geschütztes Netz: zuerst eine Reparaturkopie erstellen.",
                    "Protected mesh: create a repair copy first.",
                ));
            }
            let ready = node.visible
                && !node.locked
                && ctx.snap.active_job.is_none()
                && !matches!(
                    ctx.snap.device.session_state,
                    scan_api::ScanSessionState::Scanning | scan_api::ScanSessionState::Paused
                );
            if secondary_button(
                ui,
                tr(de, "Reparaturkopie erstellen", "Create repair copy"),
                ready,
            )
            .clicked()
            {
                ctx.interaction.hole_tool.close();
                ctx.commands.push(UiCommand::Mesh(MeshCmd::RepairCopy {
                    target: node.id,
                    project_epoch: ctx.snap.project_epoch,
                }));
            }
        }
    }
    fn resolution_ui(&mut self, ui: &mut egui::Ui, de: bool) {
        section_title(ui, tr(de, "Voxelauflösung", "Voxel resolution"));
        ui.small(tr(
            de,
            "Das Zielprofil nutzt bei vorhandener TSDF-Quelle deren Raster.",
            "Goal meshing uses the original grid if a TSDF volume exists.",
        ));
        ui.horizontal(|ui| {
            ui.label(
                RichText::new(tr(de, "Auflösung", "Resolution"))
                    .size(10.5)
                    .color(TEXT_MUTED),
            );
            let mode_tag = match self.resolution_mode {
                ResolutionMode::Fixed { .. } => ResolutionModeTag::Fixed,
                ResolutionMode::Adaptive { .. } => ResolutionModeTag::Adaptive,
            };
            if let Some(tag) = segmented_pills(
                ui,
                mode_tag,
                &[
                    (ResolutionModeTag::Fixed, tr(de, "Fix", "Fixed")),
                    (ResolutionModeTag::Adaptive, tr(de, "Adaptiv", "Adaptive")),
                ],
            ) {
                let new_mode = match tag {
                    ResolutionModeTag::Fixed => {
                        let voxel_mm = match self.resolution_mode {
                            ResolutionMode::Fixed { voxel_mm } => voxel_mm,
                            ResolutionMode::Adaptive { min_mm, .. } => min_mm,
                        };
                        ResolutionMode::Fixed { voxel_mm }
                    }
                    ResolutionModeTag::Adaptive => match self.resolution_mode {
                        ResolutionMode::Fixed { voxel_mm } => {
                            let max_mm = voxel_mm.max(2.0 * MIN_VOXEL_MM);
                            ResolutionMode::Adaptive {
                                min_mm: (max_mm * 0.5)
                                    .min(scan_api::resolution::ADAPTIVE_DEFAULT_MIN_MM),
                                max_mm,
                            }
                        }
                        ResolutionMode::Adaptive { min_mm, max_mm } => {
                            ResolutionMode::Adaptive { min_mm, max_mm }
                        }
                    },
                };
                self.resolution_mode = new_mode;
            }
        });
        match &mut self.resolution_mode {
            ResolutionMode::Fixed { voxel_mm } => {
                voxel_size_input(ui, tr(de, "Voxelgröße", "Voxel size"), voxel_mm);
                if normalize_voxel_mm(*voxel_mm).experimental {
                    ui.colored_label(
                        STATUS_YELLOW,
                        tr(
                            de,
                            "Experimentell unter 0,10 mm – noch nicht validiert.",
                            "Experimental below 0.10 mm – not validated yet.",
                        ),
                    );
                }
            }
            ResolutionMode::Adaptive { min_mm, max_mm } => {
                if voxel_size_input(ui, "Minimum", min_mm) {
                    *max_mm = max_mm.max(*min_mm);
                }
                if voxel_size_input(ui, "Maximum", max_mm) {
                    *min_mm = min_mm.min(*max_mm);
                }
                ui.colored_label(STATUS_YELLOW,tr(de,"Adaptiv nur für experimentelle Raw-Rekonstruktion. Zum Anwenden Fix wählen.","Adaptive is for experimental raw reconstruction only. Choose Fixed to apply."));
            }
        }
    }
    #[cfg(feature = "experimental-t14")]
    fn measured_ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool) {
        if let Some(result) = self.measured_dialog.poll(ui.ctx())
            && let Some(raw) = result.path
            && result.payload.0 == ctx.snap.project_epoch
            && result.payload.3 == ctx.snap.active_node
        {
            ctx.commands
                .push(UiCommand::Mesh(MeshCmd::ReconstructMeasured {
                    method: result.payload.2,
                    derived: raw.with_extension("raptor-derv"),
                    raw,
                    project_epoch: result.payload.0,
                    mode: result.payload.1,
                }));
        }
        card(ui, |ui| {
            section_title(
                ui,
                tr(
                    de,
                    "Offline-Vergleich (experimentell)",
                    "Offline comparison (experimental)",
                ),
            );
            let mut methods = vec![
                ReplayMethod::Ray,
                ReplayMethod::Surface,
                ReplayMethod::Huber,
                ReplayMethod::Legacy,
            ];
            if let Some(node) = ctx.snap.active_node {
                methods.push(ReplayMethod::Restore(node));
            }
            let choices: Vec<_> = methods
                .into_iter()
                .map(|m| (m, replay_label(m, de)))
                .collect();
            crate::ui_kit::fields::choice(ui, &mut self.replay, &choices);
            ui.small(tr(de,"Nur der Raw-Knopf erzeugt ein separates Netz. Keine Lochfüllung oder Oktree-Optionen. Raster ≠ Genauigkeit.","Only the raw button creates a separate replay mesh. No filling or octree options. Grid size ≠ accuracy."));
            ui.label(match self.replay {
                ReplayMethod::Ray => tr(de,"Laser v3 · gleiche Gewichte, ohne σ.","Laser v3 · unit weights, no σ."),
                ReplayMethod::Legacy => tr(de,"Derived mit Posen, Normalen und σ. Keine v3-Modellprüfung.","Derived with poses, normals and σ. No v3 model check."),
                _ => tr(de,"Laser v3 + externe .laser-model mit validierten Normalen, Gruppen und σ. Kein Modell mitgeliefert. Bindung wird beim Laden geprüft.","Laser v3 + external .laser-model with validated normals, groups and σ. No model supplied. Binding checked on load."),
            });
            if matches!(self.replay, ReplayMethod::Restore(_)) {
                ui.small(tr(
                    de,
                    "Originalnetz, Originaldateien und identisches Raster wählen.",
                    "Select the original mesh, original files and identical grid.",
                ));
            }
            if let Some(p) = &ctx.snap.voxel_preview
                && p.project_epoch == ctx.snap.project_epoch
                && Some(p.node) == ctx.snap.active_node
            {
                let [lo, hi] = p.effective_mm;
                let count = p.rejected.map_or_else(
                    || tr(de, "nicht erhoben", "not tracked").into(),
                    |n| n.to_string(),
                );
                ui.label(format!(
                    "{}: {} · {lo:.3}–{hi:.3} mm",
                    tr(de, "Ergebnis", "Result"),
                    replay_label(p.method, de)
                ));
                if let Some(f) = p.replay_frames {
                    ui.small(format!(
                        "{}: {} / {}",
                        tr(de, "Bilder genutzt / ohne Pose", "Frames used / untracked"),
                        f.used,
                        f.untracked
                    ));
                    if p.method != ReplayMethod::Ray {
                        ui.small(format!(
                            "{}: {}",
                            tr(
                                de,
                                "Gruppenwiederholungen ausgelassen",
                                "Repeated groups skipped"
                            ),
                            f.correlated
                        ));
                    }
                }
                ui.small(format!(
                    "{}: {count}",
                    tr(
                        de,
                        "Robust verworfene Zellbeiträge",
                        "Robustly rejected cell contributions"
                    )
                ));
            }
            use crate::interaction::VoxelDisplay;
            ui.label(tr(de, "Voxel im 3D-View", "Voxels in 3D view"));
            if let Some(display) = segmented_pills(
                ui,
                ctx.interaction.voxel_display,
                &[
                    (VoxelDisplay::Off, tr(de, "Aus", "Off")),
                    (
                        VoxelDisplay::Reference,
                        tr(de, "Größenvorschau", "Size preview"),
                    ),
                    (
                        VoxelDisplay::Reconstructed,
                        tr(de, "Ergebniszellen", "Result cells"),
                    ),
                ],
            ) {
                ctx.interaction.voxel_display = display;
            }
            match ctx.interaction.voxel_display {
                VoxelDisplay::Off => {}
                VoxelDisplay::Live => {
                    ui.label(tr(
                        de,
                        "Live-Diagnose aktiv · Scan → Live Fusion",
                        "Live diagnostics on · Scan → Live Fusion",
                    ));
                }
                VoxelDisplay::Reference => {
                    ui.label(tr(de,"Maßstäbliche Vergleichswürfel aus den Einstellungen, keine rekonstruierten Zellen.","Reference cubes at scale, not reconstructed cells."));
                }
                VoxelDisplay::Reconstructed => {
                    ui.label(tr(de,"Stichprobe der tatsächlichen Zellen des zuletzt berechneten, ausgewählten Netzes. Grob: Gold, fein: Türkis.","Sample of cells in the selected reconstructed mesh. Coarse: gold, fine: cyan."));
                }
            }
            if secondary_button(
                ui,
                tr(de, "Voxel-Detailzoom", "Zoom to voxels"),
                ctx.interaction.voxel_display != VoxelDisplay::Off,
            )
            .clicked()
            {
                ctx.interaction.focus_voxels = true;
            }
            ui.label(tr(
                de,
                "Raw und gleichnamige .raptor-derv erforderlich.",
                "Requires raw and matching .raptor-derv.",
            ));
            let mode = self.resolution_mode;
            let valid = match mode {
                ResolutionMode::Fixed { voxel_mm } => {
                    (MIN_VOXEL_MM..=MAX_VOXEL_MM).contains(&voxel_mm)
                }
                ResolutionMode::Adaptive { min_mm, max_mm } => {
                    if (scan_api::AdaptiveRange { min_mm, max_mm })
                        .two_level_mm()
                        .is_err()
                    {
                        ui.label(tr(de,"Für zwei Auflösungsstufen muss das Maximum mindestens doppelt so groß sein wie das Minimum.","Two levels require a maximum at least twice the minimum."));
                        false
                    } else {
                        true
                    }
                }
            };
            let baseline_adaptive =
                matches!(self.replay, ReplayMethod::Ray | ReplayMethod::Surface)
                    && matches!(mode, ResolutionMode::Adaptive { .. });
            let stale =
                matches!(self.replay,ReplayMethod::Restore(id) if Some(id)!=ctx.snap.active_node);
            if baseline_adaptive {
                ui.label(tr(
                    de,
                    "Für die Referenz festes Raster wählen.",
                    "Select a fixed grid for the baseline.",
                ));
            }
            if stale {
                ui.label(tr(
                    de,
                    "Ziel geändert. Verfahren neu wählen.",
                    "Target changed. Select method again.",
                ));
            }
            if primary_button(
                ui,
                tr(de, "Raw/Derived rekonstruieren", "Reconstruct raw/derived"),
                valid && !baseline_adaptive && !stale && !self.measured_dialog.is_open(),
            )
            .clicked()
            {
                self.measured_dialog.pick_open(
                    tr(de, "Raw-Aufnahme öffnen", "Open raw recording"),
                    "",
                    "raptor-raw",
                    "Raptor Raw",
                    (
                        ctx.snap.project_epoch,
                        mode,
                        self.replay,
                        ctx.snap.active_node,
                    ),
                );
            }
        });
    }
    fn gap_ui(&mut self, ui: &mut egui::Ui, de: bool) {
        card(ui, |ui| {
            section_title(
                ui,
                tr(
                    de,
                    "Lochfüllung beim Vernetzen",
                    "Fill holes during meshing",
                ),
            );
            ui.horizontal_wrapped(|ui| {
                ui.selectable_value(
                    &mut self.gap_mode,
                    GapMode::Profile,
                    tr(de, "Profil", "Profile"),
                );
                ui.selectable_value(&mut self.gap_mode, GapMode::Off, tr(de, "Aus", "Off"));
                ui.selectable_value(
                    &mut self.gap_mode,
                    GapMode::Small,
                    tr(de, "Kleine Löcher", "Small holes"),
                );
            });
            match self.gap_mode {
                GapMode::Small => {
                    ui.add(
                        egui::Slider::new(&mut self.gap_mm, 0.5..=50.)
                            .logarithmic(true)
                            .suffix(" mm")
                            .text(tr(de, "Max. Umfang", "Max. perimeter")),
                    );
                    ui.small(tr(de,"Nur geschlossene Ränder. Ergänzte Flächen sind geschätzt. Kleine echte Öffnungen prüfen!","Closed boundaries only. Filled surfaces are estimates. Check small openings."));
                }
                GapMode::Profile => {
                    ui.small(tr(de,"Zielprofil bzw. Einzelwandprofil verwenden. Bei Feature-Netzen bleibt die Lochfüllung aus.","Use the goal or single-wall profile. No filling for feature meshes."));
                }
                GapMode::Off => {
                    ui.small(tr(
                        de,
                        "Keine zusätzlichen Füllflächen erzeugen.",
                        "Do not fill additional holes.",
                    ));
                }
            }
        });
    }
    fn solid_ui(&mut self, ui: &mut egui::Ui, de: bool) {
        ui.checkbox(&mut self.watertight, tr(de, "Wasserdichten Körper erzeugen", "Create watertight solid"));
        if self.watertight {
            ui.small(tr(de, "Nur ein geprüftes Volumen. Offene Ränder führen zum Abbruch. STEP-Export mit ebenen Dreiecksflächen.",
                "One verified volume only. Open edges stop the operation. STEP export uses planar triangle faces."));
        }
    }

    fn goals_ui(&mut self, ui: &mut egui::Ui, ctx: &PanelCtx<'_>, de: bool, input: Option<scan_api::CloudSourceInfo>) {
        let limit = self.gap_limit().unwrap_or(self.gap_mm);
        let retained_pitch = input.map(|i| i.node).or_else(|| source_cloud(ctx.snap).map(|c| c.id)).and_then(|id| {
            ctx.snap
                .timelines
                .iter()
                .find(|t| t.node == id)
                .map(|t| t.voxel_mm)
        });
        card(ui, |ui| {
            section_title(
                ui,
                tr(de, "Zielprofil (interaktiv)", "Goal profile (interactive)"),
            );
            ui.horizontal_wrapped(|ui| {
                for (value, label) in [
                    (MeshGoals::METROLOGY, tr(de, "Metrologie", "Metrology")),
                    (MeshGoals::BALANCED, tr(de, "Ausgewogen", "Balanced")),
                    (MeshGoals::ORGANIC, tr(de, "Organisch", "Organic")),
                    (MeshGoals::PREVIEW, tr(de, "Vorschau", "Preview")),
                ] {
                    ui.selectable_value(&mut self.goals, value, label);
                }
            });
            goal_radar(ui, &mut self.goals, de);
            // Method / topology override pills (recipe proposes, user decides).
            ui.add_space(2.0);
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new(tr(de, "Verfahren", "Method"))
                        .size(10.5)
                        .color(TEXT_MUTED),
                );
                let methods = [
                    (ReconstructionMethod::SurfaceNets, "Surface Nets"),
                    (ReconstructionMethod::DualContouring, "Dual Contouring"),
                ];
                if let Some(m) = segmented_pills(ui, self.method, &methods) {
                    self.method = m;
                }
            });
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new(tr(de, "Netz", "Mesh"))
                        .size(10.5)
                        .color(TEXT_MUTED),
                );
                let topos = [
                    (
                        MeshOutputTopology::Triangles,
                        tr(de, "Dreiecke", "Triangles"),
                    ),
                    (MeshOutputTopology::Quads, tr(de, "Vierecke", "Quads")),
                ];
                if self.watertight {
                    ui.label(tr(de, "Dreiecke · ohne Reduktion", "Triangles · no reduction"));
                } else if let Some(t) = segmented_pills(ui, self.topology, &topos) {
                    self.topology = t;
                }
            });

            // Derived recipe readout.
            ui.add_space(4.0);
            if let Some(mm) = retained_pitch {
                ui.small(if de {
                    format!("Zielprofil · gespeichertes Scanraster: {mm:.3} mm")
                } else {
                    format!("Goal profile · retained scan grid: {mm:.3} mm")
                });
            }
            let voxel_hint = retained_pitch.unwrap_or(match self.resolution_mode {
                ResolutionMode::Fixed { voxel_mm } => voxel_mm,
                ResolutionMode::Adaptive { min_mm, .. } => min_mm,
            });
            let mut recipe = scan_api::derive_part_recipe(&self.goals, voxel_hint);
            if self.watertight { recipe.decimate_keep_ratio = 1.; }
            let mono = |s: String| RichText::new(s).monospace().size(10.2).color(TEXT_MUTED);
            ui.label(mono(if de {
                format!(
                    "Rezept: {:?} · minW {:.1} · Beob ≥ {} · Snap-Iter {}",
                    self.method,
                    recipe.min_weight,
                    recipe.min_obs_frames,
                    recipe.sharpen_iterations
                )
            } else {
                format!(
                    "Recipe: {:?} · minW {:.1} · observations ≥ {} · snap iterations {}",
                    self.method,
                    recipe.min_weight,
                    recipe.min_obs_frames,
                    recipe.sharpen_iterations
                )
            }));
            ui.label(mono(if de {
                format!(
                    "Glättung: Flach {} / Rund {} Iter · λ {:.2} · Kante ≥ {:.0}°",
                    recipe.smooth_iterations_flat,
                    recipe.smooth_iterations_round,
                    recipe.smooth_lambda,
                    recipe.edge_angle_deg
                )
            } else {
                format!(
                    "Smoothing: flat {} / curved {} iterations · λ {:.2} · edge ≥ {:.0}°",
                    recipe.smooth_iterations_flat,
                    recipe.smooth_iterations_round,
                    recipe.smooth_lambda,
                    recipe.edge_angle_deg
                )
            }));
            ui.label(mono(if de {
                format!(
                    "Grat σ {:.1} · Pull ≤ {:.2} mm · Loch ≤ {:.0} mm · Vereinf. {:.0}%",
                    recipe.spike_sigma,
                    recipe.spike_max_pull_mm,
                    limit,
                    (1.0 - recipe.decimate_keep_ratio) * 100.0
                )
            } else {
                format!(
                    "Burr σ {:.1} · pull ≤ {:.2} mm · hole ≤ {:.0} mm · reduction {:.0}%",
                    recipe.spike_sigma,
                    recipe.spike_max_pull_mm,
                    limit,
                    (1.0 - recipe.decimate_keep_ratio) * 100.0
                )
            }));
        });
    }
    fn deviation_ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool) {
        let active_mesh = editable_mesh(ctx.snap);
        // ---------------------------------------------------------------
        // Card 2: Deviation analysis (colored, vs. original TSDF surface).
        // ---------------------------------------------------------------
        card(ui, |ui| {
            section_title(ui, tr(de, "Abweichungsanalyse", "Deviation analysis"));
            ui.add_space(3.0);
            if let Some(rep) = ctx.snap.mesh_report.clone().filter(|_| {
                ctx.snap.selected_archived_variant.is_none()
                    && ctx.snap.mesh_report_node == active_mesh.map(|m| m.id)
            }) {
                ui.label(
                    RichText::new(tr(
                        de,
                        "Radar = Wunschprioritäten · Ergebnis = sicherer Kompromiss",
                        "Radar = requested priorities · result = safe compromise",
                    ))
                    .size(10.0)
                    .color(TEXT_MUTED),
                );
                if let (Some(wanted), Some(actual)) = (rep.requested_recipe, rep.effective_recipe) {
                    ui.collapsing(tr(de,"Wunsch → tatsächlich angewendet","Requested → applied"), |ui| {
                        ui.label(format!("{}: {}/{} → {}/{} {}",
                            tr(de,"Glättung Ebene/Rund","Smoothing flat/curved"),
                            wanted.smooth_iterations_flat, wanted.smooth_iterations_round,
                            actual.smooth_iterations_flat, actual.smooth_iterations_round,
                            tr(de,"Iterationen","iterations")));
                        ui.label(format!("{}: {} → {} {}; {} {:.3} → {:.3} mm",
                            tr(de,"Schärfen","Sharpen"),wanted.sharpen_iterations,actual.sharpen_iterations,
                            tr(de,"Iterationen","iterations"),tr(de,"Spitzenzug","spike pull"),
                            wanted.spike_max_pull_mm,actual.spike_max_pull_mm));
                        ui.label(format!("{}: {:.1} → {:.1} mm ({})",
                            tr(de,"Lochumfang","Hole perimeter"),wanted.hole_fill_max_perimeter_mm,actual.hole_fill_max_perimeter_mm,
                            tr(de,"ergänzte Flächen sind geschätzt","filled surfaces are estimates")));
                        ui.label(format!("{}: {:.1}% → {:.1}%",tr(de,"QEM-Behalteanteil","QEM keep ratio"),
                            wanted.decimate_keep_ratio * 100.0,actual.decimate_keep_ratio * 100.0));
                        for a in &rep.safety_attempts {
                            let status=if a.accepted {tr(de,"akzeptiert","accepted")} else {tr(de,"verworfen / reduziert","rejected / reduced")};
                            let text=format!("{} #{}: {} · {} · {} {:.2} mm",a.stage,a.attempt+1,status,a.reason,tr(de,"längste Kante","longest edge"),a.max_edge_mm);
                            ui.label(RichText::new(text).size(10.0).color(if a.accepted {TEXT_MUTED} else {STATUS_YELLOW}));
                        }
                        ui.label(tr(de,"Geometrieprüfung: endliche Flächenstichproben; keine Garantie gegen alle Selbstüberschneidungen.","Geometry checks sample the surface and cannot rule out every self-intersection."));
                    });
                }
                ui.label(
                    RichText::new(if de {
                        format!(
                            "Abweichung: {} beobachtet / {} unbekannt",
                            rep.deviation_observed_count, rep.deviation_unknown_count
                        )
                    } else {
                        format!(
                            "Deviation: {} observed / {} unknown",
                            rep.deviation_observed_count, rep.deviation_unknown_count
                        )
                    })
                    .size(10.0)
                    .color(TEXT_MUTED),
                );
                ui.label(
                    RichText::new(if de {
                        format!(
                            "Quelle: {} ({})",
                            rep.source_name,
                            if rep.used_retained_volume {
                                "TSDF-Volume"
                            } else {
                                tr(de, "Punktwolke (Fallback)", "Point cloud (fallback)")
                            }
                        )
                    } else {
                        format!(
                            "Source: {} ({})",
                            rep.source_name,
                            if rep.used_retained_volume {
                                "TSDF-Volume"
                            } else {
                                tr(de, "Punktwolke (Fallback)", "Point cloud (fallback)")
                            }
                        )
                    })
                    .size(10.5)
                    .color(TEXT_MUTED),
                );
                ui.add_space(3.0);
                if rep.deviation_observed_count == 0 {
                    ui.label(tr(
                        de,
                        "Abweichung nicht verfügbar: keine beobachteten Stichproben.",
                        "Deviation unavailable: no observed samples.",
                    ));
                } else {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;
                        metric_tile_colored(
                            ui,
                            tr(de, "Abw. RMS", "Dev. RMS"),
                            &format!("{:.3} mm", rep.deviation_rms_mm),
                            dev_color(rep.deviation_rms_mm),
                        );
                        metric_tile_colored(
                            ui,
                            tr(de, "Abw. P95", "Dev. P95"),
                            &format!("{:.3} mm", rep.deviation_p95_mm),
                            dev_color(rep.deviation_p95_mm),
                        );
                    });
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;
                        metric_tile_colored(
                            ui,
                            tr(de, "Abw. Max", "Dev. max"),
                            &format!("{:.3} mm", rep.deviation_max_mm),
                            dev_color(rep.deviation_max_mm),
                        );
                        metric_tile_colored(
                            ui,
                            tr(de, "Kanten-Winkel", "Edge angle"),
                            &format!("{:.1}°", rep.edge_dihedral_deg),
                            if rep.edge_count > 0 {
                                STATUS_GREEN
                            } else {
                                TEXT_MUTED
                            },
                        );
                    });
                }
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 4.0;
                    metric_tile_colored(
                        ui,
                        tr(de, "Regionen E/R/K/A", "Regions F/R/E/A"),
                        &format!(
                            "{} / {} / {} / {}",
                            format_count(rep.flat_count),
                            format_count(rep.round_count),
                            format_count(rep.edge_count),
                            format_count(rep.artifact_count)
                        ),
                        TEXT_MUTED,
                    );
                    metric_tile_colored(
                        ui,
                        tr(de, "Grate entfernt", "Burrs removed"),
                        &format!("{}", rep.spikes_suppressed),
                        if rep.spikes_suppressed > 0 {
                            STATUS_YELLOW
                        } else {
                            TEXT_MUTED
                        },
                    );
                });
                // Heatmap legend.
                let (lrect, _) =
                    ui.allocate_exact_size(Vec2::new(ui.available_width(), 8.0), Sense::hover());
                let p = ui.painter_at(lrect);
                let steps = 48;
                for i in 0..steps {
                    let t = i as f32 / steps as f32;
                    let col = Color32::from_rgb(
                        (t * 255.0) as u8,
                        ((1.0 - (t - 0.5).abs() * 2.0) * 220.0) as u8,
                        ((1.0 - t) * 255.0) as u8,
                    );
                    let x0 = egui::lerp(lrect.left()..=lrect.right(), i as f32 / steps as f32);
                    let x1 =
                        egui::lerp(lrect.left()..=lrect.right(), (i + 1) as f32 / steps as f32);
                    p.rect_filled(
                        egui::Rect::from_min_max(
                            egui::pos2(x0, lrect.top()),
                            egui::pos2(x1, lrect.bottom()),
                        ),
                        0.0,
                        col,
                    );
                }
                ui.label(
                    RichText::new(
                        if rep.used_retained_volume { tr(de,"Referenz: originale TSDF-Oberfläche · unbekannte Beobachtungen separat","Reference: original TSDF surface · unknown observations listed separately") } else { tr(de,"Referenz: Punktwolke / abgeleitete Quelle, keine vollständige Scan-Historie","Reference: point cloud or derived source, not a full scan history") },
                    )
                    .size(9.5)
                    .color(TEXT_MUTED),
                );
            } else {
                ui.label(
                    RichText::new(
                        tr(de,"Noch keine Analyse — die Rekonstruktion startet die farbliche Abweichungsanalyse automatisch","No analysis yet — reconstruction automatically starts colour deviation analysis"),
                    )
                    .italics()
                    .size(11.0)
                    .color(TEXT_MUTED),
                );
            }
            ui.add_space(4.0);
            egui::ComboBox::from_id_salt("mesh_analysis_reference")
                .selected_text(
                    self.analysis_reference
                        .and_then(|id| ctx.snap.scene.iter().find(|n| n.id == id))
                        .map(|n| n.name.as_str())
                        .unwrap_or(tr(
                            de,
                            "Analyse-Referenz wählen …",
                            "Choose analysis reference …",
                        )),
                )
                .show_ui(ui, |ui| {
                    ui.selectable_value(
                        &mut self.analysis_reference,
                        None,
                        tr(de, "Keine Referenz", "No reference"),
                    );
                    for cloud in ctx
                        .snap
                        .scene
                        .iter()
                        .filter(|n| n.kind == SceneNodeKind::PointCloud)
                    {
                        ui.selectable_value(
                            &mut self.analysis_reference,
                            Some(cloud.id),
                            &cloud.name,
                        );
                    }
                });
            if secondary_button(
                ui,
                tr(de, "Abweichung neu berechnen", "Recalculate deviation"),
                active_mesh.is_some() && self.analysis_reference.is_some(),
            )
            .clicked()
                && let (Some(m), Some(reference)) = (active_mesh, self.analysis_reference)
            {
                ctx.commands
                    .push(UiCommand::Mesh(MeshCmd::AnalyzeDeviation {
                        mesh: m.id,
                        reference,
                    }));
            }
        });

        ui.add_space(8.0);
    }
}

#[cfg(test)]
mod target_tests {
    use super::*;

    #[test]
    fn inspector_edits_are_local_until_apply() {
        let mut panel = MeshPanel::default();
        let mut snap = variants::tests::fixture();
        snap.archived_variants.clear();
        snap.active_node = Some(snap.scene[0].id);
        let mut interaction = crate::interaction::ViewportInteraction::default();
        let mut commands = Vec::new();
        let mut fit = None;
        let mut ctx = PanelCtx {
            snap: &snap,
            commands: &mut commands,
            fit_node: &mut fit,
            selected_points: 0,
            interaction: &mut interaction,
        };
        let egui = egui::Context::default();
        for tool in [
            Tool::Generate,
            Tool::Smooth,
            Tool::Fill,
            Tool::Decimate,
            Tool::Reconstruct,
            Tool::Precision,
            Tool::Features,
            Tool::Variants,
            Tool::Deviation,
        ] {
            let saved = panel.parameters(tool);
            let mut bad = saved.clone();
            bad["target"] = serde_json::json!(7);
            assert!(!panel.restore(tool, &bad));
            assert_eq!(panel.parameters(tool), saved);
            assert!(panel.restore(tool, &saved));
            egui.run_ui(Default::default(), |ui| {
                panel.operation_ui(ui, &mut ctx, tool, false)
            })
            .textures_delta
            .clear();
            panel.cancel_operation(tool, &mut ctx);
            assert!(ctx.commands.is_empty());
        }
        assert!(!panel.apply_operation(&mut ctx, Tool::Generate));
        assert!(panel.apply_operation(&mut ctx, Tool::Smooth));
        assert!(matches!(
            ctx.commands.as_slice(),
            [UiCommand::Mesh(MeshCmd::SmoothMesh {
                target: scan_api::SceneNodeId(11),
                ..
            })]
        ));
    }

    #[test]
    fn generate_preset_is_atomic_and_round_trips() {
        use crate::app::ribbon::catalog::Tool::Generate;
        let mut panel = MeshPanel::default();
        let initial = panel.parameters(Generate);
        panel.gap_mm = 15.;
        let mut invalid = initial.clone();
        invalid["gap_mm"] = serde_json::json!(51.);
        assert!(!panel.restore(Generate, &invalid));
        assert_eq!(panel.gap_mm, 15.);
        assert!(panel.restore(Generate, &initial));
        assert_eq!(panel.gap_mm, 6.);
        assert_eq!(panel.parameters(Generate), initial);
        let mut legacy = initial.clone();
        legacy.as_object_mut().unwrap().remove("solid");
        legacy.as_object_mut().unwrap().remove("main_only");
        panel.main_only = true;
        assert!(matches!(panel.goal_mesh_command(scan_api::SceneNodeId(1)), UiCommand::Mesh(MeshCmd::PartMesh{main_only:true,..})));
        panel.watertight = true;
        assert!(panel.restore(Generate, &legacy));
        assert!(!panel.main_only);
        assert!(!panel.watertight);
        let mut current = initial.clone();
        current["solid"] = serde_json::json!(true);
        assert!(panel.restore(Generate, &current));
        assert_eq!(panel.parameters(Generate), current);
    }

    #[test]
    fn native_empty_variants_card_is_available_without_cloud() {
        let mut panel = MeshPanel::default();
        let snap = scan_api::AppStateSnapshot::default();
        let mut commands = Vec::new();
        let mut fit = None;
        let mut interaction = crate::interaction::ViewportInteraction::default();
        let mut output = egui::Context::default().run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(900.0, 2500.0),
                )),
                ..Default::default()
            },
            |ui| {
                panel.operation_ui(
                    ui,
                    &mut PanelCtx {
                        snap: &snap,
                        commands: &mut commands,
                        fit_node: &mut fit,
                        selected_points: 0,
                        interaction: &mut interaction,
                    },
                    Tool::Variants,
                    true,
                )
            },
        );
        output.textures_delta.clear();
        let text = output
            .shapes
            .iter()
            .filter_map(|s| match &s.shape {
                egui::epaint::Shape::Text(t) => Some(t.galley.text().to_string()),
                _ => None,
            })
            .collect::<Vec<_>>()
            .join("\n");
        assert!(text.contains("Gespeicherte Varianten"), "{text}");
        assert!(text.contains("noch keine Netzvarianten"));
        assert!(!text.contains("A wählen"));
        assert!(commands.is_empty());
        assert!(fit.is_none());
    }

    #[test]
    fn mesh_selection_does_not_silently_target_hidden_first_cloud() {
        let mut snap = scan_api::AppStateSnapshot::default();
        for (id, kind, visible) in [
            (1, SceneNodeKind::PointCloud, false),
            (2, SceneNodeKind::PointCloud, true),
            (3, SceneNodeKind::Mesh, true),
        ] {
            snap.scene.push(scan_api::SceneNode {
                id: scan_api::SceneNodeId(id),
                name: format!("node {id}"),
                kind,
                visible,
                locked: false,
                vertex_count: 10,
                triangle_count: 0,
                bounds_mm: [[0.0; 3]; 2],
                transform: [[0.0; 4]; 4],
            });
        }
        snap.active_node = Some(scan_api::SceneNodeId(3));
        assert!(
            source_cloud(&snap).is_none(),
            "mesh provenance is unknown: require an explicit cloud choice"
        );
        snap.active_node = Some(scan_api::SceneNodeId(2));
        assert_eq!(source_cloud(&snap).unwrap().id, scan_api::SceneNodeId(2));
        snap.active_node = None;
        assert!(source_cloud(&snap).is_none());
        // A hidden cloud may still be chosen explicitly for meshing.
        snap.active_node = Some(scan_api::SceneNodeId(1));
        assert_eq!(source_cloud(&snap).unwrap().id, scan_api::SceneNodeId(1));
    }
}
