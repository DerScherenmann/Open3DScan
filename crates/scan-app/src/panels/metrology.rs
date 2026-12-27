//! Metrology & Reverse-Engineering inspector.

use std::path::PathBuf;

use scan_api::{
    AppStateSnapshot, MetrologyCmd, PrimitiveKind, SceneNode, SceneNodeId, SceneNodeKind, UiCommand,
};

use super::PanelCtx;
use crate::app::ribbon::catalog::Tool;
use crate::interaction::{MetrologyPickParams, SinglePickMode};
use crate::ui_kit::{fields, primary_button};
use serde_json::{Value, json};
mod surface;

pub struct MetrologyPanel {
    cylinder: MetrologyPickParams,
    refit: MetrologyPickParams,
    reference: Option<(u64, SceneNodeId)>,
    slice_axis: usize,
    slice_offset_mm: f32,
    step_path: String,
}

impl Default for MetrologyPanel {
    fn default() -> Self {
        Self {
            cylinder: MetrologyPickParams::default(),
            refit: MetrologyPickParams::default(),
            reference: None,
            slice_axis: 1,
            slice_offset_mm: 20.0,
            step_path: String::new(),
        }
    }
}

fn heatmap_geometry(node: &SceneNode) -> bool {
    node.vertex_count > 0 && matches!(node.kind, SceneNodeKind::PointCloud | SceneNodeKind::Mesh)
}

fn geometry_target(snap: &AppStateSnapshot) -> Option<SceneNodeId> {
    if snap.active_job.is_some() {
        return None;
    }
    snap.scene
        .iter()
        .find(|n| {
            Some(n.id) == snap.active_node
                && matches!(n.kind, SceneNodeKind::PointCloud | SceneNodeKind::Mesh)
        })
        .map(|n| n.id)
}

fn parse_recipe(v: &Value) -> Option<MetrologyPickParams> {
    if v.as_object()?.len() != 3 {
        return None;
    }
    let sigma_factor = v.get("sigma_factor")?.as_f64()?;
    let radius = serde_json::from_value::<Option<f64>>(v.get("held_radius_mm")?.clone()).ok()?;
    let window =
        serde_json::from_value::<Option<[f64; 2]>>(v.get("window_inset_mm")?.clone()).ok()?;
    if !(0.0..=6.0).contains(&sigma_factor)
        || radius.is_some_and(|r| !(0.05..=250.0).contains(&r))
        || window.is_some_and(|w| w.iter().any(|x| !(0.0..=50.0).contains(x)))
    {
        return None;
    }
    Some(MetrologyPickParams {
        sigma_factor: sigma_factor as f32,
        held_radius_mm: radius.map(|r| r as f32),
        window_inset_mm: window.map(|w| w.map(|x| x as f32)),
    })
}

fn held_radius(fixed: bool, diameter: f32) -> Option<f32> {
    fixed.then_some(diameter * 0.5)
}

#[test]
fn diameter_control_converts_once_and_can_be_disabled() {
    assert_eq!(held_radius(true, 10.0), Some(5.0));
    assert_eq!(held_radius(false, 10.0), None);
    assert_eq!(
        crate::interaction::MetrologyPickParams::default().sigma_factor,
        0.0
    );
}

impl MetrologyPanel {
    pub(crate) fn parameters(&self, tool: Tool) -> Value {
        match tool {
            Tool::Cylinder | Tool::Reports => {
                let p = if tool == Tool::Cylinder {
                    self.cylinder
                } else {
                    self.refit
                };
                json!({
                    "sigma_factor": p.sigma_factor,
                    "held_radius_mm": p.held_radius_mm,
                    "window_inset_mm": p.window_inset_mm,
                })
            }
            Tool::Section => json!({"axis":self.slice_axis,"offset_mm":self.slice_offset_mm}),
            _ => json!({}),
        }
    }

    pub(crate) fn restore(&mut self, tool: Tool, v: &Value) -> bool {
        match tool {
            Tool::Cylinder | Tool::Reports => {
                let Some(recipe) = parse_recipe(v) else {
                    return false;
                };
                if tool == Tool::Cylinder {
                    self.cylinder = recipe;
                } else {
                    self.refit = recipe;
                }
                true
            }
            Tool::Section => {
                let (Some(axis), Some(offset)) = (v["axis"].as_u64(), v["offset_mm"].as_f64())
                else {
                    return false;
                };
                if axis > 2
                    || !(-200.0..=200.0).contains(&offset)
                    || v.as_object().is_none_or(|o| o.len() != 2)
                {
                    return false;
                }
                self.slice_axis = axis as usize;
                self.slice_offset_mm = offset as f32;
                true
            }
            _ => v.as_object().is_some_and(|o| o.is_empty()),
        }
    }

    fn slice(&self, target: SceneNodeId) -> UiCommand {
        let mut plane_normal = [0.0; 3];
        plane_normal[self.slice_axis] = 1.0;
        UiCommand::Metrology(MetrologyCmd::SliceCrossSection {
            target,
            plane_normal,
            offset_mm: self.slice_offset_mm,
        })
    }

    fn step_file(&self) -> Option<PathBuf> {
        let path = PathBuf::from(self.step_path.trim());
        let ext = path.extension()?.to_str()?;
        (!self.step_path.contains('\0')
            && (ext.eq_ignore_ascii_case("step") || ext.eq_ignore_ascii_case("stp")))
        .then_some(path)
    }

    fn reference_node<'a>(&self, snap: &'a AppStateSnapshot) -> Option<&'a SceneNode> {
        let (epoch, id) = self.reference?;
        if snap.project_epoch != epoch {
            return None;
        }
        snap.scene
            .iter()
            .find(|node| node.id == id && Some(id) != snap.active_node && heatmap_geometry(node))
    }

    pub(crate) fn apply_operation(&mut self, ctx: &mut PanelCtx<'_>, tool: Tool) -> bool {
        if tool == Tool::ImportCad {
            let Some(path) = self.step_file() else {
                return false;
            };
            ctx.commands
                .push(UiCommand::Metrology(MetrologyCmd::ImportCadStep(path)));
            return true;
        }
        let Some(target) = geometry_target(ctx.snap) else {
            return false;
        };
        let cmd = match tool {
            Tool::Plane | Tool::Sphere | Tool::FitCylinder | Tool::Cone => {
                let kind = match tool {
                    Tool::Plane => PrimitiveKind::Plane,
                    Tool::Sphere => PrimitiveKind::Sphere,
                    Tool::FitCylinder => PrimitiveKind::Cylinder,
                    _ => PrimitiveKind::Cone,
                };
                UiCommand::Metrology(MetrologyCmd::FitPrimitive { target, kind })
            }
            Tool::Section => self.slice(target),
            Tool::Heatmap => {
                if !ctx.snap.scene.iter().any(|n| n.id == target && heatmap_geometry(n)) {
                    return false;
                }
                let Some(reference) = self.reference_node(ctx.snap) else {
                    return false;
                };
                UiCommand::Metrology(MetrologyCmd::ComputeDeviationMap {
                    scan: target,
                    reference: reference.id,
                })
            }
            _ => return false,
        };
        ctx.commands.push(cmd);
        true
    }

    pub(crate) fn cancel_operation(&mut self, tool: Tool, ctx: &mut PanelCtx<'_>) {
        match tool {
            Tool::Cylinder | Tool::Plane => {
                ctx.interaction.surface=Default::default();
                ctx.interaction.single_pick_mode = SinglePickMode::None;
            }
            Tool::Heatmap => self.reference = None,
            Tool::ImportCad => self.step_path.clear(),
            _ => {}
        }
    }

    pub(crate) fn operation_ui(
        &mut self,
        ui: &mut egui::Ui,
        ctx: &mut PanelCtx<'_>,
        tool: Tool,
        de: bool,
    ) {
        let tr = |ger, eng| if de { ger } else { eng };
        if tool == Tool::ImportCad {
            fields::file_path(
                ui,
                tr("STEP-Dateipfad", "STEP file path"),
                &mut self.step_path,
                tr("referenz.step", "reference.step"),
            );
            if self.step_file().is_none() {
                fields::validation(
                    ui,
                    tr(
                        "Pfad zu einer .step- oder .stp-Datei eingeben.",
                        "Enter the path to a .step or .stp file.",
                    ),
                );
            }
            return;
        }
        let snap = ctx.snap;
        match tool {
            Tool::Cylinder => {
                ctx.interaction.metrology_pick_params = self.cylinder;
                surface::controls(ui,ctx,false,de);
                Self::recipe_ui(ui, de, &mut self.cylinder);
                ctx.interaction.metrology_pick_params = self.cylinder;
            }
            Tool::Plane => {
                ctx.interaction.metrology_pick_params=Default::default();
                surface::controls(ui,ctx,true,de);
            }
            Tool::Reports => {
                Self::recipe_ui(ui, de, &mut self.refit);
                self.reports_ui(ui, ctx, de);
            }
            Tool::Section => {
                ui.label(tr("Ebenennormale", "Plane normal"));
                fields::segment(ui, &mut self.slice_axis, &[(0, "X"), (1, "Y"), (2, "Z")]);
                fields::slider(
                    ui,
                    tr("Ebenenversatz", "Plane offset"),
                    &mut self.slice_offset_mm,
                    -200.0..=200.0,
                    |v| format!("{v:.1} mm"),
                );
            }
            Tool::Heatmap => {
                ui.label(tr("Referenzobjekt", "Reference object"));
                fields::object_picker(
                    ui,
                    "heatmap_reference",
                    &mut self.reference,
                    tr("Referenz wählen …", "Choose a reference …"),
                    snap.project_epoch,
                    snap.scene.iter().filter(|n| Some(n.id) != snap.active_node && heatmap_geometry(n)),
                );
                if !snap.scene.iter().any(|n| Some(n.id) == snap.active_node && heatmap_geometry(n)) {
                    fields::validation(ui, tr(
                        "Nicht leere Punktwolke oder nicht leeres Netz aktivieren.",
                        "Activate a non-empty cloud or mesh.",
                    ));
                } else if self.reference_node(snap).is_none() {
                    fields::validation(ui, tr(
                        "Eine andere Punktwolke oder ein anderes Netz als Referenz wählen.",
                        "Choose another cloud or mesh as the reference.",
                    ));
                }
                ui.label(tr(
                    "Abstand zum nächsten Referenzpunkt bzw. Netzknoten in mm, ohne Vorzeichen. Kein Abstand zur Oberfläche. Objekte vorher ausrichten.",
                    "Unsigned distance to the nearest reference point or mesh vertex in mm, not to the surface. Align both objects first.",
                ));
            }
            Tool::Datum => {
                fields::validation(ui, tr(
                    "3-2-1 nicht verfügbar: Gemessene Bezüge können noch nicht gewählt werden.",
                    "3-2-1 unavailable: measured datums cannot be selected yet.",
                ));
            }
            Tool::Sphere | Tool::FitCylinder | Tool::Cone => {
                ui.label(tr(
                    "Form an die Messpunkte des aktiven Objekts anpassen.",
                    "Fit the shape to the measured points of the active object.",
                ));
            }
            _ => {}
        }
    }

    fn recipe_ui(ui: &mut egui::Ui, de: bool, params: &mut MetrologyPickParams) {
        let tr = |ger, eng| if de { ger } else { eng };
        fields::slider(
            ui,
            tr("Sigma-Faktor", "Sigma factor"),
            &mut params.sigma_factor,
            0.0..=6.0,
            |v| {
                if v <= 0.0 {
                    tr("alle Punkte", "all points").into()
                } else {
                    format!("{v:.1} σ")
                }
            },
        );
        fields::advanced(
            ui,
            "cylinder_dimensions",
            tr("Erweiterte Einstellungen", "Advanced settings"),
            params.held_radius_mm.is_some() || params.window_inset_mm.is_some(),
            |ui| {
                ui.horizontal_wrapped(|ui| {
                    let mut fixed = params.held_radius_mm.is_some();
                    fields::toggle(
                        ui,
                        &mut fixed,
                        tr("Fester Ø (Nennmaß)", "Fixed Ø (nominal)"),
                    );
                    let mut diameter = 2.0 * params.held_radius_mm.unwrap_or(5.0);
                    if fixed {
                        fields::number(ui, &mut diameter, 0.1..=500.0, 0.01, " mm Ø");
                    }
                    params.held_radius_mm = held_radius(fixed, diameter);
                });
                ui.horizontal_wrapped(|ui| {
                    let mut windowed = params.window_inset_mm.is_some();
                    fields::toggle(
                        ui,
                        &mut windowed,
                        tr("Auswertefenster axial", "Axial evaluation window"),
                    );
                    if windowed {
                        let w = params.window_inset_mm.get_or_insert([0.5, 0.5]);
                        fields::vector(ui, w, 0.0..=50.0, 0.05, [" mm ↧", " mm ↥"]);
                    } else {
                        params.window_inset_mm = None;
                    }
                });
            },
        );
        ui.add_space(4.0);
    }

    fn reports_ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool) {
        let tr = |ger, eng| if de { ger } else { eng };
        let mut reports = ctx
            .snap
            .cylinder_measurements
            .iter()
            .enumerate()
            .rev()
            .filter(|(_, r)| Some(r.node) == ctx.snap.active_node)
            .peekable();
        if reports.peek().is_none() {
            ui.weak(tr(
                "Keine Zylindermessungen für dieses Objekt.",
                "No cylinder measurements for this object.",
            ));
            return;
        }
        let label_exclusion = tr("Ausschluss", "Exclusion");
        let label_support_length = tr("Stützlänge", "Support length");
        let label_span = tr("Spanne", "Span");
        let label_arc = tr("Bogen", "Arc");
        let label_points = tr("Punkte", "Points");
        let label_excluded = tr("ausgeschlossen", "excluded");
        let label_axis = tr("Achse", "Axis");
        let label_model_sigma = tr("Modell-1σ", "Model 1σ");
        let label_cond = tr("Kond", "Cond");
        let label_held = tr("gehalten", "held");
        let label_free_fit = tr("freier Fit", "free fit");
        for (report_index, r) in reports {
            ui.separator();
            ui.strong(crate::interaction::axis_name(ctx.snap,r.axis_constraint,de));
            if let Some(f)=r.free_fit {
                ui.label(format!("{} Ø {:.4} mm · RMS {:.4} → {:.4} mm",label_free_fit,2.*f.radius_mm,f.rms_mm,r.sigma_mm));
                ui.small(tr("Modellunsicherheit gilt für den freien Fit.","Model uncertainty refers to the free fit."));
            }
            let p = &mut self.refit;
            ui.horizontal_wrapped(|ui| {
                if ui.button(tr("Rezept laden", "Load recipe")).clicked() {
                    p.sigma_factor = r.sigma_factor;
                    p.window_inset_mm = r.window_inset_mm;
                    p.held_radius_mm = r.held_radius_mm.map(|v| v as f32);
                }
                if ui
                    .button(tr(
                        "Region mit obigen Werten neu messen",
                        "Refit region with settings above",
                    ))
                    .clicked()
                {
                    ctx.commands
                        .push(UiCommand::Metrology(MetrologyCmd::RefitCylinder {
                            report_index,
                            project_epoch: ctx.snap.project_epoch,
                            sigma_factor: p.sigma_factor,
                            held_radius_mm: p.held_radius_mm,
                            window_inset_mm: p.window_inset_mm,
                        }));
                }
            });
            ui.label(format!(
                "{} · {}",
                if r.held_radius_mm.is_some() {
                    tr("Konstruktion · Ø fest", "Design · fixed Ø")
                } else {
                    tr("Freier Ø", "Free Ø")
                },
                if r.sigma_factor > 0.0 {
                    format!("{label_exclusion} {:.2} σ", r.sigma_factor)
                } else {
                    tr("ohne σ-Ausschluss", "no σ exclusion").into()
                }
            ));
            let mono = |s: String| egui::RichText::new(s).monospace().size(10.2).weak();
            ui.label(mono(format!(
                "Ø{:.4} mm · {label_support_length} {:.2} mm · RMS {:.4} mm · {label_span} {:.3} mm",
                2.0 * r.radius_mm,
                r.support_mm,
                r.sigma_mm,
                r.span_mm
            )));
            ui.label(mono(format!(
                "resid {:+.3} .. {:+.3} mm · {label_arc} {:.0}° · {label_points} {}/{} ({} {label_excluded})",
                r.residual_min_mm,
                r.residual_max_mm,
                r.coverage_deg,
                r.used_points,
                r.region_points,
                r.excluded_points,
            )));
            let axis = r.axis;
            ui.label(mono(format!(
                "{label_axis} ({:.4}, {:.4}, {:.4}) · Rev {}{}{}",
                axis[0],
                axis[1],
                axis[2],
                r.source_revision,
                if r.window_applied {
                    tr(" · Fenster aktiv", " · window active")
                } else {
                    ""
                },
                if r.refine_converged {
                    ""
                } else {
                    tr(" · Konvergenz unvollständig", " · incomplete convergence")
                },
            )));
            let radial = if r.held_radius_mm.is_some() {
                tr("Radius vorgegeben", "Fixed radius").to_owned()
            } else {
                format!("Radius {:.4} mm", r.radius_uncertainty_mm)
            };
            ui.label(mono(format!(
                "{label_model_sigma}: {label_axis} {:.3}° · {} · {label_cond} {:.1e}{}",
                r.axis_uncertainty_deg,
                radial,
                r.fit_condition,
                if r.poorly_determined {
                    tr(" · SCHLECHT BESTIMMT", " · POORLY CONSTRAINED")
                } else {
                    ""
                },
            )));
            if let (Some(h), Some(free)) = (r.held_radius_mm, r.free_radius_mm) {
                ui.label(mono(format!(
                    "{label_held} Ø{:.3} mm · {label_free_fit} Ø{:.3} mm ({:+.3} mm)",
                    2.0 * h,
                    2.0 * free,
                    2.0 * (h - free),
                )));
            }
            ui.add_space(3.0);
        }
        ui.weak(tr(
"Die Spannweite ist kein Minimumzonen-Nachweis. σ ist keine Durchmesserunsicherheit. Der Gauß-Durchmesser ist kein Passdurchmesser.",
"The span does not prove a minimum zone. σ is not diameter uncertainty. The least-squares diameter is not a mating diameter.",
));
    }
}

#[cfg(test)]
mod tests;
