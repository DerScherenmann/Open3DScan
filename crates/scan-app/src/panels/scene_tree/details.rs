use egui::{CollapsingHeader, Ui};
use crate::viewport::measurements::{Element,legend};
use scan_api::{AppStateSnapshot, ArchivedVariantSelection, SceneCmd, SceneNode, SceneNodeId, SceneNodeKind, UiCommand};

fn source_button(ui: &mut Ui, snap: &AppStateSnapshot, id: SceneNodeId, commands: &mut Vec<UiCommand>, de: bool) {
    let Some(node) = snap.scene.iter().find(|n| n.id == id) else {
        ui.small(if de {"Quelle nicht verfügbar"} else {"Source unavailable"});
        return;
    };
    if ui.small_button(if de {"Quelle anzeigen"} else {"Show source"}).clicked() {
        if !node.visible {
            commands.push(UiCommand::Scene(SceneCmd::SetNodeVisible(id, true)));
        }
        commands.push(UiCommand::Scene(SceneCmd::SelectNode(Some(id))));
    }
}

/// The right tree contains geometry features only, never scene or processing history.
pub(crate) fn feature_tree(ui: &mut Ui, snap: &AppStateSnapshot, commands: &mut Vec<UiCommand>, de: bool) {
    let tr = |a,b| if de {a} else {b};
    let stale = tr("neu messen", "refit required");
    let cylinder = tr("Zylinder", "Cylinder");
    let points = tr("Messpunkte", "points");
    ui.push_id(("features", snap.project_epoch), |ui| {
        super::card(ui, |ui| {
            let count = |plane| snap.feature_maps.iter().flat_map(|m| &m.regions)
                .filter(|r| matches!(r.shape,scan_api::FeatureShape::Plane {..}) == plane).count();
            let planes = snap.datums.len()+count(true);
            let cylinders = snap.cylinder_measurements.len()+count(false);
            let primitives = snap.scene.iter().filter(|n| n.kind == SceneNodeKind::FittedPrimitive);
            let other = primitives.clone().count();
            super::tree_header(ui, tr("Projektbaum", "Project tree"), planes + cylinders + other);
            ui.add_space(4.0);
            ui.spacing_mut().item_spacing.y = 3.0;
            CollapsingHeader::new(format!("{} ({planes})",tr("Ebenen","Planes")))
                .id_salt("planes").default_open(true).show(ui, |ui| {
                if planes == 0 { ui.label(egui::RichText::new(tr("Keine Bezugsebenen", "No datum planes")).size(11.5).color(super::TEXT_MUTED)); }
                detected(ui,snap,commands,true,de);
                for d in &snap.datums {
                    let label=if d.needs_recompute {format!("{} · {stale}",d.name)} else {d.name.clone()};
                    Element::Plane(d.id.0).row(ui,snap.project_epoch,d.needs_recompute,de,label,|ui| {
                        if !d.used.is_empty(){ui.label(format!("{} {points} · RMS {:.4} mm",d.used.len(),d.rms_mm));}
                        let [x,y,z] = d.point;
                        ui.label(format!("{} · {x:.3} / {y:.3} / {z:.3} mm",tr("Punkt","Point")));
                        let [x,y,z] = d.normal;
                        ui.label(format!("{} · {x:.3} / {y:.3} / {z:.3}",tr("Normale","Normal")));
                        source_button(ui, snap, d.node, commands,de);
                    });
                }
            });
            CollapsingHeader::new(format!("{} ({cylinders})",tr("Bohrungen / Zylinder","Bores / cylinders")))
                .id_salt("walls").default_open(true).show(ui, |ui| {
                if cylinders == 0 { ui.label(egui::RichText::new(tr("Keine Zylindermessungen", "No cylinder measurements")).size(11.5).color(super::TEXT_MUTED)); }
                detected(ui,snap,commands,false,de);
                for (i,m) in snap.cylinder_measurements.iter().enumerate() {
                    let diameter = 2. * m.radius_mm;
                    let label = if m.needs_recompute { format!("{cylinder} {} · {stale}", i+1) }
                        else { format!("{cylinder} {} · Ø {diameter:.4} mm", i+1) };
                    Element::Wall(i).row(ui,snap.project_epoch,m.needs_recompute,de,label,|ui| {
                        ui.label(crate::interaction::axis_name(snap,m.axis_constraint,de));
                        if let Some(f)=m.free_fit {
                            ui.label(format!("{} Ø {:.4} mm",tr("Frei","Free"),2.*f.radius_mm));
                            ui.label(format!("RMS {:.4} → {:.4} mm",f.rms_mm,m.sigma_mm));
                        }
                        if m.poorly_determined || !m.refine_converged { ui.label(tr("Unsicherer Fit","Uncertain fit")); }
                        if let Some(radius) = m.held_radius_mm { ui.label(format!("{} Ø {:.4} mm",tr("Vorgabe","Fixed"), 2.*radius)); }
                        ui.label(format!("{} {:.3} mm · {:.1}°",tr("Messbereich","Support"), m.support_mm, m.coverage_deg));
                        ui.label(format!("{} {points} · RMS {:.4} mm", m.used_points, m.sigma_mm));
                        let [x,y,z] = m.axis;
                        ui.label(format!("{} · {x:.3} / {y:.3} / {z:.3}",tr("Achse","Axis")));
                        source_button(ui, snap, m.node, commands,de);
                    });
                }
            });
            if other > 0 {
                CollapsingHeader::new(format!("{} ({other})", tr("Weitere Formelemente", "Other features")))
                    .id_salt("primitives").default_open(true).show(ui, |ui| {
                        for n in primitives {
                            ui.push_id(n.id, |ui| {
                                let mut toggle = false;
                                super::feature_row(ui, ui.make_persistent_id("details"), &n.name,
                                    (super::Icon::Metrology, super::STATUS_YELLOW), |ui| {
                                        let icon = if n.visible { super::Icon::Eye } else { super::Icon::EyeOff };
                                        toggle = super::icon_button(ui, icon,
                                            if n.visible { super::ACCENT_CYAN } else { super::TEXT_DISABLED },
                                            tr("Sichtbarkeit umschalten", "Toggle visibility")).clicked();
                                    }, |ui| source_button(ui, snap, n.id, commands, de));
                                if toggle {
                                    commands.push(UiCommand::Scene(SceneCmd::SetNodeVisible(n.id, !n.visible)));
                                }
                            });
                        }
                    });
            }
            if planes + cylinders > 0 {
                ui.add_space(4.0);
                egui::Frame::new()
                    .fill(super::WELL_BG)
                    .stroke(egui::Stroke::new(1.0, super::BORDER_SUBTLE))
                    .corner_radius(5)
                    .inner_margin(egui::Margin::symmetric(7, 4))
                    .show(ui, |ui| {
                        ui.set_width(ui.available_width());
                        legend(ui, snap.project_epoch, de);
                    });
            }
        });
    });
}

fn detected(ui: &mut Ui, snap: &AppStateSnapshot, commands: &mut Vec<UiCommand>, planes: bool, de: bool) {
    use scan_api::FeatureShape;
    let tr = |a,b| if de {a} else {b};
    for map in &snap.feature_maps {
        for (i,f) in map.regions.iter().enumerate() {
            let (name,axis) = match f.shape {
                FeatureShape::Plane {normal,..} if planes => (tr("Ebene","Plane").to_string(),normal),
                FeatureShape::Cylinder {axis,radius,..} if !planes => (format!("{} Ø {:.3} mm",tr("Zylinder","Cylinder"),2.*radius),axis),
                _ => continue,
            };
            Element::Auto(map.source.0,map.hash,i).row(ui,snap.project_epoch,false,de,format!("Auto {}:{} · {name}",map.source.0,i+1),|ui| {
                    ui.label(format!("{} {} · RMS {:.4} mm",f.count,tr("Punkte","points"),f.rms_mm));
                    ui.label(format!("{} {:.3} / {:.3} / {:.3}",tr("Richtung","Direction"),axis[0],axis[1],axis[2]));
                    source_button(ui,snap,map.source,commands,de);
                });
        }
    }
}

/// Only show settings bound to this exact mesh; never substitute current slider values.
pub(super) fn node_details(ui: &mut Ui, snap: &AppStateSnapshot, n: &SceneNode, commands: &mut Vec<UiCommand>, de: bool) {
    let tr = |a,b| if de { a } else { b };
    if n.kind == SceneNodeKind::Mesh {
        if let Some(binding) = snap.feature_meshes.iter().find(|h| h.result == n.id) {
            let r = binding.recipe;
            ui.collapsing(tr("Feature-Filter", "Feature filter"), |ui| {
                ui.label(format!("{} {:.0} % · {} {:.0} %", tr("Ebenen", "Planes"), r.plane_strength*100., tr("Zylinder", "Cylinders"), r.cylinder_strength*100.));
                ui.label(format!("Limit {:.3} mm · {} {}", r.limit_mm, r.disabled.count_ones(), tr("deaktiviert", "disabled")));
            });
        }
        if let Some(h) = snap.precision_history.iter().find(|h| h.result == Some(n.id)) {
            let r = h.recipe;
            ui.collapsing(tr("Präzisionsfilter", "Precision filter"), |ui| {
                ui.label(format!("{} {:.0} % · Limit {:.3} mm", tr("Glättung", "Smoothing"), 100.*r.strength, r.limit_mm));
                ui.label(format!("{} {:.3} / {:.3} mm", tr("Randabstand", "Edge distance"), r.inset[0], r.inset[1]));
                ui.label(if r.sigma == 0. { tr("Ausreißer · Auto", "Outliers · Auto").into() } else { format!("{} · {:.2} σ", tr("Ausreißer", "Outliers"), r.sigma) });
            });
        }
        if let Some(report) = snap.mesh_report.as_ref().filter(|_| snap.mesh_report_node == Some(n.id)) {
            ui.collapsing(tr("Vernetzungsfilter", "Meshing report"), |ui| {
                ui.label(format!("{:?} · {:.3} mm", report.method, report.voxel_mm));
                if let Some(r) = &report.effective_recipe {
                    ui.collapsing(tr("Glättung", "Smoothing"), |ui| {
                        ui.label(format!("{}: {} · {} {} {}", tr("Eben", "Flat"), r.smooth_iterations_flat, tr("Rund:", "Round:"), r.smooth_iterations_round, tr("Durchgänge", "passes")));
                        ui.label(format!("λ {:.3} · {} {:.3}", r.smooth_lambda, tr("Rundung", "Roundness"), r.round_strength));
                    });
                    ui.collapsing(tr("Kantenschutz", "Edge protection"), |ui| {
                        ui.label(format!("{:.1}° · {} {}", r.edge_angle_deg, r.sharpen_iterations, tr("Schärfungen", "sharpening passes")));
                        ui.label(format!("{} {:.3} mm", tr("Max. Korrektur", "Max. correction"), r.sharpen_max_snap_mm));
                    });
                    ui.collapsing(tr("Bereinigung und Reduktion", "Cleanup and reduction"), |ui| {
                        ui.label(format!("{} {} · {} {}", report.spikes_suppressed, tr("Spitzen entfernt", "spikes removed"), report.holes_filled, tr("Löcher geschlossen", "holes closed")));
                        ui.label(format!("{} {:.1} %", tr("Beibehaltungsziel", "Retention target"), r.decimate_keep_ratio*100.));
                    });
                } else { ui.small(tr("Keine Filterparameter gespeichert", "No filter parameters saved")); }
            });
        } else if let Some(v) = snap.archived_variants.iter().find(|v| v.result_node == n.id) {
            if ui.small_button(tr("Vernetzungsfilter laden", "Load meshing report")).clicked() {
                commands.push(UiCommand::Scene(SceneCmd::SelectArchivedVariant(ArchivedVariantSelection {
                    project_epoch: snap.project_epoch, result_node: n.id, iteration_id: v.iteration_id,
                })));
            }
        } else if !snap.parametric.iter().any(|r| r.target == n.id) && !snap.precision_history.iter().any(|h| h.result == Some(n.id)) && !snap.feature_meshes.iter().any(|h| h.result == n.id) {
            ui.small(tr("Kein Filterbericht verfügbar", "No filter report available"));
        }
    }
    ui.collapsing(tr("Geometrie", "Geometry"), |ui| {
        let [a,b] = n.bounds_mm;
        ui.label(format!("{:.2} × {:.2} × {:.2} mm", b[0]-a[0], b[1]-a[1], b[2]-a[2]));
        ui.label(format!("{} {} · {} {}", n.vertex_count, tr("Punkte", "points"), n.triangle_count, tr("Dreiecke", "triangles")));
    });
}
