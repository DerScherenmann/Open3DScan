use super::{PanelCtx, primary_button, source_cloud, tr};
use scan_api::{FeatureRecipe, FeatureShape, MeshCmd, SceneCmd, UiCommand};

#[derive(Default)]
pub(super) struct AutoEditor {
    pending: Option<[f32; 4]>,
    draft: Option<FeatureRecipe>,
    epoch: Option<u64>,
    original: bool,
}

impl AutoEditor {
    pub(super) fn settings(&self) -> [f32; 4] {
        self.pending
            .or_else(|| {
                self.draft.map(|r| {
                    [
                        r.plane_strength,
                        r.cylinder_strength,
                        r.limit_mm,
                        r.import_mm,
                    ]
                })
            })
            .unwrap_or([0.5, 0.25, 0.025, 0.5])
    }
    pub(super) fn set_settings(&mut self, values: [f32; 4]) {
        self.pending = Some(values);
    }

    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, limit: Option<f32>, de: bool) {
        let snap = ctx.snap;
        let project_epoch = snap.project_epoch;
        if self.epoch != Some(project_epoch) {
            self.draft = None;
            self.epoch = Some(project_epoch);
        }
        let cloud = source_cloud(snap);
        if !snap.feature_meshes.is_empty() {
            let mut selected = None;
            egui::CollapsingHeader::new(tr(
                de,
                "Feature-Netze weiterbearbeiten",
                "Resume editing feature meshes",
            ))
            .default_open(cloud.is_none())
            .show(ui, |ui| {
                for binding in &snap.feature_meshes {
                    if let Some(node) = snap.scene.iter().find(|n| n.id == binding.result)
                        && ui
                            .push_id(node.id.0, |ui| ui.button(&node.name))
                            .inner
                            .clicked()
                    {
                        selected = Some(*binding);
                    }
                }
            });
            if let Some(binding) = selected {
                let source = binding.recipe.source;
                self.draft = Some(binding.recipe);
                self.pending = None;
                ctx.commands
                    .push(UiCommand::Scene(SceneCmd::SetNodeVisible(source, true)));
                ctx.commands
                    .push(UiCommand::Scene(SceneCmd::SelectNode(Some(source))));
                return;
            }
        }
        let Some(node) = cloud.filter(|n| n.visible) else {
            ui.label(tr(
                de,
                "Sichtbare Quellwolke wählen.",
                "Select a visible source cloud.",
            ));
            return;
        };
        let source = node.id;
        let Some(map) = snap.feature_maps.iter().find(|m| m.source == source) else {
            if primary_button(
                ui,
                tr(
                    de,
                    "Features automatisch erkennen",
                    "Detect features automatically",
                ),
                snap.active_job.is_none(),
            )
            .clicked()
            {
                self.draft = None;
                ctx.interaction.cancel_single_pick();
                ctx.interaction.hole_tool.close();
                ctx.commands.push(UiCommand::Mesh(MeshCmd::DetectFeatures {
                    source,
                    project_epoch,
                }));
                return;
            }
            ui.small(tr(
                de,
                "Ebenen und Zylinder suchen. Erst nach der Vorschau wird vernetzt.",
                "Detect planes and cylinders. Review the preview before meshing.",
            ));
            return;
        };
        ctx.interaction.cancel_single_pick();
        let recipe = self.draft.get_or_insert_with(|| FeatureRecipe::new(map));
        if recipe.source != source || recipe.hash != map.hash {
            *recipe = FeatureRecipe::new(map);
        }
        if let Some(values) = self.pending.take() {
            let r = &mut *recipe;
            [
                r.plane_strength,
                r.cylinder_strength,
                r.limit_mm,
                r.import_mm,
            ] = values;
        }
        let total: usize = map.regions.iter().map(|r| r.count).sum();
        ui.strong(if de {
            format!("{} Features · {} Punkte", map.regions.len(), total)
        } else {
            format!("{} features · {} points", map.regions.len(), total)
        });
        ui.small(if de {
            format!(
                "{} Rand- oder unsichere Punkte bleiben geschützt.",
                map.labels.len() - total
            )
        } else {
            format!(
                "{} boundary or uncertain points stay protected.",
                map.labels.len() - total
            )
        });
        if map.regions.len() == 64 {
            ui.small(tr(
                de,
                "Anzeigelimit: 64 Bereiche. Weitere bleiben geschützt.",
                "Display limit: 64 regions. Others stay protected.",
            ));
        }
        ui.small(tr(de,"Blau: Ebene · Türkis: Zylinder · Grau: geschützt. Durchscheinende Punktvorschau, max. 15.000 Punkte.","Blue: plane · cyan: cylinder · grey: protected. Translucent preview, up to 15,000 points."));
        ui.checkbox(
            &mut self.original,
            tr(de, "Originalpositionen zeigen", "Show original positions"),
        );
        ui.add(
            egui::Slider::new(&mut recipe.plane_strength, 0.0..=1.0)
                .text(tr(de, "Ebenen", "Planes")),
        );
        ui.add(
            egui::Slider::new(&mut recipe.cylinder_strength, 0.0..=1.0).text(tr(
                de,
                "Zylinder",
                "Cylinders",
            )),
        );
        ui.add(
            egui::Slider::new(&mut recipe.limit_mm, 0.001..=0.1)
                .fixed_decimals(3)
                .text("Limit mm"),
        );
        ui.add(egui::Slider::new(&mut recipe.import_mm, 0.2..=2.0).text("Import mm"));
        let mut focus = None;
        egui::CollapsingHeader::new(tr(de, "Bereiche glätten", "Smooth regions"))
            .default_open(true)
            .show(ui, |ui| {
                ui.small(tr(
                    de,
                    "Haken entfernen zum Schützen · Maus darüber zum Hervorheben",
                    "Uncheck to protect · hover to highlight",
                ));
                for (i, f) in map.regions.iter().enumerate() {
                    let bit = 1u64 << i;
                    let mut active = recipe.disabled & bit == 0;
                    let title = match f.shape {
                        FeatureShape::Plane { .. } => tr(de, "Ebene", "Plane").into(),
                        FeatureShape::Cylinder { radius, .. } => {
                            if de {
                                format!("Zylinder Ø {:.3} mm", 2. * radius)
                            } else {
                                format!("Cylinder Ø {:.3} mm", 2. * radius)
                            }
                        }
                    };
                    let response = ui.checkbox(&mut active, format!("{} · {title}", i + 1));
                    if response.changed() {
                        recipe.disabled ^= bit;
                    }
                    if response.hovered() {
                        focus = Some(i);
                    }
                }
            });
        ctx.interaction.feature_overlay = Some((*recipe, self.original, focus));
        let active = map.regions.iter().enumerate().any(|(i, f)| {
            recipe.disabled & (1u64 << i) == 0
                && match f.shape {
                    FeatureShape::Plane { .. } => recipe.plane_strength > 0.,
                    FeatureShape::Cylinder { .. } => recipe.cylinder_strength > 0.,
                }
        });
        if primary_button(
            ui,
            tr(de, "Feature-Netz erstellen", "Create feature mesh"),
            active && !ctx.interaction.hole_tool.active,
        )
        .clicked()
        {
            ctx.commands.push(super::reconstruction(
                MeshCmd::FeatureMesh {
                    recipe: *recipe,
                    project_epoch,
                },
                limit,
            ));
        }
        ui.small(tr(
            de,
            "Keine globale Glättung oder Reduktion. Original bleibt erhalten.",
            "No global smoothing or decimation. Original preserved.",
        ));
        ui.collapsing(tr(de,"Zuordnung lösen","Detach features"), |ui| {
            ui.label(tr(de,"Entfernt die Erkennung und alle Feature-Rezepte dieser Quelle. Netze bleiben bestehen.","Remove detection and all feature recipes for this source. Meshes are kept."));
            if ui.button(tr(de,"Zuordnung jetzt lösen","Detach now")).clicked() {
                ctx.commands.push(UiCommand::Mesh(MeshCmd::RemoveFeatures {source,project_epoch}));
            }
        });
    }
}
