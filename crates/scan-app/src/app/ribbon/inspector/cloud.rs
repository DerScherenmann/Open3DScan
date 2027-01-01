//! Offline source picker. This binding never enters presets or the scene selection.
use super::*;
use scan_api::{CloudSourceInfo, CloudSourceKind, MeshCmd, SceneNode};

pub(super) fn supported(t: Tool) -> bool {
    matches!(t, Generate | SmoothFusion | FusionCloud)
}

fn reason(s: &AppStateSnapshot, t: Tool, info: CloudSourceInfo, de: bool) -> Option<&'static str> {
    let tr = |d, e| if de { d } else { e };
    let Some(node) = node(s, info) else {
        return Some(tr("Quelle nicht verfügbar", "Source unavailable"));
    };
    if node.locked {
        return Some(tr("Punktwolke zuerst entsperren", "Unlock the cloud first"));
    }
    if node.vertex_count < 3 {
        return Some(tr(
            "Mindestens drei Punkte erforderlich",
            "At least three points required",
        ));
    }
    if info.has_selection {
        return Some(tr(
            "Punktauswahl zuerst aufheben",
            "Clear the point selection first",
        ));
    }
    if t == SmoothFusion && info.kind != CloudSourceKind::Original {
        return Some(tr(
            "Originalfusion erforderlich",
            "Original fusion required",
        ));
    }
    if t == FusionCloud
        && !info.oriented_import
        && !s
            .timelines
            .iter()
            .any(|tl| tl.node == info.node && (1..=tl.frames).contains(&tl.cursor))
    {
        return Some(tr(
            "Messzeitleiste oder Import mit Normalen erforderlich",
            "Scan timeline or oriented import required",
        ));
    }
    None
}
pub(super) fn valid(s: &AppStateSnapshot, t: Tool, i: CloudSourceInfo) -> bool {
    s.cloud_sources.contains(&i) && reason(s, t, i, false).is_none()
}
fn node(s: &AppStateSnapshot, info: CloudSourceInfo) -> Option<&SceneNode> {
    s.scene
        .iter()
        .find(|n| n.id == info.node && n.kind == SceneNodeKind::PointCloud)
}
fn kind(k: CloudSourceKind, de: bool) -> &'static str {
    use CloudSourceKind::*;
    let (d, e) = match k {
        Original => ("Originalfusion", "Original fusion"),
        Smoothed => ("Geglättete Fusion", "Smoothed fusion"),
        Imported => ("Import", "Imported"),
        Mixed => ("Gemischt", "Mixed"),
        Derived => ("Abgeleitet", "Derived"),
    };
    if de { d } else { e }
}
impl RaptorStudioApp {
    pub(in crate::app::ribbon) fn cloud_unavailable(
        &self,
        t: Tool,
        s: &AppStateSnapshot,
    ) -> Option<String> {
        let de = self.settings.saved.language == Language::Deutsch;
        if let Some(job) = &s.active_job {
            return Some(format!(
                "{}: {}",
                self.settings.tr("Bitte warten", "Please wait"),
                job.label
            ));
        }
        if t == Generate && self.mesh_panel.precision_open() {
            return Some(
                self.settings
                    .tr("Präzisionsdialog schließen", "Close precision dialog")
                    .into(),
            );
        }
        if s.cloud_sources
            .iter()
            .any(|&i| reason(s, t, i, de).is_none())
        {
            return None;
        }
        s.cloud_sources
            .iter()
            .find_map(|&i| reason(s, t, i, de))
            .map(str::to_owned)
    }
    pub(super) fn cloud_choice(&self, t: Tool, s: &AppStateSnapshot) -> Option<CloudSourceInfo> {
        s.cloud_sources
            .iter()
            .copied()
            .find(|i| Some(i.node) == s.active_node && reason(s, t, *i, false).is_none())
            .or_else(|| {
                let &(epoch, info) = self.ribbon.inspector.last_cloud.get(&t)?;
                (epoch == s.project_epoch && valid(s, t, info)).then_some(info)
            })
    }
    pub(in crate::app::ribbon) fn bound_cloud(&self) -> Option<CloudSourceInfo> {
        self.ribbon.inspector.session.as_ref()?.cloud
    }
    pub(super) fn cloud_picker(
        &mut self,
        ui: &mut Ui,
        s: &AppStateSnapshot,
        t: Tool,
        de: bool,
        commands: &mut Vec<UiCommand>,
    ) -> bool {
        let tr = |d, e| if de { d } else { e };
        let old = self.bound_cloud();
        let mut next = old;
        let label = |n: &SceneNode| format!("{} · #{}", n.name, n.id.0);
        let details = |n: &SceneNode, i: CloudSourceInfo| {
            let mut text = kind(i.kind, de).to_owned();
            if !n.visible {
                text.push_str(tr(" · ausgeblendet", " · hidden"))
            }
            text
        };
        ui.small(tr("Quellpunktwolke", "Source cloud"));
        let placeholder = tr("Punktwolke wählen", "Choose a cloud");
        let width = ui.available_width();
        egui::ComboBox::from_id_salt("offline_source")
            .width(width)
            .truncate()
            .selected_text(
                old.and_then(|i| node(s, i))
                    .map(label)
                    .unwrap_or_else(|| placeholder.into()),
            )
            .show_ui(ui, |ui| {
                ui.set_max_width(width);
                for &i in &s.cloud_sources {
                    let Some(n) = node(s, i) else { continue };
                    ui.push_id((i.node, i.revision), |ui| {
                        let why = reason(s, t, i, de);
                        let resp = ui.add_enabled(
                            why.is_none(),
                            Button::selectable(old == Some(i), label(n)).truncate(),
                        );
                        if resp.clicked() {
                            next = Some(i)
                        }
                        ui.small(details(n, i));
                        if let Some(why) = why {
                            ui.colored_label(STATUS_YELLOW, why);
                        }
                    });
                }
            })
            .response
            .on_hover_text(tr(
                "Quelle unabhängig von der Szenenauswahl wählen.",
                "Choose a source independently of the scene selection.",
            ));
        if next != old {
            // Cancel only the old preview. A source change is not Apply: preserve the
            // original Cancel baseline, preset selection and current parameter draft.
            let first = commands.len();
            let mut ctx = PanelCtx {
                snap: s,
                commands,
                fit_node: &mut None,
                selected_points: 0,
                interaction: &mut self.interaction,
            };
            if t == FusionCloud {
                self.edit_panel.cancel_operation(t, &mut ctx);
            } else if t == SmoothFusion
                && let Some(info) = old
            {
                self.mesh_panel.cancel_operation(t, &mut ctx);
                wrap(&mut commands[first..], s.project_epoch, info);
                if s.active_job.is_some() && commands.len() > first {
                    self.ribbon.inspector.pending_smoothing =
                        Some((s.project_epoch, old, commands.remove(first)));
                }
            }
            if let Some(op) = &mut self.ribbon.inspector.session {
                op.cloud = next;
            }
            self.ribbon.inspector.error = None;
            ui.ctx().request_repaint();
            return false;
        }
        if let Some(i) = old
            && let Some(n) = node(s, i)
        {
            ui.small(details(n, i));
            true
        } else {
            false
        }
    }
}

pub(super) fn wrap(commands: &mut [UiCommand], epoch: u64, info: CloudSourceInfo) {
    for cmd in commands {
        let UiCommand::Mesh(mesh) = cmd else { continue };
        if matches!(
            mesh,
            MeshCmd::PartMesh { .. }
                | MeshCmd::QualityMerge { .. }
                | MeshCmd::GoalMesh { .. }
                | MeshCmd::SmoothFusion { .. }
                | MeshCmd::FusionPreview(..)
                | MeshCmd::FusionApply(..)
                | MeshCmd::FusionModel(..)
        ) || matches!(mesh,MeshCmd::WithHoleLimit{command,..} if matches!(command.as_ref(),MeshCmd::GoalMesh{..}))
        {
            *cmd = UiCommand::WithCloudSource {
                source: info.node,
                project_epoch: epoch,
                revision: info.revision,
                command: Box::new(cmd.clone()),
            };
        }
    }
}
