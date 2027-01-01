use super::*;

use scan_api::OverlapMap;
fn current(s: &AppStateSnapshot, m: &OverlapMap) -> bool {
    m.epoch == s.project_epoch
        && m.mesh
            .upgrade()
            .is_some_and(|mesh| m.matches(m.node, &mesh))
}
fn activate(s: &AppStateSnapshot, m: &OverlapMap, cmd: &mut Vec<UiCommand>) {
    if !current(s, m) || s.active_job.is_some() || crate::app::capture_active(s) {
        return;
    }
    for other in s
        .overlap_maps
        .iter()
        .filter(|o| o.source == m.source && o.node != m.node && current(s, o))
    {
        if s.scene
            .iter()
            .any(|n| n.id == other.node && n.visible && !n.locked)
        {
            cmd.push(UiCommand::Scene(SceneCmd::SetNodeVisible(
                other.node, false,
            )));
        }
    }
    cmd.push(UiCommand::Scene(SceneCmd::SetNodeVisible(m.node, true)));
    cmd.push(UiCommand::Scene(SceneCmd::SelectNode(Some(m.node))));
    cmd.push(UiCommand::Scene(SceneCmd::SetShadingMode(
        scan_api::ShadingMode::ScanQuality,
    )));
}
pub(super) fn branch(
    ui: &mut egui::Ui,
    s: &AppStateSnapshot,
    m: &OverlapMap,
    cmd: &mut Vec<UiCommand>,
    de: bool,
) {
    if !current(s, m) {
        return;
    }
    let label = if de { "Qualitätskarte" } else { "Quality map" };
    let ready = s.active_job.is_none()
        && !crate::app::capture_active(s)
        && !crate::paint::open(ui.ctx())
        && s.timeline_preview.is_none()
        && s.rebuild_preview.is_none()
        && s.fusion_preview.is_none()
        && s.precision_preview.is_none()
        && s.smoothing_preview.is_none();
    if ui
        .add_enabled(
            ready,
            egui::Button::new(format!("{label} · {:.3} mm", m.tolerance_mm)),
        )
        .on_hover_text(if de {
            "Karte zeigen und andere Qualitätskopien dieser Quelle ausblenden."
        } else {
            "Show map and hide other quality copies of this source."
        })
        .clicked()
    {
        activate(s, m, cmd);
    }
    let replay = m.replayable
        && s.cloud_sources.iter().any(|c| {
            c.node == m.source && c.revision == m.source_revision && c.retained_fields >= 2
        });
    let status = match (de, replay) {
        (true, true) => "Grenze im 3D-Fenster ändern",
        (true, false) => "Nur Ansicht · Quelle fehlt oder geändert",
        (false, true) => "Edit threshold in viewport",
        (false, false) => "View only · missing or changed source",
    };
    ui.small(format!("#{} · {status}", m.source.0));
    ui.collapsing(
        if de {
            "Entscheidungen (Rasterpunkte)"
        } else {
            "Decisions (voxels)"
        },
        |ui| {
            let labels = if de {
                ["Übereinstimmend", "Bevorzugt", "Ungeklärt"]
            } else {
                ["Agreed", "Preferred", "Unresolved"]
            };
            for (i, label) in labels.iter().enumerate() {
                let [r, g, b] = OverlapMap::color((i + 1) as u8);
                ui.colored_label(
                    Color32::from_rgb(r, g, b),
                    format!("{label}: {}", m.counts[i]),
                );
            }
        },
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use scan_api::*;
    use std::sync::Arc;

    #[test]
    fn switching_quality_copy_preserves_unrelated_mesh() {
        let mesh = Arc::new(MeshBuffer::default());
        let mut s = AppStateSnapshot::default();
        for (id, source) in [(1, 10), (2, 10), (3, 11)] {
            let node = SceneNodeId(id);
            s.scene.push(SceneNode {
                id: node,
                name: format!("Q{id}"),
                kind: SceneNodeKind::Mesh,
                visible: id != 2,
                locked: false,
                vertex_count: 0,
                triangle_count: 0,
                bounds_mm: [[0.; 3]; 2],
                transform: [[0.; 4]; 4],
            });
            s.overlap_maps.push(OverlapMap {
                seam: None,
                node,
                source: SceneNodeId(source),
                replayable: true,
                source_revision: 0,
                epoch: s.project_epoch,
                mesh: Arc::downgrade(&mesh),
                revision: 0,
                tolerance_mm: 0.25,
                counts: [5, 6, 7],
                classes: Default::default(),
            });
        }
        let mut cmds = vec![];
        activate(&s, &s.overlap_maps[1], &mut cmds);
        assert!(matches!(
            cmds.as_slice(),
            [
                UiCommand::Scene(SceneCmd::SetNodeVisible(SceneNodeId(1), false)),
                UiCommand::Scene(SceneCmd::SetNodeVisible(SceneNodeId(2), true)),
                UiCommand::Scene(SceneCmd::SelectNode(Some(SceneNodeId(2)))),
                UiCommand::Scene(SceneCmd::SetShadingMode(ShadingMode::ScanQuality))
            ]
        ));
        drop(mesh);
        cmds.clear();
        activate(&s, &s.overlap_maps[1], &mut cmds);
        assert!(cmds.is_empty());
    }
}
