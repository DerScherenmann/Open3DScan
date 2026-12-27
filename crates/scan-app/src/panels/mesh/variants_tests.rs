//! All data in these native rendererless UI tests is synthetic.
use super::*;
use crate::app::ribbon::catalog::Tool;
use crate::panels::{PanelCtx, mesh::MeshPanel};
use scan_api::*;

pub(crate) fn fixture() -> AppStateSnapshot {
    let mut snap = AppStateSnapshot {
        project_epoch: 7,
        ..Default::default()
    };
    for id in [11, 12] {
        snap.scene.push(SceneNode {
            id: SceneNodeId(id),
            name: format!("Result {id}"),
            kind: SceneNodeKind::Mesh,
            visible: true,
            locked: false,
            vertex_count: 30,
            triangle_count: 10,
            bounds_mm: [[-10.0; 3], [50.0; 3]],
            transform: [[0.0; 4]; 4],
        });
        snap.archived_variants.push(ArchivedVariantSummary {
            iteration_id: id + 100,
            result_node: SceneNodeId(id),
            source_node: SceneNodeId(1),
            input_sha256: [id as u8; 32],
            voxel_mm: 0.2,
            observed_count: 0,
            unknown_count: 30,
            deviation_rms_mm: 0.0,
        });
    }
    snap
}

#[test]
fn automatic_features_require_review_before_creation() {
    let mut snap = fixture();
    snap.scene[0].kind = SceneNodeKind::PointCloud;
    let source = snap.scene[0].id;
    snap.active_node = Some(source);
    let mut panel = MeshPanel::default();
    let ctx = egui::Context::default();
    let cmd = click(&mut panel, &snap, &ctx, "Features automatisch erkennen");
    assert!(matches!(
        cmd.as_slice(),
        [UiCommand::Mesh(MeshCmd::DetectFeatures {
            source: SceneNodeId(11),
            project_epoch: 7
        })]
    ));
    snap.feature_maps.push(std::sync::Arc::new(FeatureMap {
        source,
        hash: [1; 32],
        labels: vec![1; 100].into(),
        regions: vec![FeatureRegion {
            shape: FeatureShape::Plane {
                point: [0.; 3],
                normal: [0., 0., 1.],
            },
            count: 100,
            rms_mm: 0.003,
        }],
    }));
    assert!(frame(&mut panel, &snap, &ctx, vec![]).0.is_empty());
    let cmd = click(&mut panel, &snap, &ctx, "Feature-Netz erstellen");
    assert!(
        matches!(cmd.as_slice(), [UiCommand::Mesh(MeshCmd::FeatureMesh { recipe, project_epoch: 7 })] if recipe.source == source)
    );
    click(&mut panel, &snap, &ctx, "Kleine Löcher");
    let cmd = click(&mut panel, &snap, &ctx, "Feature-Netz erstellen");
    assert!(
        matches!(cmd.as_slice(),[UiCommand::Mesh(MeshCmd::WithHoleLimit { max_perimeter_mm: 6.0, command })] if matches!(**command, MeshCmd::FeatureMesh {..}))
    );
}

#[test]
fn smoothing_preview_uses_selected_cloud_and_requires_explicit_apply() {
    let mut snap = fixture();
    snap.scene[0].kind = SceneNodeKind::PointCloud;
    snap.archived_variants.clear();
    snap.active_cloud_revision = Some(10);
    snap.active_node = Some(snap.scene[0].id);
    let mut panel = MeshPanel::default();
    let ctx = egui::Context::default();
    let cmd = click(&mut panel, &snap, &ctx, "Glättung vorschauen");
    assert!(matches!(
        cmd.as_slice(),
        [UiCommand::Mesh(MeshCmd::SmoothFusion {
            source: SceneNodeId(11),
            project_epoch: 7,
            action: FusionAction::Preview,
            ..
        })]
    ));
    assert!(click(&mut panel, &snap, &ctx, "Als Fusionskopie übernehmen").is_empty());
    let cloud = std::sync::Arc::new(PointCloudBuffer {
        revision: 91,
        ..Default::default()
    });
    snap.smoothing_preview = Some(SmoothingPreview {
        source: SceneNodeId(11),
        project_epoch: 7,
        source_revision: 10,
        recipe: Default::default(),
        cloud: cloud.clone(),
        changed_voxels: 12,
        supported: 8,
        peak_mm: 0.02,
        rms_mm: 0.01,
    });
    let mut stale = snap.clone();
    stale.active_cloud_revision = Some(11);
    assert!(!panel.show_smoothing(&mut stale));
    assert!(click(&mut panel, &stale, &ctx, "Als Fusionskopie übernehmen").is_empty());
    let mut view = snap.clone();
    assert!(panel.show_smoothing(&mut view));
    assert!(std::sync::Arc::ptr_eq(
        &view.timeline_preview.unwrap().1,
        &cloud
    ));
    assert!(click(&mut panel, &snap, &ctx, "Original zum Vergleich zeigen").is_empty());
    assert!(!panel.show_smoothing(&mut snap.clone()));
    let apply = click(&mut panel, &snap, &ctx, "Als Fusionskopie übernehmen");
    assert!(matches!(
        apply.as_slice(),
        [UiCommand::Mesh(MeshCmd::SmoothFusion {
            source: SceneNodeId(11),
            action: FusionAction::Apply(91),
            ..
        })]
    ));
    let discard = click(&mut panel, &snap, &ctx, "Vorschau verwerfen");
    assert!(matches!(
        discard.as_slice(),
        [UiCommand::Mesh(MeshCmd::SmoothFusion {
            action: FusionAction::Discard,
            ..
        })]
    ));
}

#[test]
fn solid_copy_targets_only_current_mesh() {
    let mut snap = fixture();
    snap.active_node = Some(SceneNodeId(11));
    let mut panel = MeshPanel::default();
    let ctx = egui::Context::default();
    let cmd = click(&mut panel, &snap, &ctx, "Körper als Kopie erstellen");
    assert!(matches!(
        cmd.as_slice(),
        [UiCommand::Mesh(MeshCmd::SolidCopy {
            target: SceneNodeId(11),
            project_epoch: 7,
            base_mm: 2.0,
            preserve: true,
            ..
        })]
    ));
    click(&mut panel, &snap, &ctx, "Boden erzeugen");
    let cmd = click(&mut panel, &snap, &ctx, "Körper als Kopie erstellen");
    assert!(matches!(
        cmd.as_slice(),
        [UiCommand::Mesh(MeshCmd::SolidCopy { base_mm: 0.0, .. })]
    ));
}

#[test]
fn copy_presets_validate_before_mutation() {
    let mut panel = MeshPanel::default();
    for (tool, key) in [(Tool::SmoothFusion, "limit_mm"), (Tool::SolidCopy, "grid")] {
        let mut values = panel.parameters(tool);
        values[key] = serde_json::json!(0.5);
        assert!(panel.restore(tool, &values));
        assert_eq!(panel.parameters(tool), values);
        let mut bad = values.clone();
        bad[key] = serde_json::json!(0.0);
        assert!(!panel.restore(tool, &bad));
        assert_eq!(panel.parameters(tool), values);
    }
}

#[test]
fn repair_copy_available_on_archived_mesh() {
    let mut snap = fixture();
    snap.active_node = Some(SceneNodeId(11));
    let cmd = click(
        &mut MeshPanel::default(),
        &snap,
        &egui::Context::default(),
        "Reparaturkopie erstellen",
    );
    assert!(matches!(
        cmd.as_slice(),
        [UiCommand::Mesh(MeshCmd::RepairCopy {
            target: SceneNodeId(11),
            project_epoch: 7
        })]
    ));
}

#[test]
fn precision_panel_selects_wall_before_meshing() {
    let mut snap = fixture();
    snap.scene[0].kind = SceneNodeKind::PointCloud;
    snap.active_node = Some(snap.scene[0].id);
    let mut panel = MeshPanel::default();
    let ctx = egui::Context::default();
    panel.precision.open = true;
    let (_, labels) = frame(&mut panel, &snap, &ctx, vec![]);
    assert!(labels.iter().any(|(s, _)| s == "Wand anklicken"));
    assert!(click(&mut panel, &snap, &ctx, "Rekonstruieren (zielgerichtet)").is_empty());
}

pub(crate) fn configured_panel(snap: &AppStateSnapshot) -> MeshPanel {
    let mut panel = MeshPanel::default();
    panel.variants.slots = [Some(selection(snap, 0)), Some(selection(snap, 1))];
    panel.sync_snapshot(snap);
    panel
}

pub(crate) fn local_state(panel: &MeshPanel) -> ([Option<ArchivedVariantSelection>; 2], bool) {
    (panel.variants.slots, panel.variants.pending.is_some())
}

pub(crate) fn selection(snap: &AppStateSnapshot, index: usize) -> ArchivedVariantSelection {
    let v = &snap.archived_variants[index];
    ArchivedVariantSelection {
        project_epoch: snap.project_epoch,
        result_node: v.result_node,
        iteration_id: v.iteration_id,
    }
}

pub(crate) fn publish(snap: &mut AppStateSnapshot, request: ArchivedVariantShow) {
    let s = request.selection;
    let goals = MeshGoals::METROLOGY;
    let recipe = derive_mesh_recipe(&goals, 0.02);
    let repair = ArchivedRepairParams {
        smooth_iterations_flat: 2,
        smooth_iterations_round: 3,
        smooth_lambda: 0.41,
        round_strength: 0.6,
        artifact_extra_iterations: 7,
        edge_angle_deg: 33.0,
        flat_tolerance_deg: 8.0,
        cluster_tolerance_deg: 12.0,
        artifact_residual: 0.24,
        artifact_view_diversity: 0.3,
        spike_sigma: 3.0,
        spike_abs_mm: 0.07,
        spike_max_pull_mm: 0.1,
        sharpen_iterations: 4,
        sharpen_max_snap_mm: 0.04,
        sharpen_snap_range_mm: 0.13,
    };
    snap.active_node = Some(s.result_node);
    snap.archived_variant_show = Some(request);
    snap.selected_archived_variant = Some(s);
    snap.mesh_report_node = Some(s.result_node);
    snap.mesh_report = Some(MeshQualityReport {
        source_name: format!("Stored source for {}", s.result_node.0),
        voxel_mm: 0.02,
        deviation_unknown_count: 30,
        vertex_count: 30,
        ..Default::default()
    });
    snap.selected_archive_detail = Some(ArchivedVariantDetail {
        detail_version: 1,
        result_node: s.result_node,
        iteration_id: s.iteration_id,
        source_node: SceneNodeId(1),
        source_revision: None,
        created_monotonic_us: 123456,
        algorithm: "synthetic-test".into(),
        algorithm_version: "test-v1".into(),
        calibration_ref: "unknown".into(),
        source_raw: None,
        input_sha256: [s.result_node.0 as u8; 32],
        parameter_sha256: [22; 32],
        result_sha256: [33; 32],
        settings: ArchivedVariantSettings {
            goals,
            voxel_mm: 0.02,
            method: recipe.method,
            topology: MeshOutputTopology::Triangles,
            requested: recipe,
            effective: recipe,
            requested_repair: repair.clone(),
            applied_repair: None,
            repair_attempts: vec![repair],
            safety_budget_mm: 0.123,
            deviation_policy: ArchivedDeviationPolicy::ApproximateMissingCornerFillCropIgnored,
        },
    });
}

#[cfg(feature = "experimental-t14")]
#[test]
fn measured_dialog_passes_selected_resolution_and_ignores_stale_project() {
    use crate::panels::file_dialog::DialogResult;
    use scan_api::ResolutionMode;
    let mut panel = MeshPanel::default();
    let snap = AppStateSnapshot {
        project_epoch: 17,
        ..Default::default()
    };
    let mode = ResolutionMode::Adaptive {
        min_mm: 0.2,
        max_mm: 0.5,
    };
    let egui = egui::Context::default();
    for epoch in [16, 17] {
        panel.measured_dialog.complete_for_test(DialogResult {
            path: Some("scan.raptor-raw".into()),
            payload: (epoch, mode, scan_api::ReplayMethod::Huber, None),
        });
        let (cmds, _) = frame(&mut panel, &snap, &egui, vec![]);
        if epoch == 17 {
            assert!(
                matches!(cmds.as_slice(), [UiCommand::Mesh(MeshCmd::ReconstructMeasured {
                raw, derived, mode: selected, project_epoch: 17, method: scan_api::ReplayMethod::Huber,
            })] if *selected == mode && raw.to_str() == Some("scan.raptor-raw") && derived.to_str() == Some("scan.raptor-derv"))
            );
        } else {
            assert!(cmds.is_empty());
        }
    }
}

#[cfg(feature = "experimental-t14")]
#[test]
fn replay_stale_selection_and_language() {
    use crate::panels::file_dialog::DialogResult;
    use scan_api::ReplayMethod;
    let mut panel = MeshPanel::default();
    assert_eq!(panel.replay, ReplayMethod::Ray);
    for (de, title) in [(true, "Referenz · Strahl"), (false, "Baseline · ray")] {
        assert_eq!(super::super::replay_label(panel.replay, de), title);
    }
    panel.measured_dialog.complete_for_test(DialogResult {
        path: Some("changed.raptor-raw".into()),
        payload: (
            0,
            scan_api::ResolutionMode::Fixed { voxel_mm: 0.5 },
            ReplayMethod::Ray,
            Some(scan_api::SceneNodeId(5)),
        ),
    });
    let (cmds, labels) = frame(
        &mut panel,
        &Default::default(),
        &egui::Context::default(),
        vec![],
    );
    assert!(cmds.is_empty());
    assert!(labels.iter().any(|(s, _)| s.contains("Referenz · Strahl")));
}

pub(crate) fn frame(
    panel: &mut MeshPanel,
    snap: &AppStateSnapshot,
    egui: &egui::Context,
    events: Vec<egui::Event>,
) -> (Vec<UiCommand>, Vec<(String, egui::Pos2)>) {
    let mut commands = Vec::new();
    let mut fit = None;
    let mut interaction = crate::interaction::ViewportInteraction::default();
    let mut output = egui.run_ui(
        egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(1000.0, 10000.0),
            )),
            events,
            ..Default::default()
        },
        |ui| {
            let mut ctx = PanelCtx {
                snap,
                commands: &mut commands,
                fit_node: &mut fit,
                selected_points: 0,
                interaction: &mut interaction,
            };
            panel.sync_snapshot(snap);
            let editor = if panel.precision.open {
                Tool::Precision
            } else {
                Tool::Features
            };
            for tool in [
                Tool::Variants,
                Tool::Deviation,
                editor,
                Tool::Generate,
                Tool::Reconstruct,
                Tool::Smooth,
                Tool::SmoothFusion,
                Tool::SolidCopy,
            ] {
                ui.push_id(tool, |ui| panel.operation_ui(ui, &mut ctx, tool, true));
            }
            // Stand in for the host footer to exercise the operation dispatch.
            for (tool, label) in [
                (Tool::Generate, "Rekonstruieren (zielgerichtet)"),
                (Tool::Smooth, "Netz glätten"),
                (Tool::Fill, "Löcher schließen"),
                (Tool::Decimate, "Decimate Mesh"),
                (Tool::SolidCopy, "Körper als Kopie erstellen"),
            ] {
                if ui.button(label).clicked() {
                    panel.apply_operation(&mut ctx, tool);
                }
            }
        },
    );
    output.textures_delta.clear();
    assert!(fit.is_none(), "A/B never asks for a camera fit");
    let text = output
        .shapes
        .iter()
        .filter_map(|s| match &s.shape {
            egui::epaint::Shape::Text(t) => Some((
                t.galley.text().to_string(),
                t.visual_bounding_rect().center(),
            )),
            _ => None,
        })
        .collect();
    (commands, text)
}

pub(crate) fn click(
    panel: &mut MeshPanel,
    snap: &AppStateSnapshot,
    ctx: &egui::Context,
    label: &str,
) -> Vec<UiCommand> {
    let (_, text) = frame(panel, snap, ctx, vec![]);
    let pos = text
        .iter()
        .find(|(t, _)| t == label)
        .unwrap_or_else(|| panic!("missing {label}: {text:?}"))
        .1;
    frame(
        panel,
        snap,
        ctx,
        vec![
            egui::Event::PointerMoved(pos),
            egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed: true,
                modifiers: egui::Modifiers::NONE,
            },
            egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed: false,
                modifiers: egui::Modifiers::NONE,
            },
        ],
    )
    .0
}

#[test]
fn native_historical_report_is_complete_honest_and_does_not_change_draft() {
    let mut snap = fixture();
    let request = ArchivedVariantShow {
        selection: selection(&snap, 0),
        peer: None,
        request_id: 1,
    };
    publish(&mut snap, request);
    // Keep this draft independent of the part workflow's startup settings.
    let mut panel = MeshPanel { goals: MeshGoals::BALANCED, ..Default::default() };
    snap.mesh_report
        .as_mut()
        .unwrap()
        .safety_attempts
        .push(MeshSafetyAttempt {
            stage: "Rejected synthetic invalid candidate".into(),
            max_edge_mm: f32::INFINITY,
            max_aspect: f32::NAN,
            ..Default::default()
        });
    panel.variants.slots = [Some(selection(&snap, 0)), Some(selection(&snap, 1))];
    let ctx = egui::Context::default();
    ctx.global_style_mut(|style| style.animation_time = 0.);
    assert!(click(&mut panel, &snap, &ctx, "Erweitert").is_empty());
    let (commands, text) = frame(&mut panel, &snap, &ctx, vec![]);
    let text = text
        .into_iter()
        .map(|(t, _)| t)
        .collect::<Vec<_>>()
        .join("\n");
    for required in [
        "Geladener Bericht: Ergebnis 11",
        "nicht verfügbar",
        "missing-corner",
        "Crop",
        "unbekannt",
        "kein kontrollierter",
        "gemeinsame",
        "keine Mesh-zu-Mesh",
        "monoton",
        "artifact_extra_iterations",
        "sharpen_snap_range_mm",
        "safety_budget_mm",
        "deviation_mean_mm",
        "decimated_to_ratio",
        "123456",
        "Stored source for 11",
    ] {
        assert!(text.contains(required), "missing {required}: {text}");
    }
    assert!(
        text.contains("max_edge_mm: ungültig"),
        "non-finite diagnostics must be explicitly invalid, even with invalid-vertex count zero"
    );
    assert!(
        !text.contains("0.000 mm"),
        "unknown observations must not get green zero metrics"
    );
    assert!(
        text.contains("Pull ≤ 0.22 mm"),
        "draft recipe must use draft voxel, not historical 0.02 mm"
    );
    assert_eq!(panel.goals, MeshGoals::BALANCED);
    assert_eq!(
        panel.resolution_mode,
        scan_api::resolution::ResolutionMode::Fixed { voxel_mm: 0.5 }
    );
    assert!(commands.is_empty());
    assert!(click(&mut panel, &snap, &ctx, "Abweichung neu berechnen").is_empty());
    snap.archived_variants[1].input_sha256 = snap.archived_variants[0].input_sha256;
    let (_, equal_input_text) = frame(&mut panel, &snap, &ctx, vec![]);
    assert!(
        equal_input_text
            .iter()
            .any(|(t, _)| t.contains("Gleiche Input-SHA") && t.contains("keine Garantie"))
    );
    snap.mesh_report_node = Some(SceneNodeId(12));
    let (_, text) = frame(&mut panel, &snap, &ctx, vec![]);
    assert!(!text.iter().any(|(t, _)| t.contains("Geladener Bericht:")));
}

#[test]
fn native_pending_guards_late_replies_and_hidden_project_replacement() {
    let mut snap = fixture();
    let a = selection(&snap, 0);
    let b = selection(&snap, 1);
    let mut panel = MeshPanel::default();
    panel.variants.slots = [Some(a), Some(b)];
    panel.sync_snapshot(&snap);
    let ctx = egui::Context::default();
    let first = click(&mut panel, &snap, &ctx, "A anzeigen");
    let UiCommand::Scene(SceneCmd::ShowArchivedVariant(first)) = first[0] else {
        panic!()
    };
    assert!(
        click(&mut panel, &snap, &ctx, "B anzeigen").is_empty(),
        "single-flight blocks rapid B"
    );
    publish(
        &mut snap,
        ArchivedVariantShow {
            selection: b,
            peer: Some(a),
            ..first
        },
    );
    panel.sync_snapshot(&snap);
    assert!(
        panel.variants.pending.is_some(),
        "mismatched reply cannot acknowledge A"
    );
    publish(&mut snap, first);
    snap.selected_archive_detail = None;
    panel.sync_snapshot(&snap);
    assert!(
        panel.variants.pending.is_some(),
        "missing detail is not confirmation"
    );
    publish(&mut snap, first);
    panel.sync_snapshot(&snap);
    assert!(panel.variants.pending.is_none());
    let second = click(&mut panel, &snap, &ctx, "B anzeigen");
    let UiCommand::Scene(SceneCmd::ShowArchivedVariant(second)) = second[0] else {
        panic!()
    };
    publish(&mut snap, first); // late A publication while B is pending
    let (_, text) = frame(&mut panel, &snap, &ctx, vec![]);
    assert!(panel.variants.pending.is_some());
    assert!(
        text.iter()
            .any(|(t, _)| t.contains("Geladener Bericht: Ergebnis 11"))
    );
    assert!(
        !text
            .iter()
            .any(|(t, _)| t.contains("Geladener Bericht: Ergebnis 12"))
    );
    publish(&mut snap, second);
    panel.sync_snapshot(&snap);
    let third = click(&mut panel, &snap, &ctx, "A anzeigen");
    let UiCommand::Scene(SceneCmd::ShowArchivedVariant(third)) = third[0] else {
        panic!()
    };
    assert_ne!(third.request_id, first.request_id);
    publish(&mut snap, first);
    panel.sync_snapshot(&snap);
    assert!(
        panel.variants.pending.is_some(),
        "old A is not an acknowledgement for later A"
    );
    // Hidden panel: snapshot synchronization is independent of panel rendering.
    let old = snap.clone();
    snap.project_epoch += 2; // New+Open without empty frame; same IDs and path
    panel.sync_snapshot(&snap);
    assert_eq!(panel.variants.slots, [None; 2]);
    assert!(panel.variants.pending.is_none());
    assert!(frame(&mut panel, &snap, &ctx, vec![]).0.is_empty());
    panel.variants.slots = [Some(selection(&snap, 0)), Some(selection(&snap, 1))];
    panel.sync_snapshot(&snap); // failed Open leaves epoch/valid selections alone
    assert!(panel.variants.slots.iter().all(Option::is_some));
    snap.scene.retain(|n| n.id != a.result_node);
    panel.sync_snapshot(&snap);
    assert_eq!(panel.variants.slots[0], None);
    snap.scene = old.scene.clone(); // Undo restores geometry, not local selection
    panel.sync_snapshot(&snap);
    assert_eq!(panel.variants.slots[0], None);
    assert!(panel.variants.slots[1].is_some());
}

#[test]
fn native_gates_errors_and_source_deletion_leave_reports_readable() {
    let mut snap = fixture();
    let a = selection(&snap, 0);
    let b = selection(&snap, 1);
    publish(
        &mut snap,
        ArchivedVariantShow {
            selection: a,
            peer: Some(b),
            request_id: 0,
        },
    );
    let mut panel = MeshPanel::default();
    panel.variants.slots = [Some(a), Some(b)];
    let ctx = egui::Context::default();
    for gate in 0..3 {
        snap.active_job = (gate == 0).then(|| JobProgress {
            label: "Synthetic busy".into(),
            fraction: None,
        });
        snap.device.session_state = if gate == 1 {
            ScanSessionState::Scanning
        } else {
            ScanSessionState::Disconnected
        };
        snap.scanner_pose = (gate == 2).then_some(ScannerCameraPose {
            eye_mm: [0.0, 0.0, 200.0],
            target_mm: [0.0; 3],
            up_mm: [0.0, 1.0, 0.0],
            attach_viewport: true,
        });
        assert!(click(&mut panel, &snap, &ctx, "B anzeigen").is_empty());
        let (_, text) = frame(&mut panel, &snap, &ctx, vec![]);
        assert!(
            text.iter()
                .any(|(t, _)| t.contains("Geladener Bericht: Ergebnis 11"))
        );
    }
    snap.active_job = None;
    snap.scanner_pose = None;
    panel.variants.slots = [Some(a), Some(a)];
    assert!(click(&mut panel, &snap, &ctx, "A anzeigen").is_empty());
    panel.variants.slots = [Some(a), Some(b)];
    for message in ["enqueue failed", "backend worker disconnected"] {
        let commands = click(&mut panel, &snap, &ctx, "B anzeigen");
        let UiCommand::Scene(SceneCmd::ShowArchivedVariant(request)) = commands[0] else {
            panic!()
        };
        if message == "enqueue failed" {
            panel.show_send_result(Some(request), &Err(message.into()));
        } else {
            panel.backend_error(message);
        }
        assert!(panel.variants.pending.is_none());
        let (_, text) = frame(&mut panel, &snap, &ctx, vec![]);
        assert!(text.iter().any(|(t, _)| t.contains(message)));
    }
    let commands = click(&mut panel, &snap, &ctx, "A anzeigen");
    assert_eq!(commands.len(), 1);
    panel.variants.pending.as_mut().unwrap().1 = Instant::now() - Duration::from_secs(16);
    panel.sync_snapshot(&snap);
    assert!(panel.variants.pending.is_none());
    // Adding then removing only the source never invalidates surviving result slots.
    let mut source = snap.scene[0].clone();
    source.id = SceneNodeId(1);
    source.kind = SceneNodeKind::PointCloud;
    snap.scene.push(source);
    panel.sync_snapshot(&snap);
    snap.scene.retain(|n| n.id != SceneNodeId(1));
    panel.sync_snapshot(&snap);
    assert_eq!(panel.variants.slots, [Some(a), Some(b)]);
}

#[test]
fn native_ordinary_actions_require_explicit_mesh_and_analysis_reference() {
    let mut snap = fixture();
    let mut source = snap.scene[0].clone();
    source.id = SceneNodeId(1);
    source.kind = SceneNodeKind::PointCloud;
    source.name = "Explicit reference".into();
    snap.scene.push(source);
    let mut editable = snap.scene[0].clone();
    editable.id = SceneNodeId(99);
    editable.name = "Editable mesh".into();
    snap.scene.push(editable);
    let mut panel = MeshPanel::default();
    let ctx = egui::Context::default();
    for id in [None, Some(SceneNodeId(1)), Some(SceneNodeId(11))] {
        snap.active_node = id;
        for action in [
            "Löcher schließen",
            "Netz glätten",
            "Decimate Mesh",
            "Abweichung neu berechnen",
        ] {
            assert!(
                click(&mut panel, &snap, &ctx, action).is_empty(),
                "no fallback/archived mutation for {id:?}: {action}"
            );
        }
    }
    snap.active_node = Some(SceneNodeId(99));
    assert!(matches!(
        click(&mut panel, &snap, &ctx, "Löcher schließen").as_slice(),
        [UiCommand::Mesh(MeshCmd::FillHoles {
            target: SceneNodeId(99),
            ..
        })]
    ));
    assert!(matches!(
        click(&mut panel, &snap, &ctx, "Netz glätten").as_slice(),
        [UiCommand::Mesh(MeshCmd::SmoothMesh {
            target: SceneNodeId(99),
            ..
        })]
    ));
    assert!(matches!(
        click(&mut panel, &snap, &ctx, "Decimate Mesh").as_slice(),
        [UiCommand::Mesh(MeshCmd::DecimateMesh {
            target: SceneNodeId(99),
            ..
        })]
    ));
    assert!(click(&mut panel, &snap, &ctx, "Abweichung neu berechnen").is_empty());
    click(&mut panel, &snap, &ctx, "Analyse-Referenz wählen …");
    click(&mut panel, &snap, &ctx, "Explicit reference");
    assert_eq!(snap.active_node, Some(SceneNodeId(99)));
    assert!(matches!(
        click(&mut panel, &snap, &ctx, "Abweichung neu berechnen").as_slice(),
        [UiCommand::Mesh(MeshCmd::AnalyzeDeviation {
            mesh: SceneNodeId(99),
            reference: SceneNodeId(1)
        })]
    ));
}

#[test]
fn native_pickers_are_explicit_local_current_results_and_mark_self_comparison() {
    let mut snap = fixture();
    let mut panel = MeshPanel::default();
    let ctx = egui::Context::default();
    assert!(frame(&mut panel, &snap, &ctx, vec![]).0.is_empty());
    assert_eq!(panel.variants.slots, [None; 2]);
    assert!(click(&mut panel, &snap, &ctx, "A wählen …").is_empty());
    assert!(click(&mut panel, &snap, &ctx, "Result 11 · #111").is_empty());
    assert_eq!(panel.variants.slots[0], Some(selection(&snap, 0)));
    assert!(click(&mut panel, &snap, &ctx, "B wählen …").is_empty());
    assert!(click(&mut panel, &snap, &ctx, "Result 11 · #111").is_empty());
    assert!(click(&mut panel, &snap, &ctx, "A anzeigen").is_empty());
    let (_, text) = frame(&mut panel, &snap, &ctx, vec![]);
    assert!(text.iter().any(|(t, _)| t.contains("Selbstvergleich")));
    assert_eq!(snap.active_node, None);
    snap.scene.retain(|n| n.id != SceneNodeId(11));
    panel.sync_snapshot(&snap);
    assert_eq!(panel.variants.slots, [None; 2]);
    click(&mut panel, &snap, &ctx, "A wählen …");
    let (_, text) = frame(&mut panel, &snap, &ctx, vec![]);
    assert!(!text.iter().any(|(t, _)| t == "Result 11 · #111"));
    assert!(text.iter().any(|(t, _)| t == "Result 12 · #112"));
}

#[test]
fn native_a_b_a_emits_only_atomic_view_requests() {
    let mut snap = fixture();
    let mut panel = MeshPanel::default();
    panel.variants.slots = [Some(selection(&snap, 0)), Some(selection(&snap, 1))];
    let ctx = egui::Context::default();
    for (label, index) in [("A anzeigen", 0), ("B anzeigen", 1), ("A anzeigen", 0)] {
        let commands = click(&mut panel, &snap, &ctx, label);
        assert_eq!(commands.len(), 1);
        assert!(
            matches!(commands[0], UiCommand::Scene(SceneCmd::ShowArchivedVariant(request)) if request.selection == selection(&snap,index) && request.peer == Some(selection(&snap,1-index)))
        );
        if let UiCommand::Scene(SceneCmd::ShowArchivedVariant(request)) = commands[0] {
            publish(&mut snap, request);
        }
    }
}
