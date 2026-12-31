use super::*;
use ribbon::catalog::Tool::{FusionCloud, Generate, SmoothFusion};

#[test]
fn cloud_source_picker_labels_in_both_languages() {
    let mut snap = fixture();
    snap.archived_variants.clear();
    snap.scene[0].kind = SceneNodeKind::PointCloud;
    snap.active_node = Some(snap.scene[0].id);
    let mut app = mesh_test_app(&snap);
    let ctx = egui::Context::default();
    for tool in [Generate, SmoothFusion, FusionCloud] {
        app.execute_tool(tool, &snap, &mut vec![], &mut None);
        app.settings.saved.language = crate::preferences::Language::Deutsch;
        assert!(
            app_frame(&mut app, &ctx).contains("Quellpunktwolke"),
            "{tool:?}"
        );
        app.settings.saved.language = crate::preferences::Language::English;
        assert!(
            app_frame(&mut app, &ctx).contains("Source cloud"),
            "{tool:?}"
        );
    }
}
use super::edit_actions_tests::press;
fn independent() -> (
    RaptorStudioApp,
    egui::Context,
    Arc<Mutex<AppStateSnapshot>>,
    Arc<Mutex<Control>>,
) {
    let mut snap = fixture();
    snap.archived_variants.clear();
    snap.scene[0].kind = SceneNodeKind::PointCloud;
    snap.scene[0].visible = false;
    snap.active_node = Some(snap.scene[1].id);
    snap.cloud_sources.push(CloudSourceInfo {
        retained_fields: 1,
        node: snap.scene[0].id,
        revision: 41,
        kind: CloudSourceKind::Original,
        oriented_import: false,
        has_selection: false,
    });
    let state = Arc::new(Mutex::new(snap));
    let sink = Arc::new(Mutex::new(Control::default()));
    let ctx = egui::Context::default();
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(state.clone(), sink.clone())),
        WindowState::default(),
        None,
    );
    app.stage = WorkflowStage::Mesh;
    (app, ctx, state, sink)
}

#[test]
fn generate_requires_choice_and_repeats_hidden_source_without_activation() {
    let (mut app, ctx, state, sink) = independent();
    press(&mut app, &ctx, "Vernetzen");
    assert_eq!(app.inspected_tool(), Some(Generate));
    press(&mut app, &ctx, "OK");
    assert!(sink.lock().unwrap().edits.is_empty());
    press(&mut app, &ctx, "Punktwolke wählen");
    app_frame(&mut app, &ctx);
    press(&mut app, &ctx, "Result 11 · #11");
    let text = app_frame(&mut app, &ctx);
    assert!(
        text.contains("Originalfusion") && text.contains("ausgeblendet"),
        "{text}"
    );
    press(&mut app, &ctx, "OK");
    press(&mut app, &ctx, "Vernetzen");
    press(&mut app, &ctx, "OK");
    let control = sink.lock().unwrap();
    assert_eq!(control.edits.len(), 2);
    for cmd in &control.edits {
        assert!(
            matches!(cmd,UiCommand::WithCloudSource{source:SceneNodeId(11),project_epoch:7,revision:41,command} if matches!(command.as_ref(),UiCommand::Mesh(MeshCmd::PartMesh {source:SceneNodeId(11),..})))
        );
    }
    assert_eq!(state.lock().unwrap().active_node, Some(SceneNodeId(12)));
}
fn choose(app: &mut RaptorStudioApp, ctx: &egui::Context, label: &str) {
    press(app, ctx, label);
    app_frame(app, ctx);
    press(app, ctx, "Result 11 · #11");
    app_frame(app, ctx);
}
#[test]
fn quality_merge_requires_multiple_fields_and_binds_hidden_input() {
    let (mut app, ctx, _, _) = independent();
    press(&mut app, &ctx, "Vernetzen");
    choose(&mut app, &ctx, "Punktwolke wählen");
    assert!(!app_frame(&mut app, &ctx).contains("Qualitätsnetz als Kopie"));
    let (mut app, ctx, state, sink) = independent();
    state.lock().unwrap().cloud_sources[0].retained_fields = 2;
    press(&mut app, &ctx, "Vernetzen");
    choose(&mut app, &ctx, "Punktwolke wählen");
    press(&mut app, &ctx, "Qualitätsnetz als Kopie");
    let c = sink.lock().unwrap();
    assert!(
        matches!(c.edits.as_slice(),[UiCommand::WithCloudSource{source:SceneNodeId(11),revision:41,command,..}] if matches!(command.as_ref(),UiCommand::Mesh(MeshCmd::QualityMerge{source:SceneNodeId(11),..})))
    );
}
#[test]
fn smoothing_preview_displays_hidden_input_and_discard_is_bound() {
    let (mut app, ctx, state, sink) = independent();
    press(&mut app, &ctx, "Fusion glätten");
    choose(&mut app, &ctx, "Punktwolke wählen");
    press(&mut app, &ctx, "Glättung vorschauen");
    state.lock().unwrap().smoothing_preview = Some(SmoothingPreview {
        source: SceneNodeId(11),
        project_epoch: 7,
        source_revision: 41,
        recipe: Default::default(),
        cloud: Arc::new(PointCloudBuffer {
            revision: 91,
            ..Default::default()
        }),
        changed_voxels: 12,
        supported: 8,
        peak_mm: 0.02,
        rms_mm: 0.01,
    });
    app_frame(&mut app, &ctx);
    let mut snap = state.lock().unwrap().clone();
    assert_eq!(app.viewport.offline_preview, Some(SceneNodeId(11)));
    assert!(app.mesh_panel.show_smoothing(&mut snap));
    assert_eq!(snap.timeline_preview.unwrap().0, SceneNodeId(11));
    assert!(!snap.scene[0].visible);
    press(&mut app, &ctx, "Schließen");
    assert!(
        !app.mesh_panel
            .show_smoothing(&mut state.lock().unwrap().clone())
    );
    let control = sink.lock().unwrap();
    assert_eq!(control.edits.len(), 2);
    for (cmd, expected) in control
        .edits
        .iter()
        .zip([FusionAction::Preview, FusionAction::Discard])
    {
        assert!(
            matches!(cmd,UiCommand::WithCloudSource{source:SceneNodeId(11),project_epoch:7,revision:41,command} if matches!(command.as_ref(),UiCommand::Mesh(MeshCmd::SmoothFusion {source:SceneNodeId(11),action,..}) if *action==expected))
        );
    }
}
#[test]
fn fusion_import_uses_its_own_revision_preview_and_model() {
    let (mut app, ctx, state, sink) = independent();
    let snap = {
        let mut s = state.lock().unwrap();
        s.cloud_sources[0].kind = CloudSourceKind::Imported;
        s.cloud_sources[0].oriented_import = true;
        s.clone()
    };
    app.execute_tool(FusionCloud, &snap, &mut vec![], &mut None);
    choose(&mut app, &ctx, "Punktwolke wählen");
    let mut v2 = app.edit_panel.parameters(FusionCloud);
    v2["v2"] = serde_json::json!({"radius_mm":0.35,"isolated":true,"outliers":true});
    assert!(app.edit_panel.restore(FusionCloud, &v2));
    let frame = app_frame(&mut app, &ctx);
    assert!(frame.contains("V2 benötigt") && !frame.contains("Einzelfläche voranzeigen"), "{frame}");
    press(&mut app, &ctx, "V1 (Vergleich)");
    press(&mut app, &ctx, "Einzelfläche voranzeigen");
    let request = match &sink.lock().unwrap().edits[0] {
        UiCommand::WithCloudSource {
            source: SceneNodeId(11),
            project_epoch: 7,
            revision: 41,
            command,
        } => match command.as_ref() {
            UiCommand::Mesh(MeshCmd::FusionPreview(r, _)) => *r,
            _ => panic!(),
        },
        _ => panic!(),
    };
    assert_eq!(
        (request.source, request.revision, request.cursor),
        (SceneNodeId(11), 41, 0)
    );
    state.lock().unwrap().fusion_preview = Some(Arc::new(FusionPreview {
        request,
        cloud: Default::default(),
        full: 0,
        frames: 0,
        bytes: 0,
        rms: None,
        pairs: 0,
        quality: 0.,
        evidence: [0.; 4],
        isolated_removed: 0,
        outliers_removed: 0,
    }));
    app_frame(&mut app, &ctx);
    assert_eq!(app.viewport.offline_preview, Some(SceneNodeId(11)));
    press(&mut app, &ctx, "Modell erstellen");
    assert!(
        matches!(&sink.lock().unwrap().edits[1],UiCommand::WithCloudSource{source:SceneNodeId(11),project_epoch:7,revision:41,command} if matches!(command.as_ref(),UiCommand::Mesh(MeshCmd::FusionModel(r,0)) if *r==request))
    );
    assert!(app.viewport.offline_preview.is_none());
}
#[test]
fn held_apply_cannot_cross_revision_or_project() {
    for project in [false, true] {
        let (mut app, ctx, state, sink) = independent();
        press(&mut app, &ctx, "Vernetzen");
        choose(&mut app, &ctx, "Punktwolke wählen");
        let pos = app_frame_events(&mut app, &ctx, vec![])
            .into_iter()
            .find(|(t, _)| t == "Anwenden")
            .unwrap()
            .1;
        let events = |pressed| {
            vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    pressed,
                    button: egui::PointerButton::Primary,
                    modifiers: egui::Modifiers::NONE,
                },
            ]
        };
        app_frame_events(&mut app, &ctx, events(true));
        if project {
            state.lock().unwrap().project_epoch += 1;
        } else {
            state.lock().unwrap().cloud_sources[0].revision += 1;
        }
        app_frame_events(&mut app, &ctx, events(false));
        assert!(sink.lock().unwrap().edits.is_empty());
        assert!(app.inspected_tool().is_none());
        press(&mut app, &ctx, "Vernetzen");
        assert!(app_frame(&mut app, &ctx).contains("Punktwolke wählen"));
    }
}
#[test]
fn disabled_reasons_are_specific_to_the_input() {
    let (mut app, _, state, _) = independent();
    let mut snap = state.lock().unwrap().clone();
    snap.scene[0].locked = true;
    assert!(app.missing(Generate, &snap).unwrap().contains("entsperren"));
    snap.scene[0].locked = false;
    snap.cloud_sources[0].has_selection = true;
    assert!(
        app.missing(Generate, &snap)
            .unwrap()
            .contains("Punktauswahl")
    );
    snap.cloud_sources[0].has_selection = false;
    app.settings.saved.language = crate::preferences::Language::English;
    for kind in [
        CloudSourceKind::Mixed,
        CloudSourceKind::Smoothed,
        CloudSourceKind::Imported,
        CloudSourceKind::Derived,
    ] {
        snap.cloud_sources[0].kind = kind;
        assert!(app.missing(Generate, &snap).is_none());
        assert!(
            app.missing(SmoothFusion, &snap)
                .unwrap()
                .contains("Original fusion")
        );
        assert!(
            app.missing(FusionCloud, &snap)
                .unwrap()
                .contains("timeline")
        );
    }
}
#[test]
fn changing_source_cancels_the_old_preview_without_retargeting() {
    let (mut app, ctx, state, sink) = independent();
    {
        let mut s = state.lock().unwrap();
        let mut n = s.scene[0].clone();
        n.id = SceneNodeId(15);
        n.name = "Other".into();
        n.visible = true;
        let mut info = s.cloud_sources[0];
        info.node = n.id;
        info.revision = 33;
        s.scene.push(n);
        s.cloud_sources.push(info);
    }
    press(&mut app, &ctx, "Fusion glätten");
    choose(&mut app, &ctx, "Punktwolke wählen");
    press(&mut app, &ctx, "Glättung vorschauen");
    state.lock().unwrap().active_node = Some(SceneNodeId(15));
    let text = app_frame(&mut app, &ctx);
    assert!(text.contains("Result 11 · #11"));
    press(&mut app, &ctx, "Result 11 · #11");
    app_frame(&mut app, &ctx);
    press(&mut app, &ctx, "Other · #15");
    app_frame(&mut app, &ctx);
    press(&mut app, &ctx, "Glättung vorschauen");
    let control = sink.lock().unwrap();
    assert_eq!(control.edits.len(), 3);
    assert!(
        matches!(&control.edits[1],UiCommand::WithCloudSource{source:SceneNodeId(11),revision:41,command,..} if matches!(command.as_ref(),UiCommand::Mesh(MeshCmd::SmoothFusion{action:FusionAction::Discard,..})))
    );
    assert!(
        matches!(&control.edits[2],UiCommand::WithCloudSource{source:SceneNodeId(15),revision:33,command,..} if matches!(command.as_ref(),UiCommand::Mesh(MeshCmd::SmoothFusion{action:FusionAction::Preview,..})))
    );
}
#[test]
fn small_bound_inspector_keeps_rounding_visible() {
    let (mut app, ctx, state, _) = independent();
    state.lock().unwrap().active_node = Some(SceneNodeId(11));
    press(&mut app, &ctx, "Vernetzen");
    let mut visible = Vec::new();
    for _ in 0..3 {
        let mut out = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(768., 496.))),
                ..Default::default()
            },
            |ui| eframe::App::ui(&mut app, ui, &mut eframe::Frame::_new_kittest()),
        );
        out.textures_delta.clear();
        visible.clear();
        for s in out.shapes {
            if let egui::epaint::Shape::Text(t) = s.shape
                && s.clip_rect.contains(t.visual_bounding_rect().center())
            {
                visible.push(t.galley.text().to_owned());
            }
        }
    }
    for label in ["Result 11 · #11", "Kantenverrundung", "Anwenden"] {
        assert!(visible.iter().any(|s| s == label), "{label}: {visible:?}");
    }
}
