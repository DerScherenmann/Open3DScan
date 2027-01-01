use super::*;
use scan_io::project::{ProjectNode, ProjectNodeKind, RaptorProject};

const CLOUD: &str = "Ausreißer";
const MESH: &str = "Ganzes Netz glätten";

#[test]
fn regression_escape_only_closes_topmost_preset_popup() {
    let mut snap = fixture();
    snap.archived_variants.clear();
    snap.active_node = Some(snap.scene[0].id);
    let ctx = egui::Context::default();
    let mut app = mesh_test_app(&snap);
    for floating in [false, true] {
        app.settings.saved.floating_tools = floating;
        app.execute_tool(ribbon::catalog::Tool::Smooth, &snap, &mut vec![], &mut None);
        app_frame(&mut app, &ctx);
        app_frame(&mut app, &ctx);
        press(&mut app, &ctx, "Neue Vorlage");
        assert!(egui::Popup::is_any_open(&ctx));
        dashboard_key(&mut app, &ctx, Key::Escape);
        assert!(!egui::Popup::is_any_open(&ctx));
        assert_eq!(app.inspected_tool(), Some(ribbon::catalog::Tool::Smooth));
        dashboard_key(&mut app, &ctx, Key::Escape);
        assert!(app.inspected_tool().is_none());
    }
}

#[test]
fn surface_inspector_exposes_search_and_direction_before_dimensions() {
    let mut snap = fixture();
    snap.archived_variants.clear();
    snap.active_node = Some(snap.scene[0].id);
    snap.scene[0].visible = true;
    let ctx = egui::Context::default();
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(Arc::new(Mutex::new(snap)), Default::default())),
        WindowState::default(), None,
    );
    app.stage = WorkflowStage::Metrology;
    press(&mut app, &ctx, "Zylinder");
    let frame = app_frame(&mut app, &ctx);
    assert!(frame.contains("Zylinderachse") && frame.contains("Automatisch ergänzen"), "{frame}");
    assert!(!frame.contains("Fester Ø") && !frame.contains("(Esc) (Escape)"), "{frame}");
    press(&mut app, &ctx, "Mehrere");
    assert!(app_frame(&mut app, &ctx).contains("Auswahl auswerten"));
    press(&mut app, &ctx, "Ebene");
    let frame = app_frame(&mut app, &ctx);
    assert!(app.interaction.surface.plane && !frame.contains("Zylinderachse"));
    assert!(!frame.contains("(Esc) (Escape)"));
}

#[test]
fn small_mesh_inspector_keeps_rounding_and_confirmation_visible() {
    let mut snap = fixture();
    snap.archived_variants.clear();
    snap.active_node = Some(snap.scene[0].id);
    snap.scene[0].kind = SceneNodeKind::PointCloud;
    let ctx = egui::Context::default();
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(Arc::new(Mutex::new(snap)), Default::default())),
        WindowState::default(), None,
    );
    app.stage = WorkflowStage::Mesh;
    press(&mut app, &ctx, "Vernetzen");
    // 960 × 620 at 125% scale. Let the viewport area settle after resizing.
    let mut frame = eframe::Frame::_new_kittest();
    let mut visible = Vec::new();
    for _ in 0..3 {
        let mut out = ctx.run_ui(egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(768., 496.))),
            ..Default::default()
        }, |ui| eframe::App::ui(&mut app, ui, &mut frame));
        out.textures_delta.clear();
        visible.clear();
        for s in out.shapes {
            if let egui::epaint::Shape::Text(t) = s.shape
                && s.clip_rect.contains(t.visual_bounding_rect().center()) {
                visible.push(t.galley.text().to_owned());
            }
        }
    }
    for label in ["Kantenverrundung", "Anwenden", "Abbrechen"] {
        assert!(visible.iter().any(|s| s == label), "missing {label}: {visible:?}");
    }
    assert!(!visible.iter().any(|s| s == "Lasso"));
}

#[test]
fn mesh_copy_tiles_open_separate_bilingual_inspectors() {
    use ribbon::catalog::Tool;
    let mut snap = fixture();
    snap.archived_variants.clear();
    snap.active_node = Some(snap.scene[0].id);
    snap.scene[0].kind = SceneNodeKind::PointCloud;
    snap.active_cloud_revision = Some(42);
    let ctx = egui::Context::default();
    let control = Arc::new(Mutex::new(Control::default()));
    let state = Arc::new(Mutex::new(snap.clone()));
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(state.clone(), control.clone())), WindowState::default(), None,
    );
    app.stage = WorkflowStage::Mesh;
    assert!(app.missing(Tool::SolidCopy, &snap).is_some());
    press(&mut app, &ctx, "Fusion glätten");
    assert_eq!(app.inspected_tool(), Some(Tool::SmoothFusion));
    assert!(control.lock().unwrap().edits.is_empty());
    app.settings.saved.language = crate::preferences::Language::English;
    press(&mut app, &ctx, "Preview smoothing");
    assert!(matches!(control.lock().unwrap().edits.as_slice(), [UiCommand::Mesh(
        MeshCmd::SmoothFusion { action: FusionAction::Preview, source: SceneNodeId(11), .. }
    )]));
    snap.active_node = Some(snap.scene[1].id);
    snap.active_cloud_revision = None;
    snap.active_job = Some(JobProgress { label: "Preview".into(), fraction: None });
    *state.lock().unwrap() = snap.clone();
    app_frame(&mut app, &ctx);
    assert!(app.inspected_tool().is_none());
    assert_eq!(control.lock().unwrap().edits.len(), 1);
    snap.active_job = None;
    *state.lock().unwrap() = snap.clone();
    app_frame(&mut app, &ctx);
    assert!(matches!(control.lock().unwrap().edits.last(), Some(UiCommand::Mesh(
        MeshCmd::SmoothFusion { action: FusionAction::Discard, source: SceneNodeId(11), .. }
    ))));
    assert!(app.missing(Tool::SmoothFusion, &snap).is_some());
    press(&mut app, &ctx, "Watertight copy");
    assert_eq!(app.inspected_tool(), Some(Tool::SolidCopy));
    assert!(app_frame(&mut app, &ctx).contains("Create base"));
    app.settings.saved.language = crate::preferences::Language::Deutsch;
    press(&mut app, &ctx, "OK");
    assert!(matches!(control.lock().unwrap().edits.last(), Some(UiCommand::Mesh(
        MeshCmd::SolidCopy { target: SceneNodeId(12), project_epoch: 7, .. }
    ))));
}

#[test]
fn simple_part_controls_and_solid_dispatch() {
    let mut snap = fixture();
    snap.archived_variants.clear();
    snap.active_node = Some(snap.scene[0].id);
    snap.scene[0].kind = SceneNodeKind::PointCloud;
    let ctx = egui::Context::default();
    let control = Arc::new(Mutex::new(Control::default()));
    let mut app = RaptorStudioApp::new(&eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(Arc::new(Mutex::new(snap)), control.clone())), WindowState::default(), None);
    app.stage = WorkflowStage::Mesh;
    press(&mut app, &ctx, "Vernetzen");
    let frame = app_frame(&mut app, &ctx);
    assert!(frame.contains("Kantenverrundung") && frame.contains("Kleine Löcher schließen"), "{frame}");
    assert!(frame.contains("Nur Hauptfläche"), "{frame}");
    press(&mut app, &ctx, "Nur Hauptfläche");
    assert!(!frame.contains("ZIELPROFIL (INTERAKTIV)") && !frame.contains("Oktree-Tiefe"));
    press(&mut app, &ctx, "Wasserdichten Körper erzeugen");
    assert!(app_frame(&mut app, &ctx).contains("STEP"));
    press(&mut app, &ctx, "Anwenden");
    assert!(matches!(control.lock().unwrap().edits.last(), Some(UiCommand::Mesh(MeshCmd::PartMesh { solid:true, main_only:false, max_perimeter_mm:6., .. }))));
}

#[test]
fn cloud_category_hosts_fusion_without_mesh_controls() {
    let mut snap = fixture();
    snap.archived_variants.clear();
    snap.active_node = Some(snap.scene[0].id);
    snap.scene[0].kind = SceneNodeKind::PointCloud;
    let ctx = egui::Context::default();
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(Arc::new(Mutex::new(snap)), Default::default())),
        WindowState::default(), None,
    );
    app.stage = WorkflowStage::Edit;
    let frame = app_frame(&mut app, &ctx);
    assert!(frame.contains("Cloud") && frame.contains("Fusionsmodell"));
    assert!(!frame.contains(MESH));
    press(&mut app, &ctx, "Fusionsmodell");
    assert!(app_frame(&mut app, &ctx).contains("Keine Messzeitleiste"));
}

#[test]
fn fusion_ultra_inspector_uses_selected_grid_and_reports_preflight() {
    let mut snap = fixture();
    snap.archived_variants.clear();
    let node = snap.scene[0].id;
    snap.active_node = Some(node);
    snap.scene[0].kind = SceneNodeKind::PointCloud;
    snap.active_cloud_revision = Some(42);
    snap.timelines.push(ScanTimeline {
        node, cursor: 2, frames: 3, voxel_mm: 0.137, noise: NoiseFilter::Classic,
        steps: Arc::new([0, 0, 1].into_iter().map(|parent| ScanStep {
            parent, timestamp_us: 0, sample: vec![], laser: None,
        }).collect()),
    });
    let ctx = egui::Context::default();
    let state = Arc::new(Mutex::new(snap));
    let control = Arc::new(Mutex::new(Control::default()));
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(state.clone(), control.clone())), WindowState::default(), None,
    );
    app.stage = WorkflowStage::Edit;
    press(&mut app, &ctx, "Fusionsmodell");
    press(&mut app, &ctx, "Ultra Detail");
    let tool = ribbon::catalog::Tool::FusionCloud;
    assert!(app.edit_panel.parameters(tool).get("v2").is_none());
    state.lock().unwrap().timelines[0].cursor = 3;
    app_frame(&mut app, &ctx);
    press(&mut app, &ctx, "Ultra Detail");
    assert!(app_frame(&mut app, &ctx).contains("Laser"));
    let weighted = app.edit_panel.parameters(tool);
    assert_eq!(weighted["v2"]["supported"], true);
    press(&mut app, &ctx, "Nach Messstützung gewichten");
    assert!(app.edit_panel.parameters(tool)["v2"].get("supported").is_none());
    assert!(app.edit_panel.restore(tool, &weighted));
    assert_eq!(app.edit_panel.parameters(tool), weighted);
    assert!(control.lock().unwrap().edits.is_empty());
    press(&mut app, &ctx, "Vorschau berechnen");
    let r = match control.lock().unwrap().edits.as_slice() {
        [UiCommand::Mesh(MeshCmd::FusionPreview(r, _))] => *r,
        edits => panic!("{edits:?}"),
    };
    assert_eq!((r.source, r.cursor, r.voxel, r.band), (node, 3, 0.137, 3. * 0.137));
    assert_eq!((r.support, r.raster), (1, 0.));
    assert!(!r.filter && !r.optimize && !r.robust && !r.balance);
    let v = r.v2.unwrap();
    assert!(v.ultra && !v.isolated && !v.outliers && v.valid_for(r.voxel));
    control.lock().unwrap().events.push(BackendEvent::ToastError("Ultra Detail: Laser fehlt".into()));
    let frame = app_frame(&mut app, &ctx);
    assert!(frame.contains("Ultra Detail: Laser fehlt") && !frame.contains("Modell erstellen"));
    press(&mut app, &ctx, "V2");
    assert!(app.edit_panel.parameters(tool)["v2"].get("ultra").is_none());
}

#[test]
fn fusion_inspector_targets_the_loaded_branch_and_explicit_preview() {
    for model in [false,true] {
    let mut snap = fixture();
    snap.archived_variants.clear();
    let node = snap.scene[0].id;
    snap.active_node = Some(node);
    snap.scene[0].kind = SceneNodeKind::PointCloud;
    snap.active_cloud_revision = Some(42);
    snap.timelines.push(ScanTimeline {
        node, cursor: 3, frames: 3, voxel_mm: 0.25, noise: NoiseFilter::Classic,
        steps: Arc::new([0,1,1].into_iter().map(|parent| ScanStep {
            parent, timestamp_us: 0, sample: vec![], laser: None,
        }).collect()),
    });
    let ctx = egui::Context::default();
    let state = Arc::new(Mutex::new(snap));
    let control = Arc::new(Mutex::new(Control::default()));
    let mut app = RaptorStudioApp::new(&eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(state.clone(), control.clone())), WindowState::default(), None);
    app.stage = WorkflowStage::Edit;
    press(&mut app, &ctx, "Fusionsmodell");
    let frame = app_frame(&mut app, &ctx);
    assert!(frame.contains("2 Messschritte") && frame.contains("Fusionsraster"), "{frame}");
    // At 125% scaling the minimum window must still let the user reach the controls.
    let mut small = ctx.run_ui(egui::RawInput {
        screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(768., 496.))),
        ..Default::default()
    }, |ui| eframe::App::ui(&mut app, ui, &mut eframe::Frame::_new_kittest()));
    small.textures_delta.clear();
    assert!(small.shapes.iter().any(|s| matches!(&s.shape, egui::epaint::Shape::Text(t)
        if t.galley.text() == "Fusionsraster" && s.clip_rect.contains(t.visual_bounding_rect().center()))));
    assert!(control.lock().unwrap().edits.is_empty());
    press(&mut app, &ctx, "Vorschau berechnen");
    let (r, stop) = match control.lock().unwrap().edits.as_slice() {
        [UiCommand::Mesh(MeshCmd::FusionPreview(r, stop))] => (*r, stop.clone()),
        _ => panic!("expected one preview"),
    };
    assert_eq!((r.source, r.cursor, r.revision), (node, 3, 42));
    assert!(!r.optimize && r.v2.is_none());
    app.settings.saved.language = crate::preferences::Language::English;
    app.settings.saved.floating_tools = true;
    app_frame(&mut app, &ctx);
    assert!(app_frame(&mut app, &ctx).contains("Fusion grid"));
    state.lock().unwrap().timelines[0].cursor = 2;
    app_frame(&mut app, &ctx);
    assert!(stop.load(std::sync::atomic::Ordering::Acquire));
    assert!(matches!(control.lock().unwrap().edits.last(), Some(UiCommand::Mesh(MeshCmd::FusionCancel))));
    app.settings.saved.floating_tools = false;
    let tool = ribbon::catalog::Tool::FusionCloud;
    let mut preset = app.edit_panel.parameters(tool);
    assert!(app.edit_panel.restore(tool, &preset));
    preset["voxel"] = serde_json::json!(0.0);
    assert!(!app.edit_panel.restore(tool, &preset));
    if model {
        press(&mut app, &ctx, "V2");
        let frame = app_frame(&mut app, &ctx);
        press(&mut app, &ctx, "Weight by measurement support");
        assert!(frame.contains("Lateral radius") && !frame.contains("Local normals (test)"), "{frame}");
    }
    press(&mut app, &ctx, "Compute preview");
    let (r, stop) = match control.lock().unwrap().edits.last().unwrap() {
        UiCommand::Mesh(MeshCmd::FusionPreview(r, stop)) => (*r, stop.clone()),
        _ => panic!("expected a fresh preview"),
    };
    state.lock().unwrap().fusion_preview = Some(Arc::new(FusionPreview {
        request:r, cloud:Default::default(), full:0, frames:2, bytes:0, rms:None,
        pairs:0, quality:0., evidence:[0.;4], isolated_removed:7, outliers_removed:3,
    }));
    let frame = app_frame(&mut app, &ctx);
    assert!(frame.contains("Preview") && !frame.contains("Robust weighting"));
    if model {
        assert_eq!(r.v2, Some(FusionV2 {ultra: false, supported: true, radius_mm: 0.35, isolated: true, outliers: true}));
        assert!(frame.contains("Isolated measurements: 7") && frame.contains("Local outliers: 3"), "{frame}");
    }
    assert!(frame.contains("Create model"), "{frame}");
    press(&mut app, &ctx, "Show source for comparison");
    assert!(!app.edit_panel.show_fusion(&state.lock().unwrap()));
    press(&mut app, &ctx, if model {"Create model"} else {"Apply as new point cloud"});
    app.finish_operation(&state.lock().unwrap(), &mut vec![], true);
    assert!(!stop.load(std::sync::atomic::Ordering::Acquire));
    if model {
        assert!(matches!(control.lock().unwrap().edits.as_slice(), [_,_,_,UiCommand::Mesh(MeshCmd::FusionModel(req,0))] if *req == r));
    } else {
        assert!(matches!(control.lock().unwrap().edits.as_slice(), [_,_,_,UiCommand::Mesh(MeshCmd::FusionApply(req))] if *req == r));
    }
    }
}

#[test]
fn density_balance_requires_timeline_and_explicit_confirmation() {
    use ribbon::catalog::Tool;
    use serde_json::json;
    let mut snap = fixture();
    snap.archived_variants.clear();
    let node = snap.scene[0].id;
    snap.active_node = Some(node);
    snap.scene[0].kind = SceneNodeKind::PointCloud;
    let ctx = egui::Context::default();
    let state = Arc::new(Mutex::new(snap.clone()));
    let control = Arc::new(Mutex::new(Control::default()));
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(state.clone(), control.clone())),
        WindowState::default(), None,
    );
    app.stage = WorkflowStage::Edit;
    let label = "Messdichte ausgleichen";
    press(&mut app, &ctx, label);
    assert!(app.inspected_tool().is_none());
    state.lock().unwrap().timelines.push(ScanTimeline {
        node, cursor: 9, frames: 10, voxel_mm: 0.5, noise: NoiseFilter::Classic,
        steps: Arc::new(vec![ScanStep { parent: 0, timestamp_us: 0, sample: vec![], laser: None }; 10]),
    });
    press(&mut app, &ctx, label);
    assert_eq!(app.inspected_tool(), Some(Tool::Balance));
    assert!(app_frame(&mut app, &ctx).contains("Neue Vorlage"));
    assert_eq!(app.edit_panel.parameters(Tool::Balance), json!({"cap":3}));
    assert!(app.edit_panel.restore(Tool::Balance, &json!({"cap":8})));
    press(&mut app, &ctx, "Abbrechen");
    assert_eq!(app.edit_panel.parameters(Tool::Balance), json!({"cap":3}));
    app.settings.saved.language = crate::preferences::Language::English;
    app.settings.saved.floating_tools = true;
    press(&mut app, &ctx, "Balance density");
    app_frame(&mut app, &ctx);
    assert!(app_frame(&mut app, &ctx).contains("New preset"));
    assert!(app.edit_panel.restore(Tool::Balance, &json!({"cap":6})));
    for bad in [json!({"cap":2}), json!({"cap":13}), json!({"cap":6.5}), json!({"cap":3,"cursor":1})] {
        assert!(!app.edit_panel.restore(Tool::Balance, &bad));
    }
    assert!(control.lock().unwrap().edits.is_empty());
    let pos = app_frame_events(&mut app, &ctx, vec![])
        .into_iter().find(|(t, _)| t == "Apply").unwrap().1;
    for pressed in [true, false] {
        if !pressed {
            state.lock().unwrap().timelines[0].cursor = 10;
        }
        app_frame_events(&mut app, &ctx, vec![
            egui::Event::PointerMoved(pos),
            egui::Event::PointerButton {
                pos, pressed, button: egui::PointerButton::Primary, modifiers: egui::Modifiers::NONE,
            },
        ]);
    }
    assert!(control.lock().unwrap().edits.is_empty(), "scan step changed during click");
    state.lock().unwrap().timelines[0].cursor = 9;
    press(&mut app, &ctx, "Apply");
    assert!(matches!(control.lock().unwrap().edits.as_slice(),
        [UiCommand::Capture(CaptureCmd::BalanceScan { node: id, epoch, cursor: 9, cap: 6 })]
            if *id == node && *epoch == snap.project_epoch));
    state.lock().unwrap().active_node = Some(snap.scene[1].id);
    app_frame(&mut app, &ctx);
    assert!(app.inspected_tool().is_none());
    assert_eq!(app.missing(Tool::Balance, &state.lock().unwrap()).as_deref(), Some("Select a point cloud."));
}

#[test]
fn edit_reasons_and_exact_commands() {
    let mut snap = fixture();
    for id in [21, 22] {
        let mut n = snap.scene[0].clone();
        n.id = SceneNodeId(id);
        n.name = format!("Objekt {id}");
        if id == 21 {
            n.kind = SceneNodeKind::PointCloud;
            n.triangle_count = 0;
        }
        snap.scene.push(n);
    }
    let ctx = egui::Context::default();
    let state = Arc::new(Mutex::new(snap.clone()));
    let control = Arc::new(Mutex::new(Control::default()));
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(state.clone(), control.clone())),
        WindowState::default(),
        None,
    );
    app.stage = WorkflowStage::Edit;
    for (id, reason) in [
        (0, "Kein Objekt ausgewählt"),
        (99, "nicht mehr vorhanden"),
        (11, "archiviert"),
        (12, "archiviert"),
        (21, "gesperrt"),
        (22, "ausgeblendet"),
        (21, "Mindestens drei Punkte"),
        (22, "keine Dreiecke"),
        (21, "Testauftrag"),
        (22, "Scan läuft"),
        (21, "Scan pausiert"),
    ] {
        let mut s = snap.clone();
        s.active_node = (id != 0).then_some(SceneNodeId(id));
        match reason {
            "gesperrt" => s.scene[2].locked = true,
            "ausgeblendet" => s.scene[3].visible = false,
            "Mindestens drei Punkte" => s.scene[2].vertex_count = 2,
            "keine Dreiecke" => s.scene[3].triangle_count = 0,
            "Testauftrag" => {
                s.active_job = Some(JobProgress {
                    label: reason.into(),
                    fraction: None,
                })
            }
            "Scan pausiert" => s.device.session_state = ScanSessionState::Paused,
            "Scan läuft" => s.device.session_state = ScanSessionState::Scanning,
            _ => {}
        }
        let recording = capture_active(&s);
        if recording {
            assert!(crate::panels::edit::action_target(&s, SceneNodeKind::PointCloud)
                .unwrap_err().contains(reason));
        }
        *state.lock().unwrap() = s;
        let mesh = matches!(id, 11 | 12 | 22);
        app.stage = if mesh { WorkflowStage::Mesh } else { WorkflowStage::Edit };
        let frame = app_frame_events(&mut app, &ctx, vec![]);
        if recording {
            assert_eq!(app.stage, WorkflowStage::Scan);
            assert!(!frame.iter().any(|(t, _)| t == CLOUD || t == MESH));
            assert!(control.lock().unwrap().edits.is_empty());
            continue;
        }
        assert!(
            frame.iter().any(|(t, p)| t.contains(reason) && p.y < 180.),
            "missing {reason}: {:?}",
            &frame[..frame.len().min(28)]
        );
        press(&mut app, &ctx, if mesh { MESH } else { CLOUD });
        assert!(control.lock().unwrap().edits.is_empty());
    }
    app.set_stage(WorkflowStage::Edit, &snap, &mut Vec::new());
    for (id, label, why) in [
        (21, CLOUD, "Netz auswählen"),
        (22, MESH, "Punktwolke auswählen"),
    ] {
        let mut s = snap.clone();
        s.active_node = Some(SceneNodeId(id));
        *state.lock().unwrap() = s;
        app.stage = if label == CLOUD { WorkflowStage::Mesh } else { WorkflowStage::Edit };
        assert!(app_frame(&mut app, &ctx).contains(why));
        app.stage = if label == CLOUD { WorkflowStage::Edit } else { WorkflowStage::Mesh };
        let count = control.lock().unwrap().edits.len();
        press(&mut app, &ctx, label);
        assert_eq!(control.lock().unwrap().edits.len(), count);
        if label == CLOUD {
            press(&mut app, &ctx, "Treffer löschen");
            assert_eq!(control.lock().unwrap().edits.len(), count, "unchecked outlier removal");
            press(&mut app, &ctx, "Treffer geprüft");
        }
        press(
            &mut app,
            &ctx,
            if label == CLOUD {
                "Treffer löschen"
            } else {
                "OK"
            },
        );
        assert!(app.inspected_tool().is_none());
    }
    assert!(matches!(
        control.lock().unwrap().edits.as_slice(),
        [
            UiCommand::Edit(EditCmd::RemoveOutliers {
                target: SceneNodeId(21),
                std_ratio: 2.0
            }),
            UiCommand::Mesh(MeshCmd::SmoothMesh {
                target: SceneNodeId(22),
                iterations: 5,
                lambda: 0.5
            })
        ]
    ));
}

#[test]
fn edit_mesh_only_respects_presets_and_does_not_retarget_a_held_click() {
    let mut snap = fixture();
    snap.archived_variants.clear();
    snap.active_node = Some(SceneNodeId(11));
    let ctx = egui::Context::default();
    let state = Arc::new(Mutex::new(snap.clone()));
    let control = Arc::new(Mutex::new(Control::default()));
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(state.clone(), control.clone())),
        WindowState::default(),
        None,
    );
    app.stage = WorkflowStage::Mesh;
    assert!(!app_frame(&mut app, &ctx).contains(CLOUD));
    let tab = app.settings.stage(WorkflowStage::Edit, false);
    press(&mut app, &ctx, tab);
    assert_eq!(app.stage, WorkflowStage::Edit);
    assert!(!app_frame(&mut app, &ctx).contains(MESH));
    press(&mut app, &ctx, "Netz");
    assert_eq!(app.stage, WorkflowStage::Mesh);
    let panel_ctx = egui::Context::default();
    click(&mut app.mesh_panel, &snap, &panel_ctx, "Glättung aus");
    assert!(app_frame(&mut app, &ctx).contains("Glättung aus"));
    press(&mut app, &ctx, MESH);
    assert!(control.lock().unwrap().edits.is_empty());
    press(&mut app, &ctx, "Abbrechen");
    click(&mut app.mesh_panel, &snap, &panel_ctx, "Leicht");
    let pos = app_frame_events(&mut app, &ctx, vec![])
        .into_iter()
        .find(|(t, _)| t == MESH)
        .unwrap()
        .1;
    for pressed in [true, false] {
        if !pressed {
            state.lock().unwrap().active_node = Some(SceneNodeId(12));
        }
        app_frame_events(
            &mut app,
            &ctx,
            vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    pressed,
                    button: egui::PointerButton::Primary,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
    }
    assert!(
        control.lock().unwrap().edits.is_empty(),
        "selection changed during click"
    );
    press(&mut app, &ctx, MESH);
    assert!(control.lock().unwrap().edits.is_empty());
    press(&mut app, &ctx, "Anwenden");
    assert!(app.inspected_tool().is_some());
    press(&mut app, &ctx, "Abbrechen");
    assert!(app.inspected_tool().is_none());
    assert!(matches!(
        control.lock().unwrap().edits.as_slice(),
        [UiCommand::Mesh(MeshCmd::SmoothMesh {
            target: SceneNodeId(12),
            iterations: 2,
            lambda: 0.35
        })]
    ));
}

pub(super) fn press(app: &mut RaptorStudioApp, ctx: &egui::Context, label: &str) {
    let shapes = app_frame_events(app, ctx, vec![]);
    let pos = shapes
        .iter()
        .find(|(t, _)| t == label)
        .unwrap_or_else(|| panic!("missing {label} in {:?}", app.stage))
        .1;
    if matches!(label, CLOUD | MESH) {
        assert!(pos.y < 180., "{label} below quick actions: {pos:?}");
    }
    for pressed in [true, false] {
        app_frame_events(
            app,
            ctx,
            vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    pressed,
                    button: egui::PointerButton::Primary,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
    }
}
fn node(id: u64, cloud: bool) -> ProjectNode {
    let positions = if cloud {
        (0..36)
            .map(|i| [(i % 6) as f32, (i / 6) as f32, 0.])
            .chain([[60., 0., 0.]])
            .collect()
    } else {
        vec![[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 2.]]
    };
    ProjectNode {
        id,
        name: format!("Probe {id}"),
        kind: if cloud {
            ProjectNodeKind::PointCloud
        } else {
            ProjectNodeKind::Mesh
        },
        visible: true,
        locked: false,
        transform: std::array::from_fn(|i| std::array::from_fn(|j| if i == j { 1. } else { 0. })),
        normals: vec![[0., 0., 1.]; positions.len()],
        colors: vec![[255; 3]; positions.len()],
        positions,
        indices: if cloud {
            vec![]
        } else {
            vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]]
        },
        uvs: vec![],
        point_spacing_mm: 1.,
        markers: vec![],
        deviation_mm: None,
        cross_section: vec![],
        reconstruction: vec![],
        quality: None,
        quads: vec![],
        iterations: vec![],
    }
}

#[test]
fn quality_view_follows_visible_cloud_across_workspaces() {
    let mut cloud = node(1, true);
    cloud.quality = Some(vec![0.; cloud.positions.len()]);
    let path = std::env::temp_dir().join(format!("quality-view-{}.raptor-proj", std::process::id()));
    RaptorProject {
        active_node_id: Some(2),
        nodes: vec![cloud, node(2, false), node(3, true)],
    }
    .save(std::fs::File::create_new(&path).unwrap())
    .unwrap();
    let mut backend = scan_backend::MockScannerBackend::new();
    backend
        .send(UiCommand::Project(ProjectCmd::OpenProject(path.clone())))
        .unwrap();
    std::fs::remove_file(path).unwrap();
    let ctx = egui::Context::default();
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(backend),
        WindowState::default(),
        None,
    );
    app.settings.saved.language = crate::preferences::Language::Deutsch;
    for stage in WorkflowStage::ALL {
        let mut commands = vec![];
        app.set_stage(stage, &app.backend.snapshot(), &mut commands);
        assert_eq!(app.stage, stage);
        assert!(!commands.iter().any(|cmd| matches!(
            cmd, UiCommand::Scene(SceneCmd::SetShadingMode(_))
        )));
        app.backend
            .send(UiCommand::Scene(SceneCmd::SetShadingMode(ShadingMode::Solid)))
            .unwrap();
        app_frame(&mut app, &ctx);
        press(&mut app, &ctx, "Qualität");
        assert_eq!(app.stage, stage);
        assert_eq!(app.backend.snapshot().shading_mode, ShadingMode::ScanQuality);
        assert_eq!(app.backend.snapshot().active_node, Some(SceneNodeId(2)));
    }
    app.settings.saved.language = crate::preferences::Language::English;
    app_frame(&mut app, &ctx);
    press(&mut app, &ctx, "Solid");
    press(&mut app, &ctx, "Quality");
    assert_eq!(app.backend.snapshot().shading_mode, ShadingMode::ScanQuality);

    // The remaining visible cloud has no quality. Do not colour it as 50%.
    app.backend
        .send(UiCommand::Scene(SceneCmd::SetNodeVisible(SceneNodeId(1), false)))
        .unwrap();
    press(&mut app, &ctx, "Solid");
    press(&mut app, &ctx, "Quality");
    assert_eq!(app.backend.snapshot().shading_mode, ShadingMode::Solid);

    // Split alignment renders its own pair, independent of scene visibility.
    app.set_stage(WorkflowStage::Align, &app.backend.snapshot(), &mut vec![]);
    app.interaction.split_align.active = true;
    app.interaction.split_align.left_node = Some(SceneNodeId(3));
    app.interaction.split_align.right_node = Some(SceneNodeId(1));
    app_frame(&mut app, &ctx);
    press(&mut app, &ctx, "Quality");
    assert_eq!(app.backend.snapshot().shading_mode, ShadingMode::ScanQuality);
    press(&mut app, &ctx, "Solid");
    assert_eq!(app.backend.snapshot().shading_mode, ShadingMode::Solid);
    assert!(app.interaction.split_align.active);
    assert!(app.interaction.split_align.pending_left.is_none());
    assert!(app.interaction.split_align.pending_right.is_none());
    assert!(app.interaction.split_align.pairs.is_empty());

    // A visible third cloud outside the pair must not enable quality either.
    app.backend
        .send(UiCommand::Scene(SceneCmd::SetNodeVisible(SceneNodeId(1), true)))
        .unwrap();
    app.interaction.split_align.right_node = None;
    press(&mut app, &ctx, "Quality");
    assert_eq!(app.backend.snapshot().shading_mode, ShadingMode::Solid);
}

// Synthetic retained input in the SCNSRC01 project format. The backend itself
// constructs and owns the archive via GoalMesh (not a fabricated archive flag).
fn retained_plane() -> ProjectNode {
    let mut source = node(5, true);
    let points: Vec<_> = (-12..=12)
        .flat_map(|x| (-12..=12).map(move |y| [x as f64, y as f64, 0.25]))
        .collect();
    let mut volume = scan_slam::TsdfVolume::new(1.0);
    for _ in 0..5 {
        volume
            .integrate_points_world(&points, &vec![[0., 0., 1.]; points.len()], None, None, 2.5)
            .unwrap();
    }
    let mesh = volume.extract_mesh(1.0);
    source.positions = mesh.vertices;
    source.normals = mesh.normals;
    source.colors = vec![[255; 3]; source.positions.len()];
    let data = &mut source.reconstruction;
    data.extend(b"SCNSRC01");
    data.extend(1u32.to_le_bytes());
    data.extend(source.id.to_le_bytes());
    data.push(1);
    let pose = scan_slam::Pose3::identity();
    for f in pose.r.iter().flatten().chain(&pose.t) {
        data.extend(f.to_le_bytes());
    }
    data.extend((source.positions.len() as u64).to_le_bytes());
    for p in &source.positions {
        for f in p.iter().chain(p) {
            data.extend(f.to_le_bytes());
        }
    }
    volume.write_snapshot(data).unwrap();
    source
}

#[test]
fn roi_filter_buttons_only_select_or_delete_matches_inside_manual_selection() {
    use ribbon::catalog::Tool;
    let path = std::env::temp_dir().join(format!("roi-buttons-{}.raptor-proj", std::process::id()));
    let mut cloud = node(1, true);
    let original = cloud.positions.clone();
    let mut quality = vec![1.; original.len()];
    quality[..4].fill(0.1); // Index 0 matches, but lies outside the selection.
    cloud.quality = Some(quality);
    RaptorProject { active_node_id: Some(1), nodes: vec![cloud] }
        .save(std::fs::File::create_new(&path).unwrap()).unwrap();
    let mut backend = scan_backend::MockScannerBackend::new();
    backend.send(UiCommand::Project(ProjectCmd::OpenProject(path.clone()))).unwrap();
    std::fs::remove_file(path).unwrap();
    let ctx = egui::Context::default();
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()), Box::new(backend),
        WindowState::default(), None,
    );
    app.stage = WorkflowStage::Edit;
    let id = SceneNodeId(1);
    for action in ["Abbrechen", "Treffer auswählen", "Treffer löschen"] {
        app.backend.send(UiCommand::Edit(EditCmd::SelectPoints {
            target: id, indices: vec![1, 2, 3, 4], additive: false, deselect: false,
        })).unwrap();
        app.execute_tool(Tool::Quality, &app.backend.snapshot(), &mut vec![], &mut None);
        app_frame(&mut app, &ctx);
        press(&mut app, &ctx, action);
        assert!(app.inspected_tool().is_none());
        let result = app.backend.point_cloud_buffer(id).unwrap();
        if action == "Treffer löschen" {
            assert_eq!(result.positions, [&original[..1], &original[4..]].concat());
        } else {
            assert_eq!(result.positions, original);
            let selected: Vec<_> = result.selected.iter().enumerate()
                .filter_map(|(i, &v)| v.then_some(i)).collect();
            assert_eq!(selected, if action == "Abbrechen" { vec![1, 2, 3, 4] } else { vec![1, 2, 3] });
        }
    }
}

#[test]
fn quality_preview_can_be_kept_deleted_in_viewport_or_cancelled() {
    use ribbon::catalog::Tool;
    let path = std::env::temp_dir().join(format!(
        "quality-preview-{}.raptor-proj",
        std::process::id()
    ));
    let mut cloud = node(1, true);
    let mut quality = vec![1.; cloud.positions.len()];
    quality[0] = 0.1;
    quality[1] = 0.2;
    cloud.quality = Some(quality);
    let original = cloud.positions.clone();
    RaptorProject {
        active_node_id: Some(1),
        nodes: vec![cloud],
    }
    .save(std::fs::File::create_new(&path).unwrap())
    .unwrap();
    let mut backend = scan_backend::MockScannerBackend::new();
    backend
        .send(UiCommand::Project(ProjectCmd::OpenProject(path.clone())))
        .unwrap();
    std::fs::remove_file(path).unwrap();
    let ctx = egui::Context::default();
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(backend),
        WindowState::default(),
        None,
    );
    app.stage = WorkflowStage::Edit;
    let selected = |app: &RaptorStudioApp| {
        app.backend
            .point_cloud_buffer(SceneNodeId(1))
            .unwrap()
            .selected
            .iter()
            .filter(|&&v| v)
            .count()
    };
    let open = |app: &mut RaptorStudioApp| {
        app.execute_tool(
            Tool::Quality,
            &app.backend.snapshot(),
            &mut vec![],
            &mut None,
        );
        app_frame(app, &ctx);
        app_frame(app, &ctx);
        assert_eq!(selected(app), 1);
        assert_eq!(
            app.backend
                .point_cloud_buffer(SceneNodeId(1))
                .unwrap()
                .positions,
            original
        );
    };
    open(&mut app);
    press(&mut app, &ctx, "Abbrechen");
    assert_eq!(selected(&app), 0);
    open(&mut app);
    press(&mut app, &ctx, "Treffer auswählen");
    assert_eq!(selected(&app), 1);
    assert!(app.inspected_tool().is_none());
    app.backend
        .send(UiCommand::Edit(EditCmd::ClearSelection {
            target: SceneNodeId(1),
        }))
        .unwrap();
    open(&mut app);
    press(&mut app, &ctx, "Löschen (1)…");
    assert_eq!(app.inspected_tool(), Some(Tool::DeletePoints));
    assert_eq!(selected(&app), 1);
    assert_eq!(
        app.backend
            .point_cloud_buffer(SceneNodeId(1))
            .unwrap()
            .positions,
        original
    );
    press(&mut app, &ctx, "Auswahl löschen");
    assert_eq!(
        app.backend
            .point_cloud_buffer(SceneNodeId(1))
            .unwrap()
            .positions,
        original[1..]
    );
    app.backend.send(UiCommand::Scene(SceneCmd::Undo)).unwrap();
    assert_eq!(
        app.backend
            .point_cloud_buffer(SceneNodeId(1))
            .unwrap()
            .positions,
        original
    );
    app.backend
        .send(UiCommand::Edit(EditCmd::ClearSelection {
            target: SceneNodeId(1),
        }))
        .unwrap();
    open(&mut app);
    press(&mut app, &ctx, "Treffer löschen");
    assert_eq!(
        app.backend
            .point_cloud_buffer(SceneNodeId(1))
            .unwrap()
            .positions,
        original[1..]
    );
}

#[test]
fn edit_click_changes_only_selected_geometry() {
    let path =
        std::env::temp_dir().join(format!("edit-actions-{}.raptor-proj", std::process::id()));
    RaptorProject {
        active_node_id: Some(2),
        nodes: vec![
            node(1, true),
            node(2, true),
            node(3, false),
            node(4, false),
            retained_plane(),
        ],
    }
    .save(std::fs::File::create_new(&path).unwrap())
    .unwrap();
    let mut backend = scan_backend::MockScannerBackend::new();
    backend
        .send(UiCommand::Project(ProjectCmd::OpenProject(path.clone())))
        .unwrap();
    std::fs::remove_file(path).unwrap();
    backend
        .send(UiCommand::Mesh(MeshCmd::GoalMesh {
            source: SceneNodeId(5),
            goals: MeshGoals::BALANCED,
            topology: None,
            method: None,
        }))
        .unwrap();
    let archived = backend.snapshot().archived_variants[0].result_node;
    assert_eq!(backend.snapshot().active_node, Some(archived));
    let ctx = egui::Context::default();
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(backend),
        WindowState::default(),
        None,
    );
    app.stage = WorkflowStage::Edit;
    let archive_state = |app: &RaptorStudioApp| {
        let mesh = app.backend.mesh_buffer(archived).unwrap();
        let hash = scan_io::variant_result::ResultMesh {
            positions: &mesh.positions,
            normals: &mesh.normals,
            triangles: &mesh.indices,
            quads: mesh.quad_indices.as_deref().unwrap_or_default(),
            deviation: mesh.deviation_mm.as_deref(),
        }
        .digest()
        .unwrap();
        (
            mesh.revision,
            hash,
            app.backend.snapshot().archived_variants,
        )
    };
    let frozen = archive_state(&app);
    eprintln!(
        "GoalMesh archive {archived:?}: revision {}, digest {:02x?}",
        frozen.0, frozen.1
    );
    assert!(
        app.backend
            .send(UiCommand::Mesh(MeshCmd::SmoothMesh {
                target: archived,
                iterations: 5,
                lambda: 0.5
            }))
            .unwrap_err()
            .contains("Archived")
    );
    assert_eq!(archive_state(&app), frozen);
    let geometry = |app: &RaptorStudioApp| {
        (1..=4)
            .map(|id| {
                let key = SceneNodeId(id);
                if id < 3 {
                    let p = app.backend.point_cloud_buffer(key).unwrap();
                    (p.revision, p.positions.clone())
                } else {
                    let m = app.backend.mesh_buffer(key).unwrap();
                    (m.revision, m.positions.clone())
                }
            })
            .collect::<Vec<_>>()
    };
    for label in [CLOUD, MESH] {
        app.stage = if label == CLOUD { WorkflowStage::Edit } else { WorkflowStage::Mesh };
        let before = geometry(&app);
        press(&mut app, &ctx, label);
        assert_eq!(geometry(&app), before);
        assert_eq!(archive_state(&app), frozen);
    }
    for (id, label, wrong) in [
        (2, CLOUD, MESH),
        (4, MESH, CLOUD),
        (1, CLOUD, MESH),
        (3, MESH, CLOUD),
    ] {
        app.backend
            .send(UiCommand::Scene(SceneCmd::SelectNode(Some(SceneNodeId(
                id,
            )))))
            .unwrap();
        let before = geometry(&app);
        app.stage = if wrong == CLOUD { WorkflowStage::Edit } else { WorkflowStage::Mesh };
        press(&mut app, &ctx, wrong);
        app.stage = if label == CLOUD { WorkflowStage::Edit } else { WorkflowStage::Mesh };
        assert_eq!(archive_state(&app), frozen);
        assert_eq!(geometry(&app), before);
        press(&mut app, &ctx, label);
        // Preview updates the mask revision, never the positions.
        let preview = geometry(&app);
        for (i, (a, b)) in before.iter().zip(&preview).enumerate() {
            assert_eq!(a.1, b.1);
            assert_eq!(b.0, a.0 + u64::from(label == CLOUD && i + 1 == id as usize));
        }
        let before = preview;
        if label == CLOUD {
            press(&mut app, &ctx, "Treffer geprüft");
        }
        press(
            &mut app,
            &ctx,
            if label == CLOUD {
                "Treffer löschen"
            } else {
                "OK"
            },
        );
        let after = geometry(&app);
        assert_eq!(archive_state(&app), frozen);
        for (i, (a, b)) in before.iter().zip(&after).enumerate() {
            if i + 1 == id as usize {
                assert_eq!(b.0, a.0 + 1);
                assert_ne!(a.1, b.1);
                if id < 3 {
                    assert!(!b.1.contains(&[60., 0., 0.]));
                }
                eprintln!(
                    "{label}: ID {id}, revision {} -> {}, vertices {} -> {}",
                    a.0,
                    b.0,
                    a.1.len(),
                    b.1.len()
                );
            } else {
                assert_eq!(a, b)
            }
        }
    }
}
