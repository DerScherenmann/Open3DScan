use super::*;
use crate::app::ribbon::catalog::Tool;

fn scene() -> AppStateSnapshot {
    let mut s = crate::panels::scene_tree::rebuild_tests::fixture();
    s.active_node = Some(SceneNodeId(3));
    s.parametric[0].direct = true;
    for i in 0..4 {
        s.scene[2].transform[i][i] = 1.;
    }
    s
}

fn studio(
    ctx: &egui::Context,
    state: Arc<Mutex<AppStateSnapshot>>,
    sink: Arc<Mutex<Control>>,
) -> RaptorStudioApp {
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(state, sink)),
        WindowState::default(),
        None,
    );
    app.stage = WorkflowStage::Mesh;
    app.settings.saved.floating_tools = false;
    app
}

fn press(app: &mut RaptorStudioApp, ctx: &egui::Context, label: &str) {
    app_frame(app, ctx);
    let rows = app_frame_events(app, ctx, vec![]);
    let pos = rows
        .iter()
        .rfind(|(t, _)| t == label)
        .unwrap_or_else(|| panic!("missing {label}: {rows:?}"))
        .1;
    for pressed in [true, false] {
        app_frame_events(
            app,
            ctx,
            vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: Default::default(),
                },
            ],
        );
    }
}

#[test]
fn paint_region_uses_only_the_visible_unlocked_current_parametric_mesh() {
    let ctx = egui::Context::default();
    let mut s = scene();
    let mut app = studio(&ctx, Default::default(), Default::default());
    assert!(app.missing(Tool::Paint, &s).is_none());
    for change in [
        |s: &mut AppStateSnapshot| s.scene[2].visible = false,
        |s: &mut AppStateSnapshot| s.scene[2].locked = true,
        |s: &mut AppStateSnapshot| s.scene[1].locked = true,
        |s: &mut AppStateSnapshot| s.parametric[0].enabled = false,
        |s: &mut AppStateSnapshot| s.active_node = Some(SceneNodeId(2)),
        |s: &mut AppStateSnapshot| s.recording_raw = true,
        |s: &mut AppStateSnapshot| s.scene[2].transform[0][3] = 4.,
    ] {
        let mut bad = s.clone();
        change(&mut bad);
        app.execute_tool(Tool::Paint, &bad, &mut vec![], &mut None);
        assert_eq!(app.inspected_tool(), None);
    }
    app.execute_tool(Tool::Paint, &s, &mut vec![], &mut None);
    assert_eq!(app.inspected_tool(), Some(Tool::Paint));
    s.parametric[0].version += 1;
    app.sync_operation(&s, &mut vec![]);
    assert_eq!(app.inspected_tool(), None);
}
#[test]
fn paint_region_detail_is_opt_in_and_does_not_smooth_outside_by_default() {
    let ctx = egui::Context::default();
    let state = Arc::new(Mutex::new(scene()));
    let sink = Arc::new(Mutex::new(Control::default()));
    let mut app = studio(&ctx, state.clone(), sink.clone());
    app.settings.saved.language = crate::preferences::Language::Deutsch;
    press(&mut app, &ctx, "Region malen");
    assert!(app_frame(&mut app, &ctx).contains("Messdetails (Test)"));
    press(&mut app, &ctx, "Messdetails (Test)");
    let view = app_frame(&mut app, &ctx);
    assert!(
        view.contains("0.1250 mm") && view.contains("TSDF"),
        "{view}"
    );
    let editor = crate::paint::get(&ctx).unwrap();
    assert!(editor.draft.paint.regions[0].protect);
    assert_eq!(editor.draft.paint.regions[0].detail_mm, Some(0.375));
    assert_eq!(editor.draft.paint.iterations, 0);
    assert!(sink.lock().unwrap().edits.is_empty());
}

#[test]
fn paint_region_detail_rejects_unavailable_sources_and_coarse_grid() {
    for change in [
        |d: &mut ParametricMesh| d.fusion = None,
        |d: &mut ParametricMesh| d.fusion.as_mut().unwrap().cursor = 1,
        |d: &mut ParametricMesh| d.fusion.as_mut().unwrap().optimize = true,
        |d: &mut ParametricMesh| d.fusion.as_mut().unwrap().voxel = 0.02,
        |d: &mut ParametricMesh| d.import_mm = Some(0.1),
    ] {
        let mut s = scene();
        change(&mut s.parametric[0]);
        let ctx = egui::Context::default();
        let state = Arc::new(Mutex::new(s));
        let mut app = studio(&ctx, state, Default::default());
        app.settings.saved.language = crate::preferences::Language::English;
        press(&mut app, &ctx, "Paint region");
        press(&mut app, &ctx, "Measured detail (test)");
        assert_eq!(
            crate::paint::get(&ctx).unwrap().draft.paint.regions[0].detail_mm,
            None
        );
    }
    let ctx = egui::Context::default();
    let state = Arc::new(Mutex::new(scene()));
    let sink = Arc::new(Mutex::new(Control::default()));
    let mut app = studio(&ctx, state, sink.clone());
    app.settings.saved.language = crate::preferences::Language::English;
    press(&mut app, &ctx, "Paint region");
    let mut editor = crate::paint::get(&ctx).unwrap();
    editor.draft.paint.regions[0].strokes.push(dab());
    editor.draft.paint.regions[0].detail_mm = Some(0.75);
    crate::paint::put(&ctx, editor);
    press(&mut app, &ctx, "Preview");
    assert!(sink.lock().unwrap().edits.is_empty());
    press(&mut app, &ctx, "Smooth");
    let editor = crate::paint::get(&ctx).unwrap();
    assert!(!editor.draft.paint.regions[0].protect);
    assert_eq!(editor.draft.paint.regions[0].detail_mm, None);
}

#[test]
fn paint_region_direct_fusion_requires_a_matching_preview_before_apply() {
    let ctx = egui::Context::default();
    let state = Arc::new(Mutex::new(scene()));
    let sink = Arc::new(Mutex::new(Control::default()));
    let mut app = studio(&ctx, state.clone(), sink.clone());
    app.settings.saved.language = crate::preferences::Language::Deutsch;
    press(&mut app, &ctx, "Region malen");
    let view = app_frame(&mut app, &ctx);
    assert!(view.contains("Schrift schützen"), "{view}");
    press(&mut app, &ctx, "Anwenden");
    assert!(sink.lock().unwrap().edits.is_empty());
    press(&mut app, &ctx, "Vorschau");
    assert!(sink.lock().unwrap().edits.is_empty());
    let mut editor = crate::paint::get(&ctx).unwrap();
    editor.draft.paint.regions[0].strokes.push(dab());
    crate::paint::put(&ctx, editor);
    press(&mut app, &ctx, "Vorschau");
    let draft = {
        let c = sink.lock().unwrap();
        let [
            UiCommand::Mesh(MeshCmd::Rebuild {
                project_epoch: 17,
                expected,
                draft,
                action: RebuildAction::Preview,
            }),
        ] = c.edits.as_slice()
        else {
            panic!("{:?}", c.edits)
        };
        assert_eq!(**expected, scene().parametric[0]);
        assert!(draft.direct && draft.paint.regions[0].protect);
        assert_eq!(draft.paint.iterations, 2);
        (**draft).clone()
    };
    state.lock().unwrap().rebuild_preview = Some(RebuildPreview {
        detail_probe: None,
        detail_scores: vec![],
        detail_status: Default::default(),
        draft: draft.clone(),
        vertices: 50,
        triangles: 80,
        open_edges: 0,
        overfull_edges: 0,
        old_open_edges: 0,
        old_overfull_edges: 0,
        displacement: vec![0.125; 50].into(),
    });
    let preview = app_frame(&mut app, &ctx);
    assert!(preview.contains("Verschiebung") && preview.contains("0.1250 mm"));
    press(&mut app, &ctx, "Glätten");
    press(&mut app, &ctx, "Anwenden");
    assert_eq!(sink.lock().unwrap().edits.len(), 1);
    press(&mut app, &ctx, "Schrift schützen");
    sink.lock().unwrap().fail_enqueue = true;
    press(&mut app, &ctx, "Anwenden");
    assert_eq!(crate::paint::get(&ctx).unwrap().draft, draft);
    sink.lock().unwrap().fail_enqueue = false;
    press(&mut app, &ctx, "Anwenden");
    let c = sink.lock().unwrap();
    assert!(
        matches!(c.edits.as_slice(),[_,UiCommand::Mesh(MeshCmd::Rebuild{draft:d,action:RebuildAction::Apply,..})] if **d==draft)
    );
    assert!(crate::paint::get(&ctx).is_none());
}
fn dab() -> PaintStroke {
    PaintStroke {
        erase: false,
        radius_mm: 2.5,
        samples: vec![([0.; 3], [0., 0., 1.])],
    }
}
#[test]
fn paint_region_tree_opens_saved_named_region_and_cancels_its_own_preview() {
    let mut s = scene();
    s.parametric[0].paint = PaintPlan {
        iterations: 4,
        regions: vec![
            PaintRegion {
                detail_mm: None,
                name: "Marking".into(),
                protect: true,
                strokes: vec![dab()],
            },
            PaintRegion {
                detail_mm: None,
                name: "Fläche".into(),
                protect: false,
                strokes: vec![dab()],
            },
        ],
    };
    let state = Arc::new(Mutex::new(s.clone()));
    let sink = Arc::new(Mutex::new(Control::default()));
    let ctx = egui::Context::default();
    let mut app = studio(&ctx, state.clone(), sink.clone());
    app.settings.saved.language = crate::preferences::Language::English;
    press(&mut app, &ctx, "Fläche");
    let editor = crate::paint::get(&ctx).unwrap();
    assert_eq!(editor.active, 1);
    assert_eq!(editor.draft, s.parametric[0]);
    assert!(app_frame(&mut app, &ctx).contains("Protect lettering"));
    press(&mut app, &ctx, "Preview");
    press(&mut app, &ctx, "Cancel");
    assert!(crate::paint::get(&ctx).is_none());
    assert!(matches!(
        sink.lock().unwrap().edits.as_slice(),
        [
            UiCommand::Mesh(MeshCmd::Rebuild {
                action: RebuildAction::Preview,
                ..
            }),
            UiCommand::Mesh(MeshCmd::Rebuild {
                action: RebuildAction::Discard,
                ..
            })
        ]
    ));
}
#[test]
fn paint_region_drag_changes_priority_and_keeps_moved_layer_active() {
    let state = Arc::new(Mutex::new(scene()));
    let ctx = egui::Context::default();
    let mut app = studio(&ctx, state, Default::default());
    app.settings.saved.language = crate::preferences::Language::English;
    press(&mut app, &ctx, "Paint region");
    press(&mut app, &ctx, "+ Region");
    let rows = app_frame_events(&mut app, &ctx, vec![]);
    let pos = |text: &str| rows.iter().find(|(t, _)| t == text).unwrap().1;
    let from = pos("1 · Region 1");
    let to = pos("2 · Region 2");
    let button = |pos, pressed| egui::Event::PointerButton {
        pos,
        button: egui::PointerButton::Primary,
        pressed,
        modifiers: Default::default(),
    };
    for events in [
        vec![egui::Event::PointerMoved(from), button(from, true)],
        vec![egui::Event::PointerMoved(to)],
        vec![button(to, false)],
    ] {
        app_frame_events(&mut app, &ctx, events);
    }
    let editor = crate::paint::get(&ctx).unwrap();
    assert_eq!(editor.active, 1);
    assert_eq!(editor.draft.paint.regions[1].name, "Region 1");
    assert!(editor.old.paint.regions.is_empty());
}
#[test]
fn paint_region_probe_is_explicit_and_needs_new_preview_after_change() {
    let mut s = scene();
    s.parametric[0].paint = PaintPlan {
        iterations: 0,
        regions: vec![PaintRegion {
            name: "Marking".into(),
            detail_mm: Some(0.3),
            protect: true,
            strokes: vec![dab()],
        }],
    };
    let state = Arc::new(Mutex::new(s.clone()));
    let ctx = egui::Context::default();
    let sink = Arc::new(Mutex::new(Control::default()));
    let mut app = studio(&ctx, state.clone(), sink.clone());
    app.settings.saved.language = crate::preferences::Language::Deutsch;
    press(&mut app, &ctx, "Marking");
    press(&mut app, &ctx, "Detailgrößen prüfen");
    assert!(matches!(
        sink.lock().unwrap().edits.last(),
        Some(UiCommand::Mesh(MeshCmd::Rebuild {
            action: RebuildAction::ProbeDetail(0),
            ..
        }))
    ));
    state.lock().unwrap().rebuild_preview = Some(RebuildPreview {
        draft: s.parametric[0].clone(),
        detail_probe: Some(0),
        detail_scores: vec![(0.3, 1, 3), (0.45, 3, 3)],
        detail_status: vec![1, 2, 2].into(),
        displacement: vec![0.; 3].into(),
        vertices: 3,
        triangles: 1,
        open_edges: 0,
        overfull_edges: 0,
        old_open_edges: 0,
        old_overfull_edges: 0,
    });
    assert!(app_frame(&mut app, &ctx).contains("Kein lokaler Treffer: 2"));
    assert!(app_frame(&mut app, &ctx).contains("Adaptive Kopie (Test)"));
    press(&mut app, &ctx, "0.450 mm wählen");
    assert_eq!(
        crate::paint::get(&ctx).unwrap().draft.paint.regions[0].detail_mm,
        Some(0.45)
    );
    press(&mut app, &ctx, "Anwenden");
    assert_eq!(sink.lock().unwrap().edits.len(), 1);
    assert!(!app_frame(&mut app, &ctx).contains("Adaptive Kopie (Test)"));
    press(&mut app, &ctx, "Vorschau");
    state
        .lock()
        .unwrap()
        .rebuild_preview
        .as_mut()
        .unwrap()
        .draft = crate::paint::get(&ctx).unwrap().draft;
    press(&mut app, &ctx, "Adaptive Kopie (Test)");
    assert!(matches!(
        sink.lock().unwrap().edits.last(),
        Some(UiCommand::Mesh(MeshCmd::Rebuild {
            action: RebuildAction::AdaptiveCopy,
            ..
        }))
    ));
}
#[test]
fn paint_region_preview_footer_fits_minimum_window_in_both_hosts() {
    for detail in [false, true] {
        check_footer(detail);
    }
}
fn check_footer(detail: bool) {
    for floating in [false, true] {
        let mut s = scene();
        s.parametric[0].paint = PaintPlan {
            iterations: 4,
            regions: vec![PaintRegion {
                detail_mm: detail.then_some(0.3),
                name: "Marking".into(),
                protect: true,
                strokes: vec![dab()],
            }],
        };
        let state = Arc::new(Mutex::new(s.clone()));
        let ctx = egui::Context::default();
        let mut app = studio(&ctx, state.clone(), Default::default());
        app.settings.saved.language = crate::preferences::Language::Deutsch;
        press(&mut app, &ctx, "Marking");
        assert_eq!(crate::paint::get(&ctx).unwrap().draft, s.parametric[0]);
        if detail {
            assert!(app_frame(&mut app, &ctx).contains("0.1000 mm"));
        }
        press(&mut app, &ctx, "Vorschau");
        state.lock().unwrap().rebuild_preview = Some(RebuildPreview {
            detail_probe: None,
            detail_scores: vec![],
            detail_status: if detail {
                let mut status = vec![0; 50];
                status[..3].copy_from_slice(&[1, 7, 1]);
                status.into()
            } else {
                Default::default()
            },
            draft: s.parametric[0].clone(),
            vertices: 50,
            triangles: 80,
            open_edges: 0,
            overfull_edges: 0,
            old_open_edges: 0,
            old_overfull_edges: 0,
            displacement: vec![0.125; 50].into(),
        });
        app.settings.saved.floating_tools = floating;
        let mut rows = vec![];
        for _ in 0..5 {
            let mut frame = eframe::Frame::_new_kittest();
            let mut out = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(960., 620.))),
                    ..Default::default()
                },
                |ui| eframe::App::ui(&mut app, ui, &mut frame),
            );
            out.textures_delta.clear();
            rows = out
                .shapes
                .iter()
                .filter_map(|s| {
                    if let egui::Shape::Text(t) = &s.shape {
                        Some((
                            t.galley.text().to_owned(),
                            s.clip_rect,
                            t.visual_bounding_rect().center(),
                        ))
                    } else {
                        None
                    }
                })
                .collect();
        }
        let mut labels = vec!["Vorschau", "Anwenden", "Abbrechen", "Verschiebung"];
        if detail {
            labels.extend(["Gestützt: 2 (66.7 %)", "Unverändert: 1"]);
        }
        for text in labels {
            let matches = rows
                .iter()
                .filter(|(t, clip, pos)| t.contains(text) && clip.contains(*pos) && pos.y < 620.)
                .count();
            assert_eq!(
                matches,
                1,
                "{text}, floating={floating}: {:?}",
                rows.iter()
                    .filter(|(t, _, _)| t.contains(text))
                    .collect::<Vec<_>>()
            );
        }
    }
}
