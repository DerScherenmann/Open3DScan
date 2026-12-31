use super::super::variants::tests::fixture;
use super::*;
fn frame(
    ctx: &egui::Context,
    editor: &mut Editor,
    snap: &AppStateSnapshot,
    mesh: &MeshBuffer,
    events: Vec<egui::Event>,
) -> Vec<(String, egui::Pos2)> {
    let mut out = ctx.run_ui(
        egui::RawInput {
            events,
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(960., 620.),
            )),
            ..Default::default()
        },
        |ui| editor.ui(ui, snap, |_| Some(mesh), false),
    );
    out.textures_delta.clear();
    out.shapes
        .iter()
        .filter_map(|s| match &s.shape {
            egui::Shape::Text(t) => Some((
                t.galley.text().to_owned(),
                t.visual_bounding_rect().center(),
            )),
            _ => None,
        })
        .collect()
}
fn click(
    ctx: &egui::Context,
    editor: &mut Editor,
    snap: &AppStateSnapshot,
    mesh: &MeshBuffer,
    label: &str,
) {
    let rows = frame(ctx, editor, snap, mesh, vec![]);
    let pos = rows
        .iter()
        .find(|x| x.0 == label)
        .unwrap_or_else(|| panic!("missing {label}: {rows:?}"))
        .1;
    for pressed in [true, false] {
        frame(
            ctx,
            editor,
            snap,
            mesh,
            vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    pressed,
                    button: egui::PointerButton::Primary,
                    modifiers: Default::default(),
                },
            ],
        );
    }
}
#[test]
fn comparison_needs_alignment_again_after_movement_and_blocks_capture() {
    let ctx = egui::Context::default();
    let mut s = fixture();
    let m = MeshBuffer::default();
    let mut e = Editor {
        picks: [Some((7, SceneNodeId(11))), Some((7, SceneNodeId(12)))],
        ..Default::default()
    };
    frame(&ctx, &mut e, &s, &m, vec![]);
    click(&ctx, &mut e, &s, &m, "Compare meshes");
    assert!(e.job.key.is_none());
    click(&ctx, &mut e, &s, &m, "Meshes are aligned");
    s.scene[1].transform[3][0] = 5.;
    frame(&ctx, &mut e, &s, &m, vec![]);
    click(&ctx, &mut e, &s, &m, "Compare meshes");
    assert!(e.job.key.is_none());
    s.recording_raw = true;
    assert!(e.inputs(&s, |_| Some(&m), false).is_err());
    s.recording_raw = false;
    s.device.session_state = scan_api::ScanSessionState::Paused;
    assert!(e.inputs(&s, |_| Some(&m), false).is_err());
}

#[test]
fn replacement_with_equal_revision_and_radius_changes_reject_late_results() {
    let mut s = fixture();
    let m = MeshBuffer {
        positions: vec![[1., 0., 0.]],
        ..Default::default()
    };
    let mut other = m.clone();
    other.positions[0][0] = 42.;
    let mut e = Editor {
        picks: [Some((7, SceneNodeId(11))), Some((7, SceneNodeId(12)))],
        ..Default::default()
    };
    let key = e.inputs(&s, |_| Some(&m), false).unwrap().0;
    let replacement = e.inputs(&s, |_| Some(&other), false).unwrap().0;
    assert_ne!(key, replacement);
    for r in [0.05, 2.] {
        e.radius = r;
        let resized = e.inputs(&s, |_| Some(&m), false).unwrap().0;
        assert_ne!(key, resized);
        let (tx, rx) = mpsc::channel();
        let mut job = Job {
            key: Some(key),
            pending: Some(rx),
            result: None,
        };
        job.poll(Some(resized));
        tx.send(Ok(Comparison {
            forward: vec![],
            reverse: vec![],
        }))
        .unwrap();
        job.poll(Some(key));
        assert!(job.result.is_none());
    }
    for r in [0.049, 2.01, f32::NAN] {
        e.radius = r;
        assert!(e.inputs(&s, |_| Some(&m), false).is_err());
    }
    e.radius = 0.25;
    s.scene.pop();
    assert!(e.inputs(&s, |_| Some(&m), false).is_err());
}

#[test]
fn sample_plot_responds_to_drag_and_wheel() {
    use egui::{Event, Modifiers, PointerButton, pos2, vec2};
    let ctx = egui::Context::default();
    let c = Comparison {
        forward: vec![Sample {
            position: [0.; 3],
            class: Class::Match,
        }],
        reverse: vec![],
    };
    let mut view = View::default();
    let p = pos2(200., 200.);
    for events in [
        vec![],
        vec![Event::PointerMoved(p)],
        vec![Event::MouseWheel {
            phase: egui::TouchPhase::Move,
            source: egui::MouseWheelSource::Unknown,
            unit: egui::MouseWheelUnit::Point,
            delta: vec2(0., 120.),
            modifiers: Modifiers::NONE,
        }],
        vec![Event::PointerButton {
            pos: p,
            button: PointerButton::Primary,
            pressed: true,
            modifiers: Modifiers::NONE,
        }],
        vec![Event::PointerMoved(p + vec2(25., 15.))],
    ] {
        let mut out = ctx.run_ui(
            egui::RawInput {
                events,
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    vec2(480., 400.),
                )),
                ..Default::default()
            },
            |ui| view.plot(ui, &c, &c.forward),
        );
        out.textures_delta.clear();
    }
    assert!(view.zoom > 1.);
    assert_ne!(view.yaw, View::default().yaw);
    assert_ne!(view.pitch, View::default().pitch);
}

#[test]
fn renders_all_six_colors_and_counts() {
    let ctx = egui::Context::default();
    let classes = [
        Class::Angle,
        Class::Multiple,
        Class::SourceUnclear,
        Class::Nearby,
        Class::Match,
        Class::Missing,
    ];
    let c = Comparison {
        forward: classes
            .into_iter()
            .enumerate()
            .map(|(i, class)| Sample {
                position: [i as f32, 0., 0.],
                class,
            })
            .collect(),
        reverse: vec![],
    };
    let mut view = View::default();
    for i in 0..5 {
        let mut out = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(960., 620.),
                )),
                time: Some(i as f64),
                ..Default::default()
            },
            |ui| view.show(ui.ctx(), &c, ["A", "B"], 0.25, true),
        );
        out.textures_delta.clear();
        if i == 4 {
            let mut dots = std::collections::HashSet::new();
            let mut counts = 0;
            for shape in out.shapes {
                match shape.shape {
                    egui::Shape::Circle(circle) if circle.radius == 2.2 => {
                        dots.insert(circle.fill);
                    }
                    egui::Shape::Text(t) if t.galley.text().ends_with(": 1") => counts += 1,
                    _ => {}
                }
            }
            assert_eq!(dots.len(), 6);
            assert_eq!(counts, 6);
        }
    }
}
#[test]
fn explicit_mesh_comparison_splits_directions_and_drops_stale_result() {
    let ctx = egui::Context::default();
    let mut s = fixture();
    for n in &mut s.scene {
        n.transform = scan_compute::identity_mat4();
        n.vertex_count = 3;
        n.triangle_count = 1;
    }
    let mut mesh = MeshBuffer {
        positions: vec![[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]],
        indices: vec![[0, 1, 2]],
        ..Default::default()
    };
    let mut e = Editor::default();
    assert_eq!(e.radius, 0.25);
    e.picks = [Some((7, SceneNodeId(11))); 2];
    assert!(
        frame(&ctx, &mut e, &s, &mesh, vec![])
            .iter()
            .any(|x| x.0.contains("different meshes"))
    );
    e.picks[1] = Some((7, SceneNodeId(12)));
    assert!(
        !frame(&ctx, &mut e, &s, &mesh, vec![])
            .iter()
            .any(|x| x.0 == "A → B")
    );
    click(&ctx, &mut e, &s, &mesh, "Meshes are aligned");
    click(&ctx, &mut e, &s, &mesh, "Compare meshes");
    for _ in 0..100 {
        if frame(&ctx, &mut e, &s, &mesh, vec![])
            .iter()
            .any(|x| x.0 == "B → A")
        {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
    click(&ctx, &mut e, &s, &mesh, "B → A");
    let rows = frame(&ctx, &mut e, &s, &mesh, vec![]);
    assert!(
        rows.iter().any(|x| x.0.contains("Result 12 → Result 11")),
        "{rows:?}"
    );
    assert!(rows.iter().any(|x| x.0.contains("2048")));
    mesh.revision += 1;
    assert!(
        !frame(&ctx, &mut e, &s, &mesh, vec![])
            .iter()
            .any(|x| x.0 == "A → B")
    );
    s.project_epoch += 1;
    frame(&ctx, &mut e, &s, &mesh, vec![]);
    assert_eq!(e.picks, [None; 2]);
}
