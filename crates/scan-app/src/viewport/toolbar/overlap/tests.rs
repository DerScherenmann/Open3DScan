use super::*;
use scan_api::*;
use std::sync::Arc;

fn fixture() -> (AppStateSnapshot, Arc<MeshBuffer>) {
    let mut snap = crate::panels::mesh::variants::tests::fixture();
    let mut mesh_node = snap
        .scene
        .iter()
        .find(|n| n.kind == SceneNodeKind::Mesh)
        .unwrap()
        .clone();
    mesh_node.visible = true;
    mesh_node.locked = false;
    mesh_node.transform = scan_compute::camera::identity_mat4();
    let node = mesh_node.id;
    let mut cloud = mesh_node.clone();
    cloud.kind = SceneNodeKind::PointCloud;
    cloud.id = SceneNodeId(987);
    cloud.vertex_count = 30;
    cloud.visible = false;
    let source = cloud.id;
    snap.scene = vec![cloud, mesh_node];
    snap.active_node = Some(node);
    snap.cloud_sources = vec![CloudSourceInfo {
        node: source,
        revision: 17,
        retained_fields: 2,
        kind: CloudSourceKind::Mixed,
        oriented_import: false,
        has_selection: false,
    }];
    snap.shading_mode = ShadingMode::ScanQuality;
    let mesh = Arc::new(MeshBuffer {
        positions: vec![
            [0., 0., 0.],
            [-30., -30., 0.],
            [30., -30., 0.],
            [0., 30., 0.],
        ],
        normals: vec![[0., 0., 1.]; 4],
        indices: vec![[0, 1, 2], [0, 2, 3], [0, 3, 1]],
        ..Default::default()
    });
    snap.overlap_maps.push(OverlapMap {
        seam: None,
        replayable: true,
        source_revision: 17,
        node,
        source,
        epoch: snap.project_epoch,
        mesh: Arc::downgrade(&mesh),
        revision: 0,
        tolerance_mm: 0.25,
        counts: [1, 2, 3],
        classes: Arc::from([1, 2, 3, 0]),
    });
    (snap, mesh)
}
#[test]
fn seam_brush_offered_on_replayable_map() {
    let (snap, _mesh) = fixture();
    let prefs = Preferences::default();
    let ctx = egui::Context::default();
    let mut out = ctx.run_ui(Default::default(), |ui| {
        controls(ui, &snap, &snap.overlap_maps[0], &prefs, &mut vec![]);
    });
    out.textures_delta.clear();
    assert!(out.shapes.iter().any(|s| matches!(&s.shape,egui::Shape::Text(t) if t.galley.text()==prefs.text("Naht malen","Paint seam"))));
}
use egui::{Event, Modifiers, PointerButton, Pos2, pos2, vec2};
struct Backend(Arc<MeshBuffer>);
impl ScannerBackend for Backend {
    fn tick(&mut self, _: f32) {}
    fn snapshot(&self) -> AppStateSnapshot {
        unreachable!()
    }
    fn send(&mut self, _: UiCommand) -> Result<(), String> {
        unreachable!()
    }
    fn poll_events(&mut self) -> Vec<BackendEvent> {
        vec![]
    }
    fn camera_preview(&self, _: PreviewCamera) -> Option<&CameraPreviewFrame> {
        None
    }
    fn point_cloud_buffer(&self, _: SceneNodeId) -> Option<&PointCloudBuffer> {
        None
    }
    fn mesh_buffer(&self, _: SceneNodeId) -> Option<&MeshBuffer> {
        Some(&self.0)
    }
}
struct Harness {
    ctx: egui::Context,
    view: ViewportWidget,
    snap: AppStateSnapshot,
    backend: Backend,
    commands: Vec<UiCommand>,
    studio: bool,
    width: f32,
    prefs: Preferences,
}
impl Harness {
    fn new() -> Self {
        let (mut snap, mesh) = fixture();
        let mut view = ViewportWidget::new(None);
        let center = [5., 3., 1.];
        snap.scene[1].transform[3] = [5., 3., 1., 1.];
        snap.selection_tool = SelectionTool::Brush { radius_px: 15. };
        view.main_pane.camera = scan_compute::OrbitCamera {
            target: center,
            orientation: [1., 0., 0., 0.],
            distance: 60.,
            ..Default::default()
        };
        Self {
            ctx: Default::default(),
            view,
            snap,
            backend: Backend(mesh),
            commands: vec![],
            studio: true,
            width: 900.,
            prefs: Default::default(),
        }
    }
    fn frame(&mut self, events: Vec<Event>) -> Vec<(String, Pos2)> {
        let mut out = self.ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(self.width, 620.))),
                events,
                ..Default::default()
            },
            |ui| {
                self.view.ui(
                    ui,
                    None,
                    &self.backend,
                    &self.snap,
                    &mut self.commands,
                    0.,
                    self.studio,
                    &mut Default::default(),
                    &self.prefs,
                );
            },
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
    fn click(&mut self, pos: Pos2, shift: bool) {
        for pressed in [true, false] {
            self.frame(vec![
                Event::PointerMoved(pos),
                Event::PointerButton {
                    pos,
                    button: PointerButton::Primary,
                    pressed,
                    modifiers: Modifiers {
                        shift,
                        ..Default::default()
                    },
                },
            ]);
        }
    }
    fn button(&mut self, label: &str) {
        self.frame(vec![]);
        self.frame(vec![]);
        let rows = self.frame(vec![]);
        let pos = rows
            .iter()
            .find(|r| r.0 == label)
            .unwrap_or_else(|| panic!("missing {label} in {rows:?}"))
            .1;
        self.click(pos, false);
        self.frame(vec![]);
    }
}
#[test]
fn seam_gestures_change_only_overlay_until_explicit_copy() {
    let mut h = Harness::new();
    h.button("Naht malen");
    let center = pos2(450., 310.);
    let prior = h.view.main_pane.camera.distance;
    h.frame(vec![
        Event::PointerMoved(center),
        Event::MouseWheel {
            phase: egui::TouchPhase::Move,
            source: egui::MouseWheelSource::Unknown,
            unit: egui::MouseWheelUnit::Line,
            delta: vec2(0., 2.),
            modifiers: Modifiers::CTRL,
        },
    ]);
    h.click(center, false);
    let color = h.view.seam.as_ref().unwrap().overlay.colors_rgba[0];
    assert_ne!(&color[..3], &OverlapMap::color(1));
    assert!(h.backend.0.colors_rgba.is_empty());
    h.click(center, true);
    assert_eq!(
        &h.view.seam.as_ref().unwrap().overlay.colors_rgba[0][..3],
        &OverlapMap::color(1)
    );
    h.button("Strich zurück");
    assert_eq!(h.view.seam.as_ref().unwrap().overlay.colors_rgba[0], color);
    assert_eq!(h.view.main_pane.camera.distance, prior);
    assert!(h.commands.is_empty());
    h.button("Neue Kopie");
    let [
        UiCommand::WithCloudSource {
            project_epoch: 7,
            source: SceneNodeId(987),
            revision: 17,
            command,
        },
    ] = h.commands.as_slice()
    else {
        panic!("{:?}", h.commands)
    };
    let UiCommand::Mesh(MeshCmd::QualityMerge {
        source: SceneNodeId(987),
        tolerance_mm: 0.25,
        seam: Some(rule),
    }) = command.as_ref()
    else {
        panic!("{command:?}")
    };
    assert!(rule.valid());
    assert_eq!(rule.strokes.len(), 1);
    assert!(rule.strokes[0].radius_mm > 2.);
    assert_eq!(rule.strokes[0].samples, vec![([5., 3., 1.], [0., 0., 1.])]);
    assert!(h.snap.overlap_maps[0].seam.is_none());
    assert!(h.view.seam.is_none());
    h.snap.overlap_maps[0].seam = Some(rule.clone());
    h.commands.clear();
    h.prefs.language = crate::preferences::Language::English;
    h.button("Paint seam");
    assert_eq!(h.view.seam.as_ref().unwrap().overlay.colors_rgba[0], color);
    h.button("Clear");
    h.button("Cancel");
    assert!(h.commands.is_empty());
    assert!(h.snap.overlap_maps[0].seam.is_some());
    h.button("Paint seam");
    h.button("Clear");
    h.button("New copy");
    assert!(
        matches!(h.commands.as_slice(),[UiCommand::WithCloudSource{command,..}] if matches!(command.as_ref(),UiCommand::Mesh(MeshCmd::QualityMerge{seam:None,..})))
    );
}
#[test]
fn seam_aborts_on_stale_source_or_workspace_change() {
    let mut h = Harness::new();
    h.button("Naht malen");
    assert!(h.view.seam.is_some());
    h.snap.cloud_sources[0].revision += 1;
    h.frame(vec![]);
    assert!(h.view.seam.is_none());
    h.snap.cloud_sources[0].revision -= 1;
    h.button("Naht malen");
    h.view.export_preview = true;
    for studio in [true, false] {
        h.studio = studio;
        h.frame(vec![]);
        assert!(!h.frame(vec![]).iter().any(|r| r.0 == "Naht malen"));
        assert!(h.view.seam.is_none());
        h.view.export_preview = false;
    }
    assert!(h.commands.is_empty());
}
#[test]
fn seam_narrow_map_stays_reachable_after_mesh_generation() {
    let mut h = Harness::new();
    h.width = 336.;
    h.view.whole_cloud_tool = true;
    h.button("Naht malen");
    assert!(h.view.seam.is_some());
    h.button("Abbrechen");
    assert!(h.view.seam.is_none());
    assert!(h.commands.is_empty());
}
#[test]
fn seam_global_threshold_edit_preserves_saved_rule() {
    let mut h = Harness::new();
    let saved = Arc::new(SeamRule {
        tolerance_mm: 0.14,
        strokes: vec![PaintStroke {
            radius_mm: 1.,
            samples: vec![([5., 3., 1.], [0., 0., 1.])],
            erase: false,
        }],
    });
    h.snap.overlap_maps[0].seam = Some(saved.clone());
    h.frame(vec![]);
    h.frame(vec![]);
    let rows = h.frame(vec![]);
    let p = rows
        .iter()
        .find(|r| r.0 == "0.250")
        .unwrap_or_else(|| panic!("{rows:?}"))
        .1;
    let pointer = |pos, pressed| Event::PointerButton {
        pos,
        button: PointerButton::Primary,
        pressed,
        modifiers: Default::default(),
    };
    h.frame(vec![Event::PointerMoved(p), pointer(p, true)]);
    let q = p + vec2(25., 0.);
    h.frame(vec![Event::PointerMoved(q)]);
    h.frame(vec![pointer(q, false)]);
    h.button("Neue Kopie");
    assert!(
        matches!(h.commands.as_slice(),[UiCommand::WithCloudSource{command,..}] if matches!(command.as_ref(),UiCommand::Mesh(MeshCmd::QualityMerge{seam:Some(rule),tolerance_mm,..}) if *tolerance_mm!=0.25 && **rule==*saved)),
        "{:?}",
        h.commands
    );
}
