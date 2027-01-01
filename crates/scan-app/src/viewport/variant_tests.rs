//! Synthetic native Egui panel + real rendererless viewport frames, no GPU/hardware.
use super::*;
use crate::panels::mesh::variants::tests::{click, configured_panel, fixture, frame, publish};
use scan_api::*;
use scan_compute::OrbitCamera;

pub(super) struct ScriptedBackend {
    pub(super) state: AppStateSnapshot,
    pub(super) mesh: MeshBuffer,
}
impl ScannerBackend for ScriptedBackend {
    fn tick(&mut self, _: f32) {}
    fn snapshot(&self) -> AppStateSnapshot {
        self.state.clone()
    }
    fn send(&mut self, command: UiCommand) -> Result<(), String> {
        let UiCommand::Scene(SceneCmd::ShowArchivedVariant(request)) = command else {
            panic!("unexpected non-view command: {command:?}")
        };
        publish(&mut self.state, request);
        for n in &mut self.state.scene {
            if n.id == request.selection.result_node {
                n.visible = true;
            } else if request.peer.is_some_and(|p| p.result_node == n.id) {
                n.visible = false;
            }
        }
        Ok(())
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
        Some(&self.mesh)
    }
}

fn camera_bits(c: OrbitCamera) -> Vec<u32> {
    c.target
        .into_iter()
        .chain(c.orientation)
        .chain([c.distance, c.fov_y_rad, c.near, c.far])
        .map(f32::to_bits)
        .collect()
}

fn viewport_frame(
    view: &mut ViewportWidget,
    backend: &ScriptedBackend,
    ctx: &egui::Context,
    events: Vec<egui::Event>,
) {
    let mut commands = vec![];
    let mut interaction = ViewportInteraction::default();
    let mut out = ctx.run_ui(
        egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(1000.0, 800.0))),
            events,
            ..Default::default()
        },
        |ui| {
            view.ui(
                ui,
                None,
                backend,
                &backend.state,
                &mut commands,
                0.0,
                false,
                &mut interaction,
                &Default::default(),
            );
        },
    );
    out.textures_delta.clear();
    assert!(commands.is_empty());
}

#[test]
fn overlap_legend_requires_visible_active_original_mesh_and_current_project() {
    let mut snap = fixture();
    let i = snap.scene.iter().position(|n| n.kind == SceneNodeKind::Mesh).unwrap();
    let node = snap.scene[i].id;
    snap.scene[i].visible = true;
    snap.active_node = Some(node);
    let mesh = std::sync::Arc::new(MeshBuffer::default());
    snap.overlap_maps.push(OverlapMap {
        seam: None,
        replayable: true,
        source_revision: 0,
        node, source: SceneNodeId(7), epoch: snap.project_epoch,
        mesh: std::sync::Arc::downgrade(&mesh), revision: 0,
        tolerance_mm: 0.25, counts: [5, 6, 7], classes: Default::default(),
    });
    let visible = |s: &AppStateSnapshot| toolbar::visible_overlap(s, |_| Some(mesh.as_ref())).is_some();
    assert!(visible(&snap));
    snap.active_node = None;
    assert!(!visible(&snap));
    snap.active_node = Some(node);
    snap.scene[i].visible = false;
    assert!(!visible(&snap));
    snap.scene[i].visible = true;
    snap.project_epoch += 1;
    assert!(!visible(&snap));
}

#[test]
fn quality_view_fallback_preserves_preview_and_deviation_modes() {
    let prefs = crate::preferences::Preferences::default();
    let split = crate::interaction::SplitAlignState::default();
    let backend = scan_backend::MockScannerBackend::new();
    let mode = |snap: &AppStateSnapshot| {
        toolbar::ShadingControls::new(snap, &prefs, &backend, &split).mode
    };
    let mut snap = AppStateSnapshot {
        shading_mode: ShadingMode::ScanQuality,
        ..Default::default()
    };
    assert_eq!(mode(&snap), ShadingMode::Solid);
    snap.timeline_preview = Some((SceneNodeId(1), Default::default()));
    assert_eq!(mode(&snap), ShadingMode::VertexColor);
    assert_eq!(snap.shading_mode, ShadingMode::ScanQuality);
    snap.timeline_preview = None;
    snap.shading_mode = ShadingMode::DeviationHeatmap;
    assert_eq!(mode(&snap), ShadingMode::DeviationHeatmap);
}

#[test]
fn native_variant_frames_preserve_every_nontrivial_camera_field_and_manual_control() {
    let mut backend = ScriptedBackend {
        state: fixture(),
        mesh: MeshBuffer {
            positions: vec![[2.0, 1.0, 0.0], [30.0, 0.0, 4.0], [1.0, 50.0, 3.0]],
            indices: vec![[0, 1, 2]],
            ..Default::default()
        },
    };
    let mut panel = configured_panel(&backend.state);
    let panel_ctx = egui::Context::default();
    let view_ctx = egui::Context::default();
    let mut view = ViewportWidget::new(None);
    view.main_pane.camera = OrbitCamera {
        target: [17.25, -42.5, 83.0],
        orientation: [0.5, -0.5, 0.5, 0.5],
        distance: 731.125,
        fov_y_rad: 0.63,
        orthographic: false,
        near: 0.17,
        far: 23456.0,
    };
    let expected = camera_bits(view.main_pane.camera);
    viewport_frame(&mut view, &backend, &view_ctx, vec![]);
    for (label, id) in [("A anzeigen", 11), ("B anzeigen", 12), ("A anzeigen", 11)] {
        let commands = click(&mut panel, &backend.state, &panel_ctx, label);
        assert_eq!(commands.len(), 1);
        // An actual native frame while the command/report is still pending.
        viewport_frame(&mut view, &backend, &view_ctx, vec![]);
        assert_eq!(camera_bits(view.main_pane.camera), expected);
        for command in commands {
            backend.send(command).unwrap();
        }
        panel.sync_snapshot(&backend.snapshot());
        let (_, text) = frame(&mut panel, &backend.state, &panel_ctx, vec![]);
        assert!(
            text.iter()
                .any(|(t, _)| t.contains(&format!("Geladener Bericht: Ergebnis {id}")))
        );
        assert_eq!(
            backend
                .state
                .selected_archive_detail
                .as_ref()
                .unwrap()
                .result_node,
            SceneNodeId(id)
        );
        viewport_frame(&mut view, &backend, &view_ctx, vec![]);
        assert_eq!(
            camera_bits(view.main_pane.camera),
            expected,
            "all camera fields stay bitwise unchanged"
        );
    }
    // Busy state does not disable the actual viewport's mouse navigation.
    backend.state.active_job = Some(JobProgress {
        label: "Synthetic busy".into(),
        fraction: None,
    });
    viewport_frame(
        &mut view,
        &backend,
        &view_ctx,
        vec![egui::Event::PointerMoved(egui::pos2(350.0, 250.0))],
    );
    let distance = view.main_pane.camera.distance;
    viewport_frame(
        &mut view,
        &backend,
        &view_ctx,
        vec![egui::Event::MouseWheel {
            phase: egui::TouchPhase::Move,
            source: egui::MouseWheelSource::Unknown,
            unit: egui::MouseWheelUnit::Point,
            delta: egui::vec2(0.0, 120.0),
            modifiers: egui::Modifiers::NONE,
        }],
    );
    assert_ne!(
        view.main_pane.camera.distance.to_bits(),
        distance.to_bits(),
        "manual camera remains usable"
    );
    assert_eq!(view.main_pane.camera.target, [17.25, -42.5, 83.0]);
}
