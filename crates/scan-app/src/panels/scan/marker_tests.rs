use super::*;
use crate::interaction::ViewportInteraction;
use egui::{Event, PointerButton, Pos2};
use scan_api::{AppStateSnapshot, DetectedMarker, ScannerBackend};

struct Harness {
    backend: scan_backend::MockScannerBackend,
    snap: AppStateSnapshot,
    panel: ScanPanel,
    view: crate::viewport::ViewportWidget,
    interaction: ViewportInteraction,
    ctx: egui::Context,
    commands: Vec<UiCommand>,
    labels: std::collections::HashMap<String, Pos2>,
    center: Pos2,
    tool: Tool,
}

impl Harness {
    fn new(tool: Tool) -> Self {
        let backend = scan_backend::MockScannerBackend::new();
        let mut snap = backend.snapshot();
        snap.active_node = Some(snap.scene[0].id);
        snap.project_epoch = 99;
        snap.device.session_state = ScanSessionState::Ready;
        snap.scanner_pose = None;
        snap.markers = (0..32)
            .map(|i| DetectedMarker {
                position_mm: [(31 - i) as f32 * 15., 20., 0.],
                image_uv: [0.; 2],
                normal: [0., 0., 1.],
                curvature: [0.; 3],
                distance_mm: 200.,
                diameter_mm: 6.,
                visible: true,
            })
            .collect();
        let mut h = Self {
            snap,
            backend,
            tool,
            panel: Default::default(),
            view: crate::viewport::ViewportWidget::new(None),
            interaction: Default::default(),
            ctx: Default::default(),
            commands: vec![],
            labels: Default::default(),
            center: Pos2::ZERO,
        };
        h.interaction.selected_markers = vec![8];
        h.frame(vec![]);
        h
    }
    fn frame(&mut self, events: Vec<Event>) {
        let mut out = self.ctx.run_ui(
            egui::RawInput {
                events,
                screen_rect: Some(egui::Rect::from_min_size(
                    Pos2::ZERO,
                    egui::vec2(1150., 820.),
                )),
                predicted_dt: 0.1,
                ..Default::default()
            },
            |ui| {
                egui::Panel::left("scan").exact_size(316.).show(ui, |ui| {
                    self.panel.ui(
                        ui,
                        &mut PanelCtx {
                            snap: &self.snap,
                            commands: &mut self.commands,
                            fit_node: &mut None,
                            selected_points: 0,
                            interaction: &mut self.interaction,
                        },
                        self.tool,
                        false,
                        &mut Default::default(),
                    );
                });
                self.center = self
                    .view
                    .ui(
                        ui,
                        None,
                        &self.backend,
                        &self.snap,
                        &mut self.commands,
                        0.,
                        false,
                        &mut self.interaction,
                        &Default::default(),
                    )
                    .center();
            },
        );
        out.textures_delta.clear();
        self.labels = out
            .shapes
            .iter()
            .filter_map(|s| match &s.shape {
                egui::Shape::Text(t) if s.clip_rect.contains(t.visual_bounding_rect().center()) => {
                    Some((
                        t.galley.text().to_owned(),
                        t.visual_bounding_rect().center(),
                    ))
                }
                _ => None,
            })
            .collect();
        assert_eq!(self.interaction.selected_markers, [8]);
    }
    fn pointer(&mut self, pos: Pos2, pressed: bool) {
        self.frame(vec![
            Event::PointerMoved(pos),
            Event::PointerButton {
                pos,
                button: PointerButton::Primary,
                pressed,
                modifiers: Default::default(),
            },
        ]);
    }
    fn click(&mut self, pos: Pos2) {
        self.pointer(pos, true);
        self.pointer(pos, false);
        for _ in 0..5 {
            self.frame(vec![]);
        }
    }
    fn label(&self, prefix: &str) -> Pos2 {
        *self
            .labels
            .iter()
            .find(|(k, _)| k.starts_with(prefix))
            .unwrap_or_else(|| panic!("missing {prefix}: {:?}", self.labels.keys()))
            .1
    }
}

#[test]
fn scan_marker_history_and_quality_follow_the_snapshot() {
    let mut h = Harness::new(Tool::ScanDiagnostics);
    let assessment = scan_api::MarkerAssessment {
        trusted: true,
        score: Some(93),
        samples: 101,
        views: 3,
        position_rms_mm: None,
        spacing_rms_mm: None,
        reprojection_rms_px: None,
    };
    h.snap.device.marker_assessments = vec![assessment.clone()];
    h.frame(vec![]);
    h.label("#1   Not rated");
    h.snap.device.marker_assessments = vec![assessment; h.snap.markers.len()];
    h.snap.device.session_state = ScanSessionState::Paused;
    h.snap.can_undo = true;
    h.snap.can_redo = true;
    h.frame(vec![]);
    h.label("#1   93/100   Trusted");
    assert!(!h.labels.contains_key("Undo") && !h.labels.contains_key("Redo"));
    h.snap.device.session_state = ScanSessionState::Disconnected;
    h.frame(vec![]);
    h.click(h.label("Undo"));
    h.click(h.label("Redo"));
    assert!(matches!(
        h.commands.as_slice(),
        [
            UiCommand::Scene(scan_api::SceneCmd::Undo),
            UiCommand::Scene(scan_api::SceneCmd::Redo)
        ]
    ));
}

#[test]
fn scan_marker_no_delete_while_busy_locked_recording_preview_or_below_minimum() {
    let mut h = Harness::new(Tool::ScanDiagnostics);
    h.snap.markers.truncate(4);
    h.snap.markers[3].position_mm = [0., 20., 0.];
    let base = h.snap.clone();
    for (n, reason) in [
        "Stop scanning",
        "Stop the paused scan",
        "Stop RAW",
        "Wait for processing",
        "Unlock",
        "Exit the timeline",
        "Keep at least four",
    ]
    .into_iter()
    .enumerate()
    {
        h.snap = base.clone();
        match n {
            0 => h.snap.device.session_state = ScanSessionState::Scanning,
            1 => h.snap.device.session_state = ScanSessionState::Paused,
            2 => h.snap.recording_raw = true,
            3 => {
                h.snap.active_job = Some(scan_api::JobProgress {
                    label: "busy".into(),
                    fraction: None,
                })
            }
            4 => h.snap.scene[0].locked = true,
            5 => h.snap.timeline_preview = Some((h.snap.active_node.unwrap(), Default::default())),
            _ => (),
        }
        h.frame(vec![]);
        h.click(h.center);
        h.label(reason);
        h.click(h.label("Delete markers"));
        assert!(!h.labels.contains_key("Confirm deletion"));
        assert!(h.commands.is_empty());
    }
}

#[test]
fn scan_marker_gestures_expire_if_target_changes() {
    for change in 0..3 {
        let mutate = |s: &mut AppStateSnapshot| match change {
            0 => s.project_epoch += 1,
            1 => {
                let mut n = s.scene[0].clone();
                n.id = scan_api::SceneNodeId(703);
                s.active_node = Some(n.id);
                s.scene = vec![n];
            }
            _ => s.markers.swap(0, 1),
        };
        let mut h = Harness::new(Tool::ScanDiagnostics);
        h.pointer(h.center, true);
        mutate(&mut h.snap);
        h.pointer(h.center, false);
        h.frame(vec![]);
        assert!(!h.labels.contains_key("M32"));
        h.click(h.center);
        let row = h.label("#31 ");
        h.pointer(row, true);
        h.snap.markers.swap(0, 1);
        h.pointer(row, false);
        h.frame(vec![]);
        assert!(!h.labels.contains_key("M31") && !h.labels.contains_key("M32"));
        h.click(h.center);
        h.click(h.label("Delete markers"));
        let confirm = h.label("Confirm deletion");
        h.pointer(confirm, true);
        h.snap.project_epoch += 1;
        h.pointer(confirm, false);
        assert!(h.commands.is_empty());
        assert!(!h.labels.contains_key("Confirm deletion"));
    }
}

#[test]
fn scan_marker_click_reveals_row_and_confirms_exact_multi_selection() {
    for tool in [Tool::CaptureMode, Tool::ScanDiagnostics] {
        let mut h = Harness::new(tool);
        h.click(h.center);
        h.label("M32");
        h.label("#32 ");
        h.click(h.label("#31 "));
        h.label("M31");
        h.click(h.label("Delete markers"));
        h.click(h.label("Cancel"));
        assert!(h.commands.is_empty());
        h.click(h.label("Delete markers"));
        h.click(h.label("Confirm deletion"));
        assert!(
            matches!(h.commands.as_slice(), [UiCommand::Capture(CaptureCmd::DeleteScanMarkers {
            node, epoch: 99, expected, indices,
        })] if Some(*node) == h.snap.active_node && *expected == h.snap.markers && indices == &[30,31]),
            "{:?}",
            h.commands
        );
    }
}
