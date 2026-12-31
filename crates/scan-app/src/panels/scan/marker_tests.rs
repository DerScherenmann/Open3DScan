use super::*;
use crate::interaction::ViewportInteraction;
use egui::{Event, PointerButton, Pos2};
use scan_api::{AppStateSnapshot, DetectedMarker, MarkerMode, MarkerRole, ScannerBackend};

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
    de: bool,
}

impl Harness {
    fn new(tool: Tool) -> Self {
        let backend = scan_backend::MockScannerBackend::new();
        let mut snap = backend.snapshot();
        snap.active_node = Some(snap.scene[0].id);
        snap.project_epoch = 99;
        snap.device.session_state = ScanSessionState::Ready;
        snap.scanner_pose = None;
        // The last marker is the centre-click target in the default CAD view.
        let [x, y, z] = scan_compute::OrbitCamera::default().target;
        snap.markers = (0..32)
            .map(|i| DetectedMarker {
                position_mm: [x + (31 - i) as f32 * 15., y, z],
                image_uv: [0.; 2],
                normal: [0., 0., 1.],
                curvature: [0.; 3],
                distance_mm: 200.,
                diameter_mm: 6.,
                visible: true,
            })
            .collect();
        snap.marker_roles = vec![MarkerRole::Object; snap.markers.len()];
        let mut h = Self {
            snap,
            backend,
            tool,
            de: false,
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
                        self.de,
                        &mut Default::default(),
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
fn scan_marker_modes_need_a_template() {
    for (tool, de, reference) in [
        (Tool::ScanDiagnostics, false, "Reference only"),
        (Tool::MarkerMap, true, "Nur Referenz"),
    ] {
        let mut h = Harness::new(tool);
        h.de = de;
        h.panel.jump_to = Some(Tool::MarkerMap);
        for _ in 0..8 {
            h.frame(vec![]);
        }
        h.label(tr(de, "Vorlagenmarker: 0", "Template markers: 0"));
        h.click(h.label(reference));
        h.click(h.label("Hybrid"));
        assert!(h.commands.is_empty());
    }
}

#[test]
fn turntable_datum_is_explicit_and_locked_during_capture() {
    let mut h = Harness::new(Tool::ScanDiagnostics);
    h.snap.reference_count = 8;
    h.snap.marker_mode = MarkerMode::Hybrid;
    h.frame(vec![]);
    h.click(h.labels["Turntable as Z = 0"]);
    assert!(matches!(h.commands.as_slice(), [UiCommand::Capture(CaptureCmd::SetTurntablePlane(true))]));
    h.commands.clear();
    h.snap.turntable_plane_rms_mm = Some(0.025);
    h.snap.device.session_state = ScanSessionState::Scanning;
    h.frame(vec![]);
    h.label("Plane RMS: 0.025 mm");
    h.click(h.labels["Turntable as Z = 0"]);
    assert!(h.commands.is_empty());
}

#[test]
fn scan_marker_modes_change_only_the_next_scan_when_idle() {
    let mut h = Harness::new(Tool::ScanDiagnostics);
    h.snap.reference_count = 12;
    h.snap.scan_marker_mode = MarkerMode::Reference;
    h.frame(vec![]);
    h.label("Template markers: 12");
    h.label("Current scan: Reference only");
    for (label, mode) in [
        ("Reference only", MarkerMode::Reference),
        ("Hybrid", MarkerMode::Hybrid),
        ("Local", MarkerMode::Local),
    ] {
        h.click(h.labels[label]);
        assert!(
            matches!(h.commands.as_slice(), [UiCommand::Capture(CaptureCmd::SetMarkerMode(m))] if *m == mode)
        );
        h.commands.clear();
        h.snap.marker_mode = mode;
        h.frame(vec![]);
        h.label("Current scan: Reference only");
    }
    for state in [
        ScanSessionState::Scanning,
        ScanSessionState::Paused,
        ScanSessionState::Ready,
    ] {
        h.snap.device.session_state = state;
        h.snap.recording_raw = state == ScanSessionState::Ready;
        h.frame(vec![]);
        h.click(h.labels["Hybrid"]);
        assert!(h.commands.is_empty());
    }
}

#[test]
fn scan_marker_alignment_is_bound_to_the_reviewed_local_selection() {
    for (tool, de, from, role) in [
        (
            Tool::CaptureMode,
            false,
            MarkerRole::Local,
            MarkerRole::Object,
        ),
        (
            Tool::ScanDiagnostics,
            true,
            MarkerRole::Object,
            MarkerRole::Local,
        ),
    ] {
        let mut h = Harness::new(tool);
        h.de = de;
        h.snap.scan_marker_mode = MarkerMode::Hybrid;
        h.snap.marker_roles.fill(from);
        h.snap.marker_roles[29] = MarkerRole::Reference;
        h.frame(vec![]);
        h.click(h.center);
        h.click(h.label("#31 "));
        let action = tr(de, "Nur Tracking", "Use for alignment");
        h.label(tr(
            de,
            "#31   Ohne Bewertung · Objekt",
            "#31   Not rated · Local",
        ));
        h.click(h.label("#30 "));
        h.label(tr(
            de,
            "#30   Ohne Bewertung · Referenz",
            "#30   Not rated · Reference",
        ));
        h.click(h.labels[action]);
        assert!(h.commands.is_empty());
        h.click(h.label("#30 "));
        h.click(h.labels[action]);
        assert!(
            matches!(h.commands.as_slice(), [UiCommand::Capture(CaptureCmd::SetMarkerRole {
            node, epoch: 99, expected, indices, role: r,
        })] if Some(*node) == h.snap.active_node && *expected == h.snap.markers && indices == &[30,31] && *r == role)
        );
        h.commands.clear();
        let pos = h.labels[action];
        h.pointer(pos, true);
        h.snap.marker_roles[31] = role;
        h.pointer(pos, false);
        assert!(h.commands.is_empty());
    }
}

#[test]
fn scan_marker_role_requires_stop_but_not_four_remaining_markers() {
    let mut h = Harness::new(Tool::ScanDiagnostics);
    h.snap.markers.truncate(4);
    h.snap.marker_roles.truncate(4);
    for state in [ScanSessionState::Paused, ScanSessionState::Ready] {
        h.snap.device.session_state = state;
        h.frame(vec![]);
        h.click(h.label("#1 "));
        h.click(h.labels["Tracking only"]);
        assert_eq!(h.commands.is_empty(), state == ScanSessionState::Paused);
    }
}

#[test]
fn scan_marker_save_map_requires_a_separate_local_scan() {
    let mut h = Harness::new(Tool::MarkerMap);
    h.snap.scan_marker_mode = MarkerMode::Hybrid;
    h.snap.marker_roles[0] = MarkerRole::Reference;
    h.panel.jump_to = Some(Tool::MarkerMap);
    for _ in 0..8 {
        h.frame(vec![]);
    }
    h.click(h.labels["Save Map"]);
    assert!(h.commands.is_empty());
    h.snap.scan_marker_mode = MarkerMode::Local;
    h.snap.marker_roles.fill(MarkerRole::Object);
    h.frame(vec![]);
    h.click(h.labels["Save Map"]);
    assert!(matches!(
        h.commands.as_slice(),
        [UiCommand::Capture(CaptureCmd::SaveGlobalMarkers(_))]
    ));
}

#[test]
fn scan_marker_reference_removal_is_scan_only_and_requires_confirmation() {
    let mut h = Harness::new(Tool::ScanDiagnostics);
    h.snap.scan_marker_mode = MarkerMode::Reference;
    h.snap.marker_roles.fill(MarkerRole::Reference);
    h.snap.reference_count = 32;
    h.frame(vec![]);
    h.click(h.label("#1 "));
    h.click(h.labels["Use for alignment"]);
    h.click(h.labels["Tracking only"]);
    h.click(h.label("Delete markers"));
    h.label("Suppress references in this scan only. The template is unchanged.");
    assert!(h.commands.is_empty());
    h.click(h.label("Confirm deletion"));
    assert!(
        matches!(h.commands.as_slice(), [UiCommand::Capture(CaptureCmd::DeleteScanMarkers { indices, .. })] if indices == &[0])
    );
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
