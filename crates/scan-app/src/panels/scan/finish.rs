//! Only a Stop completion or an explicit timeline click may request a replay.
use super::*;
use scan_api::{AppStateSnapshot, FusionRequest, FusionV2, ScanTimeline, SceneNodeId};

pub(super) enum Replay {
    Ready(FusionRequest),
    Previewing(FusionRequest),
    Applying(FusionRequest),
}

#[cfg(test)]
mod tests {
    use super::*;
    use scan_api::{CloudSourceInfo, CloudSourceKind, FusionPreview, ScannerBackend};

    fn scan() -> AppStateSnapshot {
        let mut s = scan_backend::MockScannerBackend::new().snapshot();
        let node = s.scene[0].id;
        s.project_epoch = 14;
        s.active_node = Some(node);
        s.active_cloud_revision = Some(8);
        s.device.session_state = ScanSessionState::Ready;
        s.cloud_sources = vec![CloudSourceInfo {
            node, revision: 8, kind: CloudSourceKind::Original, retained_fields: 1,
            has_selection: false, oriented_import: false,
        }];
        s.timelines = vec![ScanTimeline {
            node, cursor: 4, frames: 6, steps: Default::default(),
            voxel_mm: 0.4, noise: s.device.noise_filter,
        }];
        s
    }

    fn inner(commands: &[UiCommand]) -> &MeshCmd {
        let [UiCommand::WithCloudSource { source, project_epoch: 14, revision: 8, command }] = commands else { panic!("expected one bound command"); };
        let UiCommand::Mesh(cmd) = command.as_ref() else { panic!() };
        let (MeshCmd::FusionPreview(r, _) | MeshCmd::FusionApply(r)) = cmd else { panic!() };
        assert_eq!((*source, 14, 8, 4), (r.source, r.epoch, r.revision, r.cursor));
        cmd
    }

    #[test]
    fn scan_finish_fresh_setup_defaults_to_auto() {
        let panel = ScanPanel::default();
        assert_eq!(panel.finish.mode, FinishMode::Auto);
    }

    #[test]
    fn scan_finish_auto_replays_once_and_applies_only_the_matching_cloud() {
        let mut s = scan();
        let node = s.active_node.take().unwrap(); // not the current selection
        let mut p = ScanPanel::default();
        let mut commands = vec![];
        for mode in [FinishMode::Live, FinishMode::Manual] {
            p.finish.mode = mode;
            assert!(p.scan_finalized(14, node, 8, 4));
            p.advance_finish(&s, &mut commands);
            assert!(commands.is_empty());
        }
        p.finish = FinishSettings { voxel: 0.075, ..Default::default() };
        assert!(p.scan_finalized(14, node, 8, 4));
        p.advance_finish(&s, &mut commands);
        let MeshCmd::FusionPreview(r, _) = *inner(&commands) else { panic!() };
        assert_eq!((r.source, r.voxel), (node, 0.075));
        let options = r.v2.unwrap();
        assert!(options.valid_for(r.voxel) && options.supported && !options.ultra);
        assert!(!options.isolated && !options.outliers && !r.filter && !r.optimize);
        assert_eq!((r.support, r.raster), (1, 0.));
        commands.clear();
        // Repeated delivery of the same Stop must not restart the calculation.
        assert!(p.scan_finalized(14, node, 8, 4));
        s.fusion_preview = Some(std::sync::Arc::new(FusionPreview {
            request: r, cloud: Default::default(), isolated_removed: 0, outliers_removed: 0,
            full: 8, frames: 4, bytes: 0, rms: None, pairs: 0, quality: 1., evidence: [0.; 4],
        }));
        p.advance_finish(&s, &mut commands);
        assert!(matches!(inner(&commands), MeshCmd::FusionApply(q) if *q == r));
        commands.clear();
        // A failed Apply may leave the staged volume behind. Release it once.
        p.advance_finish(&s, &mut commands);
        p.advance_finish(&s, &mut commands);
        assert!(matches!(commands.as_slice(), [UiCommand::Mesh(MeshCmd::FusionCancel)]));
        commands.clear();
        assert!(p.scan_finalized(14, node, 8, 4));
        let preview = s.fusion_preview.take();
        p.advance_finish(&s, &mut commands);
        assert!(commands.is_empty());
        s.fusion_preview = preview;
        s.cloud_sources[0].revision += 1;
        p.replay = Some(Replay::Previewing(r));
        p.advance_finish(&s, &mut commands);
        assert!(matches!(commands.as_slice(), [UiCommand::Mesh(MeshCmd::FusionCancel)]));
    }

    #[test]
    fn scan_finish_manual_click_dispatches_the_bound_timeline() {
        let s = scan();
        let mut panel = ScanPanel::default();
        panel.finish.mode = FinishMode::Manual;
        let eg = egui::Context::default();
        let mut render = |events| {
            let mut commands = vec![];
            let mut out = eg.run_ui(egui::RawInput { events, ..Default::default() }, |ui| {
                panel.manual_finish(ui, &mut PanelCtx {
                    snap: &s, commands: &mut commands, fit_node: &mut None,
                    selected_points: 0, interaction: &mut Default::default(),
                }, true, &s.timelines[0]);
            });
            out.textures_delta.clear();
            let pos = out.shapes.iter().find_map(|shape| match &shape.shape {
                egui::Shape::Text(t) if t.galley.text().contains("Qualitätsfusion starten") => Some(t.visual_bounding_rect().center()),
                _ => None,
            }).unwrap();
            (pos, commands)
        };
        let (pos, commands) = render(vec![]);
        assert!(commands.is_empty());
        let click = |pressed| egui::Event::PointerButton {
            pos, button: egui::PointerButton::Primary, pressed, modifiers: Default::default(),
        };
        assert!(render(vec![egui::Event::PointerMoved(pos), click(true)]).1.is_empty());
        assert!(matches!(inner(&render(vec![click(false)]).1), MeshCmd::FusionPreview(r, _) if r.v2.unwrap().supported));
    }

    #[test]
    fn scan_finish_rejects_missing_or_stale_measurements() {
        let s = scan();
        let id = s.scene[0].id;
        let mut p = ScanPanel::default();
        p.finish.mode = FinishMode::Auto;
        for (epoch, node, revision, cursor) in [(14, id, 8, 0), (13, id, 8, 4), (14, SceneNodeId(900), 8, 4), (14, id, 9, 4), (14, id, 8, 5)] {
            let mut commands = vec![];
            p.scan_finalized(epoch, node, revision, cursor);
            p.advance_finish(&s, &mut commands);
            assert!(commands.is_empty());
        }
    }
}

fn bound(r: FusionRequest, cmd: MeshCmd) -> UiCommand {
    UiCommand::WithCloudSource {
        source: r.source,
        project_epoch: r.epoch,
        revision: r.revision,
        command: Box::new(UiCommand::Mesh(cmd)),
    }
}

fn current(s: &AppStateSnapshot, r: FusionRequest) -> bool {
    s.project_epoch == r.epoch
        && !crate::app::capture_active(s)
        && s.timelines.iter().any(|t| t.node == r.source && t.cursor == r.cursor && t.cursor <= t.frames)
        && s.cloud_sources.iter().any(|c| c.node == r.source && c.revision == r.revision && !c.has_selection && !c.oriented_import)
        && s.scene.iter().any(|n| n.id == r.source && !n.locked && n.vertex_count >= 3 && n.kind == scan_api::SceneNodeKind::PointCloud)
}

impl ScanPanel {
    fn quality_request(&self, epoch: u64, source: SceneNodeId, revision: u64, cursor: usize) -> Option<FusionRequest> {
        let voxel = self.finish.voxel;
        // V2 fits local normals across frames. Never use cursor zero (oriented import)
        // or silently substitute V1 when there is too little evidence.
        (cursor >= 2 && self.finish.valid()).then_some(FusionRequest {
            source, epoch, revision, cursor, voxel, band: 2. * voxel,
            support: 1, filter: false, raster: 0., optimize: false, local_normals: true,
            v2: Some(FusionV2 {
                ultra: false, supported: self.finish.supported,
                radius_mm: FusionV2::default().radius_mm.min(8. * voxel),
                isolated: false, outliers: false,
            }),
            robust: false, balance: false,
        })
    }

    pub(crate) fn scan_finalized(&mut self, epoch: u64, node: SceneNodeId, revision: u64, cursor: usize) -> bool {
        let key = (epoch, node, revision, cursor);
        // A duplicate Stop event must neither replace a pending Apply nor
        // replay a finished, failed or cancelled job on the next idle frame.
        if self.last_auto == Some(key) { return true; }
        self.replay = None;
        if self.finish.mode == FinishMode::Live { return true; }
        let Some(request) = self.quality_request(epoch, node, revision, cursor) else { return false; };
        if self.finish.mode == FinishMode::Auto {
            self.last_auto = Some(key);
            self.replay = Some(Replay::Ready(request));
        }
        true
    }

    pub(crate) fn advance_finish(&mut self, s: &AppStateSnapshot, commands: &mut Vec<UiCommand>) {
        let Some(replay) = self.replay.take() else { return; };
        if crate::app::capture_active(s) { return; }
        if s.active_job.is_some() {
            self.replay = Some(replay);
            return;
        }
        match replay {
            Replay::Ready(r) if current(s, r) && s.fusion_preview.is_none() => {
                commands.push(bound(r, MeshCmd::FusionPreview(r, Default::default())));
                self.replay = Some(Replay::Previewing(r));
            }
            Replay::Previewing(r) if s.fusion_preview.as_ref().is_some_and(|p| p.request == r) => {
                commands.push(if current(s, r) {
                    self.replay = Some(Replay::Applying(r));
                    bound(r, MeshCmd::FusionApply(r))
                } else {
                    UiCommand::Mesh(MeshCmd::FusionCancel)
                });
            }
            Replay::Applying(r) if s.fusion_preview.as_ref().is_some_and(|p| p.request == r) => {
                commands.push(UiCommand::Mesh(MeshCmd::FusionCancel));
            }
            _ => {} // Failed/cancelled or stale: no retry, no substitution.
        }
    }

    pub(super) fn manual_finish(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool, t: &ScanTimeline) {
        if self.finish.mode != FinishMode::Manual { return; }
        let s = ctx.snap;
        let Some(revision) = s.active_cloud_revision else { return; };
        let request = self.quality_request(s.project_epoch, t.node, revision, t.cursor)
            .filter(|&r| current(s, r) && s.active_job.is_none() && self.replay.is_none() && s.fusion_preview.is_none());
        let label = format!("{} · {:.3} mm", tr(de, "Qualitätsfusion starten", "Start quality fusion"), self.finish.voxel);
        ui.push_id(("quality_finish", s.project_epoch, t.node, revision, t.cursor), |ui| {
            if ui.add_enabled(request.is_some(), egui::Button::new(label))
                .on_disabled_hover_text(tr(de, "Freien Originalscan mit mindestens zwei Messframes ohne Punktauswahl wählen und laufende Vorgänge abwarten.", "Select an unlocked original scan with at least two frames and no point selection, and wait for pending jobs."))
                .clicked() && ctx.commands.is_empty() && let Some(r) = request {
                self.replay = Some(Replay::Ready(r));
                self.advance_finish(s, ctx.commands);
            }
        });
    }
}