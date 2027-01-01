//! Continue and rewind fixed Raptor marker scans without mutating earlier revisions.
use super::*;
use crate::timeline::{Shared, Stamp, Timeline};
use scan_slam::TsdfVolume;
use sha2::{Digest, Sha256};
use std::sync::Mutex;

pub(super) struct Pending {
    pub id: SceneNodeId,
    pub log: Shared,
    pub volume: Arc<Mutex<TsdfVolume>>,
    initial: usize,
    undo: crate::ops::SceneSnapshot,
}

pub(crate) fn geometry(c: &PointCloudBuffer) -> [u8; 32] {
    let mut hash = Sha256::new();
    hash.update((c.positions.len() as u64).to_le_bytes());
    for &v in c.positions.iter().flatten() {
        hash.update(v.to_le_bytes());
    }
    for m in &c.markers {
        for x in m
            .position_mm
            .into_iter()
            .chain(m.normal)
            .chain([m.diameter_mm])
        {
            hash.update(x.to_le_bytes());
        }
    }
    hash.finalize().into()
}

fn binding(id: &ScannerId, cal: &ScannerCalibration) -> [u8; 32] {
    let mut hash = Sha256::new();
    hash.update(id.0.as_bytes());
    hash.update(scan_cal::capture::encode_active_calibration(cal));
    hash.finalize().into()
}

pub(super) fn markers_from(holes: &[MarkerHole]) -> Vec<DetectedMarker> {
    holes
        .iter()
        .map(|m| DetectedMarker {
            position_mm: m.center_mm.map(|v| v as f32),
            normal: m.normal.map(|v| v as f32),
            diameter_mm: m.inner_diameter_mm as f32,
            image_uv: [0.5; 2],
            distance_mm: 0.,
            curvature: [0.; 3],
            visible: false,
        })
        .collect()
}

impl LiveScannerBackend {
    pub(super) fn timeline_start(&mut self, node: SceneNodeId) {
        let d = &self.state.device;
        let (ResolutionMode::Fixed { voxel_mm }, Some(id), Some(cal)) = (
            d.live_resolution,
            d.active_scanner_id.as_ref(),
            self.calibration.as_ref(),
        ) else {
            return;
        };
        if d.scan_mode == ScanMode::BlueLaser7Line && d.tracking_mode == TrackingMode::Marker {
            let t = Timeline::new(
                voxel_mm,
                self.pipeline.profile.tsdf.truncation_voxels,
                binding(id, cal),
                d.noise_filter,
            );
            self.store.timelines.insert(node, Arc::new(Mutex::new(t)));
        }
    }

    pub(super) fn stamp(&self, timestamp: i64, holes: &[MarkerHole]) -> Option<Stamp> {
        let id = self.active_scan_node?;
        let log = if let Some(p) = &self.pending_resume {
            &p.log
        } else {
            self.store.timelines.get(&id)?
        };
        Some(Stamp {
            log: log.clone(),
            timestamp,
            laser: None,
            markers: holes.iter().take(self.marker_map.len()).copied().collect(),
        })
    }

    pub(super) fn seal_history(&mut self, id: SceneNodeId) {
        self.store.retain_original(&mut self.state, id, true);
        if let (Some(t), Some(cloud)) = (self.store.timelines.get(&id), self.store.clouds.get(&id))
        {
            t.lock().unwrap().geometry = geometry(cloud);
        }
    }

    // Read-only replay may use an edited cloud. Replacing the source in place
    // (seek/resume) additionally requires the sealed geometry below.
    fn replay_log(&self, id: SceneNodeId, epoch: u64) -> Result<Timeline, String> {
        if self.session.is_some()
            || self.final_surface.is_some()
            || self.capture_finish.is_some()
            || self.recorder.is_some()
        {
            return Err("Scan zuerst beenden und Abschluss abwarten".into());
        }
        self.store.offline_log(&self.state, id, epoch)
    }
}

impl SceneStore {
    fn offline_log(&self, state: &AppStateSnapshot, id: SceneNodeId, epoch: u64) -> Result<Timeline, String> {
        if state.project_epoch != epoch || state.recording_raw {
            return Err("Projekt wurde gewechselt".into());
        }
        let node = state
            .scene
            .iter()
            .find(|n| n.id == id)
            .ok_or("Scan fehlt")?;
        if node.locked
            || node.kind != SceneNodeKind::PointCloud
            || node.transform != identity_mat4()
        {
            return Err(
                "Nur unveränderte, entsperrte Scanquellen unterstützen die Zeitleiste".into(),
            );
        }
        if !self.clouds.contains_key(&id) {
            return Err("Punktwolke fehlt".into());
        }
        let t = self
            .timelines
            .get(&id)
            .ok_or("Keine Messhistorie für diesen Scan")?
            .lock()
            .unwrap()
            .clone();
        if t.cursor == 0 || t.cursor > t.frames.len() {
            return Err("Kein gültiger Messstand".into());
        }
        if let Some(s) = self.merged_sources.get(&id)
            && (s.len() != 1 || s[0].origin != id || !s[0].original)
        {
            return Err("Keine eindeutige Einzelquelle für diesen Messverlauf".into());
        }
        Ok(t)
    }
}

impl LiveScannerBackend {
    fn checked_log(&self, id: SceneNodeId, epoch: u64) -> Result<Timeline, String> {
        let t = self.replay_log(id, epoch)?;
        // A geometry-only capture must not recover unclassified tracking
        // markers from the timeline after a failed role commit.
        let cloud = &self.store.clouds[&id];
        if (cloud.markers.is_empty() && !t.frames[t.cursor - 1].markers.is_empty())
            || geometry(cloud) != t.geometry
            || self.store.volume_poses.contains_key(&id)
            || self.store.merged_sources.get(&id).is_some_and(|s| s[0].pose != Pose3::identity())
        {
            return Err(
                "Geometrie oder Marker verändert – zuerst Bearbeitung rückgängig machen".into(),
            );
        }
        Ok(t)
    }

    pub(super) fn prepare_resume(&self, id: SceneNodeId, epoch: u64) -> Result<Pending, String> {
        let mut t = self.checked_log(id, epoch)?;
        t.final_holes = None;
        let d = &self.state.device;
        if !matches!(d.live_resolution,ResolutionMode::Fixed{voxel_mm} if voxel_mm==t.voxel)
            || d.noise_filter != t.noise
            || d.scan_mode != ScanMode::BlueLaser7Line
            || d.tracking_mode != TrackingMode::Marker
        {
            return Err(format!(
                "Benötigt: 7 Linien, Marker, Fix {:.3} mm, Filter {:?}",
                t.voxel, t.noise
            ));
        }
        if self.store.clouds[&id].markers.len() < 4 {
            return Err("Mindestens vier gespeicherte Marker nötig".into());
        }
        let source = self
            .store
            .volumes
            .get(&id)
            .or_else(|| {
                self.store
                    .merged_sources
                    .get(&id)?
                    .first()
                    .map(|s| &s.volume)
            })
            .ok_or("TSDF fehlt")?;
        let v = source.lock().map_err(|_| "TSDF gesperrt")?;
        if v.voxel_size_mm != t.voxel || v.voxel_count() == 0 {
            return Err("Unpassendes TSDF".into());
        }
        if d.available_mb > 0 && v.chunk_bytes() as u64 / 1048576 + 512 > d.available_mb {
            return Err("Zu wenig freier Speicher für eine sichere Arbeitskopie".into());
        }
        let volume = Arc::new(Mutex::new(v.clone()));
        Ok(Pending {
            id,
            volume,
            initial: t.frames.len(),
            log: Arc::new(Mutex::new(t)),
            undo: self.store.capture_snapshot(&self.state, "Scan fortsetzen"),
        })
    }

    pub(super) fn resume_setup(&mut self, p: Pending) {
        self.clear_tracking_aids();
        self.marker_map.reset();
        self.marker_map_preloaded = true;
        self.resuming = true;
        self.gravity_locked = true;
        self.gravity_rot = Z_UP;
        self.world_origin_mm = Some([0.; 3]);
        self.scan_start_rot = Some(Pose3::identity().r);
        let cloud = &self.store.clouds[&p.id];
        self.marker_curvatures_cad.clear();
        (self.state.scan_marker_mode, self.state.marker_roles) = self.store.marker_roles(p.id, &cloud.markers);
        self.marker_map.set_growth_enabled(self.state.scan_marker_mode != MarkerMode::Reference);
        for (i, m) in cloud.markers.iter().enumerate() {
            use super::scan_markers::optical;
            self.marker_map.insert_frozen(optical(m.position_mm), optical(m.normal), m.diameter_mm.into());
            self.marker_map.set_reference(i, self.state.marker_roles[i] == MarkerRole::Reference);
            self.marker_curvatures_cad.push(m.curvature);
        }
        let binding = p.log.lock().unwrap().binding;
        let excluded: Vec<_> = self.store.exclusions(p.id, &binding).into_iter()
            .map(super::scan_markers::optical).collect();
        self.marker_map.exclude_positions(&excluded);
        self.state.markers = cloud.markers.clone();
        self.state.device.total_points = cloud.positions.len();
        self.active_scan_node = Some(p.id);
        self.state.active_node = Some(p.id);
        if let Some(n) = self.state.scene.iter_mut().find(|n| n.id == p.id) {
            n.visible = true;
        }
        self.pending_resume = Some(p);
    }

    // Publish the private working volume only after the fusion worker has actually
    // integrated a relocalized frame. An empty attempt never replaces the source.
    pub(super) fn publish_resume(&mut self) -> bool {
        let Some(p) = &self.pending_resume else {
            return true;
        };
        if p.log.lock().unwrap().frames.len() == p.initial {
            return false;
        }
        let p = self.pending_resume.take().unwrap();
        self.store.push_undo(p.undo, &mut self.state);
        self.store.merged_sources.remove(&p.id);
        self.store.volumes.insert(p.id, p.volume);
        self.store.timelines.insert(p.id, p.log);
        true
    }

    pub(super) fn finish_resume(&mut self) {
        // clear_stream_preview_state calls us just after publish_surface and
        // before clearing the registration map. Keep exactly its fill inputs.
        if let Some((id, _)) = &self.final_surface
            && self.active_scan_node == Some(*id)
            && let Some(log) = self.store.timelines.get(id)
            && let Ok(mut t) = log.lock()
        {
            t.final_holes = Some(self.current_marker_holes().into());
        }
        if self.pending_resume.is_some() {
            let _ = self.fusion.share_volume(); // FIFO barrier after the last admitted job
            if !self.publish_resume() {
                self.pending_resume = None;
                self.fusion.reset(self.fusion.voxel_size_mm());
                self.active_scan_node = None;
                push_log(
                    &mut self.state,
                    &mut self.events,
                    LogLevel::Info,
                    "Keine neue Messung integriert – Original unverändert",
                );
            }
        }
    }

    pub(super) fn balance_scan(
        &mut self, id: SceneNodeId, epoch: u64, cursor: usize, cap: u8,
    ) -> Result<(), String> {
        if self.session.is_some() || self.final_surface.is_some() || self.capture_finish.is_some() || self.recorder.is_some() {
            return Err("Scan zuerst beenden und Abschluss abwarten".into());
        }
        self.store.balance_cloud(&mut self.state, &mut self.events, id, epoch, cursor, cap)
    }
}

impl SceneStore {
    pub(crate) fn balance_cloud(
        &mut self, state: &mut AppStateSnapshot, events: &mut Vec<BackendEvent>,
        id: SceneNodeId, epoch: u64, cursor: usize, cap: u8,
    ) -> Result<(), String> {
        if self.clouds.get(&id).is_some_and(|c| c.selected.contains(&true)) {
            return Err("Auswahl aufheben – der Dichteausgleich benötigt die ganze Messzeitleiste".into());
        }
        let t = self.offline_log(state, id, epoch)?;
        if state.active_node != Some(id) || t.cursor != cursor
            || matches!(state.device.session_state, ScanSessionState::Scanning | ScanSessionState::Paused)
        {
            return Err("Auswahl oder Messstand geändert – Scan erneut wählen".into());
        }
        let index = state.scene.iter().position(|n| n.id == id && n.visible)
            .ok_or("Scan zuerst einblenden")?;
        let current = &self.clouds[&id];
        if current.positions.is_empty() {
            return Err("Keine verbleibenden Punkte für den Dichteausgleich".into());
        }
        let sources = self.shared_sources(id);
        let [source] = sources.as_slice() else {
            return Err("Fusionsquelle für den Messverlauf fehlt".into());
        };
        let pose = source.pose;
        let edited = geometry(current) != t.geometry || pose != Pose3::identity();
        let (mut volume, total, skipped) = t.balanced(cap)?;
        if skipped == 0 {
            return Err("Keine passenden Wiederholungen – keine Kopie erforderlich".into());
        }
        let (weight, obs, faces) = t.thresholds();
        let holes = &t.frames[cursor - 1].markers;
        if !holes.is_empty() { volume.fill_marker_holes(holes, weight); }
        let mesh = volume.extract_mesh_filtered(weight, obs, faces);
        if mesh.vertices.is_empty() || mesh.vertices.len() != mesh.quality.len() {
            return Err("Zu wenig Unterstützung nach dem Ausgleich – höheres Limit wählen".into());
        }
        let mut cloud = PointCloudBuffer {
            positions: mesh.vertices,
            normals: mesh.normals,
            colors_rgba: mesh.colors.into_iter().map(|[r,g,b]| [r,g,b,255]).collect(),
            quality: Some(mesh.quality),
            markers: current.markers.clone(),
            point_spacing_mm: t.voxel,
            revision: 1,
            ..Default::default()
        };
        if edited {
            let original = {
                let v = source.volume.lock().map_err(|_| "Fusionsquelle gesperrt")?;
                if v.voxel_size_mm != t.voxel {
                    return Err("Raster passt nicht zum Messverlauf".into());
                }
                let mut original = v.extract_mesh_filtered(weight, obs, faces);
                if original.vertices.is_empty() && t.noise == scan_api::NoiseFilter::Classic {
                    original = v.extract_mesh(1.);
                }
                original.vertices
            };
            transfer_edits(&mut cloud, original, &source.support, t.voxel)?;
        }
        if pose != Pose3::identity() {
            for p in &mut cloud.positions {
                *p = pose.transform_point(p.map(f64::from)).map(|v| v as f32);
            }
            for n in &mut cloud.normals {
                *n = pose.transform_normal(n.map(f64::from)).map(|v| v as f32);
            }
        }
        let cloud = Arc::new(cloud);
        // Publish only the finished reconstruction. Do not attach the unfiltered
        // timeline: seeking it would silently replace the balanced volume.
        let undo = self.capture_snapshot(state, "Messdichte ausgleichen");
        let mut node = state.scene[index].clone();
        let result = self.alloc_id();
        node.id = result;
        node.name = format!("{} · Dichte {cap} · Schritt {cursor}", node.name);
        self.inherit_marker_roles(id, result, &cloud.markers, false, None)?;
        state.scene[index].visible = false;
        state.scene.push(node);
        self.volumes.insert(result, Arc::new(Mutex::new(volume)));
        if pose != Pose3::identity() {
            self.volume_poses.insert(result, pose);
        }
        self.clouds.insert(result, cloud.clone());
        crate::ops::update_node_cloud_stats(state, result, &cloud);
        self.retain_original(state, result, false);
        state.active_node = Some(result);
        state.markers = cloud.markers.clone();
        state.device.detected_markers = cloud.markers.len();
        state.shading_mode = scan_api::ShadingMode::Solid;
        self.push_undo(undo, state);
        events.push(BackendEvent::NodeUpdated(id));
        events.push(BackendEvent::NodeCreated(result));
        push_log(state, events, LogLevel::Info,
            format!("Dichtekopie: {skipped} von {total} Messbeiträgen ausgelassen, {} Oberflächenpunkte. Original erhalten.", cloud.positions.len()));
        Ok(())
    }

}

impl LiveScannerBackend {
    pub(super) fn seek_scan(
        &mut self,
        id: SceneNodeId,
        epoch: u64,
        frame: usize,
    ) -> Result<(), String> {
        let mut t = self.checked_log(id, epoch)?;
        if frame == t.cursor {
            return Ok(());
        }
        let mut v = t.rebuild(frame)?;
        let markers = &t.frames[frame - 1].markers;
        let (weight, obs, faces) = t.thresholds();
        if !markers.is_empty() {
            v.fill_marker_holes(markers, weight);
        }
        let mut mesh = v.extract_mesh_filtered(weight, obs, faces);
        if mesh.vertices.is_empty() && t.noise == scan_api::NoiseFilter::Classic {
            mesh = v.extract_mesh(1.);
        }
        if mesh.vertices.is_empty() {
            return Err("Noch keine Oberfläche an dieser Stelle – späteren Punkt wählen".into());
        }
        let undo = self.store.capture_snapshot(&self.state, "Zeitleiste");
        let excluded = self.store.exclusions(id, &t.binding);
        // Bundle adjustment can move a reference slightly between frames.
        // Stay well below the 8 mm tracker merge radius.
        self.state.markers = markers_from(markers);
        self.state.markers.retain(|m| !excluded.iter().any(|p| {
            (0..3).map(|i| (f64::from(m.position_mm[i]) - p[i]).powi(2)).sum::<f64>() <= 4.
        }));
        self.state.device.detected_markers = self.state.markers.len();
        self.store.merged_sources.remove(&id);
        self.store.volumes.insert(id, Arc::new(Mutex::new(v)));
        t.cursor = frame;
        t.final_holes = None;
        self.store.timelines.insert(id, Arc::new(Mutex::new(t)));
        self.active_scan_node = Some(id);
        self.state.active_node = Some(id);
        self.clear_tracking_aids();
        self.marker_map.reset();
        self.marker_map_preloaded = false;
        self.fusion
            .reset(self.store.timelines[&id].lock().unwrap().voxel);
        self.store.push_undo(undo, &mut self.state);
        self.apply_surface(mesh);
        self.store.sync_marker_roles(&mut self.state);
        self.active_scan_node = None;
        self.state.voxel_preview = None;
        Ok(())
    }
}

/// Transfer the deletion mask in fusion coordinates. A nearest search on the
/// surviving points alone would bring back isolated deletions and narrow cuts.
/// Match against the complete pre-edit surface, never against display indices.
/// Return the pre-filter indices for parallel channels, or None if unchanged.
pub(crate) fn transfer_edits(
    copy: &mut PointCloudBuffer,
    original: Vec<[f32; 3]>,
    support: &[[f32; 3]],
    source_pitch_mm: f32,
) -> Result<Option<Vec<usize>>, String> {
    use scan_slam::tracker::SpatialPointGrid;

    // The mask lives on the source lattice. A finer replay must still reach
    // its original owners, including deleted owners which veto the match.
    // SpatialPointGrid checks only the adjacent buckets: scale both together.
    let pitch = f64::from(source_pitch_mm.max(copy.point_spacing_mm));
    let points: Vec<_> = original.into_iter().map(|p| p.map(f64::from)).collect();
    let grid = SpatialPointGrid::build(&points, pitch);
    let mut kept = vec![false; points.len()];
    // Rigid alignment and its inverse round through f32. No arbitrary snapping
    // to other surfaces when the retained volume does not match the scan.
    for &p in support {
        let (index, _) = grid.nearest_within(&points, p.map(f64::from), (0.02 * f64::from(source_pitch_mm)).powi(2))
            .ok_or("Bearbeitung passt nicht zur gespeicherten Scanoberfläche")?;
        kept[index] = true;
    }
    if kept.iter().all(|&k| k) && !kept.is_empty() {
        return Ok(None); // Only markers or pose changed.
    }
    let indices: Vec<_> = copy.positions.iter().enumerate().filter_map(|(i, &p)| {
        let (owner, _) = grid.nearest_within(&points, p.map(f64::from), pitch * pitch)?;
        kept[owner].then_some(i)
    }).collect();
    if indices.is_empty() {
        return Err("Nach Ausgleich und Zuschnitt bleibt keine Oberfläche übrig".into());
    }
    crate::ops::filter_cloud_by_indices(copy, &indices);
    Ok(Some(indices))
}

impl Pending {
    pub fn compatible(
        &self,
        id: &ScannerId,
        cal: &ScannerCalibration,
        trunc: f32,
    ) -> Result<(), String> {
        let t = self.log.lock().unwrap();
        if t.binding != binding(id, cal) || t.trunc != trunc {
            return Err("Scanner, Kalibrierung oder TSDF-Band weicht vom Original ab".into());
        }
        Ok(())
    }
}
