use scan_api::{AppStateSnapshot, PointCloudBuffer, ScanStep, SceneNodeId};
use std::sync::Arc;

#[derive(Default)]
pub(super) struct Preview {
    frame: usize,
    source: Arc<Vec<ScanStep>>,
    cloud: Arc<PointCloudBuffer>,
}

impl Preview {
    pub fn display(
        &mut self,
        snap: &mut AppStateSnapshot,
        draft: Option<(u64, SceneNodeId, usize, usize)>,
    ) {
        let Some((epoch, node, base, frame)) = draft else {
            return;
        };
        if epoch != snap.project_epoch || snap.active_node != Some(node) || frame == base {
            return;
        }
        let Some(t) = snap
            .timelines
            .iter()
            .find(|t| t.node == node && t.cursor == base && frame > 0 && frame <= t.steps.len())
        else {
            return;
        };
        if frame != self.frame || !Arc::ptr_eq(&self.source, &t.steps) {
            let mut cursor = frame;
            let mut cloud = PointCloudBuffer {
                revision: self.cloud.revision.wrapping_add(1).max(1 << 63),
                point_spacing_mm: t.voxel_mm.max(0.35),
                ..Default::default()
            };
            while cursor > 0 {
                let step = &t.steps[cursor - 1];
                cloud.positions.extend_from_slice(&step.sample);
                let color = if cursor == frame {
                    [255, 164, 50, 255]
                } else {
                    [137, 193, 220, 255]
                };
                cloud.colors_rgba.resize(cloud.positions.len(), color);
                cursor = step.parent;
            }
            self.frame = frame;
            self.cloud = Arc::new(cloud);
            self.source = t.steps.clone();
        }
        snap.timeline_preview = Some((node, self.cloud.clone()));
    }
}

#[test]
fn scrub_follows_selected_branch_without_modifying_measurements() {
    let id = SceneNodeId(5);
    let mut snap = AppStateSnapshot {
        active_node: Some(id),
        ..Default::default()
    };
    let steps = Arc::new(vec![
        ScanStep {
            parent: 0,
            timestamp_us: 0,
            laser: None,
            sample: vec![[1.; 3]],
        },
        ScanStep {
            parent: 1,
            timestamp_us: 1,
            laser: None,
            sample: vec![[2.; 3]],
        },
        ScanStep {
            parent: 1,
            timestamp_us: 2,
            laser: None,
            sample: vec![[3.; 3]],
        },
    ]);
    snap.timelines.push(scan_api::ScanTimeline {
        node: id,
        cursor: 2,
        frames: 3,
        voxel_mm: 0.1,
        noise: Default::default(),
        steps: steps.clone(),
    });
    let mut preview = Preview::default();
    preview.display(&mut snap, Some((0, id, 2, 3)));
    assert_eq!(
        snap.timeline_preview.unwrap().1.positions,
        vec![[3.; 3], [1.; 3]]
    );
    assert_eq!(steps[1].sample, vec![[2.; 3]]);
}
