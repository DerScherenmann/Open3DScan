use super::{MetrologyPickParams, SceneNodeId};
use scan_api::{AppStateSnapshot, AxisConstraint, MetrologyCmd};

#[derive(Debug, Default)]
pub(crate) struct SurfacePick {
    pub source: Option<(u64, SceneNodeId, u64)>,
    pub seeds: Vec<[f32; 3]>,
    pub plane: bool,
    pub multi: bool,
    pub automatic: u8,
    pub axis: Option<AxisConstraint>,
}
impl SurfacePick {
    pub fn add(&mut self, epoch: u64, target: SceneNodeId, revision: u64, p: [f32; 3]) {
        let source = (epoch, target, revision);
        if self.source != Some(source) {
            self.seeds.clear();
            self.source = Some(source);
        }
        if self.seeds.len() < 32 && !self.seeds.contains(&p) {
            self.seeds.push(p);
        }
    }
    pub fn command(&self, s: &AppStateSnapshot, p: MetrologyPickParams) -> Option<MetrologyCmd> {
        let (project_epoch, target, revision) = self.source?;
        if project_epoch != s.project_epoch
            || s.active_node != Some(target)
            || s.active_job.is_some()
            || self.seeds.is_empty()
            || !s.scene.iter().any(|n| n.id == target && n.visible)
        {
            return None;
        }
        Some(MetrologyCmd::FitSurface {
            target,
            project_epoch,
            revision,
            seeds: self.seeds.clone(),
            automatic: self.automatic,
            plane: self.plane,
            constraint: self.axis,
            sigma_factor: p.sigma_factor,
            held_radius_mm: p.held_radius_mm,
            window_inset_mm: p.window_inset_mm,
        })
    }
}

pub(crate) fn axis_name(s: &AppStateSnapshot, axis: Option<AxisConstraint>, de: bool) -> String {
    let tr = |a, b| if de { a } else { b };
    match axis {
        None => tr("Frei", "Free").into(),
        Some(AxisConstraint::WorldAxis(k)) => format!(
            "{} {}",
            tr("Parallel zu", "Parallel to"),
            ["X", "Y", "Z"].get(k as usize).unwrap_or(&"?")
        ),
        Some(AxisConstraint::PerpendicularToDatum(id)) => format!(
            "{} {}",
            tr("Senkrecht zu", "Normal to"),
            s.datums
                .iter()
                .find(|d| d.id == id)
                .map_or("?", |d| d.name.as_str())
        ),
        Some(AxisConstraint::ParallelToMeasurement { report_index }) => format!(
            "{} {}",
            tr("Parallel zu Zylinder", "Parallel to cylinder"),
            report_index + 1
        ),
    }
}
