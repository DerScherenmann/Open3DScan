//! Independent reconstruction steps and their dependency model (handover T9).
//!
//! Each pipeline stage reads from the derived-data persistence (T6) and writes
//! new iteration artifacts (T7). When a parameter of one step changes, only the
//! affected downstream steps are invalidated — recomputation is explicit, there
//! is never a silent fallback. The graph below is the single source of truth
//! for "what must rerun when X changed".

/// One processing step of the iterative reconstruction pipeline.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum StepKind {
    /// (1) Laser line extraction: sub-pixel stripe positions from IR frames.
    LaserLineExtraction,
    /// (2) Triangulation: 3D points + σ from stripe + calibration.
    Triangulation,
    /// (3) Calibration update: refined intrinsics/extrinsics residuals.
    CalibrationUpdate,
    /// (4) Tracking / pose graph: optimized per-frame poses.
    Tracking,
    /// (5) TSDF re-fusion: volume from points, σ, and poses.
    TsdfFusion,
    /// (6) Meshing: surface extraction + goal-directed repair.
    Meshing,
    /// (7) Geometric comparison between iterations (deviation statistics).
    GeometricComparison,
}

impl StepKind {
    pub const ALL: [Self; 7] = [
        Self::LaserLineExtraction,
        Self::Triangulation,
        Self::CalibrationUpdate,
        Self::Tracking,
        Self::TsdfFusion,
        Self::Meshing,
        Self::GeometricComparison,
    ];

    /// Direct predecessors: the steps whose output this step consumes.
    pub fn depends_on(self) -> &'static [Self] {
        match self {
            Self::LaserLineExtraction => &[],
            Self::Triangulation => &[Self::LaserLineExtraction, Self::CalibrationUpdate],
            Self::CalibrationUpdate => &[Self::LaserLineExtraction],
            Self::Tracking => &[Self::Triangulation],
            Self::TsdfFusion => &[Self::Triangulation, Self::Tracking],
            Self::Meshing => &[Self::TsdfFusion],
            Self::GeometricComparison => &[Self::Meshing],
        }
    }

    pub fn step_number(self) -> usize {
        match self {
            Self::LaserLineExtraction => 1,
            Self::Triangulation => 2,
            Self::CalibrationUpdate => 3,
            Self::Tracking => 4,
            Self::TsdfFusion => 5,
            Self::Meshing => 6,
            Self::GeometricComparison => 7,
        }
    }
}

/// Bookkeeping entry for one computed step of one reconstruction iteration.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StepStatus {
    pub step: StepKind,
    /// Parameters digest the step ran with; any change invalidates the step
    /// itself and everything downstream.
    pub params_hash: u64,
    /// True when the step must rerun before its artifacts may be consumed.
    pub dirty: bool,
}

/// Mark every step whose parameters changed AND all transitive downstream
/// steps dirty. Returns how many entries changed state.
///
/// This is the explicit invalidation rule from the handover: no silent
/// recomputation, no silent reuse — a consumer either finds a clean upstream
/// chain or a dirty flag it must honor.
pub fn invalidate_after(changed: StepKind, new_hash: u64, steps: &mut [StepStatus]) -> usize {
    // Downstream closure: everything that (transitively) depends on `changed`.
    let mut dirty_steps = vec![changed];
    loop {
        let mut grew = false;
        for candidate in StepKind::ALL {
            if dirty_steps.contains(&candidate) {
                continue;
            }
            if candidate
                .depends_on()
                .iter()
                .any(|dep| dirty_steps.contains(dep))
            {
                dirty_steps.push(candidate);
                grew = true;
            }
        }
        if !grew {
            break;
        }
    }
    let mut touched = 0usize;
    for entry in steps.iter_mut() {
        let mark = if entry.step == changed {
            entry.params_hash != new_hash
        } else {
            dirty_steps.contains(&entry.step)
        };
        let is_downstream = dirty_steps.contains(&entry.step);
        if is_downstream && !entry.dirty {
            entry.dirty = true;
            touched += 1;
        }
        if entry.step == changed && entry.params_hash != new_hash {
            entry.params_hash = new_hash;
        }
        let _ = mark;
    }
    touched
}

/// True when every step required by `consumer` is clean (not dirty) and the
/// consumer's own parameters match. Callers must refuse to consume artifacts
/// whose chain is not clean.
pub fn chain_is_clean(consumer: StepKind, steps: &[StepStatus]) -> bool {
    fn upstream_clean(step: StepKind, steps: &[StepStatus], seen: &mut Vec<StepKind>) -> bool {
        if seen.contains(&step) {
            return true; // DAG: already verified
        }
        seen.push(step);
        for dep in step.depends_on() {
            match steps.iter().find(|s| s.step == *dep) {
                Some(s) if s.dirty => return false,
                Some(_) => {
                    if !upstream_clean(*dep, steps, seen) {
                        return false;
                    }
                }
                // A missing upstream entry is not clean — it never ran.
                None => return false,
            }
        }
        true
    }
    steps
        .iter()
        .find(|s| s.step == consumer)
        .is_some_and(|s| !s.dirty)
        && upstream_clean(consumer, steps, &mut Vec::new())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn all_clean() -> Vec<StepStatus> {
        StepKind::ALL
            .iter()
            .map(|&step| StepStatus {
                step,
                params_hash: 1,
                dirty: false,
            })
            .collect()
    }

    #[test]
    fn t9_meshing_change_invalidates_only_comparison() {
        let mut steps = all_clean();
        let touched = invalidate_after(StepKind::Meshing, 42, &mut steps);
        // The changed step itself (its parameters changed, artifacts are stale)
        // plus its single downstream consumer.
        assert_eq!(touched, 2);
        assert!(steps.iter().find(|s| s.step == StepKind::Meshing).unwrap().dirty);
        assert!(steps.iter().find(|s| s.step == StepKind::GeometricComparison).unwrap().dirty);
        assert!(!steps.iter().find(|s| s.step == StepKind::TsdfFusion).unwrap().dirty);
        assert!(!chain_is_clean(StepKind::GeometricComparison, &steps));
        assert!(!chain_is_clean(StepKind::Meshing, &steps));
    }

    #[test]
    fn t9_calibration_change_invalidates_everything_downstream() {
        let mut steps = all_clean();
        let touched = invalidate_after(StepKind::CalibrationUpdate, 7, &mut steps);
        // CalibrationUpdate itself + Triangulation, Tracking, TsdfFusion,
        // Meshing, GeometricComparison.
        assert_eq!(touched, 6);
        assert!(!steps.iter().find(|s| s.step == StepKind::LaserLineExtraction).unwrap().dirty);
        assert!(!chain_is_clean(StepKind::Meshing, &steps));
    }

    #[test]
    fn t9_extraction_change_uses_laser_only_upstream() {
        let mut steps = all_clean();
        invalidate_after(StepKind::LaserLineExtraction, 9, &mut steps);
        // Extraction is the DAG root: itself plus every other step is downstream.
        assert_eq!(steps.iter().filter(|s| s.dirty).count(), 7);
    }

    #[test]
    fn t9_missing_upstream_entry_is_not_clean() {
        let steps = all_clean()
            .into_iter()
            .filter(|s| s.step != StepKind::Tracking)
            .collect::<Vec<_>>();
        assert!(!chain_is_clean(StepKind::TsdfFusion, &steps));
    }

    #[test]
    fn t9_dependency_graph_is_acyclic() {
        // Reachability from any node must never include the node itself.
        for step in StepKind::ALL {
            let mut seen = Vec::new();
            let mut stack: Vec<StepKind> = step.depends_on().to_vec();
            while let Some(s) = stack.pop() {
                if s == step {
                    panic!("dependency cycle through {step:?}");
                }
                if seen.contains(&s) {
                    continue;
                }
                seen.push(s);
                stack.extend_from_slice(s.depends_on());
            }
        }
    }
}
