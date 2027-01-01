use crate::worker::job_checkpoint;
use scan_api::{MeshRecipe, MeshSafetyAttempt};
use scan_geom::{RepairMesh, RepairParams, RepairReport};

#[test]
fn simplification_protects_supported_measurements() {
    let mut original = RepairMesh {
        positions: vec![[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]],
        tri_faces: vec![[0, 1, 2]],
        ..Default::default()
    };
    let mut candidate = original.clone();
    for p in &mut candidate.positions {
        p[2] = 0.08;
    }
    assert!(check_support(&original, &candidate, 0.1).is_ok());
    original.quality = vec![
        scan_geom::VertexQuality {
            quality: 0.9,
            ..Default::default()
        };
        3
    ];
    assert!(check_support(&original, &candidate, 0.1).is_err());
}

#[test]
fn support_guard_propagates_cancel_instead_of_retrying() {
    let mut m = RepairMesh::default();
    m.positions = vec![[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]];
    m.tri_faces = vec![[0, 1, 2]];
    m.quality = vec![Default::default(); 3];
    let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(true));
    let result = crate::worker::with_job_token(Some(stop), || check_support(&m, &m, 0.1));
    assert_eq!(result, Err("Berechnung abgebrochen".into()));
}

// Extra reverse-distance guard, never a relaxation of the global safety budget.
fn check_support(original: &RepairMesh, candidate: &RepairMesh, budget: f32) -> Result<(), String> {
    if original.quality.is_empty() {
        return Ok(());
    }
    let surface = scan_geom::safety::SurfaceReference::try_new(candidate, &job_checkpoint)?;
    for (i, (&p, q)) in original.positions.iter().zip(&original.quality).enumerate() {
        if i % 1024 == 0 {
            job_checkpoint()?;
        }
        if q.quality > 0. && surface.distance(p) > budget * (1. - 0.5 * q.quality.clamp(0., 1.)) {
            return Err("simplification moved supported geometry beyond local budget".into());
        }
    }
    Ok(())
}

pub(super) struct SafeOutcome {
    pub repair: RepairReport,
    pub holes: usize,
    pub ratio: f32,
    pub effective: MeshRecipe,
    pub attempts: Vec<MeshSafetyAttempt>,
    pub applied_repair: Option<RepairParams>,
    pub repair_attempts: Vec<RepairParams>,
}
pub(super) fn record(
    attempts: &mut Vec<MeshSafetyAttempt>,
    stage: &str,
    attempt: usize,
    m: &RepairMesh,
    parameter: f32,
    result: Result<(), String>,
) -> bool {
    let metrics = scan_geom::safety::geometry_metrics(m);
    let accepted = result.is_ok();
    attempts.push(MeshSafetyAttempt {
        stage: stage.into(),
        attempt,
        accepted,
        reason: result
            .err()
            .unwrap_or_else(|| "measured checks passed".into()),
        vertices: metrics.vertices,
        faces: metrics.faces,
        max_edge_mm: metrics.max_edge_mm,
        max_aspect: metrics.max_aspect,
        invalid: metrics.invalid,
        degenerate: metrics.degenerate,
        parameter,
    });
    accepted
}

/// Each retry starts from the immutable stage input. Exhaustion restores it;
/// unsafe candidates are never published, and no faces are silently removed.
pub(super) fn run(
    m: &mut RepairMesh,
    recipe: MeshRecipe,
    params: RepairParams,
    budget: f32,
    small_gaps: bool,
    rounding: f32,
    finish: impl FnOnce(&RepairMesh, &mut RepairMesh) -> Result<(), String>,
) -> Result<SafeOutcome, String> {
    job_checkpoint()?;
    let metrics = scan_geom::safety::geometry_metrics(m);
    if metrics.invalid > 0 || metrics.degenerate > 0 || m.face_count() == 0 {
        return Err(format!(
            "Unsafe extraction: invalid={}, degenerate={}, faces={}",
            metrics.invalid, metrics.degenerate, metrics.faces
        ));
    }
    let original = m.clone();
    let mut out = SafeOutcome {
        repair: RepairReport::default(),
        holes: 0,
        ratio: 1.0,
        effective: recipe,
        attempts: Vec::new(),
        applied_repair: None,
        repair_attempts: Vec::new(),
    };
    record(
        &mut out.attempts,
        "extraction",
        0,
        m,
        recipe.min_weight,
        Ok(()),
    );
    let mut p = params;
    for attempt in 0..=4 {
        job_checkpoint()?;
        let mut candidate = original.clone();
        out.repair_attempts.push(p);
        job_checkpoint()?;
        let report = scan_geom::goal_repair(&mut candidate, &p);
        job_checkpoint()?;
        if attempt < 4 && rounding > 0. {
            scan_geom::solid::round_creases(&mut candidate, rounding / (1 << attempt) as f32, budget * 0.8);
        }
        let result =
            scan_geom::safety::validate_stage_with_checkpoint(&original, &original, &candidate, budget, false, job_checkpoint)
                .map(|_| ());
        job_checkpoint()?;
        if record(
            &mut out.attempts,
            "repair",
            attempt,
            &candidate,
            p.smooth_iterations_flat as f32,
            result,
        ) {
            *m = candidate;
            out.repair = report;
            out.applied_repair = Some(p);
            break;
        }
        p.smooth_iterations_flat /= 2;
        p.smooth_iterations_round /= 2;
        p.artifact_extra_iterations /= 2;
        p.sharpen_iterations /= 2;
        p.spike_max_pull_mm *= 0.5;
        p.sharpen_max_snap_mm *= 0.5;
        if attempt == 3 {
            p.spike_max_pull_mm = 0.0;
            p.smooth_iterations_flat = 0;
            p.smooth_iterations_round = 0;
            p.artifact_extra_iterations = 0;
            p.sharpen_iterations = 0;
        }
    }
    // On exhaustion there is no applied repair: geometry is the extraction input.
    let p = out.applied_repair.unwrap_or(RepairParams {
        smooth_iterations_flat: 0,
        smooth_iterations_round: 0,
        artifact_extra_iterations: 0,
        sharpen_iterations: 0,
        spike_max_pull_mm: 0.0,
        sharpen_max_snap_mm: 0.0,
        ..params
    });
    out.effective.smooth_iterations_flat = p.smooth_iterations_flat;
    out.effective.smooth_iterations_round = p.smooth_iterations_round;
    out.effective.sharpen_iterations = p.sharpen_iterations;
    out.effective.spike_max_pull_mm = p.spike_max_pull_mm;
    out.effective.sharpen_max_snap_mm = p.sharpen_max_snap_mm;
    let before = m.clone();
    let mut perimeter = recipe.hole_fill_max_perimeter_mm;
    out.effective.hole_fill_max_perimeter_mm = 0.0;
    let fill_requested = perimeter > if small_gaps { 0.0 } else { 2.0 };
    if fill_requested {
        for attempt in 0..4 {
            job_checkpoint()?;
            let mut candidate = before.clone();
            let fill = super::holes::checked_fill(
                &mut candidate.positions,
                &mut candidate.tri_faces,
                &candidate.quad_faces,
                perimeter,
                false,
            );
            job_checkpoint()?;
            let added = match fill {
                Ok(n) => n,
                Err(reason) => {
                    record(&mut out.attempts, "fill (inferred)", attempt, &candidate, perimeter, Err(reason.into()));
                    // Lower limits can only remove already rejected candidates.
                    break;
                }
            };
            let result = if added == 0 { Ok(()) } else {
                scan_geom::safety::validate_stage_with_checkpoint(&original, &before, &candidate, budget, true, job_checkpoint).map(|_| ())
            };
            job_checkpoint()?;
            if record(
                &mut out.attempts,
                "fill (inferred)",
                attempt,
                &candidate,
                perimeter,
                result,
            ) {
                *m = candidate;
                out.holes = added;
                out.effective.hole_fill_max_perimeter_mm = perimeter;
                break;
            }
            perimeter *= 0.5;
        }
    }
    let before = m.clone();
    let count = before.tri_faces.len();
    if fill_requested && out.effective.hole_fill_max_perimeter_mm == 0.0 {
        record(&mut out.attempts, "fill rollback", 4, m, 0.0, Ok(()));
        out.attempts.last_mut().unwrap().reason =
            "all fill candidates rejected; retained complete stage input".into();
    }
    let mut reference = original.clone();
    // Keep repair displacement anchored to extraction, not a moving baseline.
    // Explicitly inferred patches are the only extension of that reference.
    reference
        .positions
        .extend_from_slice(&before.positions[original.positions.len()..]);
    reference
        .tri_faces
        .extend_from_slice(&before.tri_faces[original.tri_faces.len()..]);
    let mut ratio = recipe.decimate_keep_ratio;
    out.effective.decimate_keep_ratio = 1.0;
    if ratio < 0.999 && m.quad_faces.is_empty() {
        for attempt in 0..4 {
            job_checkpoint()?;
            let (positions, tri_faces) =
                scan_geom::decimate_qem(&before.positions, &before.tri_faces, ratio);
            let candidate = RepairMesh {
                positions,
                tri_faces,
                ..Default::default()
            };
            let result =
                scan_geom::safety::validate_stage_with_checkpoint(&reference, &before, &candidate, budget, false, job_checkpoint)
                    .and_then(|_| check_support(&original, &candidate, budget));
            job_checkpoint()?;
            if record(
                &mut out.attempts,
                "simplify",
                attempt,
                &candidate,
                ratio,
                result,
            ) {
                out.ratio = candidate.tri_faces.len() as f32 / count.max(1) as f32;
                *m = candidate;
                out.effective.decimate_keep_ratio = ratio;
                break;
            }
            ratio = (1.0 + ratio) * 0.5;
        }
    }
    if recipe.decimate_keep_ratio < 0.999
        && out.effective.decimate_keep_ratio == 1.0
        && m.quad_faces.is_empty()
    {
        record(&mut out.attempts, "simplify rollback", 4, m, 1.0, Ok(()));
        out.attempts.last_mut().unwrap().reason =
            "all simplification candidates rejected; retained complete stage input".into();
    }
    job_checkpoint()?;
    finish(&reference, m)?;
    job_checkpoint()?;
    Ok(out)
}
