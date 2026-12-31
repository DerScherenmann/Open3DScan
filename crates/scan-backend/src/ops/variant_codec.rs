//! Explicit conversions at the API/geometry/storage boundary.
use scan_api::{
    MeshGoals, MeshOutputTopology, MeshQualityReport, MeshRecipe, MeshSafetyAttempt,
    ReconstructionMethod,
};
use scan_io::variant_codec as dto;
fn method(v: ReconstructionMethod) -> dto::Choice {
    dto::Choice(match v {
        ReconstructionMethod::SurfaceNets => 0,
        ReconstructionMethod::DualContouring => 1,
    })
}
fn method_api(v: dto::Choice) -> ReconstructionMethod {
    match v.0 {
        0 => ReconstructionMethod::SurfaceNets,
        1 => ReconstructionMethod::DualContouring,
        _ => unreachable!("decoded enum"),
    }
}
fn topology(v: MeshOutputTopology) -> dto::Choice {
    dto::Choice(match v {
        MeshOutputTopology::Triangles => 0,
        MeshOutputTopology::Quads => 1,
    })
}
fn topology_api(v: dto::Choice) -> MeshOutputTopology {
    match v.0 {
        0 => MeshOutputTopology::Triangles,
        1 => MeshOutputTopology::Quads,
        _ => unreachable!("decoded enum"),
    }
}
macro_rules! goals_conversion { ($($f:ident),*) => {
 pub(crate) fn goals(v:&MeshGoals)->dto::Goals {dto::Goals{$($f:v.$f),*}}
 fn goals_api(v:&dto::Goals)->MeshGoals {MeshGoals{$($f:v.$f),*}}
}; }
goals_conversion!(
    edge_sharpness,
    surface_smoothness,
    burr_suppression,
    detail_preservation,
    dimensional_accuracy,
    roundness,
    contour_closing,
    simplification
);
macro_rules! recipe_conversion { ($($f:ident),*) => {
 pub(crate) fn recipe(v:&MeshRecipe)->dto::Recipe {dto::Recipe{method:method(v.method),$($f:v.$f),*}}
 fn recipe_api(v:&dto::Recipe)->MeshRecipe {MeshRecipe{method:method_api(v.method),$($f:v.$f),*}}
}; }
recipe_conversion!(
    min_weight,
    min_obs_frames,
    smooth_iterations_flat,
    smooth_iterations_round,
    smooth_lambda,
    round_strength,
    edge_angle_deg,
    sharpen_iterations,
    sharpen_max_snap_mm,
    spike_sigma,
    spike_abs_mm,
    spike_max_pull_mm,
    artifact_residual,
    hole_fill_max_perimeter_mm,
    decimate_keep_ratio
);
macro_rules! repair_conversion { ($($f:ident),*) => {
 pub(crate) fn repair(v:&scan_geom::RepairParams)->dto::Repair {dto::Repair{$($f:v.$f),*}}
 fn repair_api(v:&dto::Repair)->scan_api::ArchivedRepairParams {scan_api::ArchivedRepairParams{$($f:v.$f),*}}
}; }
repair_conversion!(
    smooth_iterations_flat,
    smooth_iterations_round,
    smooth_lambda,
    round_strength,
    artifact_extra_iterations,
    edge_angle_deg,
    flat_tolerance_deg,
    cluster_tolerance_deg,
    artifact_residual,
    artifact_view_diversity,
    spike_sigma,
    spike_abs_mm,
    spike_max_pull_mm,
    sharpen_iterations,
    sharpen_max_snap_mm,
    sharpen_snap_range_mm
);
fn attempt(v: &MeshSafetyAttempt) -> dto::Attempt {
    dto::Attempt {
        stage: v.stage.clone(),
        attempt: v.attempt as u64,
        accepted: v.accepted,
        reason: v.reason.clone(),
        vertices: v.vertices as u64,
        faces: v.faces as u64,
        max_edge_mm: dto::Diagnostic::from_f32(v.max_edge_mm),
        max_aspect: dto::Diagnostic::from_f32(v.max_aspect),
        invalid: v.invalid as u64,
        degenerate: v.degenerate as u64,
        parameter: v.parameter,
    }
}
fn count(v: u64) -> Result<usize, String> {
    usize::try_from(v).map_err(|_| "Archived report count exceeds platform capacity".into())
}
fn attempt_api(v: &dto::Attempt) -> Result<MeshSafetyAttempt, String> {
    Ok(MeshSafetyAttempt {
        stage: v.stage.clone(),
        attempt: count(v.attempt)?,
        accepted: v.accepted,
        reason: v.reason.clone(),
        vertices: count(v.vertices)?,
        faces: count(v.faces)?,
        max_edge_mm: v.max_edge_mm.value(),
        max_aspect: v.max_aspect.value(),
        invalid: count(v.invalid)?,
        degenerate: count(v.degenerate)?,
        parameter: v.parameter,
    })
}
macro_rules! report_conversion { (floats: $($f:ident),*; counts: $($c:ident),*) => {
 pub(crate) fn report(v:&MeshQualityReport)->dto::Report {dto::Report{
 requested_goals:goals(&v.requested_goals),requested_recipe:v.requested_recipe.as_ref().map(recipe),effective_recipe:v.effective_recipe.as_ref().map(recipe),safety_attempts:v.safety_attempts.iter().map(attempt).collect(),source_name:v.source_name.clone(),used_retained_volume:v.used_retained_volume,method:method(v.method),topology:topology(v.topology),$($f:v.$f,)*$($c:v.$c as u64,)*}}
 pub(crate) fn report_api(v:&dto::Report)->Result<MeshQualityReport,String> {Ok(MeshQualityReport{
 requested_goals:goals_api(&v.requested_goals),requested_recipe:v.requested_recipe.as_ref().map(recipe_api),effective_recipe:v.effective_recipe.as_ref().map(recipe_api),safety_attempts:v.safety_attempts.iter().map(attempt_api).collect::<Result<_,_>>()?,source_name:v.source_name.clone(),used_retained_volume:v.used_retained_volume,method:method_api(v.method),topology:topology_api(v.topology),$($f:v.$f,)*$($c:count(v.$c)?,)*})}
}; }
report_conversion!(floats: voxel_mm,edge_dihedral_deg,deviation_mean_mm,deviation_rms_mm,deviation_p95_mm,deviation_max_mm,decimated_to_ratio; counts: deviation_observed_count,deviation_unknown_count,vertex_count,triangle_count,quad_count,flat_count,round_count,edge_count,artifact_count,spikes_suppressed,holes_filled);
pub(crate) fn parameters(
    report: &MeshQualityReport,
    requested: &scan_geom::RepairParams,
    applied: Option<&scan_geom::RepairParams>,
    attempts: &[scan_geom::RepairParams],
    budget: f32,
) -> dto::Parameters {
    dto::Parameters {
        goals: goals(&report.requested_goals),
        voxel_mm: report.voxel_mm,
        method: method(report.method),
        topology: topology(report.topology),
        requested: recipe(&report.requested_recipe.expect("GoalMesh requested recipe")),
        effective: recipe(&report.effective_recipe.expect("GoalMesh effective recipe")),
        requested_repair: repair(requested),
        applied_repair: applied.map(repair),
        repair_attempts: attempts.iter().map(repair).collect(),
        safety_budget_mm: budget,
        deviation_policy: dto::Choice(0),
    }
}

/// Decode only small typed settings/provenance, never the frozen source payload.
pub(crate) fn selected_detail(record: &scan_io::project::ProjectIteration) -> Result<Option<scan_api::ArchivedVariantDetail>, String> {
    let Some(detail) = &record.detail else { return Ok(None); };
    let p = dto::Parameters::decode(&detail.parameters).map_err(|e| e.to_string())?;
    let deviation_policy = match p.deviation_policy.0 {
        0 => scan_api::ArchivedDeviationPolicy::ApproximateMissingCornerFillCropIgnored,
        _ => return Err("Unsupported archived deviation policy".into()),
    };
    Ok(Some(scan_api::ArchivedVariantDetail {
        detail_version: detail.version, result_node: scan_api::SceneNodeId(detail.result_node_id),
        iteration_id: record.id, source_node: scan_api::SceneNodeId(detail.source_node_id),
        source_revision: detail.source_revision, created_monotonic_us: record.created_us,
        algorithm: record.algorithm.clone(), algorithm_version: detail.algorithm_version.clone(),
        calibration_ref: record.calibration_ref.clone(), source_raw: record.source_raw.clone(),
        input_sha256: detail.input_sha256, parameter_sha256: detail.parameter_sha256, result_sha256: detail.result_sha256,
        settings: scan_api::ArchivedVariantSettings {
            goals: goals_api(&p.goals), voxel_mm: p.voxel_mm, method: method_api(p.method), topology: topology_api(p.topology),
            requested: recipe_api(&p.requested), effective: recipe_api(&p.effective), requested_repair: repair_api(&p.requested_repair),
            applied_repair: p.applied_repair.as_ref().map(repair_api), repair_attempts: p.repair_attempts.iter().map(repair_api).collect(),
            safety_budget_mm: p.safety_budget_mm, deviation_policy,
        },
    }))
}
