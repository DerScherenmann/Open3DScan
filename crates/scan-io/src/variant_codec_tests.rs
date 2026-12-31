use super::*;

pub(crate) fn parameters() -> Parameters {
    // Wire-zero fixtures deliberately differ from production defaults; real
    // GoalMesh report/settings equality is covered in backend integration.
    let mut recipe = Recipe::get(&mut &[0u8; 128][..]).unwrap();
    recipe.min_weight = 1.0;
    recipe.min_obs_frames = 1;
    recipe.decimate_keep_ratio = 1.0;
    let repair = Repair::get(&mut &[0u8; 128][..]).unwrap();
    Parameters {
        goals: Goals::get(&mut &[0u8; 32][..]).unwrap(),
        voxel_mm: 0.5,
        method: Choice(0),
        topology: Choice(1),
        requested: recipe.clone(),
        effective: recipe,
        requested_repair: repair,
        applied_repair: None,
        repair_attempts: vec![],
        safety_budget_mm: 0.25,
        deviation_policy: Choice(0),
    }
}
pub(crate) fn report() -> Report {
    let p = parameters();
    Report {
        requested_goals: p.goals,
        requested_recipe: Some(p.requested),
        effective_recipe: Some(p.effective),
        safety_attempts: vec![Attempt {
            stage: "repair".into(),
            attempt: 0,
            accepted: false,
            reason: "invalid candidate".into(),
            vertices: 3,
            faces: 1,
            max_edge_mm: Diagnostic::from_f32(f32::INFINITY),
            max_aspect: Diagnostic::from_f32(f32::from_bits(0x7fc01234)),
            invalid: 1,
            degenerate: 0,
            parameter: 2.0,
        }],
        deviation_observed_count: 2,
        deviation_unknown_count: 1,
        source_name: "synthetic β".into(),
        used_retained_volume: true,
        method: p.method,
        topology: p.topology,
        voxel_mm: p.voxel_mm,
        vertex_count: 3,
        triangle_count: 1,
        quad_count: 0,
        flat_count: 1,
        round_count: 1,
        edge_count: 1,
        artifact_count: 0,
        spikes_suppressed: 0,
        holes_filled: 0,
        edge_dihedral_deg: 35.0,
        deviation_mean_mm: 0.01,
        deviation_rms_mm: 0.02,
        deviation_p95_mm: 0.03,
        deviation_max_mm: 0.04,
        decimated_to_ratio: 1.0,
    }
}
pub(crate) fn rehash(mut b: Vec<u8>) -> Vec<u8> {
    b.truncate(b.len() - 32);
    let hash = Sha256::digest(&b);
    b.extend_from_slice(&hash);
    b
}
#[test]
fn complete_settings_and_report_roundtrip() {
    let p = parameters();
    assert_eq!(Parameters::decode(&p.encode()).unwrap(), p);
    let r = report();
    assert_eq!(Report::decode(&r.encode()).unwrap(), r);
    let mut r = report();
    r.safety_attempts[0].accepted = true;
    assert!(
        Report::decode(&r.encode()).is_err(),
        "invalid diagnostics cannot be accepted measurements"
    );
}
#[test]
fn applied_repair_must_be_an_actual_attempt() {
    let mut p = parameters();
    p.applied_repair = Some(p.requested_repair.clone());
    assert!(
        Parameters::decode(&p.encode()).is_err(),
        "fabricated applied repair without an attempt accepted"
    );
}

#[test]
fn every_recipe_repair_and_final_report_float_is_validated() {
    macro_rules! recipes { ($($f:ident),*) => { $(
        let mut p=parameters();p.requested.$f=f32::NAN;
        assert!(Parameters::decode(&p.encode()).is_err(),stringify!($f));
        let mut p=parameters();p.effective.$f=f32::INFINITY;
        assert!(Parameters::decode(&p.encode()).is_err(),stringify!($f));
    )* }; }
    recipes!(
        min_weight,
        smooth_lambda,
        round_strength,
        edge_angle_deg,
        sharpen_max_snap_mm,
        spike_sigma,
        spike_abs_mm,
        spike_max_pull_mm,
        artifact_residual,
        hole_fill_max_perimeter_mm,
        decimate_keep_ratio
    );
    macro_rules! repairs { ($($f:ident),*) => { $(
        let mut p=parameters();p.requested_repair.$f=f32::NAN;
        assert!(Parameters::decode(&p.encode()).is_err(),stringify!($f));
        let mut p=parameters();let mut attempt=p.requested_repair.clone();attempt.$f=f32::INFINITY;
        p.repair_attempts.push(attempt);
        assert!(Parameters::decode(&p.encode()).is_err(),stringify!($f));
    )* }; }
    repairs!(
        smooth_lambda,
        round_strength,
        edge_angle_deg,
        flat_tolerance_deg,
        cluster_tolerance_deg,
        artifact_residual,
        artifact_view_diversity,
        spike_sigma,
        spike_abs_mm,
        spike_max_pull_mm,
        sharpen_max_snap_mm,
        sharpen_snap_range_mm
    );
    macro_rules! reports { ($($f:ident),*) => { $(
        let mut r=report();r.$f=f32::NAN;
        assert!(Report::decode(&r.encode()).is_err(),stringify!($f));
    )* }; }
    reports!(
        voxel_mm,
        edge_dihedral_deg,
        deviation_mean_mm,
        deviation_rms_mm,
        deviation_p95_mm,
        deviation_max_mm,
        decimated_to_ratio
    );
}

#[test]
fn all_typed_scalar_slots_enums_flags_and_lengths_are_checked() {
    let p = parameters();
    let bytes = p.encode();
    for n in 0..bytes.len() {
        assert!(Parameters::decode(&bytes[..n]).is_err(), "truncation {n}");
    }
    let mut extra = bytes.clone();
    extra.insert(extra.len() - 32, 0);
    assert!(Parameters::decode(&rehash(extra)).is_err());
    let mut unsupported = bytes.clone();
    unsupported[10] = b'9';
    assert!(Parameters::decode(&rehash(unsupported)).is_err());
    // The requested recipe starts after eight goals, voxel and two enums. Its
    // f32 is interleaved with method/u16/u32 values, not a scalar prefix.
    let recipe_start = 11 + 32 + 4 + 2;
    let mut bad_float = bytes.clone();
    bad_float[recipe_start + 1..recipe_start + 5].copy_from_slice(&f32::NAN.to_le_bytes());
    assert!(Parameters::decode(&rehash(bad_float)).is_err());
    let mut bad_enum = p.clone();
    bad_enum.requested.method = Choice(9);
    assert!(Parameters::decode(&bad_enum.encode()).is_err());
    let mut bad_range = p.clone();
    bad_range.requested.decimate_keep_ratio = 1.1;
    assert!(Parameters::decode(&bad_range.encode()).is_err());
    let mut bad_goal = p.clone();
    bad_goal.goals.roundness = f32::INFINITY;
    assert!(Parameters::decode(&bad_goal.encode()).is_err());
    let mut bad_repair = p.clone();
    bad_repair.requested_repair.sharpen_snap_range_mm = f32::NAN;
    assert!(Parameters::decode(&bad_repair.encode()).is_err());
    let mut bad_count = p.clone();
    bad_count.repair_attempts = vec![p.requested_repair.clone(); 129];
    assert!(Parameters::decode(&bad_count.encode()).is_err());
    let mut bad_string = report();
    bad_string.source_name = "x".repeat(4097);
    assert!(Report::decode(&bad_string.encode()).is_err());
    let mut corrupt = report().encode();
    corrupt[20] ^= 1;
    assert!(Report::decode(&corrupt).is_err());
    let mut bad_final = report();
    bad_final.deviation_max_mm = f32::INFINITY;
    assert!(Report::decode(&bad_final.encode()).is_err());
    let mut bad_flag = Vec::new();
    bad_flag.extend_from_slice(&2u8.to_le_bytes());
    assert!(bool::get(&mut bad_flag.as_slice()).is_err());
    assert!(Option::<Recipe>::get(&mut &[2u8][..]).is_err());
}
