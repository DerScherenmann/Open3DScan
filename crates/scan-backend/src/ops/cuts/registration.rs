use super::*;
use scan_api::{AlignMethod, RegistrationFit};

/// Propagate changed inputs along active registration edges once per cloud.
/// A disabled fit still needs a warning if re-enabled, but does not move its output.
pub(in crate::ops) fn invalidate(
    store: &SceneStore,
    state: &mut AppStateSnapshot,
    before: &SceneSnapshot,
) {
    use std::collections::{HashMap, HashSet};
    let mut edges = HashMap::<_, Vec<_>>::new();
    for (i, h) in state.cuts.iter().enumerate() {
        for (j, step) in h.steps.iter().enumerate() {
            if let Some(fit) = &step.registration {
                edges.entry(fit.reference).or_default().push((i, j));
            }
        }
    }
    let mut pending = Vec::new();
    for &id in edges.keys() {
        let changed = match (before.clouds.get(&id), store.clouds.get(&id)) {
            (Some(old), Some(new)) => !Arc::ptr_eq(old, new) && old.positions != new.positions,
            (Some(_), None) => true,
            _ => false,
        };
        if changed {
            pending.push(id);
        }
    }
    let mut seen = HashSet::new();
    while let Some(id) = pending.pop() {
        if !seen.insert(id) {
            continue;
        }
        if let Some(dependents) = edges.get(&id) {
            for &(i, j) in dependents {
                let h = &mut state.cuts[i];
                let step = &mut h.steps[j];
                if let Some(fit) = &mut step.registration {
                    Arc::make_mut(fit).needs_review = true;
                }
                if step.enabled {
                    pending.push(h.target);
                }
            }
        }
    }
}

pub(in crate::ops) fn checked_fit(
    reference: SceneNodeId,
    method: AlignMethod,
    pose: Pose3,
) -> Result<RegistrationFit, String> {
    let fit = RegistrationFit {
        needs_review: false,
        reference,
        method,
        rotation: pose.r,
        translation_mm: pose.t,
    };
    valid_fit(&fit)
        .then_some(fit)
        .ok_or_else(|| "Invalid registration pose".into())
}

pub(in crate::ops) fn apply(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    events: &mut Vec<BackendEvent>,
    target: SceneNodeId,
    fit: RegistrationFit,
) -> Result<(), String> {
    let pose = Pose3 {
        r: fit.rotation,
        t: fit.translation_mm,
    };
    let action = Action::Transform {
        rot_deg: [0.; 3],
        translate_mm: [0.; 3],
    };
    let history = prepare(
        store,
        state,
        &EditCmd::AlignToCoordSystem { target, action },
    );
    apply_pose_to_node(store, state, events, target, &pose)?;
    if let Some(mut history) = history {
        history.steps.last_mut().unwrap().registration = Some(Arc::new(fit));
        bind(store, state, history);
    }
    Ok(())
}

pub(super) fn valid_fit(f: &RegistrationFit) -> bool {
    let [a, b, c] = f.rotation;
    let dot = |u: [f64; 3], v: [f64; 3]| u.into_iter().zip(v).map(|(x, y)| x * y).sum::<f64>();
    let cross = [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ];
    f.translation_mm.iter().all(|v| v.is_finite())
        && f.rotation
            .iter()
            .all(|&row| (dot(row, row) - 1.).abs() < 1e-6)
        && dot(a, b).abs() < 1e-6
        && dot(a, c).abs() < 1e-6
        && dot(b, c).abs() < 1e-6
        && dot(cross, c) > 0.
}

pub(super) fn encode(f: &RegistrationFit, out: &mut Vec<u8>) {
    out.extend(f.reference.0.to_le_bytes());
    out.push(match f.method {
        AlignMethod::AutoFeature => 1,
        AlignMethod::MarkerBased => 2,
        AlignMethod::GlobalBundleRefine => 3,
        AlignMethod::ManualThreePoint => 4,
    });
    for value in f.rotation.iter().flatten().chain(&f.translation_mm) {
        out.extend(value.to_le_bytes());
    }
}

pub(super) fn decode(bytes: &mut &[u8]) -> Result<RegistrationFit, String> {
    let (b, tail) = bytes
        .split_at_checked(105)
        .ok_or("Missing registration fit")?;
    let reference = SceneNodeId(u64::from_le_bytes(b[..8].try_into().unwrap()));
    let method = match b[8] {
        1 => AlignMethod::AutoFeature,
        2 => AlignMethod::MarkerBased,
        3 => AlignMethod::GlobalBundleRefine,
        4 => AlignMethod::ManualThreePoint,
        _ => return Err("Unknown registration method".into()),
    };
    let mut rotation = [[0.; 3]; 3];
    let mut translation_mm = [0.; 3];
    for (v, raw) in rotation
        .iter_mut()
        .flatten()
        .chain(&mut translation_mm)
        .zip(b[9..].chunks_exact(8))
    {
        *v = f64::from_le_bytes(raw.try_into().unwrap());
    }
    *bytes = tail;
    Ok(RegistrationFit {
        needs_review: false,
        reference,
        method,
        rotation,
        translation_mm,
    })
}
