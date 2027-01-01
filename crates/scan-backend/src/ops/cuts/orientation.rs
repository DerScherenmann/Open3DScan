use super::Action;
use Action::*;

pub(super) fn valid(a: Action) -> bool {
    match a {
        Transform {
            rot_deg,
            translate_mm,
        } => {
            rot_deg.iter().all(|v| v.abs() <= 180.) && translate_mm.iter().all(|v| v.abs() <= 250.)
        }
        PlaneToXz { points, .. } | PlaneToXy { points, .. } => {
            points.iter().flatten().all(|v| v.is_finite())
        }
        _ => true,
    }
}

pub(super) fn compatible(old: Option<Action>, new: Option<Action>) -> bool {
    match (old, new) {
        (Some(PlaneToXy { points: a, .. }), Some(PlaneToXy { points: b, .. }))
        | (Some(PlaneToXz { points: a, .. }), Some(PlaneToXz { points: b, .. })) => a == b,
        (Some(Transform { .. }), Some(Transform { .. }))
        | (Some(AutoPcaXy { .. }), Some(AutoPcaXy { .. }))
        | (Some(AutoPca { .. }), Some(AutoPca { .. })) => true,
        _ => old == new,
    }
}

pub(super) fn encode(a: Action, bytes: &mut Vec<u8>) {
    let mut data = [[0f32; 3]; 3];
    let header = match a {
        AutoPca {
            place_on_xz,
            center_xz,
        } => [1, place_on_xz as u8, center_xz as u8],
        PlaneToXz {
            points,
            flip_up,
            center_xz,
        } => {
            data = points;
            [2, flip_up as u8, center_xz as u8]
        }
        PlaceOnXzPlane => [3, 0, 0],
        CenterOnYAxis => [4, 0, 0],
        AutoPcaXy {
            place_on_xy,
            center_xy,
        } => [7, place_on_xy as u8, center_xy as u8],
        PlaneToXy {
            points,
            flip_up,
            center_xy,
        } => {
            data = points;
            [8, flip_up as u8, center_xy as u8]
        }
        PlaceOnXyPlane => [9, 0, 0],
        CenterOnZAxis => [10, 0, 0],
        CenterOrigin => [5, 0, 0],
        Transform {
            rot_deg,
            translate_mm,
        } => {
            data[0] = rot_deg;
            data[1] = translate_mm;
            [6, 0, 0]
        }
    };
    bytes.extend(header);
    for v in data.into_iter().flatten() {
        bytes.extend(v.to_le_bytes());
    }
}

pub(super) fn decode(bytes: &mut &[u8]) -> Result<Action, String> {
    let (b, tail) = bytes
        .split_at_checked(39)
        .ok_or("Missing coordinate action")?;
    *bytes = tail;
    let mut points = [[0.; 3]; 3];
    for (v, raw) in points.iter_mut().flatten().zip(b[3..].chunks_exact(4)) {
        *v = f32::from_le_bytes(raw.try_into().unwrap());
    }
    let a = match b[0] {
        1 => AutoPca {
            place_on_xz: b[1] != 0,
            center_xz: b[2] != 0,
        },
        2 => PlaneToXz {
            points,
            flip_up: b[1] != 0,
            center_xz: b[2] != 0,
        },
        3 => PlaceOnXzPlane,
        4 => CenterOnYAxis,
        7 => AutoPcaXy {
            place_on_xy: b[1] != 0,
            center_xy: b[2] != 0,
        },
        8 => PlaneToXy {
            points,
            flip_up: b[1] != 0,
            center_xy: b[2] != 0,
        },
        9 => PlaceOnXyPlane,
        10 => CenterOnZAxis,
        5 => CenterOrigin,
        6 => Transform {
            rot_deg: points[0],
            translate_mm: points[1],
        },
        _ => return Err("Unknown coordinate action".into()),
    };
    let mut canonical = Vec::new();
    encode(a, &mut canonical);
    if !valid(a) || canonical != b {
        return Err("Invalid coordinate action".into());
    }
    Ok(a)
}

#[test]
fn orientation_tags_preserve_legacy_and_dispatch_xy() {
    let pts = [[1., 2., 4.], [9., 2., 4.], [1., 6., 4.], [9., 6., 4.]];
    for (tag, expected) in [
        (1, [-4., 0., 2.]),
        (2, [-4., 0., 2.]),
        (3, [1., 0., 4.]),
        (4, [-4., 2., 0.]),
        (7, [-4., -2., 0.]),
        (8, [-4., -2., 0.]),
        (9, [1., 2., 0.]),
        (10, [-4., -2., 4.]),
    ] {
        let mut bytes = [0; 39];
        bytes[0] = tag;
        if matches!(tag, 1 | 7) {
            bytes[1..3].fill(1);
        }
        if matches!(tag, 2 | 8) {
            bytes[2] = 1;
            for (p, chunk) in pts[..3]
                .iter()
                .flatten()
                .zip(bytes[3..].chunks_exact_mut(4))
            {
                chunk.copy_from_slice(&(*p as f32).to_le_bytes());
            }
        }
        let action = decode(&mut bytes.as_slice()).unwrap();
        let (pose, _) = super::super::align::coordinate_pose(&pts, action).unwrap();
        assert_eq!(pose.transform_point(pts[0]), expected, "tag {tag}");
    }
}
