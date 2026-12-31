//! Fixed right-handed table frame. Preview rotation/mirroring never changes QR metrology.
use super::*;
use scan_backend::calibration_worker::CalibrationPreviewFrame;
use scan_cal::cbr1::{CBR1_GRID_PITCH_MM, CBR1_LARGE_FIDUCIALS_MM};

// QR +x runs away from UP, QR +y to the left, QR +z into the glass.
fn point([x, y, z]: [f64; 3]) -> [f64; 3] {
    [75. - y, 90. - x, -z]
}

pub(super) fn markers(board: Option<&CalibrationBoard>, preview: Option<&CalibrationPreviewFrame>) -> Vec<GuidanceMarker> {
    let dot = |[x, y]: [f64; 2], diameter_mm, locked| {
        let [x, y, _] = point([x, y, 0.]);
        GuidanceMarker { pos_mm: [x as f32, y as f32, 0.5], normal: [0., 0., 1.], diameter_mm, locked }
    };
    let mut dots = Vec::with_capacity(42);
    if let Some(board) = board {
        for (i, &p) in board.points_mm.iter().enumerate() {
            dots.push(dot(p, 5., preview.is_some_and(|f| f.matched[i])));
        }
    } else {
        for i in 0..7 {
            for j in 0..6 {
                let p = [i as f64 * CBR1_GRID_PITCH_MM, j as f64 * CBR1_GRID_PITCH_MM];
                if !CBR1_LARGE_FIDUCIALS_MM.contains(&p) {
                    dots.push(dot(p, 5., false));
                }
            }
        }
    }
    let oriented = preview.is_some_and(|f| f.orientation_detected);
    dots.extend(CBR1_LARGE_FIDUCIALS_MM.map(|p| dot(p, 10., oriented)));
    dots
}

pub(super) fn live(p: &scan_cal::RigidTransform) -> Pose3 {
    let [a, b, c] = p.rotation;
    Pose3 { t: point(p.translation), r: [b, a, c].map(|row| row.map(|v| -v)) }
}

pub(super) fn target(dist: f64, tx: f64, ty: f64) -> Pose3 {
    let (sx, cx) = tx.to_radians().sin_cos();
    let (sy, cy) = ty.to_radians().sin_cos();
    // Keep the scanner baseline continuous through the vertical position.
    let r = [[0., -cy, sy], [-cx, sx * sy, sx * cy], [-sx, -cx * sy, -cx * cy]];
    Pose3 { r, t: r.map(|row| -dist * row[2]) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn plate_seen_from_above_with_up_at_top() {
        let mut rows = [[' '; 6]; 7];
        let dots = markers(None, None);
        assert_eq!(dots.len(), 42);
        for dot in dots {
            let [x, y, _] = dot.pos_mm;
            rows[((90. - y) / 30.) as usize][((x + 75.) / 30.) as usize] = match dot.diameter_mm {
                5.0 => '.',
                10.0 => 'O',
                _ => panic!(),
            };
        }
        assert_eq!(rows.map(|row| row.into_iter().collect::<String>()),
            ["......", "......", "..O...", "...O..", "..OO..", "......", "......"]);
    }

    #[test]
    fn keeps_individual_qr_offsets() {
        let board = CalibrationBoard {
            points_mm: vec![[30.125, 29.75]; 38], reference_values: [0.; 4], serial: String::new(),
        };
        let dots = markers(Some(&board), None);
        assert_eq!(dots.len(), 42);
        assert_eq!(dots[0].pos_mm, [45.25, 59.875, 0.5]);
    }

    #[test]
    fn grip_is_continuous_through_right_sweep() {
        let grip = |degrees: f64| {
            let a = degrees.to_radians();
            let p = target(300., 0., -degrees);
            let (s, c) = a.sin_cos();
            let measured = live(&scan_cal::RigidTransform {
                translation: [90., 75. - 300. * s, -300. * c],
                rotation: [[1., 0., 0.], [0., c, s], [0., -s, c]],
            });
            assert_eq!(measured.r, p.r);
            assert!((measured.t[0] - p.t[0]).abs() < 1e-10);
            p.r.map(|row| row[1])
        };
        let mut previous = grip(0.);
        for i in 1..=320 {
            let current = grip(i as f64 / 10.);
            let dot: f64 = current.iter().zip(previous).map(|(x, y)| x * y).sum();
            assert!(dot > 0.99999, "grip jumped at {}°: {dot}", i as f64 / 10.);
            previous = current;
        }
        assert_eq!(grip(0.), [-1., 0., 0.]);
    }

    #[test]
    fn targets_and_live_share_table_axes() {
        for (spec, (axis, sign)) in GUIDED_POSES[5..].iter().zip([(1, 1.), (1, -1.), (0, 1.), (0, -1.)]) {
            let (i, s, min, max) = spec.target_tilt_axis.unwrap();
            let mut tilt = [0.; 2];
            tilt[i] = s * (min + max) / 2.;
            let p = target(300., tilt[0], tilt[1]);
            assert!(p.t[axis] * sign > 0. && p.t[2] > 0.);
            assert_eq!(p.t[1-axis], 0.);
            for k in 0..3 {
                assert!((p.t[k] + 300. * p.r[k][2]).abs() < 1e-9);
            }
        }
        let p = live(&scan_cal::RigidTransform {
            translation: [80., 73., -300.],
            rotation: [[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],
        });
        assert_eq!(p.t, [2.,10.,300.]);
        assert_eq!(p.r, target(300., 0., 0.).r);
    }
}
