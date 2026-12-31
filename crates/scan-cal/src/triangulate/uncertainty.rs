//! Experimental offline propagation conditional on a fixed Joint correspondence.
use super::*;

/// By using this model the caller assumes uncorrelated pixel coordinates
/// and uncorrelated error sources. No noise floor or defaults are supplied.
#[derive(Clone, Copy, Debug)]
pub struct IndependentVariances {
    /// Measured variances of effective (u1, u2, v2), in px². IR1 row is fixed.
    pub pixels_px2: [f64; 3],
    /// Pose contribution already propagated to IR1 point XYZ, in mm².
    pub pose_mm2: Option<[f64; 3]>,
    /// Calibration contribution in the same point coordinates, in mm².
    pub calibration_mm2: Option<[f64; 3]>,
}

#[derive(Clone, Copy, Debug)]
pub struct JointUncertainty {
    pub fit: TriangulatedLaserPoint,
    /// Marginal XYZ variances in IR1 from pixels alone.
    pub pixel_variance_mm2: [f64; 3],
    /// Marginal XYZ standard deviations, only with both additional contributions.
    pub total_sigma_mm: Option<[f64; 3]>,
}

/// Refit effective calibrated image observations `[u1, u2, v2]` at fixed IR1 row.
/// Returns `None` for invalid budgets or failed nominal/perturbed Joint fits.
/// No matching, mask checks or legacy fallback are performed here.
pub fn propagate(
    cal: &ScannerCalibration,
    plane: &LaserPlane,
    row: u32,
    pixels: [f64; 3],
    variances: IndependentVariances,
) -> Option<JointUncertainty> {
    if !variances.pixels_px2.iter().all(|v| v.is_finite() && *v >= 0.) { return None; }
    let [a,b,c] = variances.pixels_px2.map(f64::sqrt);
    JointModel::new(cal).from_sources(plane, row, pixels, &[[a,0.,0.],[0.,b,0.],[0.,0.,c]], variances.pose_mm2, variances.calibration_mm2)
}

/// Reuse one undistortion table across points of the same calibration.
pub struct JointModel<'a> {
    cal: &'a ScannerCalibration,
    lut: crate::geometry::UndistortLut,
}
impl<'a> JointModel<'a> {
    pub fn new(cal: &'a ScannerCalibration) -> Self {
        Self { cal, lut: crate::geometry::UndistortLut::build(&cal.ir1_intrinsics, &cal.ir1_distortion) }
    }

    /// XYZ rows by effective [u1,u2,v2] columns, mm/px. No noise assumptions.
    /// Conditional on a fixed correspondence and successful perturbed fits.
    pub fn response(
        &self,
        plane: &LaserPlane,
        row: u32,
        pixels: [f64; 3],
    ) -> Option<(TriangulatedLaserPoint, [[f64; 3]; 3])> {
        self.response_at_step(plane, row, pixels, 1e-4)
    }

    /// Vary the numerical step to detect unstable local linearizations.
    pub(crate) fn response_at_step(
        &self, plane: &LaserPlane, row: u32, pixels: [f64; 3], h: f64,
    ) -> Option<(TriangulatedLaserPoint, [[f64; 3]; 3])> {
        if !h.is_finite() || h <= 0. { return None; }
        let cal = self.cal;
        let lut = &self.lut;
        let fit_at = |[u1, u2, v2]: [f64; 3]| {
            let a = &cal.ir1_intrinsics;
            let b = &cal.ir2_intrinsics;
            if row >= a.height
                || !(0.0..a.width as f64).contains(&u1)
                || !(0.0..b.width as f64).contains(&u2)
                || !(0.0..b.height as f64).contains(&v2)
            {
                return None;
            }
            let point_mm = intersect_ray_plane(lut.undistort(u1, row as f64), plane)?;
            let original = TriangulatedLaserPoint {
                point_mm,
                row,
                plane_index: plane.index,
                match_error_px: (u2
                    - project_point(
                        cal.ir1_to_ir2.transform_point(point_mm),
                        &cal.ir2_intrinsics,
                        &cal.ir2_distortion,
                    )?
                    .0)
                    .abs() as f32,
            };
            let (fit, _) = joint::refine(original, plane, cal, u1, u2, v2)?;
            (fit.point_mm.into_iter().all(f64::is_finite) && fit.match_error_px.is_finite())
                .then_some(fit)
        };
        let fit = fit_at(pixels)?;
        let mut jacobian = [[0.;3];3];
        for i in 0..3 {
            let mut offset = pixels;
            offset[i] += h;
            let plus = fit_at(offset)?.point_mm;
            offset[i] = pixels[i] - h;
            let minus = fit_at(offset)?.point_mm;
            for axis in 0..3 {
                let derivative = (plus[axis] - minus[axis]) / (2. * h);
                jacobian[axis][i] = derivative;
            }
        }
        jacobian.iter().flatten().all(|v| v.is_finite()).then_some((fit, jacobian))
    }

    /// Each source is the signed change of [u1,u2,v2] in pixels for one
    /// standard deviation of an independent input. Components within a source
    /// may be correlated. Pose and calibration are independent of these inputs.
    pub fn from_sources(&self, plane: &LaserPlane, row: u32, pixels: [f64;3], sources: &[[f64;3]], pose_mm2: Option<[f64;3]>, calibration_mm2: Option<[f64;3]>) -> Option<JointUncertainty> {
    if sources.is_empty() || !sources.iter().flatten().all(|v| v.is_finite())
        || ![pose_mm2,calibration_mm2].into_iter().flatten().flatten().all(|v| v.is_finite() && v >= 0.) {return None;}
    let (fit, jacobian) = self.response(plane, row, pixels)?;
    let pixel_variance_mm2 = jacobian.map(|j| sources.iter().map(|s| {
        (j[0]*s[0] + j[1]*s[1] + j[2]*s[2]).powi(2)
    }).sum::<f64>());
    let total_sigma_mm = pose_mm2.zip(calibration_mm2)
            .map(|(pose, calibration)| {
                std::array::from_fn(|i| (pixel_variance_mm2[i] + pose[i] + calibration[i]).sqrt())
            });
    if !pixel_variance_mm2
        .into_iter()
        .chain(total_sigma_mm.into_iter().flatten())
        .all(f64::is_finite)
    {
        return None;
    }
    Some(JointUncertainty {
        fit,
        pixel_variance_mm2,
        total_sigma_mm,
    })
}
}

#[cfg(test)]
mod tests {
    use super::*;
    fn calibration() -> ScannerCalibration {
        let k = CameraIntrinsics {
            width: 128,
            height: 64,
            fx: 100.,
            fy: 100.,
            cx: 64.,
            cy: 32.,
        };
        ScannerCalibration {
            ir1_intrinsics: k,
            ir2_intrinsics: CameraIntrinsics { cx: 72., ..k },
            rgb_intrinsics: k,
            ir1_distortion: Default::default(),
            ir2_distortion: Default::default(),
            rgb_distortion: Default::default(),
            ir1_to_ir2: RigidTransform {
                translation: [-20., 0., 0.],
                ..Default::default()
            },
            ir1_to_rgb: Default::default(),
            laser_planes: Vec::new(),
            imu: Default::default(),
            frame_mapping: Default::default(),
        }
    }
    fn input() -> IndependentVariances {
        IndependentVariances {
            pixels_px2: [0.01, 0.04, 0.09],
            pose_mm2: None,
            calibration_mm2: None,
        }
    }
    fn sheet() -> LaserPlane {
        LaserPlane::new(4, 1., 0., 0., -10.)
    }
    #[test]
    fn joint_response_is_continuous_for_oblique_baseline() {
        let mut cal = calibration();
        cal.ir1_to_ir2.translation = [-60., -7.2, 0.];
        let sheet = LaserPlane::new(4, 1., 0., 0., -24.);
        // At Z=200 the projections are (76,32) and (54,28.4).
        // Keep both intersections well inside the local fit bounds.
        let model = JointModel::new(&cal);
        let z = |e| {
            let (fit, _) = model.response(&sheet, 32, [76., 54. + e, 28.2]).unwrap();
            fit.point_mm[2]
        };
        let jump = (z(0.8851) - z(0.8850)).abs();
        assert!(jump < 0.01, "depth jump {jump} mm for 0.0001 px");
    }

    #[test]
    fn joint_response_preserves_signed_depth_and_rejects_missing_fit() {
        let cal = calibration();
        let model = JointModel::new(&cal);
        let (_, j) = model.response(&sheet(), 32, [69.1, 67.1, 32.]).unwrap();
        assert!(model.response_at_step(&sheet(), 32, [69.1, 67.1, 32.], 0.).is_none());
        let (_, half) = model.response_at_step(&sheet(), 32, [69.1, 67.1, 32.], 5e-5).unwrap();
        assert!((half[2][0] - j[2][0]).abs() < 1e-5);
        for (dz, expected) in j[2].into_iter().zip([-20., 20., 0.]) {
            assert!((dz - expected).abs() < 1e-5);
        }
        assert!(model.response(&sheet(), 32, [69.1, 67.1, 35.]).is_none());
    }

    #[test]
    fn symmetric_sheet_matches_analytic_depth_sensitivity() {
        let result = propagate(&calibration(), &sheet(), 32, [69.1, 67.1, 32.], input()).unwrap();
        assert!((result.fit.point_mm[2] - 200.).abs() < 1e-8);
        // z = 2000 / (u1 - u2 + 8); dz/du = +/-20 mm/px
        assert!((result.pixel_variance_mm2[2] - 20.).abs() < 1e-6);
        assert_eq!(result.total_sigma_mm, None);
    }
    #[test]
    fn shared_pixel_shifts_cancel_but_opposite_shifts_add() {
        let cal = calibration();
        let model = JointModel::new(&cal);
        let eval = |sources: &[[f64; 3]]| model.from_sources(&sheet(), 32, [69.1, 67.1, 32.], sources, None, None);
        assert!(eval(&[]).is_none());
        assert!(eval(&[[0., f64::NAN, 0.]]).is_none());
        let common = eval(&[[0.1, 0.1, 0.]]).unwrap();
        assert!(common.pixel_variance_mm2[2] < 1e-10);
        assert!(common.total_sigma_mm.is_none());
        let opposite = eval(&[[0.1, -0.1, 0.]]).unwrap();
        assert!((opposite.pixel_variance_mm2[2] - 16.).abs() < 1e-6);
        let independent = eval(&[[0.1, 0., 0.], [0., 0.2, 0.], [0., 0., 0.3]]).unwrap();
        assert!((independent.pixel_variance_mm2[2] - 20.).abs() < 1e-6);
        assert!(eval(&[[f64::MAX, 0., 0.]]).is_none());
    }
    #[test]
    fn total_requires_both_point_contributions() {
        let sigma = |pose_mm2, calibration_mm2| {
            propagate(
                &calibration(),
                &sheet(),
                32,
                [69.1, 67.1, 32.],
                IndependentVariances {
                    pose_mm2,
                    calibration_mm2,
                    ..input()
                },
            )
            .unwrap()
            .total_sigma_mm
        };
        let pose = Some([9., 0., 1.]);
        let cal = Some([0., 16., 4.]);
        assert_eq!(sigma(pose, None), None);
        assert_eq!(sigma(None, cal), None);
        let total = sigma(pose, cal).unwrap();
        for (got, want) in total.into_iter().zip([3., 4., 5.]) {
            assert!((got - want).abs() < 1e-6);
        }
    }
    #[test]
    fn invalid_or_overflowing_budgets_are_not_partial_results() {
        let check =
            |v| assert!(propagate(&calibration(), &sheet(), 32, [69.1, 67.1, 32.], v).is_none());
        for bad in [-1., f64::NAN, f64::INFINITY] {
            check(IndependentVariances {
                pixels_px2: [0., 0., bad],
                ..input()
            });
            check(IndependentVariances {
                pose_mm2: Some([bad; 3]),
                ..input()
            });
            check(IndependentVariances {
                calibration_mm2: Some([bad; 3]),
                ..input()
            });
        }
        check(IndependentVariances {
            pixels_px2: [f64::MAX; 3],
            ..input()
        });
        check(IndependentVariances {
            pose_mm2: Some([f64::MAX; 3]),
            calibration_mm2: Some([f64::MAX; 3]),
            ..input()
        });
    }
    #[test]
    fn rejects_outside_sensor_and_legacy_fallback() {
        let mut c = calibration();
        c.ir2_intrinsics.width = 67;
        assert!(propagate(&c, &sheet(), 32, [69.1, 67.1, 32.], input()).is_none());
        c = calibration();
        c.ir1_to_ir2.translation = [0.; 3];
        assert!(propagate(&c, &sheet(), 32, [69.1, 77.1, 32.], input()).is_none());
        // Negative u1 step makes the two hits coincide: no Joint derivative.
        assert!(propagate(&calibration(), &sheet(), 32, [69.0001, 67., 32.], input()).is_none());
    }
    #[test]
    fn matches_joint_with_distorted_primary_and_bowed_sheet() {
        let mut c = calibration();
        c.ir1_distortion.k1 = 0.15;
        let plane = LaserPlane::with_curvature(6, 1., 0., 0., -11., 0.01);
        c.laser_planes.push(plane);
        let peak = |row, subpixel_col| {
            vec![VerticalStripePeak {
                row,
                subpixel_col,
                peak_intensity: 200,
            }]
        };
        let points = triangulate_stereo_laser_masked_labeled_joint(
            &[peak(37, 69.1)],
            &[peak(36, 67.), peak(38, 67.)],
            &[],
            &[],
            &c,
            100.,
            550.,
        );
        let lut = crate::geometry::UndistortLut::build(&c.ir1_intrinsics, &c.ir1_distortion);
        let p = intersect_ray_plane(lut.undistort(69.1, 37.), &plane).unwrap();
        let (_, v) = project_point(
            c.ir1_to_ir2.transform_point(p),
            &c.ir2_intrinsics,
            &c.ir2_distortion,
        )
        .unwrap();
        let result = propagate(&c, &plane, 37, [69.1, 67., v], input()).unwrap();
        assert_eq!(points, [result.fit]);
        assert!(result.pixel_variance_mm2.into_iter().all(|v| v > 0.));
    }
}
