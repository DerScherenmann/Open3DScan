//! Offline comparison only; never used to adjust the active calibration.
use super::*;

// One slope through the origin per hypothesis, equal mass per training view.
fn fit(rows: &[Vec<[f64; 3]>], test: usize) -> Option<[f64; 3]> {
    rows.get(test)?;
    let mut xy = [0.; 3];
    let mut xx = [0.; 3];
    for (i, view) in rows.iter().enumerate() {
        if i == test {
            continue;
        }
        if view.is_empty() {
            return None;
        }
        for j in 0..3 {
            let x = |r: &[f64; 3]| if j == 0 { 1. } else { r[j] };
            xy[j] += view.iter().map(|r| r[0] * x(r)).sum::<f64>() / view.len() as f64;
            xx[j] += view.iter().map(|r| x(r).powi(2)).sum::<f64>() / view.len() as f64;
        }
    }
    let beta: [f64; 3] = std::array::from_fn(|j| xy[j] / xx[j]);
    beta.iter().all(|v| v.is_finite()).then_some(beta)
}

impl LengthFold {
    /// Original views only, once per position, in fold order. All evaluated
    /// under this fold's geometry. Returns shared count, [mm, raw IR1 px,
    /// raw IR2 px] and RMS mm [unchanged, height, IR1, IR2]. Fixed matches
    /// and local reference at the unmodified stereo midpoint.
    pub fn local_bias_probe(
        &self,
        originals: &[CalibrationPoseCapture],
    ) -> Option<(usize, [f64; 3], [f64; 4])> {
        let c = &self.trained;
        let mut rows = Vec::new();
        for p in originals {
            let xy: Vec<_> = p.dots.iter().map(|d| d.board_mm).collect();
            let measured: Vec<_> = p
                .dots
                .iter()
                .map(|d| measure(c, d))
                .collect::<Option<_>>()?;
            let board = align_planar_board_to_3d(&xy, &measured)?.0.inverse();
            let dots: Vec<_> = measured
                .into_iter()
                .map(|q| board.transform_point(q))
                .collect();
            let view = p
                .laser_obs
                .iter()
                .filter_map(|obs| {
                    let [x, y, z] = board.transform_point(stereo_midpoint(c, obs, 0.)?.0);
                    let h = local_height(&dots, [x, y])?;
                    let [a, b] = column_response(c, board.rotation[2], obs)?;
                    (z - h).is_finite().then_some([z - h, a[1], b[1]])
                })
                .collect();
            rows.push(view);
        }
        let beta = fit(&rows, self.index)?;
        let held = &rows[self.index];
        if held.is_empty() {
            return None;
        }
        let mut sums = [0.; 4];
        for &[y, a, b] in held {
            for (s, r) in sums
                .iter_mut()
                .zip([y, y - beta[0], y - beta[1] * a, y - beta[2] * b])
            {
                *s += r * r;
            }
        }
        let rms = sums.map(|s| (s / held.len() as f64).sqrt());
        rms.iter()
            .all(|x| x.is_finite())
            .then_some((held.len(), beta, rms))
    }
}

#[test]
fn local_bias_excludes_test_and_weights_positions_equally() {
    let rows = vec![
        vec![[1., 2., -1.]; 10],
        vec![[3., 2., -1.]],
        vec![[100., 2., -1.]],
    ];
    assert_eq!(fit(&rows, 2), Some([2., 1., -2.]));
    assert_eq!(fit(&rows, 3), None);
    assert_eq!(fit(&[vec![], rows[1].clone()], 1), None);
    assert_eq!(fit(&[vec![[1., 0., 1.]], rows[1].clone()], 1), None);
}
