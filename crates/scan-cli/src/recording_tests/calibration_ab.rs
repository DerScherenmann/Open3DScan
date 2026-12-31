use super::*;
use scan_cal::triangulate::{PeakStage, VerticalStripePeak, trace_joint};
use std::collections::BTreeMap;

type Hit = (u64, [(u32, u64); 2], f64);
fn paired(a: &[Hit], b: &[Hit]) -> Option<[f64; 2]> {
    let ([x], [y]) = (a, b) else { return None };
    (x.0 == y.0 && x.1 == y.1).then_some([x.2, y.2])
}

type Tracks = BTreeMap<(u8, u32), Vec<(usize, [f64; 2])>>;
pub(super) struct Audit {
    models: [ScannerCalibration; 4],
    per_line: [[usize; 4]; 7],
    common: BTreeMap<(u8, u32), Vec<(usize, [f64; 4])>>,
    tracks: Tracks,
    counts: [usize; 4],
    transitions: BTreeMap<(usize, u8, PeakStage), [usize; 2]>,
    switches: [usize; 4],
    ambiguous: usize,
    missing: usize,
    changed: usize,
    shifts: Vec<f64>,
}
// Diagnostic counterfactuals only. Do not write or activate mixed models.
fn factorial([base, extra]: [ScannerCalibration; 2]) -> [ScannerCalibration; 4] {
    let mut stereo = base.clone();
    stereo.ir1_to_ir2 = extra.ir1_to_ir2;
    let mut sheets = base.clone();
    sheets.laser_planes.clone_from(&extra.laser_planes);
    assert_eq!(
        ScannerCalibration {
            ir1_to_ir2: extra.ir1_to_ir2,
            ..sheets.clone()
        },
        extra
    );
    [base, stereo, sheets, extra]
}

impl Audit {
    pub(super) fn load() -> Option<Self> {
        let dir = std::path::PathBuf::from(std::env::var_os("CBR1_AB_DIR")?);
        let models = ["base.actcal", "extra.actcal"].map(|name| {
            scan_cal::capture::decode_active_calibration(&std::fs::read(dir.join(name)).unwrap())
                .unwrap()
        });
        assert_ne!(models[0], models[1]);
        Some(Self {
            models: factorial(models),
            per_line: [[0; 4]; 7],
            common: BTreeMap::new(),
            tracks: Tracks::new(),
            counts: [0; 4],
            transitions: BTreeMap::new(),
            switches: [0; 4],
            ambiguous: 0,
            missing: 0,
            changed: 0,
            shifts: vec![],
        })
    }
    pub(super) fn record(
        &mut self,
        frame: usize,
        active: &ScannerCalibration,
        rows: [&[Vec<VerticalStripePeak>]; 2],
    ) {
        let mut hits = BTreeMap::<_, [Vec<Hit>; 4]>::new();
        let mut baseline = Vec::new();
        for (i, c) in self.models.iter().enumerate() {
            if frame == 0 {
                assert_eq!(active.ir1_intrinsics, c.ir1_intrinsics);
                assert_eq!(active.ir2_intrinsics, c.ir2_intrinsics);
                assert_eq!(active.ir1_distortion, c.ir1_distortion);
                assert_eq!(active.ir2_distortion, c.ir2_distortion);
                assert_eq!(active.frame_mapping, c.frame_mapping);
                eprintln!("AB model={i} identical_to_active={}", c == active);
            }
            let (points, sources, trace) = trace_joint(rows, c, [135., 520.]);
            use PeakStage::Accepted;
            assert_eq!(
                trace.iter().filter(|x| x.0 == Accepted).count(),
                points.len()
            );
            if i == 0 {
                baseline = trace;
            } else {
                assert_eq!(baseline.len(), trace.len());
                for (&(a, p), &(b, q)) in baseline.iter().zip(&trace) {
                    match (a, b) {
                        (Accepted, Accepted) => self.switches[i] += usize::from(p != q),
                        (Accepted, _) => {
                            self.transitions.entry((i, p.unwrap(), b)).or_default()[0] += 1
                        }
                        (_, Accepted) => {
                            self.transitions.entry((i, q.unwrap(), a)).or_default()[1] += 1
                        }
                        _ => {}
                    }
                }
            }
            self.counts[i] += points.len();
            assert_eq!(points.len(), sources.len());
            for (p, s) in points.iter().zip(sources) {
                assert!(p.point_mm[2].is_finite());
                self.per_line[p.plane_index as usize][i] += 1;
                hits.entry((p.plane_index, p.row)).or_default()[i].push((
                    s.primary.subpixel_col.to_bits(),
                    s.secondary,
                    p.point_mm[2],
                ));
            }
        }
        for (k, [a, stereo, sheets, b]) in hits {
            if let (Some(x), Some(y), Some(z)) =
                (paired(&a, &stereo), paired(&a, &sheets), paired(&a, &b))
            {
                self.common
                    .entry(k)
                    .or_default()
                    .push((frame, [x[0], x[1], y[1], z[1]]));
            }
            if a.is_empty() && b.is_empty() {
                continue;
            }
            if let Some(z) = paired(&a, &b) {
                self.tracks.entry(k).or_default().push((frame, z));
                self.shifts.push(z[1] - z[0]);
            } else if a.len() > 1 || b.len() > 1 {
                self.ambiguous += 1;
            } else if a.is_empty() || b.is_empty() {
                self.missing += 1;
            } else {
                self.changed += 1;
            }
        }
    }
    pub(super) fn report(mut self) {
        let mut balance = [self.counts[0]; 4];
        for ((model, plane, stage), [lost, gained]) in self.transitions {
            eprintln!("STAGE {model} {plane} {stage:?} {lost} {gained}");
            balance[model] += gained;
            balance[model] -= lost;
        }
        assert_eq!(balance, self.counts);
        eprintln!("SWITCH {:?}", self.switches);
        let scores: Vec<_> = self
            .common
            .values()
            .filter_map(|v| holdout(v, 120, 105).map(|s| s[2]))
            .collect();
        let groups = scores.len();
        assert!(groups > 0);
        let stats = [0, 1, 2, 3].map(|i| {
            let mut v: Vec<_> = scores.iter().map(|s| s[i]).collect();
            v.sort_by(f64::total_cmp);
            [
                (v[(groups - 1) / 2] + v[groups / 2]) * 0.5,
                v[(95 * groups).div_ceil(100) - 1],
            ]
        });
        eprintln!(
            "FACT base/stereo/sheets/both totals={:?} per_line={:?} exact={} groups={groups} median_p95_mm={stats:?}",
            self.counts,
            self.per_line,
            self.common.values().map(Vec::len).sum::<usize>()
        );

        let mut scores = Vec::new();
        for (&(plane, _), v) in &self.tracks {
            if let Some(s) = holdout(v, 120, 105) {
                scores.push((plane, s[2]));
            }
        }
        assert!(!scores.is_empty());
        let mut abs: Vec<_> = self.shifts.iter().map(|x| x.abs()).collect();
        abs.sort_by(f64::total_cmp);
        self.shifts.sort_by(f64::total_cmp);
        let n = abs.len();
        eprintln!(
            "AB totals={:?} exact={n} missing={} ambiguous={} changed={} median_dz_mm={} p95_abs_mm={} tracks={}/{}",
            [self.counts[0], self.counts[3]],
            self.missing,
            self.ambiguous,
            self.changed,
            self.shifts[n / 2],
            abs[(95 * n).div_ceil(100) - 1],
            scores.len(),
            self.tracks.len()
        );
        for plane in std::iter::once(None).chain((0..7).map(Some)) {
            let subset: Vec<_> = scores
                .iter()
                .filter(|(p, _)| plane.is_none_or(|x| x == *p))
                .collect();
            let n = subset.len();
            if n == 0 {
                continue;
            }
            let wins = subset.iter().filter(|(_, r)| r[1] < r[0]).count();
            let stats = [0, 1].map(|i| {
                let mut v: Vec<_> = subset.iter().map(|(_, r)| r[i]).collect();
                v.sort_by(f64::total_cmp);
                [
                    (v[(n - 1) / 2] + v[n / 2]) * 0.5,
                    v[(95 * n).div_ceil(100) - 1],
                ]
            });
            eprintln!("AB plane={plane:?} n={n} wins={wins} median_p95_rmse_mm={stats:?}");
        }
    }
}

#[test]
fn factorial_isolates_extrinsics_and_laser_sheets() {
    let mut a = fixture_calibration();
    a.laser_planes.push(scan_cal::model::LaserPlane {
        index: 0,
        a: 1.,
        b: 0.,
        c: 0.,
        d: 1.,
        cy2: 0.,
    });
    let mut b = a.clone();
    b.ir1_to_ir2.translation[0] += 0.01;
    b.laser_planes[0].cy2 = 0.00001;
    let [base, stereo, sheets, both] = factorial([a.clone(), b.clone()]);
    assert_eq!(base, a);
    assert_eq!(both, b);
    assert_eq!(
        stereo,
        ScannerCalibration {
            ir1_to_ir2: b.ir1_to_ir2,
            ..a.clone()
        }
    );
    assert_eq!(
        sheets,
        ScannerCalibration {
            laser_planes: b.laser_planes,
            ..a
        }
    );
}

#[test]
fn only_unique_identical_sources_are_comparable() {
    let a = (2_u64, [(5_u32, 4_u64); 2], 2.);
    let b = (2, [(5, 4); 2], 3.);
    let c = (2, [(6, 4); 2], 4.);
    assert_eq!(paired(&[a], &[b]), Some([2., 3.]));
    assert_eq!(paired(&[a], &[c]), None);
    assert_eq!(paired(&[a, a], &[b]), None);
    assert_eq!(paired(&[], &[b]), None);
}
