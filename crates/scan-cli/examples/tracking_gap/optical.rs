use scan_cal::triangulate::VerticalStripePeak;
use scan_cal::{geometry::project_point, model::ScannerCalibration};

#[test]
fn a_shared_partner_or_second_plane_cannot_be_unique() {
    let mut g = Graph::default();
    g.add(0, 0, false);
    g.add(1, 0, false);
    g.add(2, 1, false);
    g.add(2, 1, false);
    g.add(3, 2, true);
    g.add(4, 3, false);
    // no edge, multiple, shared, already covered, unique unused
    assert_eq!(g.counts(0..6), [1, 1, 2, 1, 1]);
    let mut xyz = Vec::new();
    g.positions.insert(4, [1., 2., 300.]);
    g.collect_unique(0..6, &mut xyz);
    assert_eq!(xyz, [[1., 2., 300.]]);
}

#[derive(Default)]
struct Graph {
    positions: std::collections::BTreeMap<usize, [f64; 3]>,
    edges: std::collections::BTreeMap<usize, Vec<(usize, bool)>>,
    degree: std::collections::BTreeMap<usize, usize>,
}
impl Graph {
    fn collect_unique(&self, sources: impl IntoIterator<Item = usize>, out: &mut Vec<[f64; 3]>) {
        for i in sources {
            if let Some([(j, false)]) = self.edges.get(&i).map(Vec::as_slice)
                && self.degree[j] == 1
            {
                out.push(self.positions[&i]);
            }
        }
    }
    fn add(&mut self, source: usize, target: usize, covered: bool) {
        self.edges
            .entry(source)
            .or_default()
            .push((target, covered));
        *self.degree.entry(target).or_default() += 1;
    }
    fn counts(&self, sources: impl IntoIterator<Item = usize>) -> [usize; 5] {
        let mut counts = [0; 5];
        for i in sources {
            let class = match self.edges.get(&i).map(Vec::as_slice) {
                None => 0,
                Some([(j, _)]) if self.degree[j] > 1 => 2,
                Some([(_, true)]) => 3,
                Some([(_, false)]) => 4,
                _ => 1,
            };
            counts[class] += 1;
        }
        counts
    }
}

pub(super) type Probes = [Vec<[f64; 3]>; 3];
// One nearest populated row per projection. Count every competing plane,
// including edges from peaks already near an archived point.
fn candidates(
    cal: &ScannerCalibration,
    a: &Index,
    b: &Index,
    probes: &mut Probes,
) -> [[usize; 5]; 3] {
    let mut graphs: [Graph; 3] = Default::default();
    let mut unused = Vec::new();
    let mut base = 0;
    let offsets: Vec<_> =
        b.0.iter()
            .map(|row| {
                let old = base;
                base += row.len();
                old
            })
            .collect();
    let flip = |u: f64| {
        if cal.frame_mapping.flip_x {
            1919. - u
        } else {
            u
        }
    };
    let mut id = 0;
    for (y, row) in a.0.iter().enumerate() {
        for &(x, covered) in row {
            id += 1;
            if !covered {
                unused.push(id);
            }
            let ray = scan_cal::geometry::undistort_pixel(
                flip(x),
                y as f64,
                &cal.ir1_intrinsics,
                &cal.ir1_distortion,
            );
            for plane in &cal.laser_planes {
                let Some(p) = scan_cal::triangulate::intersect_ray_plane(ray, plane) else {
                    continue;
                };
                if !(135.0..=520.).contains(&p[2]) {
                    continue;
                }
                let Some((u, v)) = project_point(
                    cal.ir1_to_ir2.transform_point(p),
                    &cal.ir2_intrinsics,
                    &cal.ir2_distortion,
                ) else {
                    continue;
                };
                let u = flip(u);
                if !(0.0..1920.).contains(&u) || !(0.0..1200.).contains(&v) {
                    continue;
                }
                let Some(r) = ((v - 2.).ceil().max(0.) as usize
                    ..=(v + 2.).floor().min(1199.) as usize)
                    .filter(|&j| !b.0[j].is_empty())
                    .min_by(|&j, &k| (v - j as f64).abs().total_cmp(&(v - k as f64).abs()))
                else {
                    continue;
                };
                for (j, &(x, used)) in b.0[r].iter().enumerate() {
                    for (g, shift) in graphs.iter_mut().zip([-12., 0., 12.]) {
                        if (x - u - shift).abs() <= 1. {
                            g.add(id, offsets[r] + j, used);
                            g.positions.insert(id, p);
                        }
                    }
                }
            }
        }
    }
    for (graph, out) in graphs.iter().zip(probes) {
        graph.collect_unique(unused.iter().copied(), out);
    }
    graphs.map(|g| g.counts(unused.iter().copied()))
}
// Diagnostic only. Proximity is not proof of stripe identity.
struct Index(Vec<Vec<(f64, bool)>>);
impl Index {
    fn new(rows: &[Vec<VerticalStripePeak>]) -> Self {
        let mut bins = vec![Vec::new(); 1200];
        for p in rows.iter().flatten() {
            bins[p.row as usize].push((p.subpixel_col, false));
        }
        Self(bins)
    }
    fn mark(&mut self, uv: Option<(f64, f64)>) -> bool {
        let Some((u, v)) = uv else { return false };
        if !(0.0..1920.).contains(&u) || !(0.0..1200.).contains(&v) {
            return false;
        }
        let mut found = false;
        for y in (v - 2.).ceil().max(0.) as usize..=(v + 2.).floor().min(1199.) as usize {
            for (x, used) in &mut self.0[y] {
                if (*x - u).abs() <= 2. {
                    *used = true;
                    found = true;
                }
            }
        }
        found
    }
    fn counts(&self) -> [usize; 2] {
        [
            self.0.iter().map(Vec::len).sum(),
            self.0.iter().flatten().filter(|x| x.1).count(),
        ]
    }
}
#[derive(Default, Debug)]
pub(super) struct Audit {
    frames: usize,
    peaks: [[usize; 2]; 2],
    support: [usize; 4],
    hypotheses: [[usize; 5]; 3],
}
impl Audit {
    pub(super) fn observe(
        &mut self,
        cal: &ScannerCalibration,
        rows: &[Vec<Vec<VerticalStripePeak>>; 2],
        points: &[[f32; 3]],
    ) -> Probes {
        let mut eyes = [Index::new(&rows[0]), Index::new(&rows[1])];
        let map = |uv: Option<(f64, f64)>| {
            uv.map(|(x, y)| {
                (
                    if cal.frame_mapping.flip_x {
                        1919. - x
                    } else {
                        x
                    },
                    y,
                )
            })
        };
        let primary = usize::from(cal.frame_mapping.swap_cameras);
        for q in points {
            let p = q.map(f64::from);
            let a = map(project_point(p, &cal.ir1_intrinsics, &cal.ir1_distortion));
            let b = map(project_point(
                cal.ir1_to_ir2.transform_point(p),
                &cal.ir2_intrinsics,
                &cal.ir2_distortion,
            ));
            let uv = if primary == 1 { [b, a] } else { [a, b] };
            let mask = usize::from(eyes[0].mark(uv[0])) + 2 * usize::from(eyes[1].mark(uv[1]));
            self.support[mask] += 1;
        }
        for (total, eye) in self.peaks.iter_mut().zip(&eyes) {
            for (v, x) in total.iter_mut().zip(eye.counts()) {
                *v += x;
            }
        }
        let mut probes = Probes::default();
        let counts = candidates(cal, &eyes[primary], &eyes[1 - primary], &mut probes);
        for (c, p) in counts.iter().zip(&probes) {
            assert_eq!(c[4], p.len());
        }
        for (total, frame) in self.hypotheses.iter_mut().zip(counts) {
            for (v, x) in total.iter_mut().zip(frame) {
                *v += x;
            }
            assert_eq!(
                total.iter().sum::<usize>(),
                self.peaks[primary][0] - self.peaks[primary][1]
            );
        }
        self.frames += 1;
        probes
    }
}

#[test]
fn peaks_are_counted_once_and_missing_rows_do_not_match() {
    let peak = VerticalStripePeak {
        row: 5,
        subpixel_col: 7.25,
        peak_intensity: 80,
    };
    let rows = vec![
        vec![],
        vec![
            peak,
            VerticalStripePeak {
                subpixel_col: 12.,
                ..peak
            },
        ],
    ];
    let mut index = Index::new(&rows);
    assert!(!index.mark(Some((7.25, 8.))));
    assert!(!index.mark(None));
    assert!(index.mark(Some((7.25, 5.))));
    assert!(index.mark(Some((7.5, 6.))));
    assert_eq!(index.counts(), [2, 1]);
}
