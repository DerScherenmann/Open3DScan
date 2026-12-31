include!("../../../../tools/cbr1_trace.rs");

fn unpack(gray: &[u8], low: &[u8]) -> Vec<u16> {
    assert_eq!(gray.len(), low.len() * 4);
    gray.iter()
        .enumerate()
        .map(|(i, &v)| u16::from(v) * 4 + u16::from((low[i / 4] >> (6 - 2 * (i % 4))) & 3))
        .collect()
}

use scan_cal::triangulate::VerticalStripePeak;

#[test]
fn dense_row_requires_actual_signal_at_projected_row() {
    let mut image = vec![160u16; 1920 * 9];
    let pair = [(2, 100f64.to_bits()), (6, 100f64.to_bits())];
    for y in 0..9 {
        let i = y * 1920 + 99 + usize::from(y == 4);
        image[i..i + 3].copy_from_slice(&[600, 960, 600]);
    }
    let (key, uv) = dense_row(&image, pair, 4.2).unwrap();
    assert_eq!(key, (4, 101f64.to_bits()));
    assert_eq!(uv, [101., 4.]);
    assert!(dense_row(&image, pair, 7.).is_none());
    image[4 * 1920..5 * 1920].fill(160);
    assert!(dense_row(&image, pair, 4.2).is_none());
}

#[test]
fn shared_endpoint_counts_distinct_matches_not_repeated_rows() {
    let a = (1, 12f64.to_bits());
    let b = (2, 13f64.to_bits());
    let c = (3, 14f64.to_bits());
    let counts = endpoint_counts([[a, a], [a, b], [c, c]]);
    assert_eq!([counts[&a], counts[&b], counts[&c]], [2, 1, 1]);
}

#[test]
fn symmetric_compares_guard_and_keeps_unmodified_joint() {
    let mut jpeg = vec![40u8; 1920 * 5];
    for (i, row) in jpeg.chunks_mut(1920).enumerate() {
        let x = if i < 2 { 100 } else { 101 };
        row[x - 1..=x + 1].copy_from_slice(&[150, 240, 150]);
    }
    let rows = [
        vec![],
        vec![vec![VerticalStripePeak {
            row: 2,
            subpixel_col: 101.1,
            peak_intensity: 240,
        }]],
    ];
    let fit = Fit::Symmetric;
    assert_eq!(fit.baseline(), ("guard", "joint", "same_guard"));
    assert_eq!(fit.labels(), ("symmetric", "same_symmetric"));
    let set = variants(&rows, &[], &[], &jpeg, fit);
    assert_eq!(set[1], rows);
    assert_eq!(set[0][1][0][0].subpixel_col, 101.);
    assert!((set[2][1][0][0].subpixel_col - 100.9375).abs() < 1e-8);
}

#[derive(Clone, Copy)]
pub(super) enum Fit {
    Trace,
    Guard,
    Step,
    Symmetric,
    Stereo,
}
impl Fit {
    pub(super) fn baseline(self) -> (&'static str, &'static str, &'static str) {
        match self {
            Self::Symmetric => ("guard", "joint", "same_guard"),
            Self::Stereo => ("symmetric", "joint", "same_symmetric"),
            _ => ("joint", "capped", "same_joint"),
        }
    }
    pub(super) fn labels(self) -> (&'static str, &'static str) {
        match self {
            Self::Trace => ("trace", "same_trace"),
            Self::Guard => ("guard", "same_guard"),
            Self::Step => ("step", "same_step"),
            Self::Symmetric => ("symmetric", "same_symmetric"),
            Self::Stereo => ("stereo", "same_stereo"),
        }
    }
}

pub(super) fn variants(
    rows: &[Vec<Vec<VerticalStripePeak>>; 2],
    gray: &[u8],
    low: &[u8],
    jpeg: &[u8],
    fit: Fit,
) -> [[Vec<Vec<VerticalStripePeak>>; 2]; 3] {
    let raw = unpack(gray, low);
    [0, 1, 2].map(|mode| {
        let mut peaks = rows.clone();
        if matches!(fit, Fit::Symmetric) {
            if mode != 1 {
                let method = if mode == 0 { Fit::Guard } else { fit };
                adjust(&mut peaks[0], &raw, 2, true, method);
                adjust(&mut peaks[1], jpeg, 0, true, method);
            }
        } else if mode != 0 {
            adjust(&mut peaks[0], &raw, 2, mode == 2, fit);
            adjust(&mut peaks[1], jpeg, 0, mode == 2, fit);
        }
        peaks
    })
}

fn adjust<T: Copy + Into<u16>>(
    rows: &mut [Vec<VerticalStripePeak>],
    image: &[T],
    bits: u32,
    trace: bool,
    fit: Fit,
) {
    for row in rows {
        for p in row.iter_mut() {
            let uv = [p.subpixel_col, f64::from(p.row)];
            let estimate = if trace {
                match fit {
                    Fit::Step => step_center(image, 1920, uv, bits),
                    Fit::Stereo => unreachable!("requires stereo_variants"),
                    Fit::Symmetric => symmetric_center(image, 1920, uv, bits),
                    Fit::Guard => guarded_center(image, 1920, uv, bits),
                    Fit::Trace => trace_center(image, 1920, uv, bits),
                }
            } else {
                capped(image, 1920, uv, bits)
            };
            if let Some(x) = estimate {
                p.subpixel_col = x;
            }
        }
        // Preserve original indices until source lookup has been built.
    }
}

#[test]
fn packed_sensor_order() {
    assert_eq!(unpack(&[0, 1, 2, 255], &[0b00011011]), [0, 5, 10, 1023]);
}

use std::collections::BTreeMap;

type PeakId = (u32, u64);

// Interpolate only the search seed. The peak itself must exist in the original row.
fn dense_row(raw: &[u16], [a, b]: [PeakId; 2], y: f64) -> Option<(PeakId, [f64; 2])> {
    let row = y.round();
    let [lo, hi] = [a, b].map(|p| f64::from(p.0));
    if !(lo.min(hi)..=lo.max(hi)).contains(&row) || (lo == hi && a != b) {
        return None;
    }
    let t = if lo == hi { 0. } else { (row - lo) / (hi - lo) };
    let seed = f64::from_bits(a.1) * (1. - t) + f64::from_bits(b.1) * t;
    if !seed.is_finite() || !(0.0..1920.).contains(&seed) {
        return None;
    }
    let center = capped(raw, 1920, [seed, row], 2)?;
    if (center - seed).abs() > 2. {
        return None;
    }
    let x = symmetric_center(raw, 1920, [center, row], 2)?;
    Some(((row as u32, center.to_bits()), [x, row]))
}
fn endpoint_counts(pairs: impl IntoIterator<Item = [PeakId; 2]>) -> BTreeMap<PeakId, usize> {
    let mut counts = BTreeMap::new();
    for [a, b] in pairs {
        *counts.entry(a).or_default() += 1;
        if a != b {
            *counts.entry(b).or_default() += 1;
        }
    }
    counts
}

// Offline two-pass probe. Only edit a uniquely owned pair in the clone;
// source indices stay in extraction order for the final rematch audit.
pub(super) fn stereo_variants(
    rows: &[Vec<Vec<VerticalStripePeak>>; 2],
    gray: &[u8],
    low: &[u8],
    jpeg: &[u8],
    masks: [&[scan_cal::board::DetectedBlob]; 2],
    cal: &scan_cal::model::ScannerCalibration,
) -> [[Vec<Vec<VerticalStripePeak>>; 2]; 3] {
    assert!(cal.frame_mapping.swap_cameras);
    assert_eq!(
        (cal.ir1_intrinsics.width, cal.ir2_intrinsics.width),
        (1920, 1920)
    );
    let raw = unpack(gray, low);
    let mut sym = rows.clone();
    adjust(&mut sym[0], &raw, 2, true, Fit::Symmetric);
    adjust(&mut sym[1], jpeg, 0, true, Fit::Symmetric);
    let mut corrected = sym.clone();
    let mut sorted = sym.clone();
    for row in sorted.iter_mut().flatten() {
        row.sort_by(|a, b| a.subpixel_col.total_cmp(&b.subpixel_col));
    }
    let (points, sources) =
        scan_cal::triangulate::joint_sources([&sorted[0], &sorted[1]], masks, cal, [135., 520.]);
    assert_eq!(points.len(), sources.len());
    let counts = endpoint_counts(sources.iter().map(|s| s.secondary));
    let id = |p: &VerticalStripePeak| (p.row, p.subpixel_col.to_bits());
    let lookup = sym.each_ref().map(|eye| {
        let mut map = BTreeMap::new();
        for (i, row) in eye.iter().enumerate() {
            for (j, p) in row.iter().enumerate() {
                map.entry(id(p))
                    .and_modify(|v| *v = None)
                    .or_insert(Some((i, j)));
            }
        }
        map
    });
    let flip = |u: f64| {
        if cal.frame_mapping.flip_x {
            1919. - u
        } else {
            u
        }
    };
    let mut shared = 0;
    let mut skipped = [0usize; 4];
    let mut gaps = BTreeMap::<u32, usize>::new();
    let mut evidence = [0usize; 9];
    let mut dense = Vec::new();
    let mut audit = [[0usize; 7]; 2];
    let mut hits = 0;
    let mut used = 0;
    for (point, s) in points.iter().zip(&sources) {
        let Some((i, j)) = lookup[1][&id(&s.primary)] else {
            skipped[0] += 1;
            continue;
        };
        let a = rows[1][i][j];
        let uv = [a.subpixel_col, f64::from(a.row)];
        let project = |x, y| {
            let plane = cal
                .laser_planes
                .iter()
                .find(|p| p.index == point.plane_index)?;
            let ray = scan_cal::geometry::undistort_pixel(
                flip(x),
                y,
                &cal.ir1_intrinsics,
                &cal.ir1_distortion,
            );
            let xyz = scan_cal::triangulate::intersect_ray_plane(ray, plane)?;
            let (px, py) = scan_cal::geometry::project_point(
                cal.ir1_to_ir2.transform_point(xyz),
                &cal.ir2_intrinsics,
                &cal.ir2_distortion,
            )?;
            Some((flip(px), py))
        };
        let Some((_, y)) = project(s.primary.subpixel_col, uv[1]) else {
            skipped[1] += 1;
            continue;
        };
        let [lo, hi] = s.secondary;
        *gaps.entry(lo.0.abs_diff(hi.0)).or_default() += 1;
        let dist = |k: PeakId| (f64::from(k.0) - y).abs();
        let key = if dist(lo) <= dist(hi) { lo } else { hi };
        // Independent audit, never write intermediate measurements into sparse rows.
        let group = usize::from(dist(key) > 0.75);
        audit[group][0] += 1;
        if let Some((peak, target)) = dense_row(&raw, s.secondary, y) {
            let left = step_evidence(jpeg, 1920, uv, 0);
            let right = step_evidence(&raw, 1920, target, 2);
            let both = left == Some(true) && right == Some(true);
            let confirmed = both && stereo_step(jpeg, &raw, 1920, uv, target, project).is_some();
            audit[group][1] += 1;
            audit[group][2] += usize::from(left.is_some() && right.is_some());
            audit[group][3] += usize::from(both);
            audit[group][4] += usize::from(confirmed);
            dense.push((group, peak, confirmed));
        }
        if dist(key) > 0.75 {
            skipped[2] += 1;
            continue;
        }
        let Some((k, l)) = lookup[0][&key] else {
            skipped[3] += 1;
            continue;
        };
        let b = rows[0][k][l];
        let is_shared = counts[&key] > 1;
        shared += usize::from(is_shared);
        // JPEG-major matrix, values missing / no step / step per eye.
        let class = |v: Option<bool>| v.map_or(0, |s| 1 + usize::from(s));
        let first = class(step_evidence(jpeg, 1920, uv, 0));
        let second = class(step_evidence(
            &raw,
            1920,
            [b.subpixel_col, f64::from(b.row)],
            2,
        ));
        evidence[3 * first + second] += 1;
        if first != 2 || second != 2 {
            continue;
        }
        if let Some([x, p]) = stereo_step(
            jpeg,
            &raw,
            1920,
            uv,
            [b.subpixel_col, f64::from(b.row)],
            project,
        ) {
            hits += 1;
            if !is_shared {
                corrected[1][i][j].subpixel_col = x;
                corrected[0][k][l].subpixel_col = p;
                used += 1;
            }
        }
    }
    assert_eq!(
        points.len(),
        skipped.iter().sum::<usize>() + evidence.iter().sum::<usize>()
    );
    let owners = endpoint_counts(dense.iter().map(|&(_, p, _)| [p, p]));
    for (group, peak, confirmed) in dense {
        if owners[&peak] == 1 {
            audit[group][5] += 1;
            audit[group][6] += usize::from(confirmed);
        }
    }
    assert_eq!(audit[1][0], skipped[2]);
    assert_eq!(
        audit[0][0] + audit[1][0] + skipped[0] + skipped[1],
        points.len()
    );
    eprintln!("DENSE_ROWS {audit:?}");
    eprintln!("EDGE_SKIP {skipped:?} gaps={gaps:?}");
    eprintln!("EDGE_EVIDENCE {evidence:?}");
    eprintln!(
        "EDGE_AUDIT matches={} shared_nearest={shared} confirmed={hits} used={used}",
        points.len()
    );
    [sym, rows.clone(), corrected]
}

type Key = (usize, u8, [usize; 2]);
fn paired(a: &[Option<Key>], b: &[Option<Key>]) -> [Vec<usize>; 2] {
    let [x, y] = [a, b].map(|list| {
        let mut ids = BTreeMap::new();
        for (i, key) in list.iter().enumerate() {
            if let Some(k) = key {
                ids.entry(*k).and_modify(|v| *v = None).or_insert(Some(i));
            }
        }
        ids
    });
    let (a, b) = x
        .into_iter()
        .filter_map(|(k, i)| Some((i?, (*y.get(&k)?)?)))
        .unzip();
    [a, b]
}

pub(super) fn compare(
    variants: [[Vec<Vec<VerticalStripePeak>>; 2]; 3],
    masks: [&[scan_cal::board::DetectedBlob]; 2],
    cal: &scan_cal::model::ScannerCalibration,
) -> (super::optical::Probes, [Vec<usize>; 2]) {
    let results = variants.map(|mut rows| {
        let mut indices = rows.each_ref().map(|eye| {
            let mut ids = BTreeMap::new();
            for (i, p) in eye.iter().flatten().enumerate() {
                ids.entry((p.row, p.subpixel_col.to_bits()))
                    .and_modify(|v| *v = None)
                    .or_insert(Some(i));
            }
            ids
        });
        if cal.frame_mapping.swap_cameras {
            indices.swap(0, 1);
        }
        for row in rows.iter_mut().flatten() {
            row.sort_by(|a, b| a.subpixel_col.total_cmp(&b.subpixel_col));
        }
        let (points, sources) =
            scan_cal::triangulate::joint_sources([&rows[0], &rows[1]], masks, cal, [135., 520.]);
        assert_eq!(points.len(), sources.len());
        let keys: Vec<_> = points
            .iter()
            .zip(sources)
            .map(|(p, s)| {
                let primary = indices[0][&(s.primary.row, s.primary.subpixel_col.to_bits())]?;
                let [a, b] = s.secondary.map(|key| indices[1][&key]);
                Some((primary, p.plane_index, [a?, b?]))
            })
            .collect();
        (points.into_iter().map(|p| p.point_mm).collect(), keys)
    });
    let common = paired(&results[0].1, &results[2].1);
    (results.map(|r| r.0), common)
}

#[test]
fn split_requires_both_secondary_rows_and_plane() {
    let keys = [(0, 3, [1, 2]), (1, 4, [3, 4]), (2, 5, [6, 7])];
    let alt = [(2, 6, [6, 7]), (1, 4, [3, 5]), keys[0]];
    assert_eq!(paired(&keys.map(Some), &alt.map(Some)), [vec![0], vec![2]]);
    assert_eq!(
        paired(&[None, Some(keys[0]), Some(keys[0])], &[Some(keys[0])]),
        [Vec::<usize>::new(), Vec::<usize>::new()]
    );
}
