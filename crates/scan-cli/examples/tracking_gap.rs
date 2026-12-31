//! Offline-Diagnose für capture-2212369-132750071593, siehe raptor-tracking-replay-0.12.md.
#[path = "tracking_gap/bundle.rs"]
mod bundle;
#[path = "tracking_gap/multiview.rs"]
mod multiview;
#[path = "tracking_gap/optical.rs"]
mod optical;
#[path = "tracking_gap/trace.rs"]
mod trace;
use scan_cal::capture::{ACTIVE_CALIBRATION_RECORD_ID, decode_active_calibration};
use scan_compute::{ComputeProfile, DepthPipeline};
use scan_driver::transport::raptor_bulk::ir2::Decoder;
use scan_io::{
    derived::{DerivedReader, Registration},
    raw_recording::{CaptureTiming, RawReader, SessionEventRecord, SessionPhase, StreamKind},
};
use scan_slam::{BlobTrackSet, GlobalMarkerMap, MarkerMapMatch, RelocTracker, RelocTuning};
use std::{collections::BTreeMap, fs::File, io::BufReader, path::PathBuf};

use scan_slam::tracker::SpatialPointGrid;

#[derive(Default, Debug)]
struct Overlap {
    // Strict radii 0.1 / 0.25 / 0.5 / 1 mm, then all points (including misses).
    counts: [usize; 5],
    frames: usize,
}
impl Overlap {
    fn add(&mut self, grid: &SpatialPointGrid, reference: &[[f64; 3]], points: &[[f64; 3]]) {
        self.frames += 1;
        self.counts[4] += points.len();
        for &p in points {
            assert!(p.iter().all(|v| v.is_finite()));
            if let Some((_, d2)) = grid.nearest_within(reference, p, 1.) {
                for (i, r) in [0.1, 0.25, 0.5, 1.].into_iter().enumerate() {
                    self.counts[i] += usize::from(d2 < r * r);
                }
            }
        }
    }
}

// Fixed windows specific to capture 132750071593. All coordinates in the
// replay marker frame (archived poses include a separate CAD transform).
#[derive(Default)]
struct SurfaceCheck {
    reference: Vec<[f64; 3]>,
    grid: Option<SpatialPointGrid>,
    scores: BTreeMap<(&'static str, i32), Overlap>,
}
impl SurfaceCheck {
    fn observe(&mut self, seq: u32, archived: bool, pose: scan_slam::Pose3, local: &[[f32; 3]]) {
        let world: Vec<_> = local
            .iter()
            .map(|p| pose.transform_point(p.map(f64::from)))
            .collect();
        assert!(world.iter().flatten().all(|x| x.is_finite()));
        if seq < 1252 && archived {
            assert!(self.grid.is_none());
            self.reference.extend(world);
            return;
        }
        let label = match seq {
            1252..=1386 if !archived => "recovered",
            1387..=1414 if archived => "control",
            _ => return,
        };
        assert!(!self.reference.is_empty());
        let grid = self
            .grid
            .get_or_insert_with(|| SpatialPointGrid::build(&self.reference, 1.));
        for shift in [-1, 0, 1] {
            let shifted: Vec<_> = world
                .iter()
                .map(|&[x, y, z]| [x, y, z + f64::from(shift)])
                .collect();
            self.scores
                .entry((label, shift))
                .or_default()
                .add(grid, &self.reference, &shifted);
        }
    }
}

#[test]
fn overlap_counts_unmatched_points_and_detects_displacement() {
    let reference = [[0., 0., 0.], [2., 0., 0.]];
    let grid = scan_slam::tracker::SpatialPointGrid::build(&reference, 1.);
    let points = [[0., 0., 0.], [2., 0., 0.], [9., 0., 0.]];
    let mut scores = Overlap::default();
    scores.add(&grid, &reference, &points);
    assert_eq!(scores.counts, [2, 2, 2, 2, 3]);
    scores.add(
        &grid,
        &reference,
        &points.map(|[x, y, z]| [x, y, z + 0.375]),
    );
    assert_eq!(scores.counts, [2, 2, 4, 4, 6]);
}

fn main() -> std::io::Result<()> {
    let path = PathBuf::from(
        std::env::args_os()
            .nth(1)
            .expect("tracking_gap DATEI.raptor-raw"),
    );
    let mut der = DerivedReader::open(BufReader::new(File::open(
        path.with_extension("raptor-derv"),
    )?))?;
    assert_eq!(path.file_name().unwrap(), der.reference.name.as_str());
    // All Derived frames must share the same verified ACTCAL01 payload.
    let fixed_cal = std::cell::OnceCell::new();
    let mut multi = std::env::args_os()
        .any(|a| a == "--multiview")
        .then(multiview::Audit::default);
    if multi.is_some() {
        assert_eq!(std::env::args_os().count(), 3, "use --multiview alone");
        assert_eq!(path.metadata()?.len(), der.reference.size_bytes);
    }
    let mut surface = std::env::args_os()
        .any(|a| a == "--surface-check")
        .then(SurfaceCheck::default);
    let mut audit = std::env::args_os()
        .any(|a| a == "--bundle")
        .then(bundle::Audit::default);
    assert!(
        audit.is_none() || surface.is_some(),
        "--bundle requires --surface-check"
    );
    if surface.is_some() {
        assert_eq!(path.file_stem().unwrap(), "capture-2212369-132750071593");
    }
    let mut local = BTreeMap::new();
    let mut frames = BTreeMap::new();
    let mut sha = None;
    while let Some((rec, laser)) = der.next_observed()? {
        let f = rec.frame().unwrap();
        let e = laser.unwrap();
        if let Some(check) = &mut multi {
            check.add(f, &e);
        }
        assert_eq!(
            *sha.get_or_insert(e.calibration_sha256),
            e.calibration_sha256
        );
        assert!(
            frames
                .insert(
                    f.frame_seq,
                    (
                        f.timestamp_us,
                        e.ir2_seq,
                        e.ir2_timestamp_us,
                        e.registration,
                        f.points.len()
                    )
                )
                .is_none()
        );
        if surface.is_some() && f.frame_seq <= 1414 {
            local.insert(f.frame_seq, f.points.clone());
        }
    }
    eprintln!("ACTCAL01 SHA-256 laut Derived: {:02x?}", sha.unwrap());
    let mut reader = RawReader::open(BufReader::new(File::open(path)?))?;
    let mut decoder = Decoder::default();
    let mut pending = BTreeMap::new();
    let trace = std::env::args_os().any(|a| a == "--trace-check");
    let guard = std::env::args_os().any(|a| a == "--trace-guard");
    let step = std::env::args_os().any(|a| a == "--trace-step");
    let symmetric = std::env::args_os().any(|a| a == "--trace-symmetric");
    let stereo_step = std::env::args_os().any(|a| a == "--trace-stereo-step");
    let trace_fit = match (guard, step, symmetric, stereo_step) {
        (false, false, false, false) => trace::Fit::Trace,
        (true, false, false, false) if trace => trace::Fit::Guard,
        (false, true, false, false) if trace => trace::Fit::Step,
        (false, false, true, false) if trace => trace::Fit::Symmetric,
        (false, false, false, true) if trace => trace::Fit::Stereo,
        _ => panic!("Use --trace-check with at most one trace fit option"),
    };
    let optical = std::env::args_os().any(|a| a == "--optical-check");
    assert!(!trace || (!optical && audit.is_some()));
    assert!(
        !optical || surface.is_some(),
        "--optical-check requires --surface-check"
    );
    let mut optics = BTreeMap::<_, optical::Audit>::new();
    let mut optical_probes = BTreeMap::new();
    let mut common = BTreeMap::new();
    let mut cal = None;
    let mut start = None;
    let pipe = DepthPipeline::cpu_reference(ComputeProfile::default());
    let mut lt = BlobTrackSet::new();
    let mut rt = BlobTrackSet::new();
    let mut memory = Vec::new();
    let mut map = GlobalMarkerMap::new();
    let unique = std::env::args_os().any(|a| a == "--unique");
    let temporal = std::env::args_os().any(|a| a == "--temporal");
    let mut sparse = scan_slam::reloc::SparseRecovery::default();
    let calibrated = std::env::args_os().any(|a| a == "--stereo-view");
    let mut prior: Option<scan_slam::Pose3> = None;
    let mut misses = 0;
    let mut last = None;
    let mut round = 0;
    let mut reloc = RelocTracker::new(RelocTuning {
        confirm_hits: 2,
        max_dt_mm: 25.,
        max_ang_deg: 12.,
        global_interval_us: 140000,
    });
    if multi.is_some() {
        println!(
            "seq,index,row,old,new,gap_px,view_a,view_b,also_1mm,x_mm,y_mm,z_mm,minus2,plus2,delta_mm"
        );
    } else {
        println!(
            "seq,us,archiv,punkte,ir1,ir2,stereo,karte,referenzen,treffer,rms,pose,suche,kandidat,restbloecke,pool,global_treffer,global_rms"
        );
    }
    while let Some(rec) = reader.next_record()? {
        match rec.kind {
            StreamKind::CalibBlob if rec.sequence == ACTIVE_CALIBRATION_RECORD_ID => {
                if multi.is_some() {
                    use sha2::{Digest, Sha256};
                    let digest: [u8; 32] = Sha256::digest(&rec.payload).into();
                    assert_eq!(Some(digest), sha, "wrong RAW calibration");
                }
                cal = Some(decode_active_calibration(&rec.payload).unwrap());
                continue;
            }
            StreamKind::SessionEvent
                if SessionEventRecord::decode(&rec.payload)?.phase == SessionPhase::Resume =>
            {
                start = Some(rec.timestamp_us);
                continue;
            }
            StreamKind::Ir1 | StreamKind::Ir2 => {}
            _ => continue,
        }
        let timing = reader.next_record()?.unwrap();
        assert_eq!(timing.kind, StreamKind::CaptureTiming);
        let clock = CaptureTiming::decode(&timing.payload)?;
        assert_eq!((clock.stream, clock.sequence), (rec.kind, rec.sequence));
        let pts = clock.uvc_pts.unwrap();
        let mut low = None;
        let gray = if rec.kind == StreamKind::Ir2 {
            match decoder.decode(&rec.payload, pts) {
                Ok(image) => image,
                Err(err) => {
                    let source = frames.iter().find(|(_, f)| f.1 == rec.sequence);
                    let msg = format!("IR2 #{} PTS {pts}, Derived {source:?}: {err}", rec.sequence);
                    if multi.is_none()
                        || source.is_some_and(|(_, f)| f.3 != Registration::Unavailable)
                    {
                        return Err(std::io::Error::new(std::io::ErrorKind::InvalidData, msg));
                    }
                    eprintln!("UNTRACKED_DECODE_ERROR {msg}");
                    // Consume this exact PTS without ever using it for geometry.
                    Vec::new()
                }
            }
        } else if optical || trace || multi.is_some() {
            let (g, bits) =
                scan_driver::rle::extract_gray8_with_low2_from_rle(&rec.payload, 1920, 1200)
                    .unwrap();
            low = Some(bits);
            g
        } else {
            scan_driver::rle::extract_gray8_from_rle(&rec.payload, 1920, 1200).unwrap()
        };
        let Some(t0) = start else { continue };
        let item = (rec.kind, rec.sequence, rec.timestamp_us, gray, low);
        let Some(other) = pending.remove(&pts) else {
            pending.insert(pts, item);
            assert!(pending.len() < 16);
            continue;
        };
        let (l, r) = if rec.kind == StreamKind::Ir1 {
            (item, other)
        } else {
            (other, item)
        };
        assert_eq!((l.0, r.0), (StreamKind::Ir1, StreamKind::Ir2));
        // Der Direkttransport setzt für beide Augen die spätere Empfangszeit.
        let (seq, t) = (l.1, l.2.max(r.2));
        let us = t - t0;
        if us < 0 {
            continue;
        }
        let Some(&(time, right, tr, reg, points)) = frames.get(&seq) else {
            eprintln!(
                "IR1 #{seq} at {us} us has no Derived counterpart; excluded from paired comparison"
            );
            sparse.reset();
            continue;
        };
        assert_eq!((time, right, tr), (t, r.1, t));
        let c = cal.as_ref().unwrap();
        if let Some(check) = &mut multi {
            if r.3.is_empty() {
                assert_eq!(reg, Registration::Unavailable);
                continue;
            }
            let fixed = fixed_cal.get_or_init(|| c.clone());
            check.observe(seq, fixed, &pipe, &l.3, l.4.as_ref().unwrap(), &r.3);
            continue;
        }
        if optical && seq <= 1414 {
            let mut rows = pipe.extract_stripes_stereo(&l.3, &r.3, 1920, 1200).unwrap();
            pipe.refine_ir1_10bit(&mut rows[0], &l.3, l.4.as_ref().unwrap(), 1920, 1200)
                .unwrap();
            let window = match seq {
                0..=1251 => "before",
                1252..=1386 => "gap",
                _ => "after",
            };
            let candidates = optics
                .entry(window)
                .or_default()
                .observe(c, &rows, &local[&seq]);
            if seq >= 1252 {
                optical_probes.insert(seq, candidates);
            }
        }
        if calibrated {
            map.set_stereo_visibility(Some(c));
        }
        let a = pipe.detect_blobs(&l.3, 1920, 1200, Some(c));
        let b = pipe.detect_blobs(&r.3, 1920, 1200, Some(c));
        if trace && (1252..=1414).contains(&seq) {
            let mut rows = pipe.extract_stripes_stereo(&l.3, &r.3, 1920, 1200).unwrap();
            let low = l.4.as_ref().unwrap();
            pipe.refine_ir1_10bit(&mut rows[0], &l.3, low, 1920, 1200)
                .unwrap();
            let variants = if matches!(trace_fit, trace::Fit::Stereo) {
                trace::stereo_variants(&rows, &l.3, low, &r.3, [&a, &b], c)
            } else {
                trace::variants(&rows, &l.3, low, &r.3, trace_fit)
            };
            let (probes, paired) = trace::compare(variants, [&a, &b], c);
            common.insert(seq, paired);
            optical_probes.insert(seq, probes);
        }
        let ai = lt.update(&a.iter().map(|m| (m.u, m.v)).collect::<Vec<_>>());
        let bi = rt.update(&b.iter().map(|m| (m.u, m.v)).collect::<Vec<_>>());
        let pairs = pipe.triangulate_markers_sized(&a, &ai, &b, &bi, &memory, c);
        if !a.is_empty() && !b.is_empty() {
            memory = pairs.iter().map(|p| (ai[p.left], bi[p.right])).collect();
        }
        let xyz: Vec<_> = pairs.iter().map(|p| p.marker.position_mm).collect();
        let diam: Vec<_> = pairs.iter().map(|p| p.marker.diameter_mm).collect();
        let global = !map.is_empty() && prior.is_none();
        // Vor der Schätzung: Abstand zum nächsten Kartenpunkt ohne Durchmesserfilter.
        if (1249..=1251).contains(&seq)
            && let Some(pose) = prior
        {
            for (&p, d) in xyz.iter().zip(&diam) {
                let w = pose.transform_point(p);
                let (j, dist) = map
                    .markers_world
                    .iter()
                    .enumerate()
                    .map(|(j, q)| {
                        (
                            j,
                            w.iter()
                                .zip(q)
                                .map(|(a, b)| (a - b).powi(2))
                                .sum::<f64>()
                                .sqrt(),
                        )
                    })
                    .min_by(|a, b| a.1.total_cmp(&b.1))
                    .unwrap();
                eprintln!(
                    "{seq}: nächster Marker {j}, Abstand {dist:.3} mm, Durchmesser {d:.2} / {:.2} mm",
                    map.diameters_world[j]
                );
            }
        }
        let mut search = false;
        let mut pool = 0;
        let mut raw_hits = 0;
        let mut raw_rms = f64::NAN;
        let fit = if a.is_empty() || b.is_empty() {
            None
        } else if global {
            search = sparse.pending() || reloc.pending() || reloc.global_search_due(t, 140000);
            let extra = [0, 8, 24, 64][round];
            let view = (search && extra > 0).then(|| map.recovery_view(extra));
            let m = view.as_ref().unwrap_or(&map);
            if search {
                pool = (0..m.len())
                    .filter(|&i| m.is_reference_candidate(i))
                    .count();
            }
            let eligible = |x: &MarkerMapMatch| {
                (x.matched_known >= 6 && x.rms_mm <= 0.65)
                    || x.matched_indices
                        .iter()
                        .all(|&i| map.is_reference_candidate(i))
            };
            let mut probe = None;
            let hit = reloc.step(
                t,
                |p| {
                    m.verify_relocalize_with_diameters(&xyz, Some(&diam), p, 2.5, 4)
                        .filter(eligible)
                },
                || {
                    m.localize_with_prior(&xyz, Some(&diam), None, None, 2.5, 2.5, 4)
                        .inspect(|x| {
                            raw_hits = x.matched_known;
                            raw_rms = x.rms_mm;
                            if temporal {
                                probe = Some(x.clone());
                            }
                        })
                        .filter(eligible)
                },
            );
            let hit = if hit.is_some() || reloc.pending() || !temporal {
                sparse.reset();
                hit
            } else {
                if sparse.pending() && probe.is_none() {
                    probe = m.localize_with_prior(&xyz, Some(&diam), None, None, 2.5, 2.5, 4);
                }
                match probe {
                    Some(x) => {
                        let locked = if unique {
                            sparse.observe_unique(t, &x, &m.markers_world)
                        } else {
                            sparse.observe(t, &x)
                        };
                        locked.then_some(x)
                    }
                    None => {
                        sparse.reset();
                        None
                    }
                }
            };
            if search && !reloc.pending() && !sparse.pending() && xyz.len() >= 4 {
                round = (round + 1).min(3);
            }
            hit
        } else {
            round = 0;
            map.prune_dead_markers();
            map.track_local_with_prior(&xyz, Some(&diam), prior, None, 2.5, 2.5, 3, 8.)
        };
        if let Some(m) = &fit {
            if !global {
                map.observe_stereo(|i| {
                    let p = pairs.get(i)?;
                    Some((
                        p.reprojection_rms_px?,
                        (1. - (a[p.left].circularity - b[p.right].circularity).abs()).clamp(0., 1.),
                    ))
                });
            }
            if let Some(check) = &mut surface
                && seq <= 1414
            {
                if let Some(audit) = &mut audit {
                    audit.record(
                        seq,
                        reg == Registration::Marker,
                        m,
                        &map.markers_world,
                        &xyz,
                    );
                }
                check.observe(seq, reg == Registration::Marker, m.pose, &local[&seq]);
            }
            if (1387..=1414).contains(&seq) {
                // Compare both fits at fixed locations, not just camera translation.
                let probes = [
                    [0., 0., 275.],
                    [50., 0., 275.],
                    [0., 50., 275.],
                    [0., 0., 325.],
                ];
                eprintln!(
                    "CHECK {seq} {:?}",
                    probes.map(|p| m.pose.transform_point(p))
                );
            }
            prior = Some(m.pose);
            last = Some(t);
        }
        let pose = last.is_some_and(|x| t - x <= 40000);
        if pose {
            misses = 0;
        } else {
            misses += 1;
            if misses >= 15 && !map.is_empty() {
                prior = None;
                map.clear_pending();
            }
        }
        let refs = (0..map.len())
            .filter(|&i| map.is_reference_candidate(i))
            .count();
        println!(
            "{seq},{us},{},{points},{},{},{},{},{refs},{},{:.4},{},{},{},{},{pool},{raw_hits},{raw_rms:.4}",
            u8::from(reg == Registration::Marker),
            a.len(),
            b.len(),
            pairs.len(),
            map.len(),
            fit.as_ref().map_or(0, |m| m.matched_known),
            fit.map_or(f64::NAN, |m| m.rms_mm),
            u8::from(pose),
            u8::from(search),
            u8::from(reloc.pending()),
            decoder.pending_blocks()
        );
        if us >= 21500000
            && let Some(check) = &surface
        {
            eprintln!(
                "SURFACE reference={} {:?}",
                check.reference.len(),
                check.scores
            );
        }
        if us >= 21500000
            && let Some(audit) = &audit
        {
            audit.report(&local, &optical_probes, trace, trace_fit, &common);
        }
        if us >= 21500000 {
            if optical {
                eprintln!("OPTICAL {optics:?}");
            }
            return Ok(());
        }
    }
    if let Some(check) = multi {
        eprintln!("Unpaired PTS at EOF: {}", pending.len());
        check.finish();
        return Ok(());
    }
    panic!("Analysefenster unvollständig")
}
