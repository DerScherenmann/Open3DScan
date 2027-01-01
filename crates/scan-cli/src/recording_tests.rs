use super::*;
use scan_cal::*;
use scan_io::raw_recording::RawWriter;

#[path = "recording_tests/calibration_ab.rs"]
mod calibration_ab;
#[path = "recording_tests/v4l2.rs"]
mod v4l2;

use scan_cal::triangulate::{PeakOutcome, PeakStage, trace_joint};

#[derive(Default)]
struct PrecisionChanges {
    stages: std::collections::BTreeMap<(u8, PeakStage), [usize; 2]>,
    rows: std::collections::BTreeMap<(u8, u32), [usize; 2]>,
    switches: usize,
}
impl PrecisionChanges {
    fn record(&mut self, row: u32, a: PeakOutcome, b: PeakOutcome) {
        use PeakStage::Accepted;
        let (plane, stage, index) = match (a.0, b.0) {
            (Accepted, Accepted) => {
                self.switches += usize::from(a.1 != b.1);
                return;
            }
            (Accepted, stage) => (a.1.unwrap(), stage, 0),
            (stage, Accepted) => (b.1.unwrap(), stage, 1),
            _ => return,
        };
        self.stages.entry((plane, stage)).or_default()[index] += 1;
        self.rows.entry((plane, row)).or_default()[index] += 1;
    }
    fn report(&self, before: usize, after: usize) {
        let [lost, gained] = [0, 1].map(|i| self.stages.values().map(|n| n[i]).sum::<usize>());
        assert_eq!(before + gained, after + lost);
        eprintln!(
            "BITS lost={lost} gained={gained} switches={} rows={}",
            self.switches,
            self.rows.len()
        );
        for ((plane, stage), counts) in &self.stages {
            eprintln!("BITS_STAGE {plane} {stage:?} {} {}", counts[0], counts[1]);
        }
        for ((plane, row), [lost, gained]) in &self.rows {
            eprintln!("BITS_ROW {plane} {row} {lost} {gained}");
        }
    }
}

#[test]
fn precision_changes_separate_gains_losses_and_relabeling() {
    use scan_cal::triangulate::PeakStage::*;
    let mut changes = PrecisionChanges::default();
    let hit = (Accepted, Some(3));
    let miss = (Residual, None);
    changes.record(100, hit, miss);
    changes.record(100, miss, hit);
    changes.record(101, hit, (Accepted, Some(4)));
    changes.record(102, miss, (Support, None));
    assert_eq!(changes.stages[&(3, Residual)], [1, 1]);
    assert_eq!(changes.rows[&(3, 100)], [1, 1]);
    assert_eq!(changes.rows.len(), 1);
    assert_eq!(changes.switches, 1);
}

#[test]
fn lines_v2_never_falls_back_to_legacy_without_direct_pts() {
    let raw = std::env::temp_dir().join(format!("lines-{}.raptor-raw", std::process::id()));
    let mut writer = RawWriter::create(File::create(&raw).unwrap()).unwrap();
    for (kind, payload) in [
        (
            StreamKind::CaptureConfig,
            b"\x01\x00\x00RC-CAPTURE-1\n\x0f\nlaser_geometry=lines-v2\n".to_vec(),
        ),
        (
            StreamKind::CalibBlob,
            active_payload(&fixture_calibration()),
        ),
        (StreamKind::Ir1, vec![0; 128 * 64]),
    ] {
        writer
            .write_record(&RawRecord {
                kind,
                width: 128,
                height: 64,
                fourcc: u32::from_le_bytes(*b"GREY"),
                sequence: scan_cal::capture::ACTIVE_CALIBRATION_RECORD_ID,
                timestamp_us: 1,
                payload,
            })
            .unwrap();
    }
    writer.write_end_record(2).unwrap();
    writer.flush().unwrap();
    let err = process(&[
        raw.display().to_string(),
        raw.with_extension("ply").display().to_string(),
    ])
    .unwrap_err();
    std::fs::remove_file(raw).unwrap();
    assert!(err.contains("lines-v2 requires direct"), "{err}");
}

#[test]
fn replay_geometry_uses_only_exact_recorded_tags() {
    let mut geometry = LaserGeometry::default();
    geometry
        .update(b"settings=laser_geometry=lines-v2\nlaser_geometry=lines-v20")
        .unwrap();
    assert_eq!(geometry, LaserGeometry::Legacy);
    geometry
        .update(b"settings=x\nlaser_geometry=joint-v1\n")
        .unwrap();
    assert_eq!(geometry, LaserGeometry::Joint);
    assert!(geometry.update(b"laser_geometry=lines-v2").is_err());
    let mut lines = LaserGeometry::default();
    lines.update(b"laser_geometry=lines-v2\n").unwrap();
    lines.update(b"settings=updated").unwrap();
    assert_eq!(lines, LaserGeometry::Lines);
    assert!(lines.update(b"laser_geometry=profile-v3").is_err());
}

#[test]
fn comparison_does_not_treat_input_as_an_output_file() {
    let err = process(&[
        "--compare-lines".into(),
        "missing.raptor-raw".into(),
        "out.ply".into(),
    ])
    .unwrap_err();
    assert!(err.contains("--compare-lines"), "{err}");
}

#[test]
fn v4l_replay_uses_kernel_clock_and_rejects_mismatched_metadata() {
    let mut geometry = LaserGeometry::default();
    geometry.update(b"laser_geometry=v4l2-centroid-10\n").unwrap();
    assert_eq!(geometry, LaserGeometry::V4lCentroid);
    let image = RawRecord {
        kind: StreamKind::Ir2, sequence: 22, timestamp_us: 3000,
        width: 1920, height: 1200, fourcc: u32::from_le_bytes(*b"MJPG"), payload: vec![1],
    };
    for sequence in [22, 23] {
        let mut time = CaptureTiming {
            stream: image.kind, sequence, host_receipt_us: 3200,
            transport_timestamp_us: 3000, transport_flags: 0x2000, v4l2_pts: None, uvc_pts: None,
        }.to_record();
        time.payload[0] = 3;
        time.payload.extend_from_slice(&0u32.to_le_bytes());
        let mut bytes = vec![];
        let mut w = RawWriter::create(&mut bytes).unwrap();
        w.write_record(&image).unwrap();
        w.write_record(&time).unwrap();
        w.write_end_record(3310).unwrap();
        drop(w);
        let first = replay_records(RawReader::open(bytes.as_slice()).unwrap()).next().unwrap();
        if sequence == 22 {
            let (r, direct, v4l) = first.unwrap();
            assert_eq!(r.timestamp_us, 3000);
            assert_eq!((direct, v4l), (None, Some((0x2000, Some(0)))));
        } else {
            assert!(first.is_err());
        }
    }
}

#[test]
fn direct_replay_rejects_misattributed_timing_before_decoding() {
    let raw =
        std::env::temp_dir().join(format!("cli-bad-timing-{}.raptor-raw", std::process::id()));
    let mut writer = RawWriter::create(File::create(&raw).unwrap()).unwrap();
    let timing = scan_io::raw_recording::CaptureTiming {
        stream: StreamKind::Ir2,
        sequence: 7,
        host_receipt_us: 10,
        transport_timestamp_us: 10,
        transport_flags: 0,
        uvc_pts: Some(123),
        v4l2_pts: None,
    };
    for (kind, sequence, payload) in [
        (StreamKind::CaptureConfig, 0, vec![1, 0, 1]),
        (
            StreamKind::CalibBlob,
            0xffff_fffe,
            active_payload(&fixture_calibration()),
        ),
        (StreamKind::Ir1, 7, vec![]),
    ] {
        writer
            .write_record(&RawRecord {
                kind,
                sequence,
                payload,
                width: 1920,
                height: 1200,
                fourcc: u32::from_le_bytes(*b"MJPG"),
                timestamp_us: 10,
            })
            .unwrap();
    }
    writer.write_record(&timing.to_record()).unwrap();
    writer.write_end_record(100).unwrap();
    drop(writer);
    let error = process(&[
        raw.to_string_lossy().into_owned(),
        raw.to_string_lossy().into_owned(),
    ])
    .unwrap_err();
    std::fs::remove_file(raw).unwrap();
    assert!(error.contains("CaptureTiming"), "{error}");
}

#[test]
#[ignore = "private §19 capture; set SCAN_IR2_RAW"]
fn direct_replay_excludes_preview_and_wrong_pts() {
    let file = File::open(std::env::var_os("SCAN_IR2_RAW").unwrap()).unwrap();
    let mut reader = RawReader::open(BufReader::new(file)).unwrap();
    let path = std::env::temp_dir().join(format!("cli-preview-{}.raptor-raw", std::process::id()));
    let mut writer = RawWriter::create(File::create_new(&path).unwrap()).unwrap();
    let mut frames = 0;
    while let Some(mut rec) = reader.next_record().unwrap() {
        if rec.kind == StreamKind::CaptureTiming {
            frames += 1;
            if frames == 4 {
                // Same host time window, different device presentation tick.
                rec.payload[28] ^= 1;
            }
        }
        writer.write_record(&rec).unwrap();
        if frames == 2 && rec.kind == StreamKind::CaptureTiming {
            writer
                .write_record(&RawRecord {
                    kind: StreamKind::SessionEvent,
                    payload: vec![1, 0, 0],
                    ..rec
                })
                .unwrap();
        }
        if frames == 4 {
            break;
        }
    }
    writer.write_end_record(i64::MAX).unwrap();
    drop(writer);
    let input = path.to_string_lossy().into_owned();
    let error = process(&[input.clone(), input]).unwrap_err();
    std::fs::remove_file(path).unwrap();
    assert!(error.contains("pairs=0,"), "{error}");
}

#[test]
#[ignore = "private §19 capture; set SCAN_IR2_RAW"]
fn three_slips_replay_all_right_images_across_pauses_and_bad_left() {
    let file = File::open(std::env::var_os("SCAN_IR2_RAW").unwrap()).unwrap();
    let reader = RawReader::open(BufReader::new(file)).unwrap();
    let mut replay = DirectReplay::default();
    let mut active = Vec::new();
    let mut bad_left = 0;
    let mut right_count = 0;
    for record in replay_records(reader) {
        let (rec, pts, _) = record.unwrap();
        if rec.kind == StreamKind::SessionEvent {
            let phase = SessionEventRecord::decode(&rec.payload).unwrap().phase;
            replay.boundary(phase, rec.timestamp_us);
            if phase == SessionPhase::Resume {
                active.push(0);
            }
        }
        let Some(pts) = pts else { continue };
        let seq = rec.sequence;
        let kind = rec.kind;
        let Ok(gray) = replay.decode(&rec, pts) else {
            assert_eq!(kind, StreamKind::Ir1);
            bad_left += 1;
            continue;
        };
        if kind == StreamKind::Ir2 {
            right_count += 1;
            let expected = [1321, 1464, 2538].iter().filter(|&&s| seq >= s).count();
            assert_eq!(replay.right.pending_blocks(), expected, "IR2 #{seq}");
        }
        if replay.pair(pts, ir_packet(&rec, gray, true)).is_some() {
            *active.last_mut().unwrap() += 1;
        }
    }
    assert_eq!((right_count, bad_left), (2590, 6));
    assert_eq!(active, [542, 315, 127]);
}

#[test]
fn direct_pairs_use_pts_and_later_receipt_without_crossing_pauses() {
    let packet = |kind, sequence, timestamp_us| {
        ir_packet(
            &RawRecord {
                kind,
                sequence,
                timestamp_us,
                width: 1920,
                height: 1200,
                fourcc: u32::from_le_bytes(*b"MJPG"),
                payload: Vec::new(),
            },
            vec![],
            true,
        )
    };
    let mut replay = DirectReplay::default();
    let left = |time| packet(StreamKind::Ir1, 41, time);
    let right = |time| packet(StreamKind::Ir2, 17, time);
    let mut trial = DirectReplay::default();
    assert!(trial.pair_with_low(5, left(1), Some(vec![5])).is_none());
    assert!(trial.pair_with_low(6, left(2), Some(vec![6])).is_none());
    assert_eq!(
        trial.pair_with_low(6, right(3), None).unwrap().1,
        Some(vec![6])
    );
    assert_eq!(
        trial.pair_with_low(5, right(4), None).unwrap().1,
        Some(vec![5])
    );
    assert!(trial.pair_with_low(7, right(5), None).is_none());
    assert_eq!(
        trial.pair_with_low(7, left(6), Some(vec![7])).unwrap().1,
        Some(vec![7])
    );
    assert!(replay.pair(u32::MAX, left(1)).is_none());
    assert!(replay.pair(0, right(1)).is_none());
    let pair = replay.pair(0, left(10_000)).unwrap();
    assert!(matches!(
        pair.ir1,
        SessionPacket::Ir1 {
            sequence: 41,
            timestamp_us: 10_000,
            ..
        }
    ));
    assert!(matches!(
        pair.ir2,
        SessionPacket::Ir2 {
            sequence: 17,
            timestamp_us: 10_000,
            ..
        }
    ));
    replay.boundary(SessionPhase::Pause, 20_000);
    replay.boundary(SessionPhase::Resume, 30_000);
    assert!(replay.pair(u32::MAX, right(30_001)).is_none());
    replay.boundary(SessionPhase::Stop, 40_000);
    assert!(replay.pair(1, left(40_001)).is_none());
    assert!(replay.pair(1, right(40_002)).is_none());
}

#[test]
fn support_audit_distinguishes_refinement_from_peak_switch() {
    let key = |x: f64| (30u32, x.to_bits());
    let cols = std::collections::BTreeMap::from([(key(8.), 8.01), (key(9.), 9.02)]);
    let old = [key(8.), key(9.)];
    assert!(same_support(old, [key(8.01), key(9.02)], &cols));
    assert!(!same_support(old, [key(8.01); 2], &cols));
    assert!(!same_support(
        old,
        [(31, 8.01f64.to_bits()), key(9.02)],
        &cols
    ));
}

fn same_support(
    old: [(u32, u64); 2],
    new: [(u32, u64); 2],
    cols: &std::collections::BTreeMap<(u32, u64), f64>,
) -> bool {
    old.map(|key| (key.0, cols[&key].to_bits())) == new
}

/// Split by sampled frame, never by the number of returns in this track.
fn holdout<const N: usize>(
    rows: &[(usize, [f64; N])],
    split: usize,
    minimum: usize,
) -> Option<[[f64; N]; 3]> {
    if minimum < 2
        || rows.windows(2).any(|p| p[0].0 >= p[1].0)
        || rows.iter().any(|(_, z)| z.iter().any(|x| !x.is_finite()))
    {
        return None;
    }
    let (a, b) = rows.split_at(rows.partition_point(|r| r.0 < split));
    if a.len().min(b.len()) < minimum {
        return None;
    }
    let n = b.len() as f64;
    let mut scores = [[0.; N]; 3];
    for i in 0..N {
        let early = a.iter().map(|(_, z)| z[i]).sum::<f64>() / a.len() as f64;
        let late = b.iter().map(|(_, z)| z[i]).sum::<f64>() / n;
        let ss = |center: f64| b.iter().map(|(_, z)| (z[i] - center).powi(2)).sum::<f64>();
        scores[0][i] = (ss(late) / (n - 1.)).sqrt();
        scores[1][i] = (late - early).abs();
        scores[2][i] = (ss(early) / n).sqrt();
    }
    Some(scores)
}
#[test]
fn holdout_separates_drift_from_scatter_and_respects_frame_gaps() {
    let rows = [(0, [1.; 3]), (2, [3.; 3]), (3, [5.; 3]), (5, [5.; 3])];
    let [sd, drift, rms] = holdout(&rows, 3, 2).unwrap();
    assert_eq!(sd, [0.; 3]);
    assert_eq!(drift, [3.; 3]);
    assert_eq!(rms, [3.; 3]);
    assert!(holdout(&rows, 2, 2).is_none());
    assert!(holdout(&rows[..3], 3, 2).is_none());
}

#[test]
fn holdout_rejects_bad_samples_and_keeps_methods_paired() {
    let mut rows = [
        (0, [0.; 3]),
        (1, [0.; 3]),
        (2, [-1., 0., 2.]),
        (3, [1., 0., 2.]),
    ];
    let [sd, drift, rms] = holdout(&rows, 2, 2).unwrap();
    assert_eq!(sd, [2_f64.sqrt(), 0., 0.]);
    assert_eq!(drift, [0., 0., 2.]);
    assert_eq!(rms, [1., 0., 2.]);
    rows[1].0 = 0;
    assert!(holdout(&rows, 2, 2).is_none());
    rows[1].0 = 1;
    rows[0].1[1] = f64::NAN;
    assert!(holdout(&rows, 2, 2).is_none());
}

#[test]
fn source_tracks_count_reuse_once_and_never_resolve_ambiguity_by_order() {
    let mut tracks = SourceTracks::default();
    let key = (1, 4, 20);
    tracks.record(0, [(key, 3.), (key, 3.)]);
    tracks.record(1, [(key, 4.), (key, 5.), (key, 4.)]);
    tracks.record(2, [(key, 6.)]);
    assert_eq!(tracks.rows[&key], [(0, 3.), (2, 6.)]);
    assert_eq!(tracks.ambiguous, 1);
    assert_eq!(tracks.reused, 2);
    let scalar = [(0, [1.]), (1, [1.]), (2, [3.]), (3, [3.])];
    assert_eq!(holdout(&scalar, 2, 2), Some([[0.], [2.], [2.]]));
}

#[test]
fn pixel_lags_keep_exact_frame_spacing_and_holdout_boundary() {
    let track = [(119, 90.), (120, 1.), (121, 3.), (123, 7.)];
    assert_eq!(pixel_lag(&track, 1), Some((1, 2_f64.sqrt())));
    assert_eq!(pixel_lag(&track, 2), Some((1, 8_f64.sqrt())));
    assert_eq!(pixel_lag(&track, 4), None);
    assert_eq!(pixel_lag(&track, 0), None);
    assert_eq!(pixel_lag(&[(120, 1.), (120, 1.), (121, 2.)], 1), None);
}

// Square root of the empirical semivariogram, not an absolute sensor sigma.
fn pixel_lag(track: &[(usize, f64)], lag: usize) -> Option<(usize, f64)> {
    if lag == 0
        || track.windows(2).any(|p| p[0].0 >= p[1].0)
        || track.iter().any(|p| !p.1.is_finite())
    {
        return None;
    }
    let late = &track[track.partition_point(|p| p.0 < 120)..];
    let mut n = 0;
    let mut sum = 0.;
    for &(i, u) in late {
        if let Ok(j) = late.binary_search_by_key(&i.checked_add(lag)?, |p| p.0) {
            sum += (late[j].1 - u).powi(2);
            n += 1;
        }
    }
    (n > 0).then(|| (n, (sum / (2. * n as f64)).sqrt()))
}

// Physical stream number, laser sheet, raw image row. No association across rows.
type SourceKey = (u8, u8, u32);
mod stationary_profile {
    include!("../../../tools/cbr1_profile.rs");
}
#[test]
fn source_profile_uses_actual_bits_and_only_current_early_hits() {
    let mut tracks = SourceTracks::default();
    let mut gray = [10u8; 64];
    gray[42] = 255;
    let mut low = [0u8; 16];
    low[10] = 12;
    let a = (1, 5, 1);
    let b = (2, 5, 1);
    tracks.record(119, [(a, 10.), (b, 10.), ((1, 5, 0), 2.)]);
    for i in [118, 119, 120] {
        tracks.profiles_at(i, &gray, &low, &gray, 32);
    }
    assert_eq!(tracks.early.len(), 2);
    assert_eq!(tracks.early[&a], [[1023., 40., 1., 1.]]);
    assert_eq!(tracks.early[&b], [[255., 10., 1., 1.]]);
    tracks.record(120, [(a, 10.)]);
    tracks.profiles_at(120, &gray, &low, &gray, 32);
    assert_eq!(tracks.early[&a].len(), 1);
}

#[derive(Default)]
struct SourceTracks {
    early: std::collections::BTreeMap<SourceKey, Vec<[f64; 4]>>,
    rows: std::collections::BTreeMap<SourceKey, Vec<(usize, f64)>>,
    ambiguous: usize,
    reused: usize,
}
impl SourceTracks {
    fn profiles_at(&mut self, frame: usize, gray: &[u8], low: &[u8], jpeg: &[u8], w: usize) {
        if frame >= 120 {
            return;
        }
        assert_eq!(gray.len(), low.len() * 4);
        for (&key @ (eye, _, row), track) in &self.rows {
            let &(last, u) = track.last().unwrap();
            if last != frame {
                continue;
            }
            let uv = [u, f64::from(row)];
            let p = if eye == 1 {
                if w < 17
                    || !(8.0..(w - 8) as f64).contains(&u.round())
                    || row as usize >= gray.len() / w
                {
                    continue;
                }
                let start = row as usize * w + u.round() as usize - 8;
                let taps: [u16; 17] = std::array::from_fn(|j| {
                    let i = start + j;
                    u16::from(gray[i]) * 4 + u16::from((low[i / 4] >> (6 - 2 * (i % 4))) & 3)
                });
                stationary_profile::profile(&taps, 17, [8., 0.], 1023)
            } else {
                stationary_profile::profile(jpeg, w, uv, 255)
            };
            if let Some(p) = p {
                self.early.entry(key).or_default().push(p);
            }
        }
    }

    fn record(&mut self, frame: usize, hits: impl IntoIterator<Item = (SourceKey, f64)>) {
        let mut unique = std::collections::BTreeMap::<_, std::collections::BTreeSet<_>>::new();
        for (key, col) in hits {
            assert!(col.is_finite());
            if !unique.entry(key).or_default().insert(col.to_bits()) {
                self.reused += 1;
            }
        }
        for (key, cols) in unique {
            if cols.len() == 1 {
                self.rows
                    .entry(key)
                    .or_default()
                    .push((frame, f64::from_bits(*cols.first().unwrap())));
            } else {
                self.ambiguous += 1;
            }
        }
    }
}

/// Stationary diagnostic, not absolute accuracy. Compare the same physical
/// scanline/plane in all variants; do not score ambiguous multiple returns.
#[test]
#[ignore = "private stationary direct recording; set SCAN_STATIONARY_RAW"]
fn stationary_precision_comparison() {
    use scan_cal::triangulate::{
        triangulate_stereo_laser_masked_labeled as legacy,
        triangulate_stereo_laser_masked_labeled_joint as joint,
    };
    use std::collections::BTreeMap;
    let f = File::open(std::env::var_os("SCAN_STATIONARY_RAW").unwrap()).unwrap();
    let reader = RawReader::open(BufReader::new(f)).unwrap();
    let mut replay = DirectReplay::default();
    let pipe = DepthPipeline::cpu_reference(Default::default());
    let mut cal = None;
    let mut pairs = 0;
    let mut sampled = 0;
    let mut totals = [0; 3];
    let mut tracks = BTreeMap::<(u8, u32), Vec<(usize, [f64; 3])>>::new();
    let (mut ambiguous, mut incomplete) = (0, 0);
    let mut changes = Vec::new();
    let mut sources = SourceTracks::default();
    let mut audit = calibration_ab::Audit::load();
    let mut bits = PrecisionChanges::default();
    let mut lines_audit = line_geometry::Audit::default();
    let mut profile_tracks = BTreeMap::<_, Vec<_>>::new();
    let mut fixed_tracks = BTreeMap::<(u8, u32), Vec<(usize, [f64; 3])>>::new();
    let mut fixed_changes = 0;
    let mut matched_support = [0usize; 4];
    let mut only_fixed = 0;
    let mut only_free = 0;
    let stride = if std::env::var_os("SCAN_STATIONARY_CONSECUTIVE").is_some() {
        1
    } else {
        10
    };
    let start = if std::env::var_os("SCAN_STATIONARY_INTERLEAVED").is_some() {
        100 + stride / 2
    } else {
        100
    };
    let mut times = Vec::new();
    for entry in replay_records(reader) {
        let (rec, pts, _) = entry.unwrap();
        if rec.kind == StreamKind::CalibBlob
            && rec.sequence == scan_cal::capture::ACTIVE_CALIBRATION_RECORD_ID
        {
            cal = Some(scan_cal::capture::decode_active_calibration(&rec.payload).unwrap());
        }
        let Some(pts) = pts else { continue };
        let (gray, low) = if rec.kind == StreamKind::Ir1 {
            let (g, low) =
                scan_driver::rle::extract_gray8_with_low2_from_rle(&rec.payload, 1920, 1200)
                    .unwrap();
            (g, Some(low))
        } else {
            (replay.decode(&rec, pts).unwrap(), None)
        };
        let Some((pair, low)) = replay.pair_with_low(pts, ir_packet(&rec, gray, true), low) else {
            continue;
        };
        pairs += 1;
        if pairs < start || (pairs - start) % stride != 0 {
            continue;
        }
        let SessionPacket::Ir1 { gray8: l, .. } = pair.ir1 else {
            unreachable!()
        };
        let SessionPacket::Ir2 { gray8: r, .. } = pair.ir2 else {
            unreachable!()
        };
        let cal = cal.as_ref().unwrap();
        times.push(pts);
        let [mut left, right] = pipe.extract_stripes_stereo(&l, &r, 1920, 1200).unwrap();
        let base = legacy(&left, &right, &[], &[], cal, 135., 520.);
        let (both, original_sources, before) = trace_joint([&left, &right], cal, [135., 520.]);
        assert_eq!(base.len(), both.len());
        let original = left.clone();
        pipe.refine_ir1_10bit(&mut left, &l, low.as_ref().unwrap(), 1920, 1200)
            .unwrap();
        assert!(cal.frame_mapping.swap_cameras);
        let fixed = scan_cal::triangulate::joint_fixed_secondary(
            [&original, &right],
            &left,
            cal,
            [135., 520.],
        )
        .unwrap();
        assert_eq!(fixed.len(), both.len());
        let mut paired = BTreeMap::new();
        for ((p, q), f) in base.iter().zip(&both).zip(&fixed) {
            let key = (q.plane_index, q.row);
            assert_eq!(key, (p.plane_index, p.row));
            assert_eq!(key, (f.plane_index, f.row));
            fixed_changes += usize::from(q.point_mm != f.point_mm);
            assert!(f.point_mm.iter().all(|v| v.is_finite()));
            paired.entry(key).and_modify(|v| *v = None).or_insert(Some([
                p.point_mm[2],
                q.point_mm[2],
                f.point_mm[2],
            ]));
        }
        for (key, v) in paired {
            if let Some(z) = v {
                fixed_tracks.entry(key).or_default().push((sampled, z));
            }
        }
        let (precise, provenance, after) = trace_joint([&left, &right], cal, [135., 520.]);
        let lines = scan_cal::triangulate::triangulate_stereo_laser_masked_labeled_lines_v2(
            &left,
            &right,
            &[],
            &[],
            cal,
            135.,
            520.,
        );
        assert!(lines.starts_with(&precise));
        let mut native = original.clone();
        pipe.refine_ir1_profile(&mut native, &l, low.as_ref().unwrap(), 1920, 1200)
            .unwrap();
        let profile = scan_cal::triangulate::joint_fixed_secondary(
            [&original, &right],
            &native,
            cal,
            [135., 520.],
        )
        .unwrap();
        assert_eq!(profile.len(), fixed.len());
        let mut unique = BTreeMap::new();
        for ((a, b), c) in both.iter().zip(&fixed).zip(&profile) {
            let key = (b.plane_index, b.row);
            assert_eq!(key, (c.plane_index, c.row));
            unique.entry(key).and_modify(|v| *v = None).or_insert(Some([
                a.point_mm[2],
                b.point_mm[2],
                c.point_mm[2],
            ]));
        }
        for (k, z) in unique {
            if let Some(z) = z {
                profile_tracks.entry(k).or_default().push((sampled, z));
            }
        }
        lines_audit.record(
            [&base, &precise, &lines],
            if sampled < 120 {
                line_geometry::Phase::Reference
            } else {
                line_geometry::Phase::Validation
            },
        );
        assert_eq!(before.len(), after.len());
        assert_eq!(before.len(), right.iter().flatten().count());
        for (peak, (a, b)) in right.iter().flatten().zip(before.into_iter().zip(after)) {
            bits.record(peak.row, a, b);
        }
        assert_eq!(precise.len(), provenance.len());
        let cols: BTreeMap<_, _> = original
            .iter()
            .flatten()
            .zip(left.iter().flatten())
            .map(|(a, b)| ((a.row, a.subpixel_col.to_bits()), b.subpixel_col))
            .collect();
        let identity = |s: &scan_cal::triangulate::JointSources| {
            (s.primary.row, s.primary.subpixel_col.to_bits())
        };
        let mut by_primary = BTreeMap::new();
        assert_eq!(fixed.len(), original_sources.len());
        for (src, p) in original_sources.iter().zip(&fixed) {
            assert!(
                by_primary
                    .insert(identity(src), (src.secondary, p))
                    .is_none()
            );
        }
        for (src, p) in provenance.iter().zip(&precise) {
            if let Some((old, q)) = by_primary.remove(&identity(src)) {
                assert_eq!(p.plane_index, q.plane_index);
                let switched = !same_support(old, src.secondary, &cols);
                let moved = p.point_mm != q.point_mm;
                matched_support[2 * usize::from(switched) + usize::from(moved)] += 1;
            } else {
                only_free += 1;
            }
        }
        only_fixed += by_primary.len();
        if let Some(a) = &mut audit {
            a.record(sampled, cal, [&left, &right]);
        }
        assert_eq!(precise, joint(&left, &right, &[], &[], cal, 135., 520.));
        sources.record(
            sampled,
            precise.iter().zip(provenance).flat_map(|(point, s)| {
                let plane = point.plane_index;
                let mut hits = vec![((2, plane, s.primary.row), s.primary.subpixel_col)];
                for (j, (row, bits)) in s.secondary.into_iter().enumerate() {
                    if j == 0 || s.secondary[0] != s.secondary[1] {
                        hits.push(((1, plane, row), f64::from_bits(bits)));
                    }
                }
                hits
            }),
        );
        sources.profiles_at(sampled, &l, low.as_ref().unwrap(), &r, 1920);
        let mut rows = BTreeMap::<_, [Vec<f64>; 3]>::new();
        for (i, points) in [base, both, precise].iter().enumerate() {
            totals[i] += points.len();
            for p in points {
                rows.entry((p.plane_index, p.row)).or_default()[i].push(p.point_mm[2]);
            }
        }
        for (k, v) in rows {
            if v.iter().all(|z| z.len() == 1) {
                let z = v.map(|v| v[0]);
                changes.push((z[2] - z[0]).abs());
                assert!(z.iter().all(|x| x.is_finite()));
                tracks.entry(k).or_default().push((sampled, z));
            } else if v.iter().any(|r| r.len() > 1) {
                ambiguous += 1;
            } else {
                incomplete += 1;
            }
        }
        sampled += 1;
        if sampled == 240 {
            break;
        }
    }
    assert_eq!(sampled, 240);
    lines_audit.print();
    bits.report(totals[1], totals[2]);
    let shared = matched_support.iter().sum::<usize>();
    assert_eq!(shared + only_fixed, totals[1]);
    assert_eq!(shared + only_free, totals[2]);
    eprintln!(
        "SUPPORT shared={shared} fixed_only={only_fixed} free_only={only_free} same_sameXYZ/same_moved/switched_sameXYZ/switched_moved={matched_support:?}"
    );
    if let Some(a) = audit {
        a.report();
    }
    assert_eq!(replay.right.pending_blocks(), 0);
    let mut deviations: [Vec<f64>; 3] = Default::default();
    for t in tracks.values().filter(|v| v.len() >= 210) {
        let n = t.len() as f64;
        for (i, d) in deviations.iter_mut().enumerate() {
            let mean = t.iter().map(|(_, z)| z[i]).sum::<f64>() / n;
            d.push((t.iter().map(|(_, z)| (z[i] - mean).powi(2)).sum::<f64>() / (n - 1.)).sqrt());
        }
    }
    let improved = deviations[0]
        .iter()
        .zip(&deviations[2])
        .filter(|(a, b)| b < a)
        .count();
    let groups = deviations[0].len();
    assert!(groups > 0);
    let median = |mut v: Vec<f64>| {
        v.sort_by(f64::total_cmp);
        (v[(v.len() - 1) / 2] + v[v.len() / 2]) * 0.5
    };
    for index in 0..=7 {
        let scores: Vec<_> = profile_tracks
            .iter()
            .filter(|((id, _), _)| index == 7 || *id == index)
            .filter_map(|(_, t)| holdout(t, 120, 105))
            .collect();
        if scores.is_empty() {
            continue;
        }
        let rms = [0, 1, 2].map(|i| {
            (scores.iter().map(|s| s[2][i].powi(2)).sum::<f64>() / scores.len() as f64).sqrt()
        });
        let wins = scores.iter().filter(|s| s[2][2] < s[2][1]).count();
        eprintln!(
            "PROFILE sheet_or_all={index} n={} wins={wins} rms={rms:?}",
            scores.len()
        );
    }
    let locked: Vec<_> = fixed_tracks
        .values()
        .filter_map(|t| holdout(t, 120, 105))
        .collect();
    assert!(!locked.is_empty() && fixed_changes > 0);
    for (metric, name) in ["sd", "drift", "rmse"].iter().enumerate() {
        let m = [0, 1, 2].map(|i| median(locked.iter().map(|s| s[metric][i]).collect()));
        let wins = [0, 1].map(|i| {
            locked
                .iter()
                .filter(|s| s[metric][2] < s[metric][i])
                .count()
        });
        eprintln!(
            "FIXED {name} groups={} changes={fixed_changes} points={} median={m:?} wins={wins:?}",
            locked.len(),
            totals[1]
        );
    }
    let scored: Vec<_> = tracks
        .iter()
        .filter_map(|(&(plane, _), rows)| {
            holdout(rows, 120, 105).map(|scores| (plane, rows.len(), scores))
        })
        .collect();
    assert!(!scored.is_empty());
    eprintln!(
        "holdout groups={}/{} observations={} ambiguous={} incomplete={}",
        scored.len(),
        tracks.len(),
        scored.iter().map(|s| s.1).sum::<usize>(),
        ambiguous,
        incomplete
    );
    for (metric, name) in ["sd", "drift", "rmse"].iter().enumerate() {
        let mut cols: [Vec<f64>; 3] =
            std::array::from_fn(|i| scored.iter().map(|s| s.2[metric][i]).collect());
        for c in &mut cols {
            c.sort_by(f64::total_cmp);
        }
        let p95 = cols.each_ref().map(|c| c[(95 * c.len()).div_ceil(100) - 1]);
        let wins = [0, 1].map(|i| {
            scored
                .iter()
                .filter(|s| s.2[metric][2] < s.2[metric][i])
                .count()
        });
        eprintln!(
            "{name} median={:?} p95={p95:?} joint10_wins={wins:?}",
            cols.map(median)
        );
    }
    let mut planes = BTreeMap::<_, Vec<[f64; 3]>>::new();
    for (plane, _, scores) in scored {
        planes.entry(plane).or_default().push(scores[2]);
    }
    let mut pixel_scores = BTreeMap::<_, Vec<[f64; 3]>>::new();
    let mut deltas: Vec<_> = times.windows(2).map(|p| p[1].wrapping_sub(p[0])).collect();
    deltas.sort_unstable();
    eprintln!(
        "CADENCE stride={stride} pts_delta={}/{}/{}",
        deltas[0],
        deltas[deltas.len() / 2],
        deltas.last().unwrap()
    );
    let mut lags = BTreeMap::<_, Vec<(usize, f64)>>::new();
    let mut used = 0;
    for (&(eye, plane, row), track) in &sources.rows {
        let scalar: Vec<_> = track.iter().map(|&(i, u)| (i, [u])).collect();
        if let Some(scores) = holdout(&scalar, 120, 105) {
            for lag in [1, 2, 5, 10, 20, 60] {
                lags.entry((eye, lag))
                    .or_default()
                    .push(pixel_lag(track, lag).unwrap());
            }
            if std::env::var_os("SCAN_STATIONARY_PROFILES").is_some() {
                let profiles = sources
                    .early
                    .get(&(eye, plane, row))
                    .map_or(&[][..], Vec::as_slice);
                let early: Vec<_> = track.iter().filter(|x| x.0 < 120).collect();
                let u = early.iter().map(|x| x.1).sum::<f64>() / early.len() as f64;
                let [peak, bg, width, full]: [f64; 4] = std::array::from_fn(|k| {
                    let values: Vec<_> = profiles
                        .iter()
                        .map(|p| p[k])
                        .filter(|x| x.is_finite())
                        .collect();
                    values.iter().sum::<f64>() / values.len() as f64
                });
                let widths = profiles.iter().filter(|p| p[2].is_finite()).count();
                eprintln!(
                    "TRACK,{eye},{plane},{row},{u},{},{},{widths},{peak},{bg},{width},{full},{}",
                    early.len(),
                    profiles.len(),
                    scores[0][0]
                );
            }
            pixel_scores
                .entry((eye, plane))
                .or_default()
                .push(scores.map(|s| s[0]));
            used += track.len();
        }
    }
    eprintln!(
        "PIXEL tracks={} eligible={} used={used} ambiguous={} reused={}",
        sources.rows.len(),
        pixel_scores.values().map(Vec::len).sum::<usize>(),
        sources.ambiguous,
        sources.reused
    );
    for ((eye, lag), values) in lags {
        eprintln!(
            "LAG eye={eye} lag={lag} tracks={} pairs={} median_px={:.7}",
            values.len(),
            values.iter().map(|x| x.0).sum::<usize>(),
            median(values.iter().map(|x| x.1).collect())
        );
    }
    for ((eye, plane), scores) in pixel_scores {
        let stats = [0, 1, 2].map(|i| median(scores.iter().map(|s| s[i]).collect()));
        eprintln!(
            "PIXEL eye={eye} plane={plane} n={} sd_drift_rmse_px={stats:?}",
            scores.len()
        );
    }
    for (plane, rows) in planes {
        let rms = [0, 1, 2].map(|i| median(rows.iter().map(|z| z[i]).collect()));
        eprintln!("plane={plane} n={} median_rmse={rms:?}", rows.len());
    }
    changes.sort_by(f64::total_cmp);
    assert!(changes.iter().any(|&d| d > 1e-6));
    eprintln!(
        "sampled={sampled} totals={totals:?} matched={} changed={} abs_dz_p95_mm={} groups={groups} improved={improved} median_sd_z_mm={:?}",
        changes.len(),
        changes.iter().filter(|&&d| d > 1e-6).count(),
        changes[changes.len() * 95 / 100],
        deviations.map(median)
    );
}

fn fixture_calibration() -> ScannerCalibration {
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
        laser_planes: vec![],
        imu: Default::default(),
        frame_mapping: Default::default(),
    }
}

// Independent ACTCAL01 producer fixture in the existing live writer's field order.
fn active_payload(cal: &ScannerCalibration) -> Vec<u8> {
    fn doubles(out: &mut Vec<u8>, values: impl IntoIterator<Item = f64>) {
        for v in values {
            out.extend_from_slice(&v.to_le_bytes());
        }
    }
    fn transform(out: &mut Vec<u8>, t: RigidTransform) {
        doubles(out, t.rotation.into_iter().flatten().chain(t.translation));
    }
    let mut p = b"ACTCAL01".to_vec();
    for k in [cal.ir1_intrinsics, cal.ir2_intrinsics, cal.rgb_intrinsics] {
        p.extend_from_slice(&k.width.to_le_bytes());
        p.extend_from_slice(&k.height.to_le_bytes());
        doubles(&mut p, [k.fx, k.fy, k.cx, k.cy]);
    }
    for d in [cal.ir1_distortion, cal.ir2_distortion, cal.rgb_distortion] {
        doubles(&mut p, [d.k1, d.k2, d.p1, d.p2, d.k3, d.k4, d.k5, d.k6]);
    }
    transform(&mut p, cal.ir1_to_ir2);
    transform(&mut p, cal.ir1_to_rgb);
    p.extend_from_slice(&(cal.laser_planes.len() as u32).to_le_bytes());
    for plane in &cal.laser_planes {
        p.push(plane.index);
        doubles(&mut p, [plane.a, plane.b, plane.c, plane.d, plane.cy2]);
    }
    doubles(
        &mut p,
        cal.imu.accel_bias.into_iter().chain(cal.imu.gyro_bias),
    );
    transform(&mut p, cal.imu.imu_to_ir1);
    p.extend_from_slice(&[
        u8::from(cal.frame_mapping.swap_cameras),
        u8::from(cal.frame_mapping.flip_x),
    ]);
    p
}

#[test]
fn shared_active_calibration_codec_matches_live_wire_and_preserves_coefficients() {
    let mut cal = fixture_calibration();
    cal.ir1_intrinsics.fx = 100.123456789123;
    cal.ir1_distortion.k3 = 0.000123456789123;
    cal.laser_planes.push(LaserPlane {
        index: 7,
        a: 0.5,
        b: 0.25,
        c: 0.75,
        d: 123.456789123,
        cy2: 0.0000987654321,
    });
    cal.imu.accel_bias = [1e-12, 2e-10, -0.00123456789123];
    cal.frame_mapping = StereoFrameMapping {
        swap_cameras: true,
        flip_x: true,
    };
    let actual = scan_cal::capture::encode_active_calibration(&cal);
    assert_eq!(actual, active_payload(&cal));
    let restored = scan_cal::capture::decode_active_calibration(&actual).unwrap();
    assert_eq!(restored, cal);
    assert_eq!(
        scan_cal::capture::encode_active_calibration(&restored),
        actual
    );
    for len in [0, 8, 24, actual.len() - 1] {
        assert!(scan_cal::capture::decode_active_calibration(&actual[..len]).is_err());
    }
    let mut trailing = actual.clone();
    trailing.push(0);
    assert!(scan_cal::capture::decode_active_calibration(&trailing).is_err());
    let mut invalid = cal.clone();
    invalid.imu.imu_to_ir1.rotation[0][0] = -1.;
    assert!(
        scan_cal::capture::decode_active_calibration(
            &scan_cal::capture::encode_active_calibration(&invalid)
        )
        .is_err()
    );
}

#[test]
fn capture_rc_active_calibration_context_and_original_frames_reprocess_to_surface() {
    let dir = std::env::temp_dir().join(format!("cli-capture-replay-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let raw = dir.join("source.raptor-raw");
    let out = dir.join("replayed.ply");
    let mut writer = RawWriter::create(File::create(&raw).unwrap()).unwrap();
    let mut record = |kind, sequence, payload: Vec<u8>, time| {
        writer
            .write_record(&RawRecord {
                kind,
                width: if matches!(kind, StreamKind::Ir1 | StreamKind::Ir2) {
                    128
                } else {
                    0
                },
                height: if matches!(kind, StreamKind::Ir1 | StreamKind::Ir2) {
                    64
                } else {
                    0
                },
                fourcc: u32::from_le_bytes(*b"GREY"),
                sequence,
                timestamp_us: time,
                payload,
            })
            .unwrap();
    };
    record(
        StreamKind::CalibBlob,
        0xffff_fffe,
        active_payload(&fixture_calibration()),
        1,
    );
    let mut config = vec![1, 1, 0];
    config.extend_from_slice(b"RC-CAPTURE-1\n");
    config.push(15);
    config.extend_from_slice(b"\nsettings=fixture\n");
    record(StreamKind::CaptureConfig, 0, config, 2);
    let mut seed = 17u32;
    let left: Vec<u8> = (0..128 * 64)
        .map(|_| {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            (seed >> 24) as u8
        })
        .collect();
    let mut right = vec![0; 128 * 64];
    for y in 0..64 {
        for x in 2..128 {
            right[y * 128 + x - 2] = left[y * 128 + x];
        }
    }
    for seq in 0..3 {
        let t = 100_000 + seq as i64 * 20_000;
        record(
            StreamKind::CaptureTiming,
            seq,
            scan_io::raw_recording::CaptureTiming {
                stream: StreamKind::Ir1,
                sequence: seq,
                host_receipt_us: t,
                transport_timestamp_us: t,
                transport_flags: 0,
                uvc_pts: None,
                v4l2_pts: None,
            }
            .encode(),
            t,
        );
        record(StreamKind::Ir1, seq, left.clone(), t);
        record(StreamKind::Ir2, seq, right.clone(), t);
    }
    writer.write_end_record(200_000).unwrap();
    writer.flush().unwrap();
    drop(writer);
    let before = std::fs::read(&raw).unwrap();
    let result = process(&[
        raw.to_string_lossy().into_owned(),
        out.to_string_lossy().into_owned(),
    ]);
    assert!(result.is_ok(), "capture RC reprocessing failed: {result:?}");
    assert!(std::fs::metadata(&out).unwrap().len() > 100);
    assert_eq!(std::fs::read(&raw).unwrap(), before);
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn cli_capture_config_preserves_requested_settings_and_explicit_readback_limit() {
    let cfg = SessionConfig {
        scan_mode: ScanMode::NirStructuredLight,
        tracking_mode: TrackingMode::Geometry,
        blue_marker_light: None,
        exposure_us: 2345,
        gain: 1234,
        laser_power: 4,
        enable_rgb: true,
        enable_imu: true,
        start_armed: false,
    };
    let profile = Some(scan_driver::traits::PrecisionGeometry::ProfileV3);
    let parsed = CaptureConfig::decode(&recording_config_payload(&cfg, profile)).unwrap();
    assert_eq!(parsed.mode, 1);
    assert_eq!(parsed.expected_streams, Some(15));
    let context = String::from_utf8(parsed.context).unwrap();
    assert!(context.contains("exposure_us: 2345"));
    assert!(context.contains("gain: 1234"));
    assert!(context.contains("control_readback=unavailable_in_cli"));
    assert!(!context.contains("laser_geometry="));
    let laser = SessionConfig { scan_mode: ScanMode::BlueLaser7Line, ..cfg };
    for (mode, expected) in [(None, LaserGeometry::Legacy), (profile, LaserGeometry::Profile)] {
        let config = CaptureConfig::decode(&recording_config_payload(&laser, mode)).unwrap();
        let mut replay = LaserGeometry::default();
        replay.update(&config.context).unwrap();
        assert_eq!(replay, expected);
    }
}
