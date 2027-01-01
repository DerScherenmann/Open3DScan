use super::*;

// Synthetic baseline JPEG: flat blocks cost 12 zero bits. The final block
// starts the next image with DC +160 (category 8, quantizer 3 → gray 188).
fn ir2_with_restart(first: bool) -> RawRecord {
    let mut h = vec![0; 328];
    h[..6].copy_from_slice(&[255, 216, 255, 224, 0, 16]);
    h[20..25].copy_from_slice(&[255, 219, 0, 67, 0]);
    h[25..89].fill(3);
    h[89..102].copy_from_slice(&[255, 192, 0, 11, 8, 4, 176, 7, 128, 1, 1, 17, 0]);
    h[102..107].copy_from_slice(&[255, 196, 0, 31, 0]);
    h[110] = 12;
    for (i, s) in h[123..135].iter_mut().enumerate() {
        *s = i as u8;
    }
    h[135..140].copy_from_slice(&[255, 196, 0, 181, 16]);
    h[147] = 162;
    h[157] = 240;
    for (i, s) in h[158..318].iter_mut().enumerate() {
        *s = ((i / 10) * 16 + i % 10 + 1) as u8;
    }
    h[318..].copy_from_slice(&[255, 218, 0, 8, 1, 1, 0, 0, 63, 0]);
    if first {
        h.resize(328 + 36_000 * 12 / 8, 0);
        h.extend_from_slice(&[0x8a, 0, 0x0f]);
    } else {
        h.resize(328 + 35_999 * 12 / 8, 0);
        h.extend_from_slice(&[0x08, 0xa0, 0]);
    }
    h.extend_from_slice(&[255, 217]);
    RawRecord {
        kind: StreamKind::Ir2,
        sequence: 1,
        timestamp_us: 20_000,
        width: 1920,
        height: 1200,
        fourcc: u32::from_le_bytes(*b"MJPG"),
        payload: h,
    }
}

#[test]
fn ir2_relock_after_rejected_v4l_buffers() {
    for flags in [0x40, 0] {
        let mut replay = v4l::V4lReplay::default();
        replay.decode(&ir2_with_restart(true), 0, None).unwrap();
        let mut bad = ir2_with_restart(false);
        bad.sequence = 2;
        bad.timestamp_us = 40_000;
        if flags == 0 {
            bad.payload.clear();
        }
        assert!(replay.decode(&bad, flags, None).is_err());
        assert_eq!(replay.right.pending_blocks(), 0);
        let mut next = ir2_with_restart(false);
        next.sequence = 3;
        next.timestamp_us = 60_000;
        assert!(replay.decode(&next, 0, None).is_err());
        next.sequence += 1;
        next.timestamp_us += 20_000;
        assert!(replay.decode(&next, 0, None).unwrap().iter().all(|&p| p == 188));
    }
}

#[test]
fn ir2_relock_after_recorded_gap() {
    let mut direct = DirectReplay::default();
    let mut v4l = v4l::V4lReplay::default();
    let first = ir2_with_restart(true);
    direct.decode(&first, 20_000).unwrap();
    v4l.decode(&first, 0, None).unwrap();
    let gap = FrameGapRecord {
        stream: StreamKind::Ir2,
        last_seq: 1,
        next_seq: 3,
        reason: scan_io::raw_recording::GapReason::SeqDiscontinuity,
    };
    replay_gap(&gap.encode(), &mut direct, &mut v4l);
    assert_eq!(direct.right.pending_blocks(), 0);
    assert_eq!(v4l.right.pending_blocks(), 0);
    let mut next = ir2_with_restart(false);
    next.sequence = 3;
    next.timestamp_us = 60_000;
    assert!(direct.decode(&next, 60_000).is_err());
    assert!(v4l.decode(&next, 0, None).is_err());
    next.sequence += 1;
    next.timestamp_us += 20_000;
    let pixels = direct.decode(&next, 80_000).unwrap();
    assert!(pixels.iter().all(|&p| p == 188));
    assert!(v4l.decode(&next, 0, None).unwrap() == pixels);
}

#[test]
#[ignore = "requires SCAN_IR1_FRAGMENT_RAW and SCAN_IR1_EDGES from stationary run"]
fn stationary_ir1_partial_replay() {
    let file = File::open(std::env::var_os("SCAN_IR1_FRAGMENT_RAW").unwrap()).unwrap();
    let dir = std::path::PathBuf::from(std::env::var_os("SCAN_IR1_EDGES").unwrap());
    let reader = RawReader::open(BufReader::new(file)).unwrap();
    let mut replay = v4l::V4lReplay::default();
    let mut counts = [0usize; 2];
    for item in replay_records(reader) {
        let (r, _, timing) = item.unwrap();
        if r.kind != StreamKind::Ir1 || ![471,800,1733,1743,1744,2593,2663].contains(&r.sequence) { continue; }
        let (flags, pts) = timing.unwrap();
        replay.recover = false;
        assert!(replay.decode(&r, flags, pts).is_err());
        replay.recover = true;
        let gray = replay.decode(&r, flags, pts).unwrap();
        let got = scan_driver::rle::recover_ir1(&r.payload).unwrap();
        assert_eq!(gray, got.gray);
        for (label, rows) in [("prefix", 0..got.gap.start), ("suffix", got.gap.end..1200)] {
            let pgm = std::fs::read(dir.join(format!("ir1-{}-{label}.pgm", r.sequence))).unwrap();
            let bytes = pgm.splitn(5, |&b| b == b'\n').nth(4).unwrap();
            assert_eq!(bytes.len(), rows.len()*3840);
            for (i, sample) in bytes.chunks_exact(2).enumerate() {
                let x = rows.start*1920+i;
                let low = (got.low[x/4] >> (6-2*(x%4))) & 3;
                assert_eq!(4*u16::from(gray[x])+u16::from(low), u16::from_be_bytes([sample[0],sample[1]]));
            }
            counts[1] += rows.len();
        }
        counts[0] += 1;
    }
    eprintln!("partial frames / rows {counts:?}");
    assert_eq!(counts, [7,8134]);
}

// Private capture: same raw bytes, matching by kernel time, no synthetic PTS.
#[test]
#[ignore = "set SCAN_V4L2_RAW to the 1681-frame IR2 single/double surplus capture"]
fn v4l2_replays_single_and_double_surplus() {
    let file = File::open(std::env::var_os("SCAN_V4L2_RAW").unwrap()).unwrap();
    let reader = RawReader::open(BufReader::new(file)).unwrap();
    let mut replay = v4l::V4lReplay::default();
    let mut sync = StereoSynchronizer::default();
    let pipe = DepthPipeline::cpu_reference(Default::default());
    let mut cal = None;
    let mut original = std::collections::BTreeMap::new();
    let mut counts = [0usize; 4];
    let mut scores = [[0usize; 4]; 2];
    for item in replay_records(reader) {
        let (r, direct, timing) = item.unwrap();
        assert_eq!(direct, None);
        if r.kind == StreamKind::CalibBlob && r.payload.starts_with(b"ACTCAL01") {
            cal = Some(scan_cal::capture::decode_active_calibration(&r.payload).unwrap());
        }
        if !matches!(r.kind, StreamKind::Ir1 | StreamKind::Ir2) {
            continue;
        }
        let (flags, pts) = timing.unwrap();
        let gray = match replay.decode(&r, flags, pts) {
            Ok(g) => g,
            Err(_) if r.kind == StreamKind::Ir1 => {
                counts[0] += 1;
                continue;
            }
            Err(e) => panic!("IR2 #{}: {e}", r.sequence),
        };
        if r.kind == StreamKind::Ir1 {
            assert!(
                gray == scan_driver::rle::extract_gray8_from_rle(&r.payload, 1920, 1200).unwrap()
            );
            counts[1] += 1;
        } else {
            let expected = match r.sequence {
                ..=1145 => 0,
                1146..=1424 => 1,
                _ => 3,
            };
            assert_eq!(replay.right.pending_blocks(), expected);
            let baseline = scan_driver::rle::decode_mjpg_gray(&r.payload, 1920, 1200).unwrap();
            if r.sequence <= 1146 {
                assert!(baseline == gray);
            }
            if baseline != gray {
                counts[3] += 1;
            }
            counts[2] += 1;
            original.insert(r.sequence, baseline);
            while original.len() > 9 {
                original.pop_first();
            }
        }
        let Some(pair) = sync.push(ir_packet(&r, gray, true)) else {
            continue;
        };
        let low = replay.take(&pair).unwrap().unwrap();
        assert_eq!(low.len(), 480 * 1200);
        let SessionPacket::Ir1 { gray8: l, .. } = pair.ir1 else {
            unreachable!()
        };
        let SessionPacket::Ir2 {
            gray8: g, sequence, ..
        } = pair.ir2
        else {
            unreachable!()
        };
        if sequence <= 1146 {
            continue;
        }
        let before = original.remove(&sequence).unwrap();
        let stats = &mut scores[usize::from(sequence > 1425)];
        stats[0] += 1;
        for (i, image) in [&before, &g].into_iter().enumerate() {
            let [mut left, right] = pipe.extract_stripes_stereo(&l, image, 1920, 1200).unwrap();
            let score = |peaks: &[Vec<scan_cal::triangulate::VerticalStripePeak>]| {
                scan_cal::triangulate::triangulate_stereo_laser_masked_labeled(
                    peaks,
                    &right,
                    &[],
                    &[],
                    cal.as_ref().unwrap(),
                    135.,
                    520.,
                )
                .len()
            };
            stats[1 + i] += score(&left);
            if i == 1 {
                pipe.refine_ir1_10bit(&mut left, &l, &low, 1920, 1200)
                    .unwrap();
                stats[3] += score(&left);
            }
        }
    }
    eprintln!(
        "IR1 invalid/valid, IR2 valid/changed {counts:?}; pairs, original, carry, carry+10bit {scores:?}"
    );
    assert_eq!(counts, [21, 1659, 1681, 553]);
    for [pairs, baseline, repaired, precision] in scores {
        assert!(pairs > 250 && repaired > 10 * baseline && precision > 10 * baseline);
    }
}
