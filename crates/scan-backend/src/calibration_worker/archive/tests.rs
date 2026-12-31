use super::*;
use scan_io::raw_recording::{CaptureConfig, RawReader};

fn feed(sink: &mut scan_driver::RecordSink, stream: StreamKind, seq: u32) {
    let t = CaptureTiming {
        stream,
        sequence: seq,
        host_receipt_us: 1234,
        transport_timestamp_us: 1000 + i64::from(seq),
        transport_flags: 0,
    };
    for r in [
        RawRecord {
            kind: stream,
            width: 2,
            height: 2,
            fourcc: u32::from_le_bytes(*b"GREY"),
            sequence: seq,
            timestamp_us: t.transport_timestamp_us,
            payload: vec![seq as u8; 4],
        },
        t.to_record(),
    ] {
        sink(scan_driver::CaptureRecord {
            kind: r.kind as u8,
            width: r.width,
            height: r.height,
            fourcc: r.fourcc,
            sequence: r.sequence,
            timestamp_us: r.timestamp_us,
            payload: r.payload,
        })
        .unwrap();
    }
}

#[test]
fn exact_stereo_pair_survives_queue_eviction_and_recapture() {
    let cache = Cache::default();
    let mut sink = cache.sink();
    feed(&mut sink, StreamKind::Ir1, 2);
    feed(&mut sink, StreamKind::Ir2, 7);
    assert!(cache.pair([(2, 1003), (7, 1007)]).is_none());
    let pair = cache.pair([(2, 1002), (7, 1007)]).unwrap();
    for seq in 10..42 {
        feed(&mut sink, StreamKind::Ir1, seq);
    }
    assert!(cache.pair([(2, 1002), (7, 1007)]).is_none());
    let mut archive = Archive::create(&std::env::temp_dir()).unwrap();
    let meta = serde_json::json!({"slot":1, "label":"A"});
    for _ in 0..2 {
        archive.commit(0, &pair, &[(42, vec![42])], &meta).unwrap();
    }
    let first = archive.dir.join("pose-01-0001.raptor-raw");
    let mut reader = RawReader::open(File::open(&first).unwrap()).unwrap();
    assert!(reader.checksummed());
    let mut recs = vec![];
    while let Some(r) = reader.next_record().unwrap() {
        recs.push(r);
    }
    let cfg = CaptureConfig::decode(&recs[0].payload).unwrap();
    assert_eq!(cfg.expected_streams, Some(3));
    assert_eq!(
        serde_json::from_slice::<serde_json::Value>(&cfg.context).unwrap(),
        meta
    );
    assert_eq!(recs[1].payload, [42]);
    assert_eq!(recs[2].payload, [2; 4]);
    assert_eq!(recs[4].payload, [7; 4]);
    assert_eq!(recs.last().unwrap().kind, StreamKind::RecordingEnd);
    assert_eq!(archive.slots[0].as_deref(), Some("pose-01-0002.raptor-raw"));
    archive.record_solve(true).unwrap();
    archive.clear(Some(0)).unwrap();
    assert!(archive.slots[0].is_none() && first.exists());
    let read = |file: &str| {
        serde_json::from_slice::<serde_json::Value>(&fs::read(archive.dir.join(file)).unwrap())
            .unwrap()
    };
    assert_eq!(
        read("solve-0003.json")["slots"][0],
        "pose-01-0002.raptor-raw"
    );
    assert!(read("current.json")["slots"][0].is_null());
    fs::remove_dir_all(archive.dir).unwrap();
}

#[test]
#[ignore = "set SCAN_BLUE_RAW to a Raptor recording with both IR streams and timing"]
fn original_transport_round_trip() {
    let path = std::env::var_os("SCAN_BLUE_RAW").unwrap();
    let mut reader = RawReader::open(io::BufReader::new(File::open(path).unwrap())).unwrap();
    let cache = Cache::default();
    let mut sink = cache.sink();
    let mut keys = [(0, 0); 2];
    let mut blobs = Vec::new();
    let pair = loop {
        let r = reader
            .next_record()
            .unwrap()
            .expect("missing timed stereo pair");
        match r.kind {
            StreamKind::CalibBlob => {
                blobs.push((r.sequence, r.payload));
                continue;
            }
            StreamKind::Ir1 | StreamKind::Ir2 => {
                keys[usize::from(r.kind == StreamKind::Ir2)] = (r.sequence, r.timestamp_us)
            }
            StreamKind::CaptureTiming => (),
            _ => continue,
        }
        sink(scan_driver::CaptureRecord {
            kind: r.kind as u8,
            width: r.width,
            height: r.height,
            fourcc: r.fourcc,
            sequence: r.sequence,
            timestamp_us: r.timestamp_us,
            payload: r.payload,
        })
        .unwrap();
        if keys[0].1.abs_diff(keys[1].1) <= 15_000
            && let Some(p) = cache.pair(keys)
        {
            break p;
        }
    };
    assert!(
        blobs
            .iter()
            .any(|(id, _)| *id == scan_cal::capture::ACTIVE_CALIBRATION_RECORD_ID)
    );
    let mut a = Archive::create(&std::env::temp_dir()).unwrap();
    a.commit(0, &pair, &blobs, &json!({"test":"transport"}))
        .unwrap();
    let mut read =
        RawReader::open(File::open(a.dir.join(a.slots[0].as_ref().unwrap())).unwrap()).unwrap();
    let mut frames = 0;
    while let Some(r) = read.next_record().unwrap() {
        if matches!(r.kind, StreamKind::Ir1 | StreamKind::Ir2) {
            assert_eq!(r, pair[frames].0);
            let gray =
                scan_driver::rle::decode_mjpg_gray(&r.payload, r.width.into(), r.height.into())
                    .unwrap();
            assert_eq!(gray.len(), usize::from(r.width) * usize::from(r.height));
            eprintln!(
                "{:?}: {}x{} · {} original bytes",
                r.kind,
                r.width,
                r.height,
                r.payload.len()
            );
            frames += 1;
        }
    }
    assert_eq!(frames, 2);
    fs::remove_dir_all(a.dir).unwrap();
}

#[test]
fn pose_metadata_preserves_unsampled_laser_evidence() {
    let cache = Cache::default();
    let mut sink = cache.sink();
    feed(&mut sink, StreamKind::Ir1, 2);
    feed(&mut sink, StreamKind::Ir2, 7);
    let mut a = Archive::create(&std::env::temp_dir()).unwrap();
    let mut input = Input {
        width: 2,
        height: 2,
        g1: vec![2; 4],
        g2: vec![7; 4],
        raw: None,
        exposure_us: 2700,
    };
    let board = CalibrationBoard {
        serial: "test-board".into(),
        points_mm: vec![[1., 2.]; 38],
        reference_values: [3.; 4],
    };
    let ctx = context(&board, "test-device", "test-driver", &Default::default());
    let pose = CalibrationPoseCapture {
        label: "pose".into(),
        dots: vec![scan_cal::calibrate_solve::PoseDotObservation {
            dot_index: 0,
            board_mm: [1., 2.],
            ir1_cal_uv: [1., 1.],
            ir2_cal_uv: [0., 1.],
        }],
        laser_obs: vec![],
        mean_accel_g: None,
    };
    let summary = CapturedPoseSummary {
        slot_index: 8,
        label: pose.label.clone(),
        dot_count: 1,
        laser_samples: 1200,
        distance_mm: 250.,
        tilt_deg: 1.,
        factory_cmm_rms_mm: 0.1,
        clipped_pct: 0.,
        laser_rms_mm: 0.02,
        solved_rms_mm: None,
    };
    let sample = scan_cal::cbr1::LaserBoardSample {
        plane_index: 3,
        ir1_cal_uv: [1., 1.],
        ir2_cal_uv: [0., 1.],
        ir1_ray: [0., 0., 1.],
        glass_point_ir1_mm: [0., 0., 250.],
        board_xy_mm: [0., 0.],
        plane_signed_error_mm: 0.01,
        depth_signed_error_mm: -0.02,
    };
    let laser = LaserBoardEvaluation {
        samples: vec![sample; 2400],
        per_plane: vec![],
        overall_rms_offset_mm: 0.01,
        overall_rms_depth_mm: 0.02,
    };
    assert!(a.save(&input, &[], &ctx, &pose, &summary, &laser).is_err());
    assert!(a.slots[8].is_none());
    input.raw = cache.pair([(2, 1002), (7, 1007)]);
    a.save(&input, &[], &ctx, &pose, &summary, &laser).unwrap();
    let mut r =
        RawReader::open(File::open(a.dir.join(a.slots[8].as_ref().unwrap())).unwrap()).unwrap();
    let cfg = CaptureConfig::decode(&r.next_record().unwrap().unwrap().payload).unwrap();
    let v: Value = serde_json::from_slice(&cfg.context).unwrap();
    assert_eq!(v["slot"], 9);
    assert_eq!(v["session"]["points_mm"].as_array().unwrap().len(), 38);
    assert_eq!(v["dots"][0][1], json!([1., 2.]));
    assert_eq!(v["samples"].as_array().unwrap().len(), 2400);
    assert_eq!(v["samples"][2399][7], -0.02);
    assert_eq!(v["solver_stride"], 2);
    a.clear(None).unwrap();
    assert!(a.slots.iter().all(Option::is_none));
    fs::remove_dir_all(a.dir).unwrap();
}

#[test]
fn failed_archive_does_not_replace_active_slot() {
    let mut a = Archive::create(&std::env::temp_dir()).unwrap();
    let cache = Cache::default();
    let mut sink = cache.sink();
    feed(&mut sink, StreamKind::Ir1, 2);
    feed(&mut sink, StreamKind::Ir2, 7);
    let p = cache.pair([(2, 1002), (7, 1007)]).unwrap();
    a.commit(0, &p, &[], &serde_json::json!({})).unwrap();
    let before = a.slots.clone();
    fs::create_dir(a.dir.join("pose-01-0002.raptor-raw")).unwrap();
    assert!(a.commit(0, &p, &[], &serde_json::json!({})).is_err());
    assert_eq!(a.slots, before);
    fs::remove_dir_all(a.dir).unwrap();
}
