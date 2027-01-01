use super::*;
use scan_io::raw_recording::{CaptureConfig, RawReader};

#[test]
#[ignore = "requires SCAN_CBR1_ARCHIVE with legacy Raptor stereo pairs"]
fn direct_profile_roundtrip() {
    let path = std::env::var_os("SCAN_CBR1_ARCHIVE").unwrap();
    let source = Archive::open_complete(Path::new(&path)).unwrap();
    let (meta, cal, _) = source.read_pose(0).unwrap();
    assert_eq!(meta["schema"], "CBR1-POSE-1");
    let mut session = meta["session"].clone();
    // Synthetic FW, timing and 1056; original archive remains read-only.
    session["firmware"] = "1.5.9".into();
    let session = &session;
    let board = CalibrationBoard {
        points_mm: serde_json::from_value(session["points_mm"].clone()).unwrap(),
        reference_values: serde_json::from_value(session["reference_values"].clone()).unwrap(),
        serial: session["board"].as_str().unwrap().into(),
    };
    let id = scan_api::ScannerId(session["scanner"].as_str().unwrap().into());
    assert!(cal.frame_mapping.swap_cameras);
    let legacy = super::super::restore::load(&source, &board, &id, None).unwrap();
    let mut legacy_snap = super::super::CalibrationWizardSnapshot::default();
    let legacy_report = legacy.review(&board, false, &mut legacy_snap).unwrap();
    assert!(
        legacy_report
            .warnings
            .iter()
            .any(|s| s.contains("CBR1-POSE-1"))
    );
    let mut scratch = Archive::create(&std::env::temp_dir()).unwrap();
    let blobs = [(
        scan_cal::capture::ACTIVE_CALIBRATION_RECORD_ID,
        scan_cal::capture::encode_active_calibration(&cal),
    )];
    let mut expected = Vec::new();
    for i in 0..9 {
        let (meta, _, frames) = source.read_pose(i).unwrap();
        assert!(meta.get("laser_geometry").is_none());
        // Replay real pixels with synthetic direct timing only in the scratch archive.
        let pair = frames.map(|r| {
            let timing = CaptureTiming {
                stream: r.kind,
                sequence: r.sequence,
                host_receipt_us: r.timestamp_us,
                transport_timestamp_us: r.timestamp_us,
                transport_flags: 0,
                uvc_pts: Some(i as u32),
                v4l2_pts: None,
            };
            Arc::new((r, timing))
        });
        let decode = |eye: usize| {
            scan_driver::rle::decode_mjpg_gray(&pair[eye].0.payload, 1920, 1200).unwrap()
        };
        let mut frame = Input {
            width: 1920,
            height: 1200,
            g1: decode(0),
            g2: decode(1),
            sample: Some(synthetic_sample(
                pair[0].0.timestamp_us.min(pair[1].0.timestamp_us) - 1000,
            )),
            raw: Some(pair),
            precision: Some(scan_driver::traits::PrecisionGeometry::ProfileV3),
            exposure_us: 2700,
        };
        let (pose, mut summary, laser) =
            super::super::capture_instant_genlocked_pose(&frame, &cal, &board, "health").unwrap();
        let original = legacy.poses[i].as_ref().unwrap();
        assert!(
            pose.dots
                .iter()
                .map(|d| d.dot_index)
                .eq(original.dots.iter().map(|d| d.dot_index))
        );
        // Isolate the low bits from the V2 change in dot centroids.
        frame.precision = None;
        let old = super::super::capture_instant_genlocked_pose(&frame, &cal, &board, "health")
            .unwrap()
            .0;
        frame.precision = Some(scan_driver::traits::PrecisionGeometry::ProfileV3);
        assert_eq!(pose.dots, old.dots);
        let changed = pose
            .laser_obs
            .iter()
            .zip(&old.laser_obs)
            .filter(|(a, b)| a.ir1_cal_uv == b.ir1_cal_uv && a.ir2_cal_uv != b.ir2_cal_uv)
            .count();
        assert!(
            changed > 0,
            "wire IR1 (calibration IR2) was not refined at pose {i}"
        );
        eprintln!("pose {}: {changed} changed secondary observations", i + 1);
        summary.slot_index = i;
        scratch
            .save(
                &frame,
                &blobs,
                session,
                (&pose, &Value::Null),
                &summary,
                &laser,
            )
            .unwrap();
        assert_eq!(
            scratch.read_pose(i).unwrap().0["laser_geometry"],
            "profile-v3"
        );
        let (stored, basis, _) = scratch.read_pose(i).unwrap();
        assert_eq!(basis, cal);
        let acq = &stored["acquisition"];
        assert_eq!(acq["temperature"]["status"], "valid");
        assert_eq!(acq["transport_stream_for_cal_camera"], json!([2, 1]));
        assert_eq!(acq["profile"], PROFILE);
        assert_eq!(acq["driver_precision"], PROFILE);
        expected.push((pose.dots, pose.laser_obs));
        if i == 0 {
            frame.g1[0] ^= 1;
            assert!(frame.profile_bits().is_err());
            frame.g1[0] ^= 1;
            frame.g2[0] ^= 1;
            assert!(frame.profile_bits().is_err(), "reject unreplayable IR2");
        }
    }
    // ACTCAL01 predates the separate 4036 IMU time shift. A live retake must
    // match every archived coefficient but not that unrecorded field.
    let mut live = cal.clone();
    live.imu.timeshift_cam_to_imu = 0.001;
    let restored = super::super::restore::load(&scratch, &board, &id, Some(&live)).unwrap();
    live.ir1_intrinsics.fx += 0.001;
    assert!(super::super::restore::load(&scratch, &board, &id, Some(&live)).is_err());
    for (pose, (dots, obs)) in restored.poses.iter().flatten().zip(expected) {
        assert_eq!(pose.dots, dots);
        assert_eq!(pose.laser_obs, obs);
    }
    // Reviewing a previous candidate must start from the same immutable snapshot.
    let mut snap = super::super::CalibrationWizardSnapshot::default();
    let first = restored.review(&board, true, &mut snap).unwrap();
    snap.solve_report = Some(first.clone());
    let second = restored.review(&board, true, &mut snap).unwrap();
    assert_eq!(first.calibrated, second.calibrated);
    let saved = super::super::SavedCalibrationOverride::from_report(
        "creality-raptor",
        &board.serial,
        &first,
        true,
    );
    assert_eq!(saved.apply_to_factory(&cal), first.calibrated);
    assert_eq!(saved.apply_to_factory(&first.calibrated), first.calibrated);
    assert_eq!(first.baseline_factory_mm, second.baseline_factory_mm);
    eprintln!(
        "repeat solve: updated={:?}, safety={}, gates={:?}",
        first.planes_updated, first.safety_passed, first.gate_failures
    );
    let (meta, _, frames) = scratch.read_pose(0).unwrap();
    let pair = frames.map(|r| {
        let timing = CaptureTiming {
            stream: r.kind,
            sequence: r.sequence,
            host_receipt_us: r.timestamp_us,
            transport_timestamp_us: r.timestamp_us,
            transport_flags: 0,
            uvc_pts: Some(r.kind as u32),
            v4l2_pts: None,
        };
        Arc::new((r, timing))
    });
    let sample = synthetic_sample(pair[0].0.timestamp_us.min(pair[1].0.timestamp_us) - 1000);
    scratch
        .commit_pose(0, &pair, &blobs, &meta, Some(&sample))
        .unwrap();
    let rejected = scratch.read_pose(0).is_err();
    fs::remove_dir_all(scratch.dir).unwrap();
    assert!(rejected, "tagged profile requires matching direct PTS");
}

#[test]
#[ignore = "requires CBR1_SESSION with nine ordinary views"]
fn supplemental_review_requires_recorded_tilt() {
    let base = std::path::PathBuf::from(std::env::var_os("CBR1_SESSION").unwrap());
    let source = Archive::open_complete(&base).unwrap();
    let mut a = Archive::create(&std::env::temp_dir()).unwrap();
    let mut slots: [Option<String>; 9] = Default::default();
    slots[4] = source.slots[4].clone();
    let name = slots[4].as_ref().unwrap();
    fs::copy(base.join(name), a.dir.join(name)).unwrap();
    a.update(slots).unwrap();
    a.mark_extra(4).unwrap();
    let err = crate::calibration_worker::review_cbr1_coverage(&base, &[(5, a.dir.clone())])
        .err()
        .unwrap();
    fs::remove_dir_all(a.dir).unwrap();
    assert!(err.contains("Neigung"), "{err}");
}

#[test]
fn supplemental_capture_is_not_a_retake_or_incomplete_wizard() {
    let mut a = Archive::create(&std::env::temp_dir()).unwrap();
    let cache = Cache::default();
    let mut sink = cache.sink();
    feed(&mut sink, StreamKind::Ir1, 2);
    feed(&mut sink, StreamKind::Ir2, 7);
    let pair = cache.pair([(2, 1002), (7, 1007)]).unwrap();
    a.commit(4, &pair, &[], &json!({})).unwrap();
    assert!(Archive::open_extra(&a.dir, 4).is_err());
    a.mark_extra(4).unwrap();
    assert!(Archive::open_complete(&a.dir).is_err());
    let holdout = Archive::open_holdout(&a.dir).unwrap();
    assert!(!holdout.recorded(0));
    assert!(holdout.recorded(4));
    assert_eq!(holdout.slots, a.slots);
    assert!(Archive::open_extra(&a.dir, 0).is_err());
    assert_eq!(Archive::open_extra(&a.dir, 4).unwrap().slots, a.slots);
    a.commit(4, &pair, &[], &json!({})).unwrap();
    assert!(Archive::open_extra(&a.dir, 4).is_err());
    fs::remove_dir_all(a.dir).unwrap();
}

#[test]
fn equal_timestamps_never_reuse_an_archive() {
    let root = Archive::create(&std::env::temp_dir()).unwrap().dir;
    let a = Archive::create_at(&root, 123).unwrap();
    let b = Archive::create_at(&root, 123).unwrap();
    assert!(a.dir < b.dir);
    assert!(a.dir.is_dir() && b.dir.is_dir());
    fs::remove_dir(a.dir).unwrap();
    fs::remove_dir(b.dir).unwrap();
    fs::remove_dir(root).unwrap();
}

#[test]
fn native_shoulders_follow_wire_ir1_on_every_sampled_row() {
    let mut gray = [5; 64 * 5];
    let mut low = [0; 16 * 5];
    for y in 0..5 {
        gray[y * 64 + 20] = 45;
        low[y * 16 + 5] = 0b00_11_00_00;
    }
    for swap in [false, true] {
        let rows = super::super::profile_rows([&gray, &gray], &low, (64, 5), swap).unwrap();
        assert_eq!((rows[0].len(), rows[1].len()), (3, 5));
        for (i, eye) in rows.iter().enumerate() {
            let center = if i == usize::from(swap) {
                20. + 3. / 163.
            } else {
                20.
            };
            assert!(eye.iter().all(|row| row[0].subpixel_col == center));
        }
        assert!(super::super::profile_rows([&gray, &gray], &low[1..], (64, 5), swap).is_err());
    }
}

#[test]
fn profile_requires_direct_timing_and_never_falls_back_on_invalid_rle() {
    let cache = Cache::default();
    let mut sink = cache.sink();
    feed(&mut sink, StreamKind::Ir1, 2);
    feed(&mut sink, StreamKind::Ir2, 7);
    let mut frame = Input {
        width: 2,
        height: 2,
        g1: vec![2; 4],
        g2: vec![7; 4],
        sample: None,
        raw: cache.pair([(2, 1002), (7, 1007)]),
        exposure_us: 2700,
        precision: Some(scan_driver::traits::PrecisionGeometry::ProfileV3),
    };
    assert!(frame.profile_bits().is_err());
    feed_timed(&mut sink, StreamKind::Ir1, 2, Some(7));
    feed_timed(&mut sink, StreamKind::Ir2, 7, Some(7));
    frame.raw = cache.pair([(2, 1007), (7, 1007)]);
    assert!(frame.raw.is_some());
    assert!(frame.profile_bits().is_err());
    frame.precision = None;
    assert!(frame.profile_bits().unwrap().is_none());
}

#[test]
fn direct_cache_matches_exact_pts_and_pair_availability_time() {
    let cache = Cache::default();
    let mut sink = cache.sink();
    let keys = [(2, 1007), (7, 1007)];
    feed_timed(&mut sink, StreamKind::Ir1, 2, Some(99));
    feed_timed(&mut sink, StreamKind::Ir2, 7, Some(98));
    assert!(cache.pair(keys).is_none());
    feed_timed(&mut sink, StreamKind::Ir2, 7, Some(99));
    let pair = cache
        .pair(keys)
        .expect("later receipt belongs to both live packets");
    assert_eq!(pair[0].0.timestamp_us, 1002);
    assert!(cache.pair([(2, 1008), (7, 1008)]).is_none());
    assert!(cache.pair([(3, 1007), (7, 1007)]).is_none());
    assert!(cache.pair([(2, 1002), (7, 1007)]).is_none());
}

fn feed(sink: &mut scan_driver::RecordSink, stream: StreamKind, seq: u32) {
    feed_timed(sink, stream, seq, None)
}

fn feed_timed(sink: &mut scan_driver::RecordSink, stream: StreamKind, seq: u32, pts: Option<u32>) {
    let t = CaptureTiming {
        stream,
        sequence: seq,
        host_receipt_us: 1000 + i64::from(seq),
        transport_timestamp_us: 1000 + i64::from(seq),
        transport_flags: 0,
        uvc_pts: pts,
        v4l2_pts: None,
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
        sample: None,
        raw: None,
        precision: None,
        exposure_us: 2700,
    };
    let board = CalibrationBoard {
        serial: "test-board".into(),
        points_mm: vec![[1., 2.]; 38],
        reference_values: [3.; 4],
    };
    let mut ctx = context(&board, "test-device", "test-driver", &Default::default());
    ctx["firmware"] = "1.5.9".into();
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
        frame_count: 1,
        distance_std_mm: 0.,
        tilt_std_deg: 0.,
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
    let quality = dot_quality([&[], &[]], &[], false);
    assert!(
        a.save(&input, &[], &ctx, (&pose, &quality), &summary, &laser)
            .is_err()
    );
    assert!(a.slots[8].is_none());
    input.raw = cache.pair([(2, 1002), (7, 1007)]);
    let blobs = synthetic_blobs();
    a.save(&input, &blobs, &ctx, (&pose, &quality), &summary, &laser)
        .unwrap();
    let mut r =
        RawReader::open(File::open(a.dir.join(a.slots[8].as_ref().unwrap())).unwrap()).unwrap();
    let cfg = CaptureConfig::decode(&r.next_record().unwrap().unwrap().payload).unwrap();
    let v: Value = serde_json::from_slice(&cfg.context).unwrap();
    assert_eq!(v["slot"], 9);
    assert_eq!(v["schema"], "CBR1-POSE-2");
    assert_eq!(v["acquisition"]["temperature"]["status"], "missing");
    assert_eq!(v["acquisition"]["temperature"]["property"], 1056);
    assert_eq!(
        v["dot_quality"]["transport_stream_for_cal_camera"],
        json!([1, 2])
    );
    assert_eq!(v["dot_quality"]["cameras"], json!([[], []]));
    assert_eq!(v["session"]["points_mm"].as_array().unwrap().len(), 38);
    assert_eq!(v["dots"][0][1], json!([1., 2.]));
    assert_eq!(v["samples"].as_array().unwrap().len(), 2400);
    assert_eq!(v["samples"][2399][7], -0.02);
    assert_eq!(v["solver_stride"], 1);
    a.clear(None).unwrap();
    assert!(a.slots.iter().all(Option::is_none));
    fs::remove_dir_all(a.dir).unwrap();
}

#[test]
fn synthetic_1056_timeout_invalid_and_future_replies_never_block_a_pose() {
    assert!(supported("1.5.9"));
    assert!(!supported("1.5.8"));
    let cache = Cache::default();
    let mut sink = cache.sink();
    feed(&mut sink, StreamKind::Ir1, 2);
    feed(&mut sink, StreamKind::Ir2, 7);
    let pair = cache.pair([(2, 1002), (7, 1007)]).unwrap();
    let mut poller = Poller::default();
    let mut late = None;
    poller.poll(1, |tx| {
        late = Some(tx);
        Ok(())
    });
    poller.poll(500, |_| panic!("second request while pending"));
    assert!(poller.for_pair(&pair).is_none());
    poller.poll(1_000_001, |tx| {
        tx.try_send(Ok(vec![0; 44])).unwrap();
        Ok(())
    });
    assert!(
        late.unwrap()
            .try_send(Ok(synthetic_sample(90).raw))
            .is_err()
    );
    poller.poll(1_000_002, |_| unreachable!());
    assert!(poller.for_pair(&pair).is_none());
    let mut poller = Poller::default();
    poller.poll(40, |tx| {
        tx.try_send(Ok(synthetic_sample(50).raw)).unwrap();
        Ok(())
    });
    poller.poll(50, |_| unreachable!());
    poller.poll(1_000_040, |tx| {
        tx.try_send(Ok(synthetic_sample(1_000_050).raw)).unwrap();
        Ok(())
    });
    poller.poll(1_000_050, |_| unreachable!());
    assert_eq!(poller.for_pair(&pair).unwrap().observed, 50);
}

#[test]
fn synthetic_1056_crc_valid_substitution_and_stale_sample() {
    let mut archive = Archive::create(&std::env::temp_dir()).unwrap();
    let blobs = synthetic_blobs();
    let cal = decode_active_calibration(&blobs[0].1).unwrap();
    let pair = [StreamKind::Ir1, StreamKind::Ir2].map(|kind| {
        let time = CaptureTiming {
            stream: kind,
            sequence: 8,
            host_receipt_us: 3_000_000,
            transport_timestamp_us: 2_990_000,
            transport_flags: 0,
            uvc_pts: None,
            v4l2_pts: None,
        };
        Arc::new((
            RawRecord {
                kind,
                width: 1920,
                height: 1200,
                fourcc: u32::from_le_bytes(*b"MJPG"),
                sequence: 8,
                timestamp_us: time.transport_timestamp_us,
                payload: vec![1, 2, 3],
            },
            time,
        ))
    });
    let mut meta = json!({"schema":"CBR1-POSE-2","slot":1,"requested_exposure_us":2300,"session":{"firmware":"1.5.9","requested_gain":1000,"requested_laser_power":4}});
    let describe = |meta: &Value, sample: Option<&acquisition::Sample>| {
        acquisition::describe(
            meta,
            &cal,
            [&pair[0].0, &pair[1].0],
            [pair[0].1, pair[1].1],
            sample,
        )
    };
    assert!(describe(&meta, Some(&synthetic_sample(3_000_001))).is_err());
    let mut sample = synthetic_sample(1_000_000);
    meta["acquisition"] = describe(&meta, Some(&sample)).unwrap();
    archive
        .commit_pose(0, &pair, &blobs, &meta, Some(&sample))
        .unwrap();
    let (saved, restored, _) = archive.read_pose(0).unwrap();
    assert_eq!(restored, cal);
    let acq = &saved["acquisition"];
    assert_eq!(acq["temperature"]["status"], "stale");
    assert_eq!(acq["temperature"]["age_upper_bound_us"], 2_000_010);
    assert_eq!(acq["settings"]["requested"]["exposure_us"], 2300);
    assert_eq!(acq["settings"]["requested"]["gain"], 1000);
    assert_eq!(acq["settings"]["actual"]["exposure_us"], Value::Null);
    assert_eq!(acq["settings"]["actual"]["gain"], Value::Null);
    let mut reader =
        RawReader::open(File::open(archive.dir.join(archive.slots[0].as_ref().unwrap())).unwrap())
            .unwrap();
    reader.next_record().unwrap();
    let blob = reader.next_record().unwrap().unwrap();
    assert_eq!(
        (blob.kind, blob.sequence, blob.timestamp_us),
        (StreamKind::CalibBlob, 1056, 1_000_000)
    );
    assert_eq!(blob.payload, sample.raw);
    for key in [
        "/acquisition/temperature/age_us",
        "/acquisition/temperature/status",
        "/acquisition/temperature/property",
        "/acquisition/transport_stream_for_cal_camera",
        "/acquisition/settings/actual/gain",
        "/acquisition/basis/sha256",
        "/requested_exposure_us",
        "/schema",
    ] {
        let mut bad = meta.clone();
        *bad.pointer_mut(key).unwrap() = json!(999);
        archive
            .commit_pose(0, &pair, &blobs, &bad, Some(&sample))
            .unwrap();
        assert!(archive.read_pose(0).is_err(), "{key}");
    }
    archive.commit(0, &pair, &blobs, &meta).unwrap();
    assert!(archive.read_pose(0).is_err());
    let mut wrong = cal.clone();
    wrong.ir2_intrinsics.fy += 0.0001;
    let changed = [(
        ACTIVE_CALIBRATION_RECORD_ID,
        scan_cal::capture::encode_active_calibration(&wrong),
    )];
    archive
        .commit_pose(0, &pair, &changed, &meta, Some(&sample))
        .unwrap();
    assert!(archive.read_pose(0).is_err());
    sample.raw[43] ^= 1;
    archive
        .commit_pose(0, &pair, &blobs, &meta, Some(&sample))
        .unwrap();
    assert!(archive.read_pose(0).is_err());
    meta["acquisition"] = describe(&meta, None).unwrap();
    archive.commit(0, &pair, &blobs, &meta).unwrap();
    assert_eq!(
        archive.read_pose(0).unwrap().0["acquisition"]["temperature"]["status"],
        "missing"
    );
    archive
        .commit(0, &pair, &[blobs[0].clone(), blobs[0].clone()], &meta)
        .unwrap();
    assert!(archive.read_pose(0).is_err());
    fs::remove_dir_all(archive.dir).unwrap();
}

fn synthetic_blobs() -> Vec<(u32, Vec<u8>)> {
    let k = scan_cal::CameraIntrinsics {
        width: 1920,
        height: 1200,
        fx: 2100.,
        fy: 2100.,
        cx: 960.,
        cy: 600.,
    };
    let cal = scan_cal::ScannerCalibration {
        ir1_intrinsics: k,
        ir2_intrinsics: k,
        rgb_intrinsics: k,
        ir1_distortion: Default::default(),
        ir2_distortion: Default::default(),
        rgb_distortion: Default::default(),
        ir1_to_ir2: Default::default(),
        ir1_to_rgb: Default::default(),
        imu: Default::default(),
        laser_planes: vec![],
        frame_mapping: Default::default(),
    };
    vec![(
        ACTIVE_CALIBRATION_RECORD_ID,
        scan_cal::capture::encode_active_calibration(&cal),
    )]
}

fn synthetic_sample(observed: i64) -> acquisition::Sample {
    let mut raw = vec![0; 44];
    raw[2..6].copy_from_slice(&25.1f32.to_le_bytes());
    raw[6..10].copy_from_slice(&31.2f32.to_le_bytes());
    raw[43] = 123;
    acquisition::Sample {
        requested: observed - 10,
        observed,
        raw,
    }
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
fn save_member(a: &mut Archive, slot: usize, index: Option<usize>, seq: u32) -> Result<(), String> {
    let receipt = 10000 + i64::from(seq);
    let pair = [StreamKind::Ir1, StreamKind::Ir2].map(|kind| {
        let time = CaptureTiming {
            stream: kind,
            sequence: seq,
            host_receipt_us: receipt,
            transport_timestamp_us: receipt,
            transport_flags: 0,
            uvc_pts: Some(seq),
            v4l2_pts: None,
        };
        Arc::new((
            RawRecord {
                kind,
                width: 1920,
                height: 1200,
                fourcc: u32::from_le_bytes(*b"MJPG"),
                sequence: seq,
                timestamp_us: receipt,
                payload: vec![1, 2, seq as u8],
            },
            time,
        ))
    });
    let frame = Input {
        width: 1920,
        height: 1200,
        g1: vec![],
        g2: vec![],
        raw: Some(pair),
        sample: Some(synthetic_sample(receipt - 20)),
        precision: Some(scan_driver::traits::PrecisionGeometry::ProfileV3),
        exposure_us: 2700,
    };
    let ctx = json!({"scanner":"s","board":"b","firmware":"1.5.9","requested_gain":1000,"requested_laser_power":4});
    let pose = CalibrationPoseCapture {
        label: "pose".into(),
        dots: vec![],
        laser_obs: vec![],
        mean_accel_g: None,
    };
    let summary = CapturedPoseSummary {
        frame_count: 1,
        distance_std_mm: 0.,
        tilt_std_deg: 0.,
        slot_index: slot,
        label: pose.label.clone(),
        dot_count: 0,
        laser_samples: 0,
        distance_mm: 250.,
        tilt_deg: 1.,
        factory_cmm_rms_mm: 0.1,
        clipped_pct: 0.,
        laser_rms_mm: 0.02,
        solved_rms_mm: None,
    };
    let laser = LaserBoardEvaluation {
        samples: vec![],
        per_plane: vec![],
        overall_rms_offset_mm: 0.,
        overall_rms_depth_mm: 0.,
    };
    let quality = json!({"transport_stream_for_cal_camera":[1,2],"sequence":seq});
    let blobs = synthetic_blobs();
    match index {
        None => a.save(&frame, &blobs, &ctx, (&pose, &quality), &summary, &laser),
        Some(i) => {
            a.save_burst_member(&frame, &blobs, &ctx, (&pose, &quality), &summary, &laser, i)
        }
    }
}

#[test]
fn burst_is_published_only_after_sixteen_and_preserves_each_pair() {
    let mut a = Archive::create(&std::env::temp_dir()).unwrap();
    save_member(&mut a, 4, None, 1).unwrap();
    let current = a.dir.join("current.json");
    let before = fs::read(&current).unwrap();
    save_member(&mut a, 4, Some(0), 2).unwrap();
    assert_eq!(fs::read_dir(&a.dir).unwrap().count(), 3);
    assert!(save_member(&mut a, 4, Some(2), 3).is_err());
    for i in 0..16 {
        assert_eq!(fs::read(&current).unwrap(), before);
        assert_eq!(a.frame_count(4), 1);
        assert_eq!(a.read_pose(4).unwrap().2[0].sequence, 1);
        save_member(&mut a, 4, Some(i), 10 + i as u32).unwrap();
    }
    let restored = Archive::open_holdout(&a.dir).unwrap();
    assert_eq!(restored.frame_count(4), 16);
    assert_eq!(restored.read_pose(4).unwrap().2[0].sequence, 10);
    assert!(restored.read_member(4, 16).is_err());
    for i in 0..16 {
        let (meta, _, raw) = restored.read_member(4, i).unwrap();
        assert_eq!(raw[0].payload, [1, 2, 10 + i as u8]);
        assert_eq!(meta["dot_quality"]["sequence"], 10 + i);
        assert_eq!(meta["laser_geometry"], PROFILE);
        assert_eq!(meta["acquisition"]["temperature"]["observed_us"], 9990 + i);
    }
    fs::remove_dir_all(a.dir).unwrap();
}
#[test]
fn burst_rejects_repeated_frames_and_rolls_back_failed_publication() {
    let mut a = Archive::create(&std::env::temp_dir()).unwrap();
    save_member(&mut a, 0, None, 1).unwrap();
    save_member(&mut a, 0, Some(0), 3).unwrap();
    assert!(save_member(&mut a, 0, Some(1), 3).is_err());
    save_member(&mut a, 0, Some(0), 4).unwrap();
    a.cancel_burst();
    assert_eq!(fs::read_dir(&a.dir).unwrap().count(), 2);
    for i in 0..15 {
        save_member(&mut a, 0, Some(i), 10 + i as u32).unwrap();
    }
    fs::create_dir(a.dir.join(".current.json.part")).unwrap();
    assert!(save_member(&mut a, 0, Some(15), 25).is_err());
    assert_eq!(a.frame_count(0), 1);
    assert_eq!(
        Archive::open_holdout(&a.dir)
            .unwrap()
            .read_pose(0)
            .unwrap()
            .2[0]
            .sequence,
        1
    );
    fs::remove_dir_all(a.dir).unwrap();
}

#[test]
fn mixed_retake_copies_only_selected_members_and_rejects_invalid_siblings() {
    let mut a = Archive::create(&std::env::temp_dir()).unwrap();
    for slot in 0..9 {
        save_member(&mut a, slot, None, 1).unwrap();
    }
    for i in 0..16 {
        save_member(&mut a, 4, Some(i), 10 + i as u32).unwrap();
    }
    let a = Archive::open_complete(&a.dir).unwrap();
    let mut copy = Archive::create(&std::env::temp_dir()).unwrap();
    a.copy_except(&mut copy, 2).unwrap();
    assert_eq!(copy.frame_count(2), 0);
    assert_eq!(
        copy.read_member(4, 15).unwrap().2,
        a.read_member(4, 15).unwrap().2
    );
    save_member(&mut copy, 2, None, 100).unwrap();
    assert!(Archive::open_complete(&copy.dir).is_ok());
    let stem = copy.slots[4].as_deref().unwrap();
    let path = |i| copy.dir.join(burst::member(stem, i));
    fs::copy(path(0), path(16)).unwrap();
    fs::remove_file(path(9)).unwrap();
    assert!(Archive::open_complete(&copy.dir).is_err());
    fs::copy(path(10), path(9)).unwrap();
    assert!(copy.read_member(4, 9).is_err());
    assert!(Archive::open_complete(&copy.dir).is_err());
    let mut other = Archive::create(&std::env::temp_dir()).unwrap();
    assert!(copy.copy_except(&mut other, 1).is_err());
    assert!(!other.dir.join("current.json").exists());
    fs::remove_dir_all(other.dir).unwrap();
    fs::remove_dir_all(copy.dir).unwrap();
    fs::remove_dir_all(a.dir).unwrap();
}
#[test]
fn latest_skips_supplemental_and_broken_sets_even_with_spare_frames() {
    let root = Archive::create(&std::env::temp_dir()).unwrap().dir;
    let mut old = Archive::create_at(&root, 11).unwrap();
    let mut newer = Archive::create_at(&root, 12).unwrap();
    for slot in 0..9 {
        save_member(&mut old, slot, None, 1).unwrap();
        save_member(&mut newer, slot, None, 2).unwrap();
    }
    let latest = || Archive::latest_in(&root, "s", "b").unwrap().dir;
    assert_eq!(latest(), newer.dir);
    fs::write(newer.dir.join("extra.json"), b"{}").unwrap();
    assert_eq!(latest(), old.dir);
    fs::remove_file(newer.dir.join("extra.json")).unwrap();
    for i in 0..16 {
        save_member(&mut newer, 4, Some(i), 10 + i as u32).unwrap();
    }
    assert_eq!(latest(), newer.dir);
    let stem = newer.slots[4].as_deref().unwrap();
    fs::rename(
        newer.dir.join(burst::member(stem, 8)),
        newer.dir.join(burst::member(stem, 16)),
    )
    .unwrap();
    assert_eq!(latest(), old.dir);
    fs::remove_dir_all(root).unwrap();
}

#[test]
fn reopened_burst_retake_never_reuses_published_members() {
    let mut a = Archive::create(&std::env::temp_dir()).unwrap();
    for i in 0..16 {
        save_member(&mut a, 4, Some(i), 10 + i as u32).unwrap();
    }
    a.record_solve(false).unwrap();
    let mut reopened = Archive::open_holdout(&a.dir).unwrap();
    for i in 0..16 {
        save_member(&mut reopened, 4, Some(i), 30 + i as u32).unwrap();
    }
    reopened.record_solve(true).unwrap();
    assert_eq!(a.read_member(4, 15).unwrap().2[0].sequence, 25);
    assert_eq!(reopened.read_member(4, 15).unwrap().2[0].sequence, 45);
    fs::remove_dir_all(a.dir).unwrap();
}
