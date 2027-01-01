//! All fixtures in this file are synthetic; no hardware/reconstruction claims.
use scan_io::capture_integrity::inspect_capture;
use scan_io::raw_recording::{RawRecord, RawWriter, StreamKind};
use std::io::Write;
use std::path::PathBuf;
use std::sync::atomic::{AtomicUsize, Ordering};

fn path() -> PathBuf {
    static ID: AtomicUsize = AtomicUsize::new(0);
    std::env::temp_dir().join(format!(
        "capture-integrity-{}-{}.raw",
        std::process::id(),
        ID.fetch_add(1, Ordering::Relaxed)
    ))
}
fn record(kind: StreamKind, timestamp_us: i64, sequence: u32, payload: Vec<u8>) -> RawRecord {
    RawRecord {
        kind,
        width: 0,
        height: 0,
        fourcc: 0,
        sequence,
        timestamp_us,
        payload,
    }
}
fn fixture(records: &[RawRecord]) -> PathBuf {
    let p = path();
    let mut w = RawWriter::create(std::fs::File::create(&p).unwrap()).unwrap();
    for r in records {
        w.write_record(r).unwrap();
    }
    w.write_end_record(0).unwrap();
    p
}
fn imu(times: &[u64], host: i64, seq: u32) -> RawRecord {
    let mut payload = vec![1, 7, 24, times.len() as u8, 0, 0, 0, 0];
    for (i, ts) in times.iter().enumerate() {
        let mut sample = [0u8; 24];
        sample[..2].copy_from_slice(&(i as u16).to_le_bytes());
        sample[16..].copy_from_slice(&ts.to_le_bytes());
        payload.extend(sample);
    }
    let mut r = record(StreamKind::Imu, host, seq, payload);
    r.fourcc = u32::from_le_bytes(*b"HID1");
    r
}
#[test]
fn ten_sample_248_byte_hid_report_is_not_rejected_by_an_eight_sample_cap() {
    let p = fixture(&[imu(
        &[
            100, 5100, 10100, 15100, 20100, 25100, 30100, 35100, 40100, 45100,
        ],
        100,
        1,
    )]);
    let report = inspect_capture(&p, None).unwrap();
    assert_eq!(report.imu_samples, 10, "{}", report.to_text());
    assert_eq!(report.streams[3].invalid_payloads, 0);
    assert_eq!(report.imu_device_timing.frequency_hz(), Some(200.));
    std::fs::remove_file(p).unwrap();
}

#[test]
fn imu_zeit_gleichstand_ist_kein_ruecksprung_und_loescht_keine_probe() {
    let p = fixture(&[
        imu(&[2054276465], 132752604068, 253),
        imu(&[2054301565, 2054301565], 132752629190, 254),
    ]);
    let r = inspect_capture(&p, None).unwrap();
    std::fs::remove_file(p).unwrap();
    assert_eq!(r.imu_samples, 3);
    assert_eq!(r.imu_device_timing.nonmonotonic, 1);
    assert_eq!(r.imu_device_timing.frequency_hz(), None);
    assert_eq!(r.imu_device_timing.max_gap_us, 25100);
    assert!(r.to_text().contains("equal=1, backwards=0"));
    assert!(
        r.to_text()
            .contains("sequence=254, slot=1, previous_us=2054301565, device_us=2054301565")
    );
    assert!(r.to_json().contains(r#""equal":1,"backwards":0"#));
}

#[test]
fn imu_zeit_zeigt_auch_aussetzer_unter_der_langlueckengrenze() {
    let p = fixture(&[
        imu(&[10000, 17500], 100, 1),
        imu(&[27540, 42540], 200, 2),
        imu(&[57541, 57540], 300, 3),
    ]);
    let r = inspect_capture(&p, None).unwrap();
    std::fs::remove_file(p).unwrap();
    assert_eq!(r.imu_samples, 6);
    assert_eq!(r.imu_device_timing.long_gaps, 1);
    assert!(r.to_text().contains("equal=0, backwards=1"));
    assert!(r.to_json().contains(r#""intervals_7500_to_15000_us":2"#));
    assert!(
        r.warnings
            .iter()
            .any(|w| w.contains("7500 < delta <= 15000 us"))
    );
}

#[test]
fn two_sample_hid_batches_keep_host_and_device_clocks_separate() {
    let p = fixture(&[imu(&[100, 5100], 10000, 1), imu(&[10100, 15100], 20000, 2)]);
    let report = inspect_capture(&p, None).unwrap();
    assert_eq!(report.streams[3].records, 2);
    assert_eq!(report.imu_samples, 4);
    assert_eq!(report.streams[3].host_timing.duration_us(), Some(10000));
    assert_eq!(report.streams[3].host_timing.frequency_hz(), Some(100.0));
    assert_eq!(report.imu_device_timing.frequency_hz(), Some(200.0));
    assert!(report.raw_record_replay_passed);
    assert!(report.to_text().contains("not scanner reconstruction"));
    std::fs::remove_file(p).unwrap();
}
#[test]
fn corruption_truncation_and_bad_timestamps_are_reported_without_false_success() {
    let p = fixture(&[imu(&[100, 100], -1, 1), imu(&[5100], -2, 4)]);
    let report = inspect_capture(&p, None).unwrap();
    assert!(!report.passed());
    assert_eq!(report.streams[3].host_timing.nonmonotonic, 1);
    assert_eq!(report.streams[3].sequence_gaps, 2);
    assert_eq!(report.imu_device_timing.nonmonotonic, 1);
    assert!(report.errors.iter().any(|e| e.contains("timestamp")));
    assert!(report.errors.iter().any(|e| e.contains("calibration")));
    let bytes = std::fs::read(&p).unwrap();
    for damaged in [bytes[..bytes.len() - 1].to_vec(), {
        let mut b = bytes;
        b[50] ^= 1;
        b
    }] {
        std::fs::write(&p, damaged).unwrap();
        let bad = inspect_capture(&p, None).unwrap();
        assert!(!bad.raw_record_replay_passed);
        assert!(!bad.errors.is_empty());
    }
    std::fs::remove_file(p).unwrap();
}
#[test]
fn legacy_replay_is_not_mislabeled_as_bitflip_verified() {
    let p = path();
    let mut bytes = b"RAPTRAW1".to_vec();
    bytes.extend(1u32.to_le_bytes());
    bytes.extend(0u32.to_le_bytes());
    let mut end = [0u8; 28];
    end[0] = 7;
    bytes.extend(end);
    std::fs::write(&p, bytes).unwrap();
    let r = inspect_capture(&p, None).unwrap();
    assert!(r.raw_record_replay_passed);
    assert!(!r.raw_checksums_verified);
    assert!(r.warnings.iter().any(|w| w.contains("bitflip")));
    std::fs::remove_file(p).unwrap();
}
#[test]
fn mjpg_descriptor_non_jpeg_rle_is_unvalidated_not_malformed_jpeg() {
    let mut image = record(StreamKind::Ir1, 100, 1, vec![17, 0x87, 0, 0]);
    image.width = 4;
    image.height = 1;
    image.fourcc = u32::from_le_bytes(*b"MJPG");
    let p = fixture(&[image]);
    let report = inspect_capture(&p, None).unwrap();
    assert_eq!(
        report.streams[0].invalid_payloads,
        0,
        "{}",
        report.to_text()
    );
    assert_eq!(report.streams[0].unsupported_layouts, 1);
    assert!(
        report
            .warnings
            .iter()
            .any(|w| w.contains("layout not validated"))
    );
    std::fs::remove_file(p).unwrap();
}

#[test]
fn context_and_transport_layout_failures_are_counted() {
    use scan_io::raw_recording::*;
    let mut image = record(StreamKind::Rgb, 100, 1, vec![0; 3]);
    image.width = 2;
    image.height = 1;
    image.fourcc = u32::from_le_bytes(*b"YUYV");
    let p = fixture(&[
        record(StreamKind::CaptureConfig, 0, 0, vec![1, 1, 0]),
        record(StreamKind::CalibBlob, 0, 4026, vec![1]),
        record(StreamKind::CalibBlob, 0, 4027, vec![1]),
        SettingsEvent {
            field: SettingsField::Gain,
            value: SettingsValue::U32(50),
        }
        .to_record(50),
        FrameGapRecord {
            stream: StreamKind::Rgb,
            last_seq: 1,
            next_seq: 4,
            reason: GapReason::SeqDiscontinuity,
        }
        .to_record(100),
        FrameRejectedRecord {
            stream: StreamKind::Rgb,
            sequence: 2,
            reason: RejectReason::PartialFrame,
        }
        .to_record(100),
        SessionEventRecord {
            phase: SessionPhase::Stop,
            reason: SessionReason::QueueOverflow,
        }
        .to_record(101),
        image,
    ]);
    let r = inspect_capture(&p, None).unwrap();
    assert_eq!(r.settings_changes, 1);
    assert_eq!(r.declared_dropped_frames, 2);
    assert_eq!(r.rejected_frames, 1);
    assert_eq!(r.fatal_recording_events, 1);
    assert_eq!(r.streams[2].invalid_payloads, 1);
    assert_eq!(r.calibration_blobs, 2);
    assert!(!r.active_calibration_validated);
    assert!(r.raw_checksums_verified);
    assert!(!r.passed());
    std::fs::remove_file(p).unwrap();
}
fn derived_fixture(raw: &std::path::Path, sigma: Vec<f32>) -> PathBuf {
    use scan_io::derived::*;
    let p = path();
    let rawbytes = std::fs::read(raw).unwrap();
    let reference = RawReference {
        name: raw.file_name().unwrap().to_str().unwrap().into(),
        size_bytes: rawbytes.len() as u64,
        crc32: crc32(&rawbytes),
    };
    let mut w = DerivedWriter::create(std::fs::File::create(&p).unwrap(), &reference).unwrap();
    w.write_record(&DerivedRecord::Frame(FrameDerived {
        frame_seq: 1,
        timestamp_us: 100,
        pose: [1., 0., 0., 0., 1., 0., 0., 0., 1., 0., 0., 0.],
        tracking_quality: 0.9,
        points: vec![[1., 2., 3.]],
        normals: vec![[0., 0., 1.]],
        sigmas_mm: sigma,
    }))
    .unwrap();
    w.finish().unwrap();
    p
}
#[test]
fn actual_derived_roundtrip_validates_raw_reference_and_unknown_sigma() {
    let p = fixture(&[]);
    for sigma in [vec![0.1], vec![0.0], vec![]] {
        let d = derived_fixture(&p, sigma.clone());
        let r = inspect_capture(&p, Some(&d)).unwrap();
        assert!(r.derived.replay_passed);
        assert!(r.derived.raw_reference_matches);
        assert_eq!(r.derived.frames, 1);
        assert_eq!(r.derived.points, 1);
        assert_eq!(r.derived.tracked_frames, 1);
        assert_eq!(
            r.derived.unknown_sigma_points,
            if sigma == vec![0.1] { 0 } else { 1 }
        );
        let mut bytes = std::fs::read(&d).unwrap();
        let n = bytes.len();
        bytes[n - 6] ^= 1;
        std::fs::write(&d, bytes).unwrap();
        let bad = inspect_capture(&p, Some(&d)).unwrap();
        assert!(!bad.derived.replay_passed);
        assert!(bad.errors.iter().any(|e| e.contains("derived")));
        std::fs::remove_file(d).unwrap();
    }
    let d = derived_fixture(&p, vec![0.1]);
    std::fs::OpenOptions::new()
        .append(true)
        .open(&p)
        .unwrap()
        .write_all(b"changed")
        .unwrap();
    assert!(
        !inspect_capture(&p, Some(&d))
            .unwrap()
            .derived
            .raw_reference_matches
    );
    std::fs::remove_file(p).unwrap();
    std::fs::remove_file(d).unwrap();
}
#[test]
fn text_and_json_sidecar_expose_scope_and_never_overwrite_raw() {
    let p = fixture(&[]);
    let r = inspect_capture(&p, None).unwrap();
    let json = r.to_json();
    assert!(json.contains("\"schema_version\":1"));
    assert!(json.contains("\"scanner_reconstruction_replay\":\"not_run\""));
    assert!(r.to_text().contains("Derived"));
    assert!(r.write_json(&p).is_err());
    let side = path();
    r.write_json(&side).unwrap();
    assert_eq!(std::fs::read_to_string(&side).unwrap(), json);
    assert!(r.write_json(&side).is_err());
    std::fs::remove_file(p).unwrap();
    std::fs::remove_file(side).unwrap();
}
#[test]
fn tracked_untracked_nan_pose_then_tracked_replays_and_counts_all_frames() {
    use scan_io::derived::*;
    let raw = fixture(&[]);
    let derived = derived_fixture(&raw, vec![0.1]);
    let mut reader = DerivedReader::open(std::fs::File::open(&derived).unwrap()).unwrap();
    let reference = reader.reference.clone();
    let record = reader.next_record().unwrap().unwrap();
    drop(reader);
    let mut writer =
        DerivedWriter::create(std::fs::File::create(&derived).unwrap(), &reference).unwrap();
    for (i, tracked) in [true, false, true].into_iter().enumerate() {
        let DerivedRecord::Frame(mut frame) = record.clone();
        frame.frame_seq = i as u32;
        frame.timestamp_us = 100 + i as i64 * 10_000;
        if !tracked {
            frame.pose = [f32::from_bits(0x7fc00017); 12];
            frame.tracking_quality = 0.;
        }
        writer.write_record(&DerivedRecord::Frame(frame)).unwrap();
    }
    writer.finish().unwrap();
    let report = inspect_capture(&raw, Some(&derived)).unwrap();
    assert!(report.derived.replay_passed, "{}", report.to_text());
    assert_eq!(report.derived.frames, 3);
    assert_eq!(report.derived.tracked_frames, 2);
    assert_eq!(report.derived.lost_tracking_frames, 1);
    assert_eq!(report.derived.invalid_values, 0);
    assert!(
        report
            .warnings
            .iter()
            .any(|w| w.contains("pose UNAVAILABLE"))
    );
    for p in [raw, derived] {
        std::fs::remove_file(p).unwrap();
    }
}

#[test]
fn absent_derived_normals_are_explicitly_reported_not_complete() {
    use scan_io::derived::*;
    let raw = fixture(&[]);
    let derived = derived_fixture(&raw, vec![0.1]);
    let mut reader = DerivedReader::open(std::fs::File::open(&derived).unwrap()).unwrap();
    let reference = reader.reference.clone();
    let DerivedRecord::Frame(mut frame) = reader.next_record().unwrap().unwrap();
    frame.normals.clear();
    drop(reader);
    let mut writer =
        DerivedWriter::create(std::fs::File::create(&derived).unwrap(), &reference).unwrap();
    writer.write_record(&DerivedRecord::Frame(frame)).unwrap();
    writer.finish().unwrap();
    let report = inspect_capture(&raw, Some(&derived)).unwrap();
    assert!(report.derived.replay_passed);
    assert_eq!(report.derived.normals, 0);
    assert!(
        report
            .warnings
            .iter()
            .any(|w| w.contains("normals MISSING")),
        "{}",
        report.to_text()
    );
    for p in [raw, derived] {
        std::fs::remove_file(p).unwrap();
    }
}

fn active_calibration() -> RawRecord {
    let mut text = String::from("OPEN3DSCAN_ACTIVE_CALIBRATION_V1\nsource=synthetic-fixture\n");
    for cam in ["ir1", "ir2", "rgb"] {
        text.push_str(&format!(
            "{cam}_intrinsics=2 1 1 1 1 0.5\n{cam}_distortion=0 0 0 0 0 0 0 0\n"
        ));
    }
    for transform in ["ir1_to_ir2", "ir1_to_rgb", "imu_to_ir1"] {
        text.push_str(&format!("{transform}=1 0 0 0 1 0 0 0 1 1 0 0\n"));
    }
    text.push_str(
        "imu_accel_bias=0 0 0\nimu_gyro_bias=0 0 0\nframe_mapping=0 0\nlaser_plane_0=1 0 0 1 0\n",
    );
    let mut rec = record(StreamKind::CalibBlob, 0, 0xffff_fffe, text.into_bytes());
    rec.fourcc = u32::from_le_bytes(*b"ACAL");
    rec
}
#[test]
fn full_synthetic_capture_can_pass_without_claiming_reconstruction() {
    let mut records = vec![
        record(StreamKind::CaptureConfig, 0, 0, vec![1, 0, 0]),
        active_calibration(),
        record(StreamKind::CalibBlob, 0, 0x200000, vec![1]),
    ];
    for kind in [StreamKind::Ir1, StreamKind::Ir2, StreamKind::Rgb] {
        let mut r = record(kind, 100, 1, vec![1, 2]);
        r.width = 2;
        r.height = 1;
        r.fourcc = u32::from_le_bytes(*b"GREY");
        records.push(r);
    }
    records.push(imu(&[100, 5100], 100, 1));
    let p = fixture(&records);
    let d = derived_fixture(&p, vec![0.1]);
    let r = inspect_capture(&p, Some(&d)).unwrap();
    assert!(r.active_calibration_validated, "{}", r.to_text());
    assert!(r.passed(), "{}", r.to_text());
    let mut badcal = active_calibration();
    badcal.payload = b"OPEN3DSCAN_ACTIVE_CALIBRATION_V1\nsource=custom\n".to_vec();
    let q = fixture(&[badcal]);
    assert!(
        !inspect_capture(&q, None)
            .unwrap()
            .active_calibration_validated
    );
    for p in [p, d, q] {
        std::fs::remove_file(p).unwrap();
    }
}
#[test]
fn expected_stream_metadata_never_hides_unexpected_missing_ir() {
    let meta = record(
        StreamKind::ScannerMeta,
        0,
        0,
        b"raptor\nSynthetic scanner\nexpected_streams=IR1,IR2\n".to_vec(),
    );
    let p = fixture(&[meta]);
    let r = inspect_capture(&p, None).unwrap();
    assert!(r.streams[0].expected && r.streams[1].expected);
    assert!(!r.streams[2].expected && !r.streams[3].expected);
    assert!(!r.passed());
    std::fs::remove_file(p).unwrap();
}
#[test]
fn extended_rc_capture_config_uses_shared_decoder_and_expected_stream_mask() {
    let mut payload = vec![1, 0, 0];
    payload.extend_from_slice(b"RC-CAPTURE-1\n");
    payload.push(3); // IR1 and IR2, not absent RGB/HID.
    payload.extend_from_slice(b"exposure_us=2403;gain=50");
    let p = fixture(&[
        record(StreamKind::CaptureConfig, 0, 0, payload),
        active_calibration(),
    ]);
    let report = inspect_capture(&p, None).unwrap();
    assert!(
        !report
            .errors
            .iter()
            .any(|e| e.contains("invalid CaptureConfig")),
        "{}",
        report.to_text()
    );
    assert!(report.streams[0].expected && report.streams[1].expected);
    assert!(!report.streams[2].expected && !report.streams[3].expected);
    assert!(
        report
            .context_events
            .iter()
            .any(|e| e.contains("exposure_us=2403"))
    );
    assert!(!report.passed(), "missing expected IR streams still fail");
    std::fs::remove_file(p).unwrap();
}

#[test]
fn initial_unchanged_scan_mode_setting_does_not_invalidate_active_calibration() {
    use scan_io::raw_recording::*;
    let p = fixture(&[
        record(StreamKind::CaptureConfig, 0, 0, vec![1, 0, 0]),
        active_calibration(),
        SettingsEvent {
            field: SettingsField::ScanMode,
            value: SettingsValue::U32(0),
        }
        .to_record(1),
        imu(&[100, 5100], 100, 1),
    ]);
    let report = inspect_capture(&p, None).unwrap();
    assert!(report.active_calibration_validated, "{}", report.to_text());
    assert_eq!(report.sensor_records_without_active_calibration, 0);
    std::fs::remove_file(p).unwrap();
}

#[test]
fn late_calibration_and_mode_changes_do_not_cover_earlier_frames() {
    use scan_io::raw_recording::*;
    let mut image = record(StreamKind::Ir1, 100, 1, vec![1, 2]);
    image.width = 2;
    image.height = 1;
    image.fourcc = u32::from_le_bytes(*b"GREY");
    let p = fixture(&[
        image.clone(),
        record(StreamKind::CaptureConfig, 0, 0, vec![1, 0, 0]),
        active_calibration(),
        SettingsEvent {
            field: SettingsField::ScanMode,
            value: SettingsValue::U32(1),
        }
        .to_record(101),
        image,
    ]);
    let r = inspect_capture(&p, None).unwrap();
    assert_eq!(r.sensor_records_without_config, 1);
    assert_eq!(r.sensor_records_without_active_calibration, 2);
    assert!(!r.active_calibration_validated);
    assert!(!r.passed());
    std::fs::remove_file(p).unwrap();
}
#[test]
fn malformed_hid_batch_cannot_be_partially_counted_as_complete() {
    let mut batch = imu(&[100, 5100], 100, 1);
    batch.payload.pop();
    let p = fixture(&[batch]);
    let r = inspect_capture(&p, None).unwrap();
    assert_eq!(r.imu_samples, 0);
    assert_eq!(r.streams[3].invalid_payloads, 1);
    std::fs::remove_file(p).unwrap();
}
#[test]
fn backend_actcal01_snapshot_is_validated_without_driver_dependency() {
    let mut b = b"ACTCAL01".to_vec();
    let doubles = |b: &mut Vec<u8>, values: &[f64]| {
        for v in values {
            b.extend(v.to_le_bytes());
        }
    };
    for _ in 0..3 {
        b.extend(2u32.to_le_bytes());
        b.extend(1u32.to_le_bytes());
        doubles(&mut b, &[1., 1., 1., 0.5]);
    }
    doubles(&mut b, &[0.; 24]);
    let transform = [1., 0., 0., 0., 1., 0., 0., 0., 1., 1., 0., 0.];
    doubles(&mut b, &transform);
    doubles(&mut b, &transform);
    b.extend(1u32.to_le_bytes());
    b.push(0);
    doubles(&mut b, &[1., 0., 0., 1., 0.]);
    doubles(&mut b, &[0.; 6]);
    doubles(&mut b, &transform);
    b.extend([0, 0]);
    let rec = record(StreamKind::CalibBlob, 0, 0xffff_fffe, b.clone());
    let p = fixture(&[rec]);
    assert!(
        inspect_capture(&p, None)
            .unwrap()
            .active_calibration_validated
    );
    b.pop();
    let q = fixture(&[record(StreamKind::CalibBlob, 0, 0xffff_fffe, b)]);
    assert!(
        !inspect_capture(&q, None)
            .unwrap()
            .active_calibration_validated
    );
    // Initial snapshot may precede CaptureConfig; laser support must be checked later.
    let mut no_laser = active_calibration();
    no_laser.payload = String::from_utf8(no_laser.payload)
        .unwrap()
        .lines()
        .filter(|line| !line.starts_with("laser_plane_"))
        .collect::<Vec<_>>()
        .join("\n")
        .into_bytes();
    let z = fixture(&[
        no_laser,
        record(StreamKind::CaptureConfig, 0, 0, vec![1, 0, 0]),
    ]);
    assert!(
        !inspect_capture(&z, None)
            .unwrap()
            .active_calibration_validated
    );
    std::fs::remove_file(z).unwrap();
    std::fs::remove_file(p).unwrap();
    std::fs::remove_file(q).unwrap();
}
#[test]
fn camera_timing_requires_matching_image_and_header_but_legacy_is_allowed() {
    let image = record(StreamKind::Ir1, 100, 1, vec![1]);
    let time = scan_io::raw_recording::CaptureTiming {
        stream: StreamKind::Ir1,
        sequence: 1,
        host_receipt_us: 200,
        transport_timestamp_us: 100,
        transport_flags: 0x2000,
        uvc_pts: None,
        v4l2_pts: None,
    }
    .to_record();
    let bad = |records: &[RawRecord]| {
        let p = fixture(records);
        let report = inspect_capture(&p, None).unwrap();
        std::fs::remove_file(p).unwrap();
        report.errors.iter().any(|e| e.contains("CaptureTiming"))
    };
    assert!(!bad(std::slice::from_ref(&image)));
    assert!(!bad(&[image.clone(), time.clone()]));
    assert!(bad(&[image.clone(), time.clone(), time.clone()]));
    assert!(bad(&[
        image.clone(),
        time.clone(),
        record(StreamKind::Ir1, 120, 2, vec![1])
    ]));
    let mut wrong = image.clone();
    wrong.timestamp_us += 1;
    assert!(bad(&[wrong, time.clone()]));
    let mut wrong = time.clone();
    wrong.sequence += 1;
    assert!(bad(&[image.clone(), wrong]));
    assert!(bad(&[
        image,
        RawRecord {
            timestamp_us: 201,
            ..time
        }
    ]));
}
#[test]
fn camera_host_receipt_and_transport_clocks_are_not_device_exposure_time() {
    use scan_io::raw_recording::CaptureTiming;
    let p = fixture(&[
        CaptureTiming {
            stream: StreamKind::Ir1,
            sequence: 1,
            host_receipt_us: 200,
            transport_timestamp_us: 100,
            transport_flags: 0x2000,
            uvc_pts: None,
            v4l2_pts: None,
        }
        .to_record(),
        CaptureTiming {
            stream: StreamKind::Ir1,
            sequence: 2,
            host_receipt_us: 400,
            transport_timestamp_us: 200,
            transport_flags: 0x2000,
            uvc_pts: None,
            v4l2_pts: None,
        }
        .to_record(),
    ]);
    let r = inspect_capture(&p, None).unwrap();
    assert_eq!(r.streams[0].receipt_timing.frequency_hz(), Some(5000.0));
    assert_eq!(r.streams[0].transport_timing.frequency_hz(), Some(10000.0));
    assert!(r.to_text().contains("device exposure clock: UNAVAILABLE"));
    std::fs::remove_file(p).unwrap();
}
#[test]
fn repeated_errors_and_context_are_bounded_independently_of_record_count() {
    let r = record(StreamKind::CaptureConfig, 0, 0, vec![255; 32]);
    let p = fixture(&vec![r; 1000]);
    let r = inspect_capture(&p, None).unwrap();
    assert_eq!(r.total_records, 1001);
    assert!(r.error_count >= 1000);
    assert_eq!(r.errors.len(), 64);
    assert_eq!(r.context_events.len(), 64);
    std::fs::remove_file(p).unwrap();
}
#[test]
fn missing_expected_rgb_and_imu_are_explicit_not_green() {
    let p = fixture(&[]);
    let report = inspect_capture(&p, None).unwrap();
    assert!(!report.passed());
    assert_eq!(report.streams.len(), 4);
    assert!(report.streams.iter().all(|s| s.expected && s.records == 0));
    assert!(report.to_text().contains("RGB: MISSING"));
    assert!(report.to_text().contains("HID/IMU: MISSING"));
    std::fs::remove_file(p).unwrap();
}
