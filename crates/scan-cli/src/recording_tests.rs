use super::*;
use scan_cal::*;
use scan_io::raw_recording::RawWriter;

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
    let parsed = CaptureConfig::decode(&recording_config_payload(&cfg)).unwrap();
    assert_eq!(parsed.mode, 1);
    assert_eq!(parsed.expected_streams, Some(15));
    let context = String::from_utf8(parsed.context).unwrap();
    assert!(context.contains("exposure_us: 2345"));
    assert!(context.contains("gain: 1234"));
    assert!(context.contains("control_readback=unavailable_in_cli"));
}
