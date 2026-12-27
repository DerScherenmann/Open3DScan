//! Offline regression: run with SCAN_MARKERLESS_RAW and SCAN_RESUME_US.
use super::*;
#[test]
#[ignore = "requires a 7-line geometry recording and resume timestamp, no USB"]
fn markerless_recording_live_path() {
    use scan_io::raw_recording::{CaptureConfig, RawReader, StreamKind};
    let mut b = LiveScannerBackend::offline();
    let mut reader = RawReader::open(std::io::BufReader::new(
        std::fs::File::open(std::env::var_os("SCAN_MARKERLESS_RAW").unwrap()).unwrap(),
    ))
    .unwrap();
    let mut sync = StereoSynchronizer::default();
    b.state.device.scan_mode = ScanMode::BlueLaser7Line;
    b.state
        .device
        .capabilities
        .apply_mode_distance_bounds(b.state.device.scan_mode);

    b.state.device.tracking_mode = TrackingMode::Geometry;
    b.state.device.session_state = ScanSessionState::Paused;
    let id = b.store.alloc_id();
    b.active_scan_node = Some(id);
    b.store.clouds.insert(
        id,
        Arc::new(PointCloudBuffer {
            positions: Vec::new(),
            normals: Vec::new(),
            colors_rgba: Vec::new(),
            deviation_mm: None,
            quality: None,
            selected: Vec::new(),
            markers: Vec::new(),
            point_spacing_mm: 0.0,
            unchanged_prefix_len: 0,
            revision: 0,
        }),
    );
    let driver = b.registry.driver_for("creality-raptor").unwrap();
    let profile = profile_from_overrides(&driver.compute_overrides(b.state.device.scan_mode));
    b.pipeline = if std::env::var_os("SCAN_REPLAY_GPU").is_some() {
        DepthPipeline::vulkan(
            Arc::new(pollster::block_on(ComputeContext::new_vulkan()).unwrap()),
            profile,
        )
    } else {
        DepthPipeline::cpu_reference(profile)
    };
    b.capture_after_us = std::env::var("SCAN_RESUME_US").unwrap().parse().unwrap();
    b.is_armed_preview = true;
    b.wait_for_stereo(0);
    let mut frames = 0;
    let mut locked = 0;
    let mut end = false;
    while let Some(rec) = reader.next_record().unwrap() {
        match rec.kind {
            StreamKind::CalibBlob
                if rec.sequence == scan_cal::capture::ACTIVE_CALIBRATION_RECORD_ID =>
            {
                b.calibration =
                    Some(scan_cal::capture::decode_active_calibration(&rec.payload).unwrap());
                continue;
            }
            StreamKind::CaptureConfig => {
                let c = CaptureConfig::decode(&rec.payload).unwrap();
                assert_eq!(c.mode, 0);
                assert!(!c.marker_tracking);
                continue;
            }
            StreamKind::RecordingEnd => {
                end = true;
                continue;
            }
            StreamKind::Ir1 | StreamKind::Ir2 => {}
            _ => continue,
        }
        let (w, h) = (rec.width as u32, rec.height as u32);
        let Ok(gray) = scan_driver::rle::decode_mjpg_gray(&rec.payload, w as usize, h as usize)
        else {
            continue;
        };
        let laser = true;
        let packet = if rec.kind == StreamKind::Ir1 {
            SessionPacket::Ir1 {
                sequence: rec.sequence,
                timestamp_us: rec.timestamp_us,
                width: w,
                height: h,
                gray8: gray,
                is_laser_frame: laser,
            }
        } else {
            SessionPacket::Ir2 {
                sequence: rec.sequence,
                timestamp_us: rec.timestamp_us,
                width: w,
                height: h,
                gray8: gray,
            }
        };
        let Some(pair) = sync.push(packet) else {
            continue;
        };
        let SessionPacket::Ir1 { timestamp_us, .. } = &pair.ir1 else {
            unreachable!()
        };
        if *timestamp_us >= b.capture_after_us {
            assert!(!b.state.device.waiting_for_stereo);
            b.state.device.session_state = ScanSessionState::Scanning;
            b.is_armed_preview = false;
            frames += 1;
        }
        b.process_pair(pair);
        b.poll_fusion_updates();
        b.publish_surface();
        if b.state.device.tracking_health == TrackingHealth::Locked {
            locked += 1;
        }
    }
    assert!(end && b.calibration.is_some() && frames > 1 && locked > 0);
    assert!(
        b.state
            .logs
            .iter()
            .any(|e| e.message.contains("Registrierung verloren")),
        "expected a tracking-loss recording"
    );
    for entry in &b.state.logs {
        eprintln!("{:?}: {}", entry.level, entry.message);
    }
    b.send(UiCommand::Capture(CaptureCmd::StopScan)).unwrap();
    b.fusion.flush_final();
    assert!(b.fusion.share_volume().is_some());
    b.poll_fusion_updates();
    b.poll_final_surface();
    eprintln!(
        "active pairs={frames} locked={locked} voxels={}",
        b.fusion.voxel_count()
    );
}
