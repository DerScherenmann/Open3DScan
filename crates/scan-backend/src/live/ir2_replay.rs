//! Replay the three-slip direct capture through one marker map and one timeline.
use super::*;
use scan_driver::transport::raptor_bulk::ir2::Decoder;
use scan_io::raw_recording::{CaptureTiming, RawReader, SessionEventRecord};

#[test]
#[ignore = "private §19 three-slip recording; set SCAN_IR2_RAW"]
fn three_slips_across_pauses() {
    replay(false);
}

#[test]
#[ignore = "private §19 three-slip recording; set SCAN_IR2_RAW"]
fn three_slips_joint_across_pauses() {
    replay(true);
}

fn replay(joint: bool) {
    let mut b = LiveScannerBackend::offline();
    let mode = ScanMode::BlueLaser7Line;
    let id = b.store.alloc_id();
    b.state.device.scan_mode = mode;
    b.state.device.capabilities.apply_mode_distance_bounds(mode);
    b.state.device.tracking_mode = TrackingMode::Marker;
    b.state.device.driver_id = "creality-raptor".into();
    b.state.device.active_scanner_id = Some(ScannerId("offline-replay".into()));
    let driver = b.registry.driver_for("creality-raptor").unwrap();
    b.pipeline =
        DepthPipeline::cpu_reference(profile_from_overrides(&driver.compute_overrides(mode)));
    b.state.device.live_resolution = ResolutionMode::Fixed { voxel_mm: 0.3 };
    b.state.device.noise_filter = scan_api::NoiseFilter::Classic;
    b.pipeline.profile.tsdf.voxel_size_mm = 0.3;
    b.reset_live_fusion(0.3).unwrap();
    b.store
        .clouds
        .insert(id, Arc::new(PointCloudBuffer::default()));
    b.active_scan_node = Some(id);
    b.state.active_node = Some(id);
    b.state.device.session_state = ScanSessionState::Paused;
    b.is_armed_preview = true;
    let file = std::fs::File::open(std::env::var_os("SCAN_IR2_RAW").unwrap()).unwrap();
    let mut reader = RawReader::open(std::io::BufReader::new(file)).unwrap();
    let mut right = Decoder::default();
    let mut pending = std::collections::BTreeMap::new();
    let mut counts = Vec::new();
    let mut start = 0;
    let mut cursor = 0;
    let mut times = Vec::new();
    let mut rejected = 0;
    let mut active = 0;
    while let Some(rec) = reader.next_record().unwrap() {
        match rec.kind {
            StreamKind::CalibBlob
                if rec.sequence == scan_cal::capture::ACTIVE_CALIBRATION_RECORD_ID =>
            {
                b.calibration =
                    Some(scan_cal::capture::decode_active_calibration(&rec.payload).unwrap());
                b.timeline_start(id);
                continue;
            }
            StreamKind::SessionEvent => {
                match SessionEventRecord::decode(&rec.payload).unwrap().phase {
                    SessionPhase::Resume => {
                        if start == 0 {
                            start = rec.timestamp_us;
                        }
                        b.is_armed_preview = false;
                        b.consecutive_reg_failures = 0;
                        b.capture_after_us = rec.timestamp_us;
                        b.clear_tracking_aids();
                        b.registration.clear_pose();
                        b.state.device.session_state = ScanSessionState::Scanning;
                        b.state.device.tracking_health = TrackingHealth::Idle;
                        active = 0;
                    }
                    SessionPhase::Pause | SessionPhase::Stop if start != 0 => {
                        b.pause_to_armed().unwrap();
                        b.fusion.flush_final();
                        let now = b.store.timelines[&id].lock().unwrap().cursor;
                        counts.push((active, now - cursor));
                        cursor = now;
                    }
                    _ => {}
                }
                continue;
            }
            StreamKind::Ir1 | StreamKind::Ir2 => {}
            _ => continue,
        }
        let meta = reader.next_record().unwrap().unwrap();
        assert_eq!(meta.kind, StreamKind::CaptureTiming);
        let clock = CaptureTiming::decode(&meta.payload).unwrap();
        assert_eq!((clock.stream, clock.sequence), (rec.kind, rec.sequence));
        let pts = clock.uvc_pts.unwrap();
        let (gray, low) = if rec.kind == StreamKind::Ir2 {
            (right.decode(&rec.payload, pts).unwrap(), None)
        } else if joint {
            let Ok((gray, low)) =
                scan_driver::rle::extract_gray8_with_low2_from_rle(&rec.payload, 1920, 1200)
            else {
                rejected += 1;
                continue;
            };
            (gray, Some(low))
        } else {
            let Ok(left) = scan_driver::rle::extract_gray8_from_rle(&rec.payload, 1920, 1200)
            else {
                rejected += 1;
                continue;
            };
            (left, None)
        };
        if start == 0 {
            continue;
        }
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
        let timestamp_us = l.2.max(r.2);
        b.elapsed_secs = (timestamp_us - start) as f64 / 1e6;
        let t = Instant::now();
        b.process_pair_samples(
            StereoPair {
                ir1: SessionPacket::Ir1 {
                    sequence: l.1,
                    timestamp_us,
                    width: 1920,
                    height: 1200,
                    gray8: l.3,
                    is_laser_frame: true,
                },
                ir2: SessionPacket::Ir2 {
                    sequence: r.1,
                    timestamp_us,
                    width: 1920,
                    height: 1200,
                    gray8: r.3,
                },
            },
            l.4,
        );
        if b.state.device.session_state == ScanSessionState::Scanning {
            active += 1;
            times.push(t.elapsed().as_micros());
        }
    }
    times.sort_unstable();
    let d = &b.state.device;
    eprintln!(
        "active/integrated={counts:?} rejected_left={rejected} map={} blocked={} shifted={} skipped={} p95_us={}",
        b.marker_map.len(),
        d.stereo_blocked,
        d.ir2_corrected,
        d.skipped_fusion,
        times[times.len() * 95 / 100]
    );
    eprintln!(
        "joint={joint} joint_frames={} points={}",
        b.joint_stats.0, b.joint_stats.1
    );
    assert_eq!(b.joint_stats.0 > 900 && b.joint_stats.1 > 0, joint);
    assert_eq!(rejected, 6);
    assert_eq!(right.pending_blocks(), 3);
    assert_eq!(counts.len(), 3);
    assert!(counts.iter().all(|&(n, m)| n > 100 && m * 10 > n * 9));
    assert_eq!(
        (d.skipped_fusion, d.ir2_corrected, d.stereo_blocked),
        (0, 0, 0)
    );
}
