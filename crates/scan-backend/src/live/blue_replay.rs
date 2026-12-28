//! Bounded offline A/B measurement using the same marker frames for both selections.
use super::*;
use scan_io::raw_recording::{CaptureConfig, RawReader, StreamKind};

#[test]
#[ignore = "set SCAN_BLUE_RAW, SCAN_BLUE_START_US and SCAN_RECOVERY_US for a marker loss and return before pause"]
fn marker_index_recovery_replay() {
    let start:i64=std::env::var("SCAN_BLUE_START_US").unwrap().parse().unwrap();
    let duration:i64=std::env::var("SCAN_RECOVERY_US").unwrap().parse().unwrap();
    let mut b=LiveScannerBackend::offline();
    let mode=ScanMode::BlueLaser7Line;
    b.state.device.scan_mode=mode;
    b.state.device.capabilities.apply_mode_distance_bounds(mode);
    b.state.device.tracking_mode=TrackingMode::Marker;
    b.state.device.driver_id="creality-raptor".into();
    let hybrid=std::env::var("SCAN_HYBRID").as_deref()==Ok("1");
    b.send_inner(UiCommand::Capture(CaptureCmd::SetHybridTracking(hybrid))).unwrap();
    let driver=b.registry.driver_for("creality-raptor").unwrap();
    b.pipeline=DepthPipeline::cpu_reference(profile_from_overrides(&driver.compute_overrides(mode)));
    b.state.device.session_state=ScanSessionState::Scanning;
    b.capture_after_us=0;
    let mut reader=RawReader::open(std::io::BufReader::new(std::fs::File::open(std::env::var_os("SCAN_BLUE_RAW").unwrap()).unwrap())).unwrap();
    let mut sync=StereoSynchronizer::default();
    let mut lost=None;
    let mut recovered=None;
    let mut locked=0;
    let mut fresh=0;
    let mut rejected=0;
    let mut checkpoint=false;
    let through_end = std::env::var("SCAN_RECOVERY_TO_END").as_deref()==Ok("1");
    let mut frames=0;
    let mut times=Vec::new();
    while let Some(rec)=reader.next_record().unwrap(){
        match rec.kind {
            StreamKind::CalibBlob if rec.sequence==scan_cal::capture::ACTIVE_CALIBRATION_RECORD_ID=>{
                b.calibration=Some(scan_cal::capture::decode_active_calibration(&rec.payload).unwrap());continue;
            }
            StreamKind::CaptureConfig=>{let cfg=CaptureConfig::decode(&rec.payload).unwrap();assert!(cfg.mode==0 && cfg.marker_tracking);continue;}
            StreamKind::Ir1 | StreamKind::Ir2 if rec.timestamp_us>=start=>{}
            _=>continue,
        }
        let (width,height)=(u32::from(rec.width),u32::from(rec.height));
        let Ok(gray8)=scan_driver::rle::decode_mjpg_gray(&rec.payload,width as usize,height as usize) else {rejected+=1; continue};
        let sequence=rec.sequence;let timestamp_us=rec.timestamp_us;
        let packet=if rec.kind==StreamKind::Ir1 {SessionPacket::Ir1{sequence,timestamp_us,width,height,gray8,is_laser_frame:true}}else{SessionPacket::Ir2{sequence,timestamp_us,width,height,gray8}};
        let Some(pair)=sync.push(packet) else{continue};
        let SessionPacket::Ir1 { timestamp_us: left_time, .. } = &pair.ir1 else { unreachable!() };
        let left_time=*left_time;
        let us=timestamp_us-start;b.elapsed_secs=us as f64/1e6;
        let t=Instant::now(); b.process_pair(pair); times.push(t.elapsed().as_micros()); frames+=1;
        match b.state.device.tracking_health {
            TrackingHealth::Lost if locked>0=>{lost.get_or_insert(us);}
            TrackingHealth::Locked=>{
                locked+=1;
                if b.last_marker_timestamp == Some(left_time) {
                    fresh+=1;
                    if let Some(at)=lost {recovered.get_or_insert(us-at);}
                }
            }
            _=>{}
        }
        if us>duration && !checkpoint {
            checkpoint=true;
            let d=&b.state.device;
            eprintln!("checkpoint frames={frames} locked={locked} fresh={fresh} bridges={} map={} recovery_us={recovered:?} skipped={} health={:?}", d.hybrid_bridges, b.marker_map.len(),d.skipped_fusion,d.tracking_health);
            assert!(recovered.is_some() && d.tracking_health==TrackingHealth::Locked);
            if !through_end {break;}
        }
    }
    times.sort_unstable();
    let q:Vec<_>=(0..b.marker_map.len()).filter_map(|i|b.marker_map.marker_quality(i)).collect();
    let snap=b.snapshot();
    let d=&snap.device;
    assert_eq!(d.hybrid_tracking,hybrid);
    assert_eq!(d.marker_assessments.iter().filter(|x|x.score.is_some()).count(),q.len());
    eprintln!("hybrid={hybrid} checks={} vetoes={} bridges={} untrusted={} scores={:?}..{:?} elapsed={}us",d.hybrid_checks,d.hybrid_vetoes,d.hybrid_bridges,d.marker_assessments.iter().filter(|a|!a.trusted).count(),q.iter().map(|x|x.score).min(),q.iter().map(|x|x.score).max(),(b.elapsed_secs*1e6) as i64);
    assert!((b.elapsed_secs*1e6) as i64 >=duration);
    eprintln!("frames={frames} locked={locked} map={} lost={lost:?} recovery_us={recovered:?} quality={} stereo={} p95_us={} skipped={}",b.marker_map.len(),q.len(),q.iter().filter(|x|x.reprojection_rms_px.is_some()).count(),times[times.len()*95/100],b.state.device.skipped_fusion);
    let held = locked - fresh - d.hybrid_bridges;
    eprintln!("fresh={fresh} held={held} rejected_decode={rejected} discarded={} final_health={:?}",sync.discarded,d.tracking_health);
    assert!(checkpoint);
    if hybrid {assert_eq!(held,0);} else {assert_eq!(d.hybrid_bridges+d.hybrid_checks+d.hybrid_vetoes,0);}
    assert!(q.iter().any(|x|x.reprojection_rms_px.is_some()));
}

#[test]
#[ignore = "set SCAN_BLUE_RAW to a seven-line marker scan with active calibration"]
fn blue_selection_replay() {
    // Capture-first files can contain a long standby period before scanning.
    let start_us = std::env::var("SCAN_BLUE_START_US").ok()
        .map(|s| s.parse::<i64>().expect("invalid SCAN_BLUE_START_US"));
    let run = |mask| {
        let mut b = LiveScannerBackend::offline();
        b.ensure_capture_recording(crate::CaptureProfile::Classic).unwrap();
        let mode = ScanMode::BlueLaser7Line;
        b.state.device.scan_mode = mode;
        b.state.device.capabilities.apply_mode_distance_bounds(mode);
        b.state.device.tracking_mode = TrackingMode::Marker;
        b.state.device.driver_id = "creality-raptor".into();
        b.send_inner(UiCommand::Capture(CaptureCmd::SetBlueOptions {
            mask, marker_light: None,
        })).unwrap();
        let driver = b.registry.driver_for("creality-raptor").unwrap();
        b.pipeline = DepthPipeline::cpu_reference(profile_from_overrides(&driver.compute_overrides(mode)));
        let probe = std::env::var("SCAN_BLUE_VOXEL_MM").ok().map(|v| v.parse::<f32>().unwrap());
        if let Some(voxel_mm) = probe {
            b.send_inner(UiCommand::Capture(CaptureCmd::SetLiveResolution(
                scan_api::ResolutionMode::Fixed { voxel_mm },
            ))).unwrap();
            let id = b.store.alloc_id();
            b.active_scan_node = Some(id);
            b.store.clouds.insert(id, Arc::new(PointCloudBuffer::default()));
            b.state.device.noise_filter = if std::env::var_os("SCAN_BLUE_CLASSIC_FILTER").is_some() {
                scan_api::NoiseFilter::Classic
            } else { scan_api::NoiseFilter::Off };
            b.pipeline.profile.tsdf.voxel_size_mm = voxel_mm;
            b.reset_live_fusion(voxel_mm).unwrap();
        }
        b.state.device.session_state = ScanSessionState::Scanning;
        b.capture_after_us = 0;
        let mut reader = RawReader::open(std::io::BufReader::new(
            std::fs::File::open(std::env::var_os("SCAN_BLUE_RAW").unwrap()).unwrap(),
        )).unwrap();
        let mut sync = StereoSynchronizer::default();
        let mut decode_us = [Vec::new(), Vec::new()];
        let mut times = Vec::new();
        let mut locked = 0;
        let mut segments = 0;
        while let Some(rec) = reader.next_record().unwrap() {
            match rec.kind {
                StreamKind::CalibBlob if rec.sequence == scan_cal::capture::ACTIVE_CALIBRATION_RECORD_ID => {
                    b.calibration = Some(scan_cal::capture::decode_active_calibration(&rec.payload).unwrap());
                    continue;
                }
                StreamKind::CaptureConfig => {
                    let cfg = CaptureConfig::decode(&rec.payload).unwrap();
                    assert!(cfg.mode == 0 && cfg.marker_tracking);
                    continue;
                }
                StreamKind::Ir1 | StreamKind::Ir2 if start_us.is_none_or(|t| rec.timestamp_us >= t) => {}
                _ => continue,
            }
            let (width, height) = (u32::from(rec.width), u32::from(rec.height));
            let decode_start = Instant::now();
            let Ok(gray8) = scan_driver::rle::decode_mjpg_gray(&rec.payload, width as usize, height as usize) else { continue };
            decode_us[usize::from(rec.kind == StreamKind::Ir2)].push(decode_start.elapsed().as_micros());
            let sequence = rec.sequence;
            let timestamp_us = rec.timestamp_us;
            let packet = if rec.kind == StreamKind::Ir1 {
                SessionPacket::Ir1 { sequence, timestamp_us, width, height, gray8, is_laser_frame: true }
            } else {
                SessionPacket::Ir2 { sequence, timestamp_us, width, height, gray8 }
            };
            let Some(pair) = sync.push(packet) else { continue };
            let start = Instant::now();
            b.process_pair(pair);
            times.push(start.elapsed().as_micros());
            if b.state.device.tracking_health == TrackingHealth::Locked {
                locked += 1;
                segments += b.state.laser_lines.len();
            }
            if times.len() == 150 { break; }
        }
        assert_eq!(times.len(), 150);
        // The two decoders run on separate capture threads, each with a full frame interval.
        for (i, samples) in decode_us.iter_mut().enumerate() {
            samples.sort_unstable();
            let p95 = samples[(samples.len() * 95).div_ceil(100) - 1];
            eprintln!("IR{} decode samples={} p95_us={p95}", i + 1, samples.len());
            if let Ok(limit) = std::env::var("SCAN_DECODE_P95_US") {
                assert!(p95 <= limit.parse::<u128>().unwrap(), "IR{} decode budget exceeded", i + 1);
            }
        }
        b.fusion.flush_final();
        assert!(b.recorder.is_none() && b.derived_archive.is_none());
        let voxels = b.fusion.voxel_count();
        if let Some(mm) = probe {
            let shared = b.fusion.share_volume().unwrap();
            b.poll_fusion_updates();
            let preview = &b.store.clouds[&b.active_scan_node.unwrap()];
            eprintln!("live preview: spacing={} points={} revisions={}", preview.point_spacing_mm, preview.positions.len(), preview.revision);
            assert_eq!(preview.point_spacing_mm, mm);
            assert!(!preview.positions.is_empty() && preview.revision > 1);
            let volume = shared.lock().unwrap();
            assert_eq!(volume.voxel_size_mm, mm);
            let (w, n, min) = b.surface_thresholds();
            let mesh = volume.extract_mesh_filtered(w, n, min);
            eprintln!("mm={mm} mask={mask} {:?} points={} triangles={}", b.state.device.noise_filter, mesh.vertices.len(), mesh.indices.len());
            assert!(!mesh.vertices.is_empty());
            assert_eq!(mesh.vertices.len(), mesh.quality.len());
        }
        times.sort_unstable();
        eprintln!("mask={mask} locked={locked} segments={segments} voxels={voxels} p50_us={} p95_us={} over20ms={} skipped_fusion={}",
            times[75], times[142], times.iter().filter(|&&t| t > 20_000).count(), b.state.device.skipped_fusion);
        assert!(locked > 0 && voxels > 0 && segments > 0);
        // Optional hardware-specific headroom target for a 20 ms frame interval.
        if let Ok(limit) = std::env::var("SCAN_PAIR_P95_US") {
            assert!(times[142] <= limit.parse::<u128>().unwrap(), "pair time budget exceeded");
        }
        (locked, segments, voxels)
    };
    let all = run(127);
    let center = run(8);
    assert_eq!(center.0, all.0, "line mask must not affect registration");
    assert!(center.1 < all.1 && center.2 < all.2);
}
