use std::{
    fs::File,
    io::BufReader,
    path::Path,
    time::{Duration, Instant},
};

use scan_api::{ScanMode, TrackingMode};
use scan_cal::orbbec_flash::{nir_stereo_calibration, parse_laser_flash_blob};
use scan_compute::compute::{ComputeProfile, DepthPipeline};
use scan_driver::sync::StereoSynchronizer;
use scan_driver::{ScannerRegistry, SessionConfig, SessionPacket};
use scan_io::raw_recording::{RawReader, RawRecord, RawRecorder, StreamKind};
use scan_slam::{GlobalMarkerMap, MarkerHole, TsdfVolume, live::LiveRegistration};

pub fn record(args: &[String]) -> Result<(), String> {
    let path = args
        .first()
        .ok_or("record <OUT.raptor-raw> [--frames N] [--mode laser|nir|binned] [--color]")?;
    let mut frames = 60usize;
    let mut mode = ScanMode::BlueLaser7Line;
    let mut enable_rgb = false;
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--frames" => {
                i += 1;
                frames = args
                    .get(i)
                    .ok_or("missing frame count")?
                    .parse()
                    .map_err(|_| "invalid frame count")?;
            }
            "--color" => enable_rgb = true,
            "--mode" => {
                i += 1;
                mode = match args.get(i).map(String::as_str) {
                    Some("laser") => ScanMode::BlueLaser7Line,
                    Some("cross") => ScanMode::BlueLaserCrossLines,
                    Some("nir") => ScanMode::NirStructuredLight,
                    Some("binned") => ScanMode::NirBinned,
                    _ => return Err("invalid mode".into()),
                };
            }
            other => return Err(format!("unknown record option {other}")),
        }
        i += 1;
    }
    if frames == 0 {
        return Err("frame count must be positive".into());
    }

    let registry = ScannerRegistry::with_builtin_drivers();
    let dev = super::require_device()?;
    let driver = registry
        .driver_for(&dev.info.driver_id)
        .ok_or_else(|| format!("Driver '{}' not registered", dev.info.driver_id))?;

    let tracking_mode = if matches!(
        mode,
        ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines
    ) {
        TrackingMode::Marker
    } else {
        TrackingMode::Geometry
    };
    let cfg = SessionConfig {
        scan_mode: mode,
        tracking_mode,
        // 2403 = official-app combined emitter drive default; prop 2026 below
        // ~1600 kills the laser/NIR emitters (sweep 2026-12-08).
        exposure_us: 2403,
        gain: 1000,
        laser_power: 4,
        enable_rgb,
        enable_imu: dev.info.capabilities.has_imu,
        start_armed: false,
    };

    let mut session = driver.start_session(&dev, cfg).map_err(|e| e.to_string())?;
    let (_cal, cal_records) = driver.load_calibration(&dev, mode)?;

    let recorder = RawRecorder::create(Path::new(path)).map_err(|e| e.to_string())?;
    let sink = recorder.sink();
    sink.submit(RawRecord {
        kind: StreamKind::ScannerMeta,
        width: 0,
        height: 0,
        fourcc: 0,
        sequence: 0,
        timestamp_us: 0,
        payload: format!("{}\n{}", dev.info.driver_id, dev.info.product_name).into_bytes(),
    })
    .map_err(|e| e.to_string())?;
    for (id, blob) in cal_records {
        sink.submit(RawRecord {
            kind: StreamKind::CalibBlob,
            width: 0,
            height: 0,
            fourcc: 0,
            sequence: id,
            timestamp_us: 0,
            payload: blob,
        })
        .map_err(|e| e.to_string())?;
    }
    sink.submit(RawRecord {
        kind: StreamKind::CaptureConfig,
        width: 0,
        height: 0,
        fourcc: 0,
        sequence: 0,
        timestamp_us: 0,
        payload: vec![
            1,
            match mode {
                ScanMode::BlueLaser7Line => 0,
                ScanMode::NirStructuredLight => 1,
                ScanMode::NirBinned => 2,
                ScanMode::BlueLaserCrossLines => 3,
            },
            u8::from(tracking_mode == TrackingMode::Marker),
        ],
    })
    .map_err(|e| e.to_string())?;

    session.set_record_sink(Some(Box::new(move |r| {
        sink.submit(RawRecord {
            kind: StreamKind::from_u8(r.kind)
                .ok_or_else(|| std::io::Error::other("unknown capture stream"))?,
            width: r.width,
            height: r.height,
            fourcc: r.fourcc,
            sequence: r.sequence,
            timestamp_us: r.timestamp_us,
            payload: r.payload,
        })
    })));
    let start = Instant::now();
    let mut count = 0;
    let result = (|| {
        while count < frames {
            if let Some(e) = session.health().fatal_error {
                return Err(e);
            }
            while let Some(p) = session.try_recv() {
                if matches!(p, SessionPacket::Ir1 { .. }) {
                    count += 1;
                }
            }
            if start.elapsed() > Duration::from_secs(10 + frames as u64 / 5) {
                return Err("capture timed out".into());
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        Ok(())
    })();
    session.stop();
    recorder.finish().map_err(|e| e.to_string())?;
    result?;
    println!("Recorded stereo + raw HID + calibration to {path}");
    Ok(())
}

pub fn process(args: &[String]) -> Result<(), String> {
    if args.len() != 2 {
        return Err("process <INPUT.raptor-raw> <OUTPUT.ply>".into());
    }
    let mut reader = RawReader::open(BufReader::new(
        File::open(&args[0]).map_err(|e| e.to_string())?,
    ))
    .map_err(|e| e.to_string())?;
    let mut calibration = None;
    let mut config: Option<(ScanMode, bool)> = None;
    let mut baseline = None;
    let mut runtime = None;
    let mut rgb: Option<scan_driver::texture::RgbKeyframe> = None;
    let mut sync = StereoSynchronizer::default();
    let mut markers = GlobalMarkerMap::new();
    let mut marker_pose = None;
    let mut marker_time = None;
    let mut registration = LiveRegistration::default();
    let mut volume = TsdfVolume::new(1.0);
    let mut pairs = 0;
    let mut accepted = 0;
    let mut rejected = 0;
    let mut imu_samples = 0;
    let mut complete = false;
    let mut pipeline: Option<DepthPipeline> = None;

    while let Some(rec) = reader.next_record().map_err(|e| e.to_string())? {
        if complete {
            return Err("records after recording end marker".into());
        }
        match rec.kind {
            StreamKind::RecordingEnd => {
                complete = true;
                continue;
            }
            StreamKind::ScannerMeta => {
                continue;
            }
            StreamKind::CalibBlob => {
                match rec.sequence {
                    4026 => baseline = Some(rec.payload),
                    4027 => runtime = Some(rec.payload),
                    0 | 0x200000 => {
                        calibration = Some(parse_laser_flash_blob(&rec.payload)?.remove(0))
                    }
                    _ => return Err("unknown calibration record".into()),
                }
                continue;
            }
            StreamKind::CaptureConfig => {
                if rec.payload.len() != 3
                    || rec.payload[0] != 1
                    || rec.payload[1] > 3
                    || rec.payload[2] > 1
                {
                    return Err("invalid capture config".into());
                }
                let scan_mode = match rec.payload[1] {
                    0 => ScanMode::BlueLaser7Line,
                    1 => ScanMode::NirStructuredLight,
                    2 => ScanMode::NirBinned,
                    3 => ScanMode::BlueLaserCrossLines,
                    _ => unreachable!(),
                };
                config = Some((scan_mode, rec.payload[2] != 0));
                continue;
            }
            StreamKind::Imu => {
                imu_samples += scan_driver::hid::ImuSample::decode_batch(&rec.payload).len();
                continue;
            }
            StreamKind::Rgb => {
                if rec.fourcc != u32::from_le_bytes(*b"YUYV")
                    || rec.payload.len() != rec.width as usize * rec.height as usize * 2
                {
                    return Err("invalid RGB record".into());
                }
                rgb = Some(scan_driver::texture::RgbKeyframe {
                    width: rec.width as u32,
                    height: rec.height as u32,
                    timestamp_us: rec.timestamp_us,
                    rgb8: scan_driver::texture::yuyv_to_rgb8(
                        &rec.payload,
                        rec.width as u32,
                        rec.height as u32,
                    ),
                });
                continue;
            }
            _ => {}
        }
        let (mode, requires_markers) = config.ok_or("recording lacks capture configuration")?;
        let is_laser_mode = matches!(
            mode,
            ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines
        );
        let (w, h) = (rec.width as u32, rec.height as u32);
        if !is_laser_mode {
            calibration = Some(nir_stereo_calibration(
                baseline.as_deref().ok_or("missing active NIR baseline")?,
                runtime
                    .as_deref()
                    .ok_or("missing active NIR runtime table")?,
                w,
                h,
            )?);
        }
        let cal = calibration.as_ref().ok_or(
            "recording lacks embedded calibration; legacy IR1-only files cannot reproduce stereo geometry",
        )?;
        let gray = if rec.fourcc == u32::from_le_bytes(*b"MJPG") {
            match scan_driver::rle::decode_mjpg_gray(&rec.payload, w as usize, h as usize) {
                Ok(g) => g,
                Err(_) => {
                    rejected += 1;
                    continue;
                }
            }
        } else if rec.fourcc == u32::from_le_bytes(*b"GREY")
            && rec.payload.len() == (w * h) as usize
        {
            rec.payload
        } else {
            return Err("unsupported frame format in recording".into());
        };
        let packet = if rec.kind == StreamKind::Ir1 {
            SessionPacket::Ir1 {
                sequence: rec.sequence,
                timestamp_us: rec.timestamp_us,
                width: w,
                height: h,
                gray8: gray,
                is_laser_frame: is_laser_mode,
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
        pairs += 1;
        let SessionPacket::Ir1 {
            width,
            height,
            gray8: left,
            timestamp_us,
            is_laser_frame,
            ..
        } = pair.ir1
        else {
            unreachable!()
        };
        let SessionPacket::Ir2 { gray8: right, .. } = pair.ir2 else {
            unreachable!()
        };

        let pipe = pipeline.get_or_insert_with(|| {
            let mut profile = ComputeProfile::default();
            profile.markers.use_nir_detector = !is_laser_mode;
            profile.nir.stride = if width <= 960 { 12 } else { 20 };
            DepthPipeline::cpu_reference(profile)
        });

        if requires_markers {
            let obs = pipe.detect_and_triangulate_markers(&left, &right, width, height, Some(cal));
            marker_pose = markers
                .track_or_relocalize(&obs.markers_3d, marker_pose, 2.5, 2.5, 3, 8.0)
                .map(|m| m.pose);
            marker_time = marker_pose.map(|_| timestamp_us);
        }
        if !is_laser_frame && is_laser_mode {
            continue;
        }
        let pts = pipe.reconstruct_depth(mode, &left, &right, width, height, cal)?;
        let pose = marker_pose.filter(|_| {
            marker_time.is_some_and(|t| timestamp_us >= t && timestamp_us - t <= 40_000)
        });
        if let Some(frame) = registration.register(&pts, pose, requires_markers) {
            if volume.voxel_count() > 2_000_000 {
                return Err("replay fusion volume limit reached".into());
            }
            let colors = rgb
                .as_ref()
                .filter(|f| f.timestamp_us.abs_diff(timestamp_us) <= 20_000)
                .map(|f| {
                    scan_cal::texture::sample_rgb_for_ir1_points(
                        &pts,
                        &f.rgb8,
                        f.width,
                        f.height,
                        cal,
                        [200, 210, 220],
                    )
                });
            volume.integrate_points(&pts, &frame.normals, colors.as_deref(), &frame.pose);
            accepted += 1;
        } else {
            rejected += 1;
        }
    }
    if !complete {
        return Err("recording incomplete: missing clean end marker".into());
    }
    if pairs == 0 || accepted == 0 {
        return Err(format!(
            "no registered stereo geometry: pairs={pairs}, accepted={accepted}, rejected={rejected}"
        ));
    }
    if !markers.is_empty() {
        let holes: Vec<MarkerHole> = markers
            .markers_world
            .iter()
            .enumerate()
            .map(|(i, &center_mm)| MarkerHole {
                center_mm,
                normal: markers
                    .normals_world
                    .get(i)
                    .copied()
                    .unwrap_or([0.0, 0.0, -1.0]),
                inner_diameter_mm: markers.diameters_world.get(i).copied().unwrap_or(6.0),
            })
            .collect();
        volume.fill_marker_holes(&holes, 1.0);
    }
    let mesh = volume.extract_mesh(1.0);
    if mesh.vertices.is_empty() {
        return Err("no fused surface could be extracted".into());
    }
    let file = std::fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&args[1])
        .map_err(|e| e.to_string())?;
    scan_io::mesh_export::write_ply_points(
        file,
        &mesh.vertices,
        Some(&mesh.normals),
        Some(&mesh.colors),
    )
    .map_err(|e| e.to_string())?;
    println!(
        "pairs={pairs} accepted={accepted} rejected={rejected} unpaired={} IMU samples={imu_samples} fused points={}",
        sync.discarded,
        mesh.vertices.len()
    );
    Ok(())
}
