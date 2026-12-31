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
use scan_io::raw_recording::{CaptureConfig, RawReader, RawRecord, RawRecorder, StreamKind};
use scan_slam::{GlobalMarkerMap, MarkerHole, TsdfVolume, live::LiveRegistration};

#[cfg(test)]
#[path = "recording_tests.rs"]
mod tests;

/// Cardan angles (deg) of a rotation matrix, for trace diagnostics only.
fn euler_deg(r: &[[f64; 3]; 3]) -> (f64, f64, f64) {
    let pitch = (-r[2][0]).clamp(-1.0, 1.0).asin().to_degrees();
    let (yaw, roll) = if pitch.abs() < 89.9 {
        (
            r[1][0].atan2(r[0][0]).to_degrees(),
            r[2][1].atan2(r[2][2]).to_degrees(),
        )
    } else {
        (0.0, (-r[1][2]).atan2(r[1][1]).to_degrees())
    };
    (yaw, pitch, roll)
}

fn recording_config_payload(cfg: &SessionConfig) -> Vec<u8> {
    let mode = match cfg.scan_mode {
        ScanMode::BlueLaser7Line => 0,
        ScanMode::NirStructuredLight => 1,
        ScanMode::NirBinned => 2,
        ScanMode::BlueLaserCrossLines => 3,
    };
    let mut payload = vec![1, mode, u8::from(cfg.tracking_mode == TrackingMode::Marker)];
    payload.extend_from_slice(b"RC-CAPTURE-1\n");
    payload.push(3 | (u8::from(cfg.enable_rgb) << 2) | (u8::from(cfg.enable_imu) << 3));
    payload.extend_from_slice(
        format!("\nrequested_session_config={cfg:?}\ncontrol_readback=unavailable_in_cli\n")
            .as_bytes(),
    );
    payload
}

pub fn record(args: &[String]) -> Result<(), String> {
    let path = args
        .first()
        .ok_or("record <OUT.raptor-raw> [--frames N] [--mode laser|nir|binned] [--color]")?;
    let mut frames = 60usize;
    let mut mode = ScanMode::BlueLaser7Line;
    let mut enable_rgb = true;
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
        blue_marker_light: None,
        exposure_us: 2403,
        gain: 1000,
        laser_power: 4,
        enable_rgb: enable_rgb && dev.info.capabilities.has_rgb,
        enable_imu: dev.info.capabilities.has_imu,
        start_armed: false,
    };

    let mut session = driver
        .start_session(&dev, cfg.clone())
        .map_err(|e| e.to_string())?;
    let (cal, cal_records) = driver.load_calibration(&dev, mode)?;

    let recorder = RawRecorder::create(Path::new(path)).map_err(|e| e.to_string())?;
    let sink = recorder.sink();
    sink.submit(RawRecord {
        kind: StreamKind::ScannerMeta,
        width: 0,
        height: 0,
        fourcc: 0,
        sequence: 0,
        timestamp_us: scan_driver::monotonic_us(),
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
            timestamp_us: scan_driver::monotonic_us(),
            payload: blob,
        })
        .map_err(|e| e.to_string())?;
    }
    sink.submit(RawRecord {
        kind: StreamKind::CalibBlob,
        width: 0,
        height: 0,
        fourcc: 0,
        sequence: scan_cal::capture::ACTIVE_CALIBRATION_RECORD_ID,
        timestamp_us: scan_driver::monotonic_us(),
        payload: scan_cal::capture::encode_active_calibration(&cal),
    })
    .map_err(|e| e.to_string())?;
    sink.submit(RawRecord {
        kind: StreamKind::CaptureConfig,
        width: 0,
        height: 0,
        fourcc: 0,
        sequence: 0,
        timestamp_us: scan_driver::monotonic_us(),
        payload: recording_config_payload(&cfg),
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
    let health = session.health();
    if let Some(error) = health.fatal_error.or(health.recording_error) {
        recorder.sink().fail(error);
    }
    if let Err(error) = &result {
        recorder.sink().fail(error.clone());
    }
    recorder
        .finish_at(scan_driver::monotonic_us())
        .map_err(|e| e.to_string())?;
    result?;
    println!("Recorded stereo + raw HID + calibration to {path}");
    Ok(())
}

pub fn process(args: &[String]) -> Result<(), String> {
    let mut positional: Vec<&String> = Vec::new();
    let mut trace_path: Option<&String> = None;
    let mut i = 0;
    while i < args.len() {
        if args[i] == "--trace" {
            i += 1;
            trace_path = args.get(i);
        } else {
            positional.push(&args[i]);
        }
        i += 1;
    }
    if positional.len() != 2 {
        return Err("process <INPUT.raptor-raw> <OUTPUT.ply> [--trace PATH.csv]".into());
    }
    let args = (positional[0], positional[1]);
    let mut reader = RawReader::open(BufReader::new(
        File::open(args.0).map_err(|e| e.to_string())?,
    ))
    .map_err(|e| e.to_string())?;
    let mut calibration = None;
    let mut active_calibration = false;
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
    let mut last_pts_count = 0usize;
    let mut last_marker_match: Option<scan_slam::MarkerMapMatch> = None;
    let mut obs_count_last: usize = 0;
    #[allow(unused_assignments)]
    let mut frame_accepted = false;
    let mut obs_last: Vec<[f64; 3]> = Vec::new();
    let mut trace: Vec<String> = Vec::new();
    trace.push(
        "pair,seq,timestamp_us,n_obs,map_len,matched_known,newly_added,rms_mm,tx_mm,ty_mm,tz_mm,yaw_deg,pitch_deg,roll_deg,res_p50,res_p90,res_max,within_2p5,accepted"
            .into(),
    );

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
                    scan_cal::capture::ACTIVE_CALIBRATION_RECORD_ID => {
                        calibration =
                            Some(scan_cal::capture::decode_active_calibration(&rec.payload)?);
                        active_calibration = true;
                    }
                    4026 => baseline = Some(rec.payload),
                    4027 => runtime = Some(rec.payload),
                    0 | 0x200000 => {
                        if !active_calibration {
                            calibration = Some(parse_laser_flash_blob(&rec.payload)?.remove(0));
                        }
                    }
                    _ => eprintln!(
                        "Preserved factory calibration record {} is not used by this reconstruction",
                        rec.sequence
                    ),
                }
                continue;
            }
            StreamKind::CaptureConfig => {
                let context = CaptureConfig::decode(&rec.payload).map_err(|e| e.to_string())?;
                let scan_mode = match context.mode {
                    0 => ScanMode::BlueLaser7Line,
                    1 => ScanMode::NirStructuredLight,
                    2 => ScanMode::NirBinned,
                    3 => ScanMode::BlueLaserCrossLines,
                    _ => unreachable!(),
                };
                if config.is_some_and(|(previous, _)| previous != scan_mode) {
                    if pairs > 0 {
                        return Err("reconstruction replay across scan-mode changes requires separate segments; raw record replay remains available".into());
                    }
                    active_calibration = false;
                    calibration = None;
                }
                config = Some((scan_mode, context.marker_tracking));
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
            // Metadata are replayed by the IO integrity inspector, never treated
            // as an IR2 image. Original records remain untouched in the capture.
            StreamKind::SettingsChanged
            | StreamKind::SessionEvent
            | StreamKind::FrameGap
            | StreamKind::FrameRejected
            | StreamKind::CaptureTiming => continue,
            StreamKind::Ir1 | StreamKind::Ir2 => {}
        }
        let (mode, requires_markers) = config.ok_or("recording lacks capture configuration")?;
        let is_laser_mode = matches!(
            mode,
            ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines
        );
        let (w, h) = (rec.width as u32, rec.height as u32);
        if !is_laser_mode && !active_calibration {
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
            // Match the live device profile: NirStructuredLight speckle matching needs a
            // FINE grid — the NIR depth stage requires stride >= 4 (nir.rs) and the old
            // replay rule (20) starved it to 0 points on real 1280x800 NIR captures.
            profile.nir.stride = if width <= 960 { 12 } else { 4 };
            DepthPipeline::cpu_reference(profile)
        });

        if requires_markers {
            let obs = pipe.detect_and_triangulate_markers(&left, &right, width, height, Some(cal));
            obs_count_last = obs.markers_3d.len();
            obs_last = obs.markers_3d.clone();
            let marker_match =
                markers.track_or_relocalize(&obs.markers_3d, marker_pose, 2.5, 2.5, 3, 8.0);
            marker_pose = marker_match.as_ref().map(|m| m.pose);
            marker_time = marker_pose.map(|_| timestamp_us);
            last_marker_match = marker_match;
        }
        if !is_laser_frame && is_laser_mode {
            continue;
        }
        let pts = pipe.reconstruct_depth(mode, &left, &right, width, height, cal)?;
        last_pts_count = pts.len();
        let pose = marker_pose.filter(|_| {
            marker_time.is_some_and(|t| timestamp_us >= t && timestamp_us - t <= 40_000)
        });
        frame_accepted = false;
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
            frame_accepted = true;
        } else {
            rejected += 1;
        }
        if let Some(m) = &last_marker_match {
            // Euler-ish diagnostics: cardan angles (deg) of the pose rotation, plus residual
            // distribution of every observation to its nearest map marker under this pose.
            let (yaw, pitch, roll) = euler_deg(&m.pose.r);
            let mut res: Vec<f64> = obs_last
                .iter()
                .map(|&o| {
                    let w = m.pose.transform_point(o);
                    markers
                        .markers_world
                        .iter()
                        .map(|&q| {
                            let d = [w[0] - q[0], w[1] - q[1], w[2] - q[2]];
                            (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
                        })
                        .fold(f64::INFINITY, f64::min)
                })
                .filter(|d| d.is_finite())
                .collect();
            res.sort_by(|a, b| a.total_cmp(b));
            let within = res.iter().filter(|&&d| d <= 2.5).count();
            let p = |q: usize| -> String {
                res.get(q.min(res.len().saturating_sub(1)))
                    .map(|v| format!("{v:.3}"))
                    .unwrap_or_else(|| "-".into())
            };
            trace.push(format!(
                "{},{},{},{},{},{},{},{:.4},{:.3},{:.3},{:.3},{:.2},{:.2},{:.2},{},{},{},{},{}",
                pairs,
                rec.sequence,
                timestamp_us,
                obs_count_last,
                markers.len(),
                m.matched_known,
                m.newly_added,
                m.rms_mm,
                m.pose.t[0],
                m.pose.t[1],
                m.pose.t[2],
                yaw,
                pitch,
                roll,
                p(res.len() / 2),
                p(res.len() * 9 / 10),
                p(res.len().saturating_sub(1)),
                within,
                usize::from(frame_accepted),
            ));
        }
    }
    if !complete {
        return Err("recording incomplete: missing clean end marker".into());
    }
    if pairs == 0 || accepted == 0 {
        return Err(format!(
            "no registered stereo geometry: pairs={pairs}, accepted={accepted}, rejected={rejected}, last_pts={last_pts_count}"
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
        .open(args.1)
        .map_err(|e| e.to_string())?;
    scan_io::mesh_export::write_ply_points(
        file,
        &mesh.vertices,
        Some(&mesh.normals),
        Some(&mesh.colors),
    )
    .map_err(|e| e.to_string())?;
    if let Some(tp) = trace_path {
        let mut out = trace.join("\n");
        out.push('\n');
        std::fs::write(tp, out).map_err(|e| e.to_string())?;
        println!("wrote marker trace to {tp}");
    }
    println!(
        "pairs={pairs} accepted={accepted} rejected={rejected} unpaired={} IMU samples={imu_samples} fused points={}",
        sync.discarded,
        mesh.vertices.len()
    );
    Ok(())
}
