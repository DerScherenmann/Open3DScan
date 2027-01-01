use std::{
    fs::File,
    io::BufReader,
    path::Path,
    time::{Duration, Instant},
};

use scan_api::{ScanMode, TrackingMode};
use scan_cal::orbbec_flash::{nir_stereo_calibration, parse_laser_flash_blob};
use scan_compute::compute::{ComputeProfile, DepthPipeline};
use scan_driver::sync::{StereoPair, StereoSynchronizer};
use scan_driver::transport::raptor_bulk::ir2::Decoder;
use scan_driver::{ScannerRegistry, SessionConfig, SessionPacket};
use scan_io::raw_recording::{CaptureConfig, RawReader, RawRecord, RawRecorder, StreamKind};
use scan_io::raw_recording::{CaptureTiming, FrameGapRecord, SessionEventRecord, SessionPhase};
use scan_slam::{GlobalMarkerMap, MarkerHole, TsdfVolume, live::LiveRegistration};

#[cfg(test)]
#[path = "recording_tests.rs"]
mod tests;

#[path = "line_geometry.rs"]
mod line_geometry;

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

fn recording_config_payload(
    cfg: &SessionConfig,
    geometry: Option<scan_driver::traits::PrecisionGeometry>,
) -> Vec<u8> {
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
    if cfg.scan_mode == ScanMode::BlueLaser7Line && let Some(g) = geometry {
        payload.extend_from_slice(format!("laser_geometry={}\n", g.raw_tag()).as_bytes());
    }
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

    let selected = if mode == ScanMode::BlueLaser7Line {
        scan_cal::cal_store::selected_override(&dev.info.driver_id, &dev.info.id.0)?
    } else {
        None
    };
    let mut session = driver
        .start_session(&dev, cfg.clone())
        .map_err(|e| e.to_string())?;
    let (factory, cal_records) = driver.load_calibration(&dev, mode)?;
    let cal = match selected {
        Some((id, calibration)) => {
            eprintln!("Recording with CBR1 {id}");
            calibration.apply_to_factory(&factory)
        }
        None => factory,
    };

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
        payload: {
            let mut payload = recording_config_payload(&cfg, session.precision_geometry());
            if session.v4l2_10bit() {
                payload.extend_from_slice(b"laser_geometry=v4l2-centroid-10\n");
            }
            payload
        },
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

mod v4l;

// Keep direct PTS distinct from optional V4L2 metadata, even for PTS zero.
type ReplayRecord = (RawRecord, Option<u32>, Option<(u32, Option<u32>)>);
fn replay_records<R: std::io::Read>(
    mut reader: RawReader<R>,
) -> impl Iterator<Item = Result<ReplayRecord, String>> {
    let mut records = std::iter::from_fn(move || reader.next_record().transpose()).peekable();
    std::iter::from_fn(move || {
        let rec = match records.next()? {
            Ok(rec) => rec,
            Err(e) => return Some(Err(e.to_string())),
        };
        if rec.kind == StreamKind::CaptureTiming && matches!(rec.payload.first(), Some(2 | 3)) {
            return Some(Err("orphan IR CaptureTiming".into()));
        }
        if matches!(rec.kind, StreamKind::Ir1 | StreamKind::Ir2)
            && let Some(Ok(meta)) = records.next_if(|item| {
                // Older schema-1 files can put a timing record *before* its
                // image. Leave unrelated metadata for the following iteration.
                matches!(item, Ok(m) if m.kind == StreamKind::CaptureTiming
                    && (m.payload.first() != Some(&1)
                        || (m.sequence == rec.sequence && m.payload.get(1) == Some(&(rec.kind as u8)))))
            })
        {
            let clock = match CaptureTiming::decode(&meta.payload) {
                Ok(clock) => clock,
                Err(e) => return Some(Err(e.to_string())),
            };
            if (clock.stream, clock.sequence, clock.transport_timestamp_us)
                != (rec.kind, rec.sequence, rec.timestamp_us)
                || (meta.sequence, meta.timestamp_us) != (rec.sequence, clock.host_receipt_us)
            {
                return Some(Err("CaptureTiming does not match image".into()));
            }
            let v4l = clock.uvc_pts.is_none().then_some((clock.transport_flags, clock.v4l2_pts));
            return Some(Ok((rec, clock.uvc_pts, v4l)));
        }
        Some(Ok((rec, None, None)))
    })
}

#[derive(Default)]
struct DirectReplay {
    right: Decoder,
    pending: std::collections::VecDeque<(u32, SessionPacket, Option<Vec<u8>>)>,
    paused: bool,
    resume_at: Option<i64>,
    discarded: usize,
}

fn replay_gap(payload: &[u8], direct: &mut DirectReplay, v4l: &mut v4l::V4lReplay) {
    if FrameGapRecord::decode(payload).is_ok_and(|gap| gap.stream == StreamKind::Ir2) {
        direct.right.discontinuity();
        v4l.right.discontinuity();
    }
}

impl DirectReplay {
    fn decode(&mut self, rec: &RawRecord, pts: u32) -> Result<Vec<u8>, String> {
        if rec.kind == StreamKind::Ir2 {
            self.right.decode(&rec.payload, pts)
        } else {
            scan_driver::rle::extract_gray8_from_rle(&rec.payload, 1920, 1200)
        }
    }

    fn boundary(&mut self, phase: SessionPhase, time: i64) {
        // A pause stops integration, not the camera or its entropy stream.
        self.discarded += self.pending.len();
        self.pending.clear();
        self.paused = phase != SessionPhase::Resume;
        self.resume_at = (!self.paused).then_some(time);
    }

    #[cfg(test)]
    fn pair(&mut self, pts: u32, packet: SessionPacket) -> Option<StereoPair> {
        self.pair_with_low(pts, packet, None).map(|p| p.0)
    }

    fn pair_with_low(
        &mut self,
        pts: u32,
        packet: SessionPacket,
        low: Option<Vec<u8>>,
    ) -> Option<(StereoPair, Option<Vec<u8>>)> {
        if self.paused {
            return None;
        }
        let Some(index) = self.pending.iter().position(|(key, ..)| *key == pts) else {
            // Evict in arrival order, including across u32 PTS rollover.
            if self.pending.len() == 16 {
                self.pending.pop_front();
                self.discarded += 1;
            }
            self.pending.push_back((pts, packet, low));
            return None;
        };
        let (_, other, other_low) = self.pending.remove(index)?;
        let (mut ir1, mut ir2, low) = if matches!(packet, SessionPacket::Ir1 { .. }) {
            (packet, other, low)
        } else {
            (other, packet, other_low)
        };
        let (
            SessionPacket::Ir1 {
                timestamp_us: l, ..
            },
            SessionPacket::Ir2 {
                timestamp_us: r, ..
            },
        ) = (&mut ir1, &mut ir2)
        else {
            self.discarded += 2;
            return None;
        };
        let available = (*l).max(*r);
        if self.resume_at.is_some_and(|start| available < start) {
            self.discarded += 2;
            return None;
        }
        *l = available;
        *r = available;
        Some((StereoPair { ir1, ir2 }, low))
    }
}

fn ir_packet(rec: &RawRecord, gray: Vec<u8>, is_laser_mode: bool) -> SessionPacket {
    let (w, h) = (rec.width as u32, rec.height as u32);
    if rec.kind == StreamKind::Ir1 {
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
    }
}

// A control reply can be archived after its first affected stereo pair.
// Only recordings with a thermal header need a full indexing pass.
fn thermal_history(path: &str) -> Result<scan_cal::raptor_temperature::History, String> {
    use scan_cal::raptor_temperature::{CURRENT, History, UPDATE};
    let file = File::open(path).map_err(|e| e.to_string())?;
    let mut reader = RawReader::open(BufReader::new(file)).map_err(|e| e.to_string())?;
    let mut history = History::default();
    let mut sample = None;
    while let Some(r) = reader.next_record().map_err(|e| e.to_string())? {
        match (r.kind, r.sequence) {
            (StreamKind::CalibBlob, CURRENT) => sample = Some(r.payload),
            (StreamKind::CalibBlob, scan_cal::capture::ACTIVE_CALIBRATION_RECORD_ID) => {
                let Some(s) = &sample else { break };
                history.start(s, scan_cal::capture::decode_active_calibration(&r.payload)?)?;
            }
            (StreamKind::CalibBlob, UPDATE) => history.push(r.timestamp_us, &r.payload)?,
            (StreamKind::Ir1 | StreamKind::Ir2, _) if sample.is_none() => break,
            _ => {}
        }
    }
    Ok(history)
}
#[derive(Debug, Default, PartialEq, Eq, Clone, Copy)]
enum LaserGeometry {
    #[default]
    Legacy,
    V4lCentroid,
    Joint,
    Lines,
    Profile,
}

impl LaserGeometry {
    fn requires_direct(self) -> bool {
        matches!(self, Self::Lines | Self::Profile)
    }

    // Settings updates without a geometry tag keep the recorded session mode.
    fn update(&mut self, context: &[u8]) -> Result<(), String> {
        for line in context.split(|&v| v == b'\n') {
            let next = match line {
                b"laser_geometry=v4l2-centroid-10" => Self::V4lCentroid,
                b"laser_geometry=joint-v1" => Self::Joint,
                b"laser_geometry=lines-v2" => Self::Lines,
                b"laser_geometry=profile-v3" => Self::Profile,
                _ => continue,
            };
            if *self != Self::Legacy && *self != next {
                return Err("conflicting recorded laser_geometry".into());
            }
            *self = next;
        }
        Ok(())
    }
}

pub fn process(args: &[String]) -> Result<(), String> {
    process_impl(args, None)
}

pub(crate) fn process_raw_benchmark(input: &str, report: &str) -> Result<(), String> {
    process_impl(&["--compare-lines".into(), input.into()], Some(report))
}

fn process_impl(args: &[String], report: Option<&str>) -> Result<(), String> {
    use std::hash::{Hash, Hasher};
    let mut fingerprint = std::collections::hash_map::DefaultHasher::new();
    let mut profile_delta = line_geometry::Audit::default();
    let mut timings: [Vec<f64>; 4] = Default::default();
    let usage = "process <INPUT.raptor-raw> <OUTPUT.ply> [--trace PATH.csv] | process --compare-lines <INPUT.raptor-raw> [PAIRS]";
    let (input, output, trace_path, limit) = if args.first().is_some_and(|s| s == "--compare-lines")
    {
        let limit = match &args[1..] {
            [_] => None,
            [_, n] => Some(n.parse::<usize>().ok().filter(|&n| n > 0).ok_or(usage)?),
            _ => return Err(usage.into()),
        };
        (&args[1], None, None, limit)
    } else {
        let mut positional = Vec::new();
        let mut trace = None;
        let mut iter = args.iter();
        while let Some(arg) = iter.next() {
            match arg.as_str() {
                "--trace" => trace = Some(iter.next().ok_or(usage)?),
                "--compare-lines" => return Err(usage.into()),
                _ => positional.push(arg),
            }
        }
        let [input, output] = positional[..] else {
            return Err(usage.into());
        };
        (input, Some(output), trace, None)
    };
    let compare = output.is_none();
    let mut totals = [(0usize, Duration::ZERO); 4];
    let mut audit = line_geometry::Audit::default();
    let thermal = thermal_history(input)?;
    let reader = RawReader::open(BufReader::new(
        File::open(input).map_err(|e| e.to_string())?,
    ))
    .map_err(|e| e.to_string())?;
    let mut calibration = None;
    let mut active_calibration = false;
    let mut config: Option<(ScanMode, bool)> = None;
    let mut baseline = None;
    let mut runtime = None;
    let mut rgb: Option<scan_driver::texture::RgbKeyframe> = None;
    let mut sync = StereoSynchronizer::default();
    let mut direct = DirectReplay::default();
    let mut v4l = v4l::V4lReplay::default();
    let mut direct_stream = false;
    // Replay follows the recorded geometry, not the current capture environment.
    let mut geometry = LaserGeometry::default();
    let mut refined_pairs = 0usize;
    let mut reset_pose = false;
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

    for record in replay_records(reader) {
        let (mut rec, pts, timing) = record?;
        if report.is_some() {
            std::mem::discriminant(&rec.kind).hash(&mut fingerprint);
            rec.sequence.hash(&mut fingerprint);
            pts.hash(&mut fingerprint);
            rec.payload.hash(&mut fingerprint);
        }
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
                    scan_cal::raptor_temperature::UPDATE
                    | scan_cal::raptor_temperature::CURRENT => {}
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
                geometry.update(&context.context)?;
                v4l.recover |= context.context.split(|&v| v == b'\n')
                    .any(|line| line == b"ir1_recovery=edges-v1");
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
            StreamKind::SessionEvent => {
                let event = SessionEventRecord::decode(&rec.payload).map_err(|e| e.to_string())?;
                direct.boundary(event.phase, rec.timestamp_us);
                if geometry == LaserGeometry::V4lCentroid {
                    sync.drain_unpaired();
                }
                reset_pose = event.phase == SessionPhase::Resume;
                continue;
            }
            StreamKind::FrameGap => {
                replay_gap(&rec.payload, &mut direct, &mut v4l);
                continue;
            }
            StreamKind::SettingsChanged | StreamKind::FrameRejected | StreamKind::CaptureTiming => {
                continue;
            }
            StreamKind::Ir1 | StreamKind::Ir2 => {}
        }
        let (mode, requires_markers) = config.ok_or("recording lacks capture configuration")?;
        if (compare || geometry.requires_direct())
            && (pts.is_none() || mode != ScanMode::BlueLaser7Line)
        {
            return Err("lines-v2 requires direct seven-line CaptureTiming with PTS".into());
        }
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
        let mut low = None;
        let centroid = geometry == LaserGeometry::V4lCentroid;
        let gray = if centroid {
            if mode != ScanMode::BlueLaser7Line || (w, h) != (1920, 1200)
                || rec.fourcc != u32::from_le_bytes(*b"MJPG") || pts.is_some() || direct_stream
            {
                return Err("invalid V4L2 precision recording".into());
            }
            let (flags, uvch) = timing.ok_or("missing V4L2 CaptureTiming")?;
            let Ok(gray) = v4l.decode(&rec, flags, uvch) else {
                rejected += 1;
                continue;
            };
            gray
        } else if let Some(pts) = pts {
            direct_stream = true;
            if (w, h) != (1920, 1200) || rec.fourcc != u32::from_le_bytes(*b"MJPG") {
                return Err("unsupported direct Raptor image format".into());
            }
            // Decode in camera order before phase filtering or stereo pairing.
            let decoded = if (compare || geometry != LaserGeometry::Legacy)
                && mode == ScanMode::BlueLaser7Line
                && rec.kind == StreamKind::Ir1
            {
                scan_driver::rle::extract_gray8_with_low2_from_rle(&rec.payload, 1920, 1200).map(
                    |(gray, bits)| {
                        low = Some(bits);
                        gray
                    },
                )
            } else {
                direct.decode(&rec, pts)
            };
            let Ok(gray) = decoded else {
                rejected += 1;
                continue;
            };
            gray
        } else if direct_stream {
            return Err("missing direct CaptureTiming".into());
        } else if rec.fourcc == u32::from_le_bytes(*b"MJPG") {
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
            std::mem::take(&mut rec.payload)
        } else {
            return Err("unsupported frame format in recording".into());
        };
        let packet = ir_packet(&rec, gray, is_laser_mode);
        let pair = if let Some(pts) = pts {
            direct.pair_with_low(pts, packet, low)
        } else {
            if centroid && (direct.paused || direct.resume_at.is_some_and(|t| rec.timestamp_us < t)) {
                continue;
            }
            let Some(pair) = sync.push(packet) else { continue };
            let low = if centroid {
                let Some(bits) = v4l.take(&pair)? else {
                    rejected += 1;
                    continue;
                };
                Some(bits)
            } else {
                None
            };
            Some((pair, low))
        };
        let Some((pair, low)) = pair else {
            continue;
        };
        if (direct_stream || centroid) && reset_pose {
            marker_pose = None;
            marker_time = None;
            registration.clear_pose();
            reset_pose = false;
        }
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
        let cal = thermal.at(timestamp_us).unwrap_or(cal);
        let pipe = pipeline.get_or_insert_with(|| {
            let mut profile = ComputeProfile::default();
            profile.markers.use_nir_detector = !is_laser_mode;
            // Match the live device profile: NirStructuredLight speckle matching needs a
            // FINE grid — the NIR depth stage requires stride >= 4 (nir.rs) and the old
            // replay rule (20) starved it to 0 points on real 1280x800 NIR captures.
            profile.nir.stride = if width <= 960 { 12 } else { 4 };
            DepthPipeline::cpu_reference(profile)
        });

        let mut obs = if requires_markers {
            pipe.detect_and_triangulate_markers(&left, &right, width, height, Some(cal))
        } else {
            Default::default()
        };
        if centroid && requires_markers && let Some(gap) = &v4l.gap {
            obs.ir1_blobs.retain(|b| scan_driver::rle::outside_gap(b, gap));
            obs.markers_3d = pipe.triangulate_markers(&obs.ir1_blobs, &obs.ir2_blobs, cal);
        }
        if requires_markers && !compare {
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
        let pts = if let Some(low) = low {
            let reconstruct = |variant: LaserGeometry| {
                // The old Joint replay used no masks. In the paired control all
                // variants get the same observed marker exclusions and Z range.
                let (m1, m2) = if compare || variant.requires_direct() {
                    (obs.ir1_blobs.as_slice(), obs.ir2_blobs.as_slice())
                } else {
                    (&[][..], &[][..])
                };
                let refine = match variant {
                    LaserGeometry::V4lCentroid => {
                        let [mut l, r] = pipe.extract_stripes_stereo(&left, &right, width, height)?;
                        pipe.refine_ir1_10bit(&mut l, &left, &low, width, height)?;
                        if let Some(gap) = &v4l.gap {
                            scan_driver::rle::mask_ir1_gap(&mut l, gap);
                        }
                        return Ok(scan_cal::triangulate::triangulate_stereo_laser_masked_labeled(
                            &l, &r, &obs.ir1_blobs, &obs.ir2_blobs, cal, 135., 520.,
                        ));
                    }
                    LaserGeometry::Legacy => {
                        return pipe.reconstruct_laser_points_masked(
                            &left, &right, width, height, m1, m2, cal, 100., 550.,
                        );
                    }
                    LaserGeometry::Joint => DepthPipeline::reconstruct_joint,
                    LaserGeometry::Lines => DepthPipeline::reconstruct_lines_v2,
                    LaserGeometry::Profile => DepthPipeline::reconstruct_profile_v3,
                };
                refine(
                    pipe, &left, &right, &low, width, height, None, m1, m2, cal, 100., 550.,
                )
            };
            if compare {
                // Rotate first position to distribute cache effects across variants.
                let mut sets: [Vec<_>; 4] = Default::default();
                for offset in 0..4 {
                    let i = (refined_pairs + offset) % 4;
                    let variant = [
                        LaserGeometry::Legacy,
                        LaserGeometry::Joint,
                        LaserGeometry::Lines,
                        LaserGeometry::Profile,
                    ][i];
                    let start = Instant::now();
                    let points = reconstruct(variant)?;
                    let elapsed = start.elapsed();
                    totals[i].1 += elapsed;
                    totals[i].0 += points.len();
                    if report.is_some() {
                        timings[i].push(elapsed.as_secs_f64() * 1000.);
                    }
                    sets[i] = points;
                }
                audit.record(
                    [&sets[0], &sets[1], &sets[2]],
                    line_geometry::Phase::WithinFrame,
                );
                if report.is_some() {
                    profile_delta.record(
                        [&sets[2], &sets[2], &sets[3]],
                        line_geometry::Phase::WithinFrame,
                    );
                }
                refined_pairs += 1;
                if limit == Some(refined_pairs) {
                    break;
                }
                continue;
            }
            refined_pairs += 1;
            reconstruct(geometry)?
                .into_iter()
                .map(|p| p.point_mm)
                .collect()
        } else if compare || geometry.requires_direct() {
            return Err("lines-v2 requires IR1 low bits".into());
        } else {
            pipe.reconstruct_depth(mode, &left, &right, width, height, cal)?
        };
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
    if !complete && limit != Some(refined_pairs) {
        return Err("recording incomplete: missing clean end marker".into());
    }
    let Some(output) = output else {
        if refined_pairs == 0 {
            return Err("no direct stereo pairs to compare".into());
        }
        println!(
            "pairs={refined_pairs} rejected={rejected} unpaired={} complete={complete}",
            direct.discarded + direct.pending.len()
        );
        audit.print();
        let names = ["legacy", "joint-v1", "lines-v2", "profile-v3"];
        if let Some(path) = report {
            let stages = timings
                .into_iter()
                .enumerate()
                .map(|(i, mut t)| {
                    t.sort_unstable_by(f64::total_cmp);
                    serde_json::json!({"name":names[i],"backend":"cpu","points":totals[i].0,
                    "p50_ms":t[t.len()/2], "p95_ms":t[(95*t.len()).div_ceil(100)-1],
                    "mean_ms":totals[i].1.as_secs_f64()*1000./refined_pairs as f64})
                })
                .collect();
            let data = crate::bench::raw_report(
                fingerprint.finish(),
                refined_pairs,
                rejected,
                direct.discarded + direct.pending.len(),
                stages,
                profile_delta.paired_json(),
            );
            let file = File::create_new(path).map_err(|e| e.to_string())?;
            serde_json::to_writer_pretty(file, &data).map_err(|e| e.to_string())?;
        }
        for (name, (points, elapsed)) in names.into_iter().zip(totals) {
            let ms = elapsed.as_secs_f64() * 1000.;
            println!(
                "laser_geometry={name} points={points} reconstruction_ms={ms:.3} ms_per_pair={:.3}",
                ms / refined_pairs as f64
            );
        }
        return Ok(());
    };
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
        .open(output)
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
    if refined_pairs > 0 {
        let name = if geometry == LaserGeometry::V4lCentroid {
            "v4l2-centroid-10"
        } else if geometry == LaserGeometry::Profile {
            "profile-v3"
        } else if geometry == LaserGeometry::Lines {
            "lines-v2"
        } else {
            "joint-v1"
        };
        println!("laser_geometry={name} pairs={refined_pairs}");
    }
    println!(
        "pairs={pairs} accepted={accepted} rejected={rejected} unpaired={} IMU samples={imu_samples} fused points={}",
        sync.discarded + (direct.discarded + direct.pending.len()) as u64,
        mesh.vertices.len()
    );
    Ok(())
}
