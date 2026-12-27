//! Research-only Raw replay stage cache.
//!
//! This deliberately replays the production CPU path, retaining one record for every
//! decoded stereo pair (including registration rejects) plus decode failures and unpaired
//! images.  It does not fuse, crop, decimate, fill, or assign a pose to a rejected frame.

use std::{
    fs::File,
    io::{BufReader, BufWriter, Read, Seek, SeekFrom, Write},
    path::Path,
};

use scan_api::ScanMode;
use scan_cal::orbbec_flash::{nir_stereo_calibration, parse_laser_flash_blob};
use scan_compute::compute::{ComputeProfile, DepthPipeline};
use scan_driver::{sync::StereoSynchronizer, SessionPacket};
use scan_io::{
    derived::crc32,
    raw_recording::{CaptureConfig, RawReader, StreamKind},
};
use scan_slam::{live::LiveRegistration, GlobalMarkerMap, Pose3};

const MAGIC: &[u8; 8] = b"RAPTCACH";
const VERSION: u32 = 1;
const MAX_POINTS: usize = 1_200_000;

#[repr(u8)]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Status {
    Accepted = 1,
    RegistrationRejected = 2,
    DecodeRejected = 3,
    Unpaired = 4,
}
impl Status {
    fn from_u8(v: u8) -> Result<Self, String> {
        match v {
            1 => Ok(Self::Accepted),
            2 => Ok(Self::RegistrationRejected),
            3 => Ok(Self::DecodeRejected),
            4 => Ok(Self::Unpaired),
            _ => Err(format!("bad cache status {v}")),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct CacheFrame {
    pub status: Status,
    pub segment: u32,
    pub ir1_seq: Option<u32>,
    pub ir2_seq: Option<u32>,
    pub timestamp_us: i64,
    pub pose_col_major: Option<[f64; 12]>,
    pub points: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
}

fn pose_col_major(p: Pose3) -> [f64; 12] {
    [
        p.r[0][0], p.r[1][0], p.r[2][0], p.r[0][1], p.r[1][1], p.r[2][1], p.r[0][2], p.r[1][2],
        p.r[2][2], p.t[0], p.t[1], p.t[2],
    ]
}
#[cfg(test)]
fn transform_column_major(p: [f64; 12], x: [f64; 3]) -> [f64; 3] {
    [
        p[0] * x[0] + p[3] * x[1] + p[6] * x[2] + p[9],
        p[1] * x[0] + p[4] * x[1] + p[7] * x[2] + p[10],
        p[2] * x[0] + p[5] * x[1] + p[8] * x[2] + p[11],
    ]
}

struct CacheWriter<W: Write + Seek> {
    out: W,
    records: u32,
}
impl<W: Write + Seek> CacheWriter<W> {
    fn create(mut out: W, raw_name: &str, raw_size: u64, raw_crc: u32) -> Result<Self, String> {
        if raw_name.len() > u16::MAX as usize {
            return Err("raw name too long".into());
        }
        out.write_all(MAGIC).map_err(|e| e.to_string())?;
        out.write_all(&VERSION.to_le_bytes())
            .map_err(|e| e.to_string())?;
        out.write_all(&0u32.to_le_bytes())
            .map_err(|e| e.to_string())?;
        out.write_all(&raw_size.to_le_bytes())
            .map_err(|e| e.to_string())?;
        out.write_all(&raw_crc.to_le_bytes())
            .map_err(|e| e.to_string())?;
        out.write_all(&(raw_name.len() as u16).to_le_bytes())
            .map_err(|e| e.to_string())?;
        out.write_all(raw_name.as_bytes())
            .map_err(|e| e.to_string())?;
        Ok(Self { out, records: 0 })
    }
    fn write_frame(&mut self, f: &CacheFrame) -> Result<(), String> {
        if f.points.len() != f.normals.len() || f.points.len() > MAX_POINTS {
            return Err("invalid cache point/normal lengths".into());
        }
        if f.status == Status::Accepted && f.pose_col_major.is_none() {
            return Err("accepted frame lacks pose".into());
        }
        if f.status != Status::Accepted && f.pose_col_major.is_some() {
            return Err("rejected frame has pose".into());
        }
        let mut p = Vec::with_capacity(48 + f.points.len() * 24);
        p.push(f.status as u8);
        p.extend_from_slice(&f.segment.to_le_bytes());
        p.extend_from_slice(&f.ir1_seq.unwrap_or(u32::MAX).to_le_bytes());
        p.extend_from_slice(&f.ir2_seq.unwrap_or(u32::MAX).to_le_bytes());
        p.extend_from_slice(&f.timestamp_us.to_le_bytes());
        p.push(u8::from(f.pose_col_major.is_some()));
        p.extend_from_slice(&(f.points.len() as u32).to_le_bytes());
        if let Some(pose) = f.pose_col_major {
            for v in pose {
                p.extend_from_slice(&v.to_le_bytes());
            }
        }
        for q in &f.points {
            for v in q {
                p.extend_from_slice(&v.to_le_bytes());
            }
        }
        for n in &f.normals {
            for v in n {
                p.extend_from_slice(&v.to_le_bytes());
            }
        }
        self.out
            .write_all(&(p.len() as u32).to_le_bytes())
            .map_err(|e| e.to_string())?;
        self.out.write_all(&p).map_err(|e| e.to_string())?;
        self.out
            .write_all(&crc32(&p).to_le_bytes())
            .map_err(|e| e.to_string())?;
        self.records += 1;
        Ok(())
    }
    fn finish(mut self) -> Result<(), String> {
        let end = self.out.stream_position().map_err(|e| e.to_string())?;
        self.out
            .seek(SeekFrom::Start(12))
            .map_err(|e| e.to_string())?;
        self.out
            .write_all(&self.records.to_le_bytes())
            .map_err(|e| e.to_string())?;
        self.out
            .seek(SeekFrom::Start(end))
            .map_err(|e| e.to_string())?;
        self.out.flush().map_err(|e| e.to_string())
    }
}

pub struct CacheReader<R: Read> {
    input: R,
    remaining: u32,
    raw_name: String,
    raw_size: u64,
    raw_crc: u32,
}
impl<R: Read> CacheReader<R> {
    pub fn open(mut input: R) -> Result<Self, String> {
        let mut b = [0; 8];
        input.read_exact(&mut b).map_err(|e| e.to_string())?;
        if &b != MAGIC {
            return Err("bad cache magic".into());
        };
        let version = read_u32(&mut input)?;
        if version != VERSION {
            return Err(format!("unsupported cache version {version}"));
        };
        let remaining = read_u32(&mut input)?;
        let raw_size = read_u64(&mut input)?;
        let raw_crc = read_u32(&mut input)?;
        let name_len = read_u16(&mut input)? as usize;
        if name_len > 1024 {
            return Err("cache raw name too long".into());
        };
        let mut name = vec![0; name_len];
        input.read_exact(&mut name).map_err(|e| e.to_string())?;
        Ok(Self {
            input,
            remaining,
            raw_name: String::from_utf8(name).map_err(|_| "non-utf8 cache raw name")?,
            raw_size,
            raw_crc,
        })
    }
    pub fn next(&mut self) -> Result<Option<CacheFrame>, String> {
        if self.remaining == 0 {
            let mut b = [0; 1];
            return match self.input.read(&mut b).map_err(|e| e.to_string())? {
                0 => Ok(None),
                _ => Err("trailing cache bytes".into()),
            };
        }
        let n = read_u32(&mut self.input)? as usize;
        if n > 64 * 1024 * 1024 {
            return Err("cache record too large".into());
        };
        let mut p = vec![0; n];
        self.input.read_exact(&mut p).map_err(|e| e.to_string())?;
        let declared = read_u32(&mut self.input)?;
        if crc32(&p) != declared {
            return Err("cache record CRC mismatch".into());
        };
        self.remaining -= 1;
        decode_frame(&p).map(Some)
    }
}
fn read_u16<R: Read>(r: &mut R) -> Result<u16, String> {
    let mut b = [0; 2];
    r.read_exact(&mut b).map_err(|e| e.to_string())?;
    Ok(u16::from_le_bytes(b))
}
fn read_u32<R: Read>(r: &mut R) -> Result<u32, String> {
    let mut b = [0; 4];
    r.read_exact(&mut b).map_err(|e| e.to_string())?;
    Ok(u32::from_le_bytes(b))
}
fn read_u64<R: Read>(r: &mut R) -> Result<u64, String> {
    let mut b = [0; 8];
    r.read_exact(&mut b).map_err(|e| e.to_string())?;
    Ok(u64::from_le_bytes(b))
}
fn take<'a>(p: &mut &'a [u8], n: usize) -> Result<&'a [u8], String> {
    if p.len() < n {
        return Err("truncated cache record".into());
    };
    let (a, b) = p.split_at(n);
    *p = b;
    Ok(a)
}
fn f32v(p: &mut &[u8]) -> Result<f32, String> {
    Ok(f32::from_le_bytes(take(p, 4)?.try_into().unwrap()))
}
fn f64v(p: &mut &[u8]) -> Result<f64, String> {
    Ok(f64::from_le_bytes(take(p, 8)?.try_into().unwrap()))
}
fn decode_frame(payload: &[u8]) -> Result<CacheFrame, String> {
    let mut p = payload;
    let status = Status::from_u8(take(&mut p, 1)?[0])?;
    let segment = u32::from_le_bytes(take(&mut p, 4)?.try_into().unwrap());
    let a = u32::from_le_bytes(take(&mut p, 4)?.try_into().unwrap());
    let b = u32::from_le_bytes(take(&mut p, 4)?.try_into().unwrap());
    let timestamp_us = i64::from_le_bytes(take(&mut p, 8)?.try_into().unwrap());
    let has_pose = take(&mut p, 1)?[0];
    if has_pose > 1 {
        return Err("bad pose-presence flag".into());
    };
    let n = u32::from_le_bytes(take(&mut p, 4)?.try_into().unwrap()) as usize;
    if n > MAX_POINTS {
        return Err("cache point bound".into());
    };
    let pose_col_major = if has_pose == 1 {
        let mut x = [0.; 12];
        for v in &mut x {
            *v = f64v(&mut p)?
        }
        Some(x)
    } else {
        None
    };
    let mut points = Vec::with_capacity(n);
    for _ in 0..n {
        points.push([f32v(&mut p)?, f32v(&mut p)?, f32v(&mut p)?])
    }
    let mut normals = Vec::with_capacity(n);
    for _ in 0..n {
        normals.push([f32v(&mut p)?, f32v(&mut p)?, f32v(&mut p)?])
    }
    if !p.is_empty() {
        return Err("trailing cache record data".into());
    };
    if status == Status::Accepted && pose_col_major.is_none() {
        return Err("accepted cache frame missing pose".into());
    };
    if status != Status::Accepted && pose_col_major.is_some() {
        return Err("rejected cache frame has pose".into());
    };
    Ok(CacheFrame {
        status,
        segment,
        ir1_seq: (a != u32::MAX).then_some(a),
        ir2_seq: (b != u32::MAX).then_some(b),
        timestamp_us,
        pose_col_major,
        points,
        normals,
    })
}

fn full_crc(path: &Path) -> Result<(u64, u32), String> {
    const TABLE: [u32; 256] = {
        let mut t = [0; 256];
        let mut i = 0;
        while i < 256 {
            let mut x = i as u32;
            let mut b = 0;
            while b < 8 {
                x = (x >> 1) ^ (0xedb88320 & (x & 1).wrapping_neg());
                b += 1;
            }
            t[i] = x;
            i += 1;
        }
        t
    };
    let mut f = File::open(path).map_err(|e| e.to_string())?;
    let mut buf = [0u8; 1024 * 1024];
    let (mut n, mut c) = (0u64, !0u32);
    loop {
        let got = f.read(&mut buf).map_err(|e| e.to_string())?;
        if got == 0 {
            break;
        }
        n += got as u64;
        for x in &buf[..got] {
            c = (c >> 8) ^ TABLE[((c as u8) ^ x) as usize];
        }
    }
    Ok((n, !c))
}
fn json_marker(
    out: &mut BufWriter<File>,
    segment: u32,
    seq: u32,
    time: i64,
    obs: &[[f64; 3]],
    accepted: bool,
) -> Result<(), String> {
    write!(out,"{{\"segment\":{segment},\"ir1_sequence\":{seq},\"timestamp_us\":{time},\"registered\":{accepted},\"markers_mm\":[").map_err(|e|e.to_string())?;
    for (i, p) in obs.iter().enumerate() {
        if i > 0 {
            write!(out, ",").map_err(|e| e.to_string())?
        }
        write!(out, "[{:.9},{:.9},{:.9}]", p[0], p[1], p[2]).map_err(|e| e.to_string())?
    }
    writeln!(out, "]}}").map_err(|e| e.to_string())
}

fn run(raw: &Path, out: &Path) -> Result<(), String> {
    std::fs::create_dir_all(out).map_err(|e| e.to_string())?;
    let (raw_size, raw_crc) = full_crc(raw)?;
    let cache_path = out.join("raw-stage-cache.rptcache");
    let raw_name = raw
        .file_name()
        .ok_or("raw filename")?
        .to_str()
        .ok_or("raw filename utf8")?;
    let mut cache = CacheWriter::create(
        BufWriter::new(File::create(&cache_path).map_err(|e| e.to_string())?),
        raw_name,
        raw_size,
        raw_crc,
    )?;
    let mut markers_out = BufWriter::new(
        File::create(out.join("marker-observations.jsonl")).map_err(|e| e.to_string())?,
    );
    let mut prov = BufWriter::new(
        File::create(out.join("calibration-provenance.jsonl")).map_err(|e| e.to_string())?,
    );
    let mut reader = RawReader::open(BufReader::new(File::open(raw).map_err(|e| e.to_string())?))
        .map_err(|e| e.to_string())?;
    let mut calibration = None;
    let mut active = false;
    let mut config: Option<(ScanMode, bool)> = None;
    let mut baseline = None;
    let mut runtime = None;
    // The replay persists every pairing loss as an Unpaired cache record, so it
    // explicitly enables and promptly drains the otherwise disabled packet audit.
    let mut sync = StereoSynchronizer::with_lossless_audit();
    let mut marker_map = GlobalMarkerMap::new();
    let mut marker_pose = None;
    let mut marker_time = None;
    let mut registration = LiveRegistration::default();
    let mut pipeline: Option<DepthPipeline> = None;
    let mut complete = false;
    let mut segment = 0u32;
    let (mut pairs, mut accepted, mut reg_rejected, mut decode_rejected, mut imu, mut records) =
        (0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
    while let Some(rec) = reader.next_record().map_err(|e| e.to_string())? {
        if complete {
            return Err("records after end marker".into());
        };
        match rec.kind {
            StreamKind::RecordingEnd => {
                complete = true;
                continue;
            }
            StreamKind::ScannerMeta => continue,
            StreamKind::CalibBlob => {
                let payload_crc = crc32(&rec.payload);
                match rec.sequence {
                    scan_cal::capture::ACTIVE_CALIBRATION_RECORD_ID => {
                        calibration =
                            Some(scan_cal::capture::decode_active_calibration(&rec.payload)?);
                        active = true;
                        writeln!(prov,"{{\"segment\":{segment},\"record_sequence\":{},\"selection\":\"active_actcal01\",\"payload_crc32\":\"{payload_crc:08x}\"}}",rec.sequence).map_err(|e|e.to_string())?
                    }
                    4026 => baseline = Some(rec.payload),
                    4027 => runtime = Some(rec.payload),
                    0 | 0x200000 => {
                        if !active {
                            calibration = Some(parse_laser_flash_blob(&rec.payload)?.remove(0));
                            writeln!(prov,"{{\"segment\":{segment},\"record_sequence\":{},\"selection\":\"factory_fallback\",\"payload_crc32\":\"{payload_crc:08x}\"}}",rec.sequence).map_err(|e|e.to_string())?
                        }
                    }
                    _ => {}
                }
                continue;
            }
            StreamKind::CaptureConfig => {
                let c = CaptureConfig::decode(&rec.payload).map_err(|e| e.to_string())?;
                let mode = match c.mode {
                    0 => ScanMode::BlueLaser7Line,
                    1 => ScanMode::NirStructuredLight,
                    2 => ScanMode::NirBinned,
                    3 => ScanMode::BlueLaserCrossLines,
                    _ => unreachable!(),
                };
                if config.is_some_and(|(m, _)| m != mode) {
                    if pairs > 0 {
                        return Err("mode change after pairs requires separate replay".into());
                    }
                    segment += 1;
                    active = false;
                    calibration = None
                };
                config = Some((mode, c.marker_tracking));
                continue;
            }
            StreamKind::Imu => {
                imu += scan_driver::hid::ImuSample::decode_batch(&rec.payload).len();
                continue;
            }
            StreamKind::Rgb
            | StreamKind::SettingsChanged
            | StreamKind::SessionEvent
            | StreamKind::FrameGap
            | StreamKind::FrameRejected
            | StreamKind::CaptureTiming => continue,
            StreamKind::Ir1 | StreamKind::Ir2 => {}
        };
        let (mode, requires_markers) = config.ok_or("missing capture config")?;
        let laser = matches!(
            mode,
            ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines
        );
        let (w, h) = (rec.width as u32, rec.height as u32);
        if !laser && !active {
            calibration = Some(nir_stereo_calibration(
                baseline.as_deref().ok_or("missing NIR baseline")?,
                runtime.as_deref().ok_or("missing NIR runtime")?,
                w,
                h,
            )?)
        }
        let cal = calibration.as_ref().ok_or("missing calibration")?;
        let gray = if rec.fourcc == u32::from_le_bytes(*b"MJPG") {
            match scan_driver::rle::decode_mjpg_gray(&rec.payload, w as usize, h as usize) {
                Ok(x) => x,
                Err(_) => {
                    decode_rejected += 1;
                    cache.write_frame(&CacheFrame {
                        status: Status::DecodeRejected,
                        segment,
                        ir1_seq: (rec.kind == StreamKind::Ir1).then_some(rec.sequence),
                        ir2_seq: (rec.kind == StreamKind::Ir2).then_some(rec.sequence),
                        timestamp_us: rec.timestamp_us,
                        pose_col_major: None,
                        points: vec![],
                        normals: vec![],
                    })?;
                    records += 1;
                    continue;
                }
            }
        } else if rec.fourcc == u32::from_le_bytes(*b"GREY")
            && rec.payload.len() == (w * h) as usize
        {
            rec.payload
        } else {
            return Err("unsupported frame format".into());
        };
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
        let pair = sync.push(packet);
        for packet in sync.take_discarded_packets() {
            let (seq, time, left) = match packet {
                SessionPacket::Ir1 {
                    sequence,
                    timestamp_us,
                    ..
                } => (sequence, timestamp_us, true),
                SessionPacket::Ir2 {
                    sequence,
                    timestamp_us,
                    ..
                } => (sequence, timestamp_us, false),
                _ => unreachable!(),
            };
            cache.write_frame(&CacheFrame {
                status: Status::Unpaired,
                segment,
                ir1_seq: left.then_some(seq),
                ir2_seq: (!left).then_some(seq),
                timestamp_us: time,
                pose_col_major: None,
                points: vec![],
                normals: vec![],
            })?;
            records += 1;
        }
        let Some(pair) = pair else { continue };
        pairs += 1;
        let SessionPacket::Ir1 {
            sequence: ir1_seq,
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
        let SessionPacket::Ir2 {
            sequence: ir2_seq,
            gray8: right,
            ..
        } = pair.ir2
        else {
            unreachable!()
        };
        let pipe = pipeline.get_or_insert_with(|| {
            let mut p = ComputeProfile::default();
            p.markers.use_nir_detector = !laser;
            p.nir.stride = if width <= 960 { 12 } else { 4 };
            DepthPipeline::cpu_reference(p)
        });
        let mut observations = Vec::new();
        if requires_markers {
            let o = pipe.detect_and_triangulate_markers(&left, &right, width, height, Some(cal));
            observations = o.markers_3d;
            let m = marker_map.track_or_relocalize(&observations, marker_pose, 2.5, 2.5, 3, 8.0);
            marker_pose = m.as_ref().map(|x| x.pose);
            marker_time = marker_pose.map(|_| timestamp_us)
        }
        if !is_laser_frame && laser {
            continue;
        };
        let pts = pipe.reconstruct_depth(mode, &left, &right, width, height, cal)?;
        let pose = marker_pose.filter(|_| {
            marker_time.is_some_and(|t| timestamp_us >= t && timestamp_us - t <= 40_000)
        });
        let registered = registration.register(&pts, pose, requires_markers);
        let (status, pose_col_major, normals) = if let Some(f) = registered {
            accepted += 1;
            (
                Status::Accepted,
                Some(pose_col_major(f.pose)),
                f.normals
                    .into_iter()
                    .map(|n| [n[0] as f32, n[1] as f32, n[2] as f32])
                    .collect(),
            )
        } else {
            reg_rejected += 1;
            (
                Status::RegistrationRejected,
                None,
                scan_slam::multiscan::estimate_normals(&pts, 9.0)
                    .into_iter()
                    .map(|n| [n[0] as f32, n[1] as f32, n[2] as f32])
                    .collect(),
            )
        };
        let points = pts
            .into_iter()
            .map(|p| [p[0] as f32, p[1] as f32, p[2] as f32])
            .collect();
        cache.write_frame(&CacheFrame {
            status,
            segment,
            ir1_seq: Some(ir1_seq),
            ir2_seq: Some(ir2_seq),
            timestamp_us,
            pose_col_major,
            points,
            normals,
        })?;
        json_marker(
            &mut markers_out,
            segment,
            ir1_seq,
            timestamp_us,
            &observations,
            status == Status::Accepted,
        )?;
        records += 1;
    }
    if !complete {
        return Err("missing recording end marker".into());
    };
    for packet in sync.drain_unpaired() {
        let (seq, time, left) = match packet {
            SessionPacket::Ir1 {
                sequence,
                timestamp_us,
                ..
            } => (sequence, timestamp_us, true),
            SessionPacket::Ir2 {
                sequence,
                timestamp_us,
                ..
            } => (sequence, timestamp_us, false),
            _ => unreachable!(),
        };
        cache.write_frame(&CacheFrame {
            status: Status::Unpaired,
            segment,
            ir1_seq: left.then_some(seq),
            ir2_seq: (!left).then_some(seq),
            timestamp_us: time,
            pose_col_major: None,
            points: vec![],
            normals: vec![],
        })?;
        records += 1;
    }
    cache.finish()?;
    markers_out.flush().map_err(|e| e.to_string())?;
    prov.flush().map_err(|e| e.to_string())?;
    let mut r = CacheReader::open(BufReader::new(
        File::open(&cache_path).map_err(|e| e.to_string())?,
    ))?;
    if r.raw_name != raw_name || r.raw_size != raw_size || r.raw_crc != raw_crc {
        return Err("cache raw identity mismatch".into());
    };
    let (mut read, mut points, mut normals, mut poses, mut finite, mut nontrivial, mut unpaired) =
        (0usize, 0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
    while let Some(f) = r.next()? {
        read += 1;
        points += f.points.len();
        normals += f.normals.len();
        finite += f.points.iter().flatten().filter(|x| x.is_finite()).count()
            + f.normals.iter().flatten().filter(|x| x.is_finite()).count();
        if f.status == Status::Unpaired {
            unpaired += 1
        }
        if let Some(p) = f.pose_col_major {
            poses += 1;
            if p[9].abs() + p[10].abs() + p[11].abs() > 1e-6 {
                nontrivial += 1
            }
        }
    }
    if read != records
        || points == 0
        || points != normals
        || finite != points * 6
        || poses != accepted
        || nontrivial == 0
    {
        return Err("cache validation failed".into());
    };
    println!(
        "{{\"raw\":\"{}\",\"cache\":\"{}\",\"records\":{records},\"pairs\":{pairs},\"accepted\":{accepted},\"registration_rejected\":{reg_rejected},\"decode_rejected\":{decode_rejected},\"unpaired\":{unpaired},\"imu_samples\":{imu},\"points\":{points},\"normals\":{normals},\"poses\":{poses},\"nontrivial_poses\":{nontrivial},\"raw_size\":{raw_size},\"raw_crc32\":\"{raw_crc:08x}\"}}",
        raw.display(),
        cache_path.display()
    );
    Ok(())
}
fn main() {
    let a: Vec<_> = std::env::args_os().skip(1).collect();
    if a.len() != 2 {
        eprintln!("usage: raw_stage_cache INPUT.raptor-raw OUTPUT_DIR");
        std::process::exit(2)
    }
    if let Err(e) = run(Path::new(&a[0]), Path::new(&a[1])) {
        eprintln!("raw-stage-cache: {e}");
        std::process::exit(1)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;
    fn frame(status: Status, pose: Option<[f64; 12]>) -> CacheFrame {
        CacheFrame {
            status,
            segment: 2,
            ir1_seq: Some(7),
            ir2_seq: Some(8),
            timestamp_us: 9,
            pose_col_major: pose,
            points: vec![[1., 2., 3.]],
            normals: vec![[0., 0., 1.]],
        }
    }
    #[test]
    fn nonidentity_column_major_pose_roundtrip() {
        let p = [0., 1., 0., -1., 0., 0., 0., 0., 1., 4., 5., 6.];
        assert_eq!(transform_column_major(p, [2., 3., 7.]), [1., 7., 13.]);
        let mut c = Cursor::new(Vec::new());
        let mut w = CacheWriter::create(&mut c, "raw", 10, 11).unwrap();
        w.write_frame(&frame(Status::Accepted, Some(p))).unwrap();
        w.finish().unwrap();
        let mut r = CacheReader::open(Cursor::new(c.into_inner())).unwrap();
        assert_eq!(r.next().unwrap().unwrap().pose_col_major, Some(p));
        assert!(r.next().unwrap().is_none())
    }
    #[test]
    fn absent_pose_stays_absent() {
        let mut c = Cursor::new(Vec::new());
        let mut w = CacheWriter::create(&mut c, "raw", 1, 2).unwrap();
        w.write_frame(&frame(Status::RegistrationRejected, None))
            .unwrap();
        w.finish().unwrap();
        let mut r = CacheReader::open(Cursor::new(c.into_inner())).unwrap();
        assert_eq!(r.next().unwrap().unwrap().pose_col_major, None);
        assert!(CacheWriter::create(Cursor::new(Vec::new()), "raw", 1, 2)
            .unwrap()
            .write_frame(&frame(Status::RegistrationRejected, Some([0.; 12])))
            .is_err())
    }
    #[test]
    fn record_association_and_point_normal_consistency() {
        let mut c = Cursor::new(Vec::new());
        let mut w = CacheWriter::create(&mut c, "raw", 1, 2).unwrap();
        w.write_frame(&frame(
            Status::Accepted,
            Some([1., 0., 0., 0., 1., 0., 0., 0., 1., 1., 2., 3.]),
        ))
        .unwrap();
        w.finish().unwrap();
        let mut r = CacheReader::open(Cursor::new(c.into_inner())).unwrap();
        let x = r.next().unwrap().unwrap();
        assert_eq!(
            (
                x.segment,
                x.ir1_seq,
                x.ir2_seq,
                x.points.len(),
                x.normals.len()
            ),
            (2, Some(7), Some(8), 1, 1)
        );
        assert!(r.next().unwrap().is_none())
    }
}
