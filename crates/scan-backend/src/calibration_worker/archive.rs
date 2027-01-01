//! Short, bounded transport history. Only accepted stereo pairs reach disk.
use super::{CalibrationBoard, CalibrationPoseCapture, CapturedPoseSummary, LaserBoardEvaluation};
use scan_io::raw_recording::{CaptureTiming, RawRecord, RawWriter, StreamKind};
use serde_json::{Value, json};
use std::collections::VecDeque;
use std::fs::{self, File};
use std::io;
use std::os::unix::fs::DirBuilderExt;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

mod acquisition;
mod burst;
pub(super) use acquisition::{Poller, supported};
use scan_cal::capture::{ACTIVE_CALIBRATION_RECORD_ID, decode_active_calibration};
use scan_cal::raptor_temperature::{CURRENT, UPDATE};

type Frame = Arc<(RawRecord, CaptureTiming)>;
pub(super) type Pair = [Frame; 2];

#[derive(Default)]
pub(super) struct Cache(Arc<Mutex<[VecDeque<Frame>; 2]>>);

impl Cache {
    pub fn sink(&self) -> scan_driver::RecordSink {
        let queues = Arc::clone(&self.0);
        let mut pending = None;
        Box::new(move |r| {
            // Orbbec emits each transport record and its timing in one locked batch.
            match StreamKind::from_u8(r.kind) {
                Some(kind @ (StreamKind::Ir1 | StreamKind::Ir2)) => {
                    pending = Some(RawRecord {
                        kind,
                        width: r.width,
                        height: r.height,
                        fourcc: r.fourcc,
                        sequence: r.sequence,
                        timestamp_us: r.timestamp_us,
                        payload: r.payload,
                    });
                }
                Some(StreamKind::CaptureTiming) => {
                    let Some(raw) = pending.take() else {
                        return Ok(());
                    };
                    let timing = CaptureTiming::decode(&r.payload)?;
                    if timing.stream == raw.kind
                        && timing.sequence == raw.sequence
                        && timing.transport_timestamp_us == raw.timestamp_us
                        && !raw.payload.is_empty()
                    {
                        let mut queues = queues.lock().unwrap();
                        let q = &mut queues[usize::from(raw.kind == StreamKind::Ir2)];
                        if q.len() == 12 {
                            q.pop_front();
                        }
                        q.push_back(Arc::new((raw, timing)));
                    }
                }
                _ => {}
            }
            Ok(())
        })
    }

    pub fn pair(&self, keys: [(u32, i64); 2]) -> Option<Pair> {
        let q = self.0.lock().unwrap();
        let get = |i: usize| {
            q[i].iter()
                .rev()
                .find(|f| {
                    f.0.sequence == keys[i].0
                        && (f.1.uvc_pts.is_some() || f.0.timestamp_us == keys[i].1)
                })
                .cloned()
        };
        let pair = [get(0)?, get(1)?];
        if pair[0].1.v4l2_pts.zip(pair[1].1.v4l2_pts).is_some_and(|(a, b)| a != b) {
            return None;
        }
        // Direct packets share the later receipt; RAW keeps individual timestamps.
        // Never match a direct frame by receipt proximity alone.
        let receipt = pair[0].0.timestamp_us.max(pair[1].0.timestamp_us);
        match (pair[0].1.uvc_pts, pair[1].1.uvc_pts) {
            (None, None) => Some(pair),
            (Some(l), Some(r)) if l == r && keys.iter().all(|k| k.1 == receipt) => Some(pair),
            _ => None,
        }
    }
}

pub(super) struct Archive {
    pub dir: PathBuf,
    slots: [Option<String>; 9],
    revision: usize,
    pending: Option<burst::Pending>,
}

impl Archive {
    pub fn start() -> io::Result<Self> {
        Self::create(&Self::root()?)
    }

    fn root() -> io::Result<PathBuf> {
        let base = std::env::var_os("XDG_DATA_HOME")
            .map(PathBuf::from)
            .filter(|p| p.is_absolute())
            .or_else(|| std::env::var_os("HOME").map(|p| PathBuf::from(p).join(".local/share")))
            .ok_or_else(|| io::Error::other("Missing data directory"))?;
        Ok(base.join("open3dscan/calibration-captures"))
    }

    pub(super) fn latest(scanner: &str, board: &str) -> io::Result<Self> {
        Self::latest_in(&Self::root()?, scanner, board)
    }

    fn latest_in(root: &Path, scanner: &str, board: &str) -> io::Result<Self> {
        let mut dirs: Vec<_> = fs::read_dir(root)?
            .filter_map(Result::ok)
            .filter(|e| {
                e.file_type().is_ok_and(|t| t.is_dir())
                    && e.file_name().to_string_lossy().starts_with("cbr1-")
            })
            .map(|e| e.path())
            .collect();
        dirs.sort();
        for dir in dirs.into_iter().rev() {
            if let Ok(a) = Self::open_complete(&dir)
                && (0..9).all(|slot| {
                    a.read_pose(slot).is_ok_and(|(meta, _, _)| {
                        meta["session"]["scanner"] == scanner
                            && meta["session"]["board"] == board
                            && meta["session"]["extra_direction"].is_null()
                    })
                })
            {
                return Ok(a);
            }
        }
        Err(io::Error::other(
            "Kein vollständiger RAW-Satz für diesen Scanner und diese Platte",
        ))
    }

    pub(super) fn open_complete(dir: &Path) -> io::Result<Self> {
        if dir.join("extra.json").try_exists()? {
            return Err(io::Error::other(
                "Zusatzaufnahme ist kein vollständiger RAW-Satz",
            ));
        }
        Self::open_slots(dir, None)
    }

    fn extra_manifest(&self, slot: usize) -> io::Result<Value> {
        if !matches!(slot, 0 | 4..=6)
            || self.slots[slot].is_none()
            || self.slots.iter().flatten().count() != 1
        {
            return Err(io::Error::other("Ungültige Zusatzposition"));
        }
        Ok(json!({"version":1,"position":slot+1,"file":self.slots[slot]}))
    }

    pub(super) fn mark_extra(&self, slot: usize) -> io::Result<()> {
        let manifest = self.extra_manifest(slot)?;
        self.publish("extra.json", |file| {
            serde_json::to_writer_pretty(file, &manifest)?;
            Ok(())
        })
    }

    pub(super) fn open_extra(dir: &Path, slot: usize) -> io::Result<Self> {
        let archive = Self::open_slots(dir, Some(slot))?;
        let manifest: Value = serde_json::from_reader(File::open(dir.join("extra.json"))?)?;
        if manifest != archive.extra_manifest(slot)? {
            return Err(io::Error::other(
                "Zusatzaufnahme stimmt nicht mit RAW-Auswahl überein",
            ));
        }
        Ok(archive)
    }

    fn open_slots(dir: &Path, extra: Option<usize>) -> io::Result<Self> {
        Self::open_manifest(dir, extra, false)
    }

    #[cfg(test)]
    pub(super) fn open_holdout(dir: &Path) -> io::Result<Self> {
        Self::open_manifest(dir, None, true)
    }

    #[cfg(test)]
    pub(super) fn recorded(&self, slot: usize) -> bool {
        self.slots[slot].is_some()
    }

    fn open_manifest(dir: &Path, extra: Option<usize>, partial: bool) -> io::Result<Self> {
        let data: Value = serde_json::from_reader(File::open(dir.join("current.json"))?)?;
        let slots: [Option<String>; 9] = serde_json::from_value(data["slots"].clone())?;
        if data["version"] != burst::version(&slots)
            || !slots.iter().any(Option::is_some)
            || !slots.iter().enumerate().all(|(i, f)| {
                if partial && f.is_none() {
                    return true;
                }
                if extra.is_some_and(|slot| slot != i) {
                    return f.is_none();
                }
                f.as_ref().is_some_and(|s| {
                    if burst::is_burst(s) {
                        s.starts_with(&format!("burst-{:02}-cbr1-", i + 1))
                            && s.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'-')
                    } else {
                        s.starts_with(&format!("pose-{:02}-", i + 1))
                            && s.ends_with(".raptor-raw")
                            && !s.contains(['/', '\\'])
                            && dir
                                .join(s)
                                .symlink_metadata()
                                .is_ok_and(|m| m.is_file() && m.len() <= 64 * 1024 * 1024)
                    }
                })
            })
        {
            return Err(io::Error::other("Unvollständiger RAW-Satz"));
        }
        // Old solves, cleared slots and abandoned writes reserve their revisions,
        // but only current.json can select frames.
        let revision = fs::read_dir(dir)?
            .filter_map(Result::ok)
            .filter_map(|entry| {
                let file = entry.file_name();
                let name = file.to_str()?;
                let stem = if let Some(s) = name.strip_suffix(".raptor-raw") {
                    if burst::is_burst(s) {
                        s.rsplit_once('-')?.0
                    } else {
                        s.strip_prefix("pose-")?
                    }
                } else {
                    name.strip_prefix("solve-")?.strip_suffix(".json")?
                };
                stem.rsplit('-').next()?.parse::<u32>().ok()
            })
            .max()
            .unwrap_or_default() as usize;
        let archive = Self {
            dir: dir.to_owned(),
            slots,
            revision,
            pending: None,
        };
        for (slot, name) in archive.slots.iter().enumerate() {
            if let Some(stem) = name.as_deref().filter(|s| burst::is_burst(s)) {
                archive.validate_burst(slot, stem)?;
            }
        }
        Ok(archive)
    }

    pub(super) fn read_pose(
        &self,
        slot: usize,
    ) -> io::Result<(Value, super::ScannerCalibration, [RawRecord; 2])> {
        self.read_member(slot, 0)
    }

    pub(super) fn read_member(
        &self,
        slot: usize,
        index: usize,
    ) -> io::Result<(Value, super::ScannerCalibration, [RawRecord; 2])> {
        if index >= self.frame_count(slot) {
            return Err(io::Error::other("Invalid CBR1 member"));
        }
        self.read_selected(slot, self.slots[slot].as_deref().unwrap(), index)
    }

    fn read_selected(
        &self,
        slot: usize,
        selection: &str,
        index: usize,
    ) -> io::Result<(Value, super::ScannerCalibration, [RawRecord; 2])> {
        use scan_io::raw_recording::{CaptureConfig, RawReader};
        let bad = || io::Error::other("Ungültige CBR1-Aufnahme");
        let path = self.dir.join(burst::member(selection, index));
        let stat = path.symlink_metadata()?;
        if !stat.is_file() || stat.len() > 64 * 1024 * 1024 {
            return Err(bad());
        }
        let mut reader = RawReader::open(io::BufReader::new(File::open(path)?))?;
        if !reader.checksummed() {
            return Err(bad());
        }
        let mut cal = None;
        let mut sample_record = None;
        let mut config_seen = false;
        let mut meta = Value::Null;
        let mut frames = [None, None];
        let mut timings = [None, None];
        let mut sealed = false;
        while let Some(r) = reader.next_record()? {
            match r.kind {
                StreamKind::CaptureConfig => {
                    let cfg = CaptureConfig::decode(&r.payload)?;
                    if config_seen
                        || cfg.mode != 0
                        || !cfg.marker_tracking
                        || cfg.expected_streams != Some(3)
                    {
                        return Err(bad());
                    }
                    config_seen = true;
                    meta = serde_json::from_slice(&cfg.context)?
                }
                StreamKind::CalibBlob
                    if r.sequence == scan_cal::capture::ACTIVE_CALIBRATION_RECORD_ID =>
                {
                    if cal.is_some() {
                        return Err(bad());
                    }
                    cal = Some(
                        scan_cal::capture::decode_active_calibration(&r.payload)
                            .map_err(io::Error::other)?,
                    );
                }
                StreamKind::CalibBlob if r.sequence == CURRENT => {
                    if sample_record.replace(r).is_some() {
                        return Err(bad());
                    }
                }
                StreamKind::CalibBlob if r.sequence == UPDATE => return Err(bad()),
                StreamKind::Ir1 | StreamKind::Ir2 => {
                    let idx = usize::from(r.kind == StreamKind::Ir2);
                    if frames[idx].replace(r).is_some() {
                        return Err(bad());
                    }
                }
                StreamKind::CaptureTiming => {
                    let timing = CaptureTiming::decode(&r.payload)?;
                    let idx = usize::from(timing.stream == StreamKind::Ir2);
                    if timing.to_record() != r || timings[idx].replace(timing).is_some() {
                        return Err(bad());
                    }
                }
                StreamKind::RecordingEnd => sealed = true,
                _ => {}
            }
        }
        let [Some(a), Some(b)] = frames else {
            return Err(bad());
        };
        if burst::is_burst(selection) {
            if meta["schema"] != "CBR1-POSE-2"
                || meta["burst"] != burst::tag(selection, index)
                || meta["solver_stride"] != 1
                || a.payload.is_empty()
                || b.payload.is_empty()
            {
                return Err(bad());
            }
        } else if meta.get("burst").is_some() {
            return Err(bad());
        }
        if !sealed
            || meta["slot"] != slot + 1
            || (a.width, a.height) != (1920, 1200)
            || (b.width, b.height) != (a.width, a.height)
            || a.timestamp_us.abs_diff(b.timestamp_us) > 15_000
        {
            return Err(bad());
        }
        if meta["laser_geometry"] == PROFILE {
            let pts = |r: &RawRecord, timing: Option<CaptureTiming>| {
                timing
                    .filter(|t| {
                        t.stream == r.kind
                            && t.sequence == r.sequence
                            && t.transport_timestamp_us == r.timestamp_us
                    })
                    .and_then(|t| t.uvc_pts)
                    .ok_or_else(bad)
            };
            let [left, right] = timings;
            if pts(&a, left)? != pts(&b, right)? {
                return Err(bad());
            }
        }
        let cal = cal.ok_or_else(bad)?;
        match meta["schema"].as_str() {
            Some("CBR1-POSE-1")
                if sample_record.is_none()
                    && meta.get("acquisition").is_none()
                    && meta.get("driver_precision").is_none() =>
            {
                ()
            }
            Some("CBR1-POSE-2") => {
                let desc = &meta["acquisition"];
                let sample = match sample_record {
                    Some(r) => Some(acquisition::Sample {
                        requested: desc["temperature"]["requested_us"]
                            .as_i64()
                            .ok_or_else(bad)?,
                        observed: r.timestamp_us,
                        raw: r.payload,
                    }),
                    None => None,
                };
                let [Some(l), Some(r)] = timings else {
                    return Err(bad());
                };
                if *desc != acquisition::describe(&meta, &cal, [&a, &b], [l, r], sample.as_ref())? {
                    return Err(bad());
                }
            }
            _ => return Err(bad()),
        }
        Ok((meta, cal, [a, b]))
    }

    pub(super) fn copy_except(&self, dest: &mut Self, skip: usize) -> io::Result<()> {
        if skip >= 9
            || dest.pending.is_some()
            || dest.slots.iter().any(Option::is_some)
            || dest.dir == self.dir
        {
            return Err(io::Error::other("Ungültige Position"));
        }
        let mut slots = self.slots.clone();
        slots[skip] = None;
        for (slot, selection) in slots.iter().enumerate() {
            let Some(name) = selection else { continue };
            for index in 0..self.frame_count(slot) {
                let file_name = burst::member(name, index);
                let source = self.dir.join(&file_name);
                let stat = source.symlink_metadata()?;
                if !stat.is_file() || stat.len() > 64 * 1024 * 1024 {
                    return Err(io::Error::other("Invalid CBR1 file"));
                }
                dest.publish(&file_name, |mut file| {
                    io::copy(&mut File::open(source)?, &mut file).map(|_| ())
                })?;
            }
            // Validate the actual destination before promoting any copied slot.
            if burst::is_burst(name) {
                dest.validate_burst(slot, name)?;
            } else {
                dest.read_selected(slot, name, 0)?;
            }
            let revision = name
                .trim_end_matches(".raptor-raw")
                .rsplit('-')
                .next()
                .and_then(|v| v.parse::<u32>().ok())
                .ok_or_else(|| io::Error::other("Invalid pose revision"))?;
            dest.revision = dest.revision.max(revision as usize);
        }
        dest.update(slots)
    }

    pub(super) fn create(root: &Path) -> io::Result<Self> {
        let stamp = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_err(io::Error::other)?
            .as_nanos();
        Self::create_at(root, stamp)
    }

    fn create_at(root: &Path, stamp: u128) -> io::Result<Self> {
        fs::create_dir_all(root)?;
        let base = format!("cbr1-{stamp}-{}", std::process::id());
        let mut dir = root.join(&base);
        // Clock resolution can be coarser than a nanosecond. Reserve exclusively;
        // fixed-width suffixes preserve latest() ordering for equal timestamps.
        for attempt in 1..=1024 {
            match fs::DirBuilder::new().mode(0o700).create(&dir) {
                Ok(()) => break,
                Err(e) if e.kind() == io::ErrorKind::AlreadyExists && attempt < 1024 => {
                    dir = root.join(format!("{base}-{attempt:04}"));
                }
                Err(e) => return Err(e),
            }
        }
        Ok(Self {
            dir,
            slots: Default::default(),
            revision: 0,
            pending: None,
        })
    }

    fn publish(&self, name: &str, write: impl FnOnce(&File) -> io::Result<()>) -> io::Result<()> {
        let tmp = self.dir.join(format!(".{name}.part"));
        let file = File::create_new(&tmp)?;
        let result = (|| {
            write(&file)?;
            file.sync_all()?;
            let target = self.dir.join(name);
            if matches!(name, "current.json" | "extra.json") {
                // Persist the selected directory entries before the atomic switch.
                let directory = File::open(&self.dir)?;
                directory.sync_all()?;
                fs::rename(&tmp, target)?;
                // Publication has committed. A post-rename sync failure must not
                // cause cancellation to unlink the newly selected members.
                let _ = directory.sync_all();
                Ok(())
            } else {
                // Immutable captures and solve snapshots must never clobber an old revision.
                fs::hard_link(&tmp, target)?;
                let _ = fs::remove_file(&tmp);
                Ok(())
            }
        })();
        if result.is_err() {
            let _ = fs::remove_file(tmp);
        }
        result
    }

    fn update(&mut self, slots: [Option<String>; 9]) -> io::Result<()> {
        self.publish("current.json", |f| {
            serde_json::to_writer_pretty(
                f,
                &json!({"version":burst::version(&slots),"slots":slots}),
            )?;
            Ok(())
        })?;
        self.slots = slots;
        Ok(())
    }

    pub fn clear(&mut self, slot: Option<usize>) -> io::Result<()> {
        self.cancel_burst();
        let mut next = self.slots.clone();
        if let Some(i) = slot {
            next[i] = None;
        } else {
            next.fill(None);
        }
        self.update(next)
    }

    // Keep the solver inputs identifiable after later retakes or resets.
    pub fn record_solve(&mut self, refine_stereo: bool) -> io::Result<()> {
        self.revision += 1;
        self.publish(&format!("solve-{:04}.json", self.revision), |f| {
            serde_json::to_writer_pretty(
                f,
                &json!({"version":burst::version(&self.slots),"slots":self.slots,
                "refine_stereo_extrinsics":refine_stereo}),
            )?;
            Ok(())
        })
    }

    #[cfg(test)]
    fn commit(
        &mut self,
        slot: usize,
        pair: &Pair,
        blobs: &[(u32, Vec<u8>)],
        meta: &Value,
    ) -> io::Result<()> {
        self.commit_pose(slot, pair, blobs, meta, None)
    }

    fn commit_pose(
        &mut self,
        slot: usize,
        pair: &Pair,
        blobs: &[(u32, Vec<u8>)],
        meta: &Value,
        sample: Option<&acquisition::Sample>,
    ) -> io::Result<()> {
        self.revision += 1;
        let name = format!("pose-{:02}-{:04}.raptor-raw", slot + 1, self.revision);
        self.write_pair(&name, pair, blobs, meta, sample)?;
        let mut next = self.slots.clone();
        next[slot] = Some(name);
        self.update(next)
    }

    fn write_pair(
        &self,
        name: &str,
        pair: &Pair,
        blobs: &[(u32, Vec<u8>)],
        meta: &Value,
        sample: Option<&acquisition::Sample>,
    ) -> io::Result<()> {
        self.publish(name, |file| {
            let mut writer = RawWriter::create(io::BufWriter::new(file))?;
            let record = |kind, sequence, payload| RawRecord {
                kind,
                sequence,
                payload,
                width: 0,
                height: 0,
                fourcc: 0,
                timestamp_us: pair[0].0.timestamp_us.min(pair[1].0.timestamp_us),
            };
            let mut config = b"\x01\x00\x01RC-CAPTURE-1\n\x03".to_vec();
            serde_json::to_writer(&mut config, meta)?;
            writer.write_record(&record(StreamKind::CaptureConfig, 0, config))?;
            if let Some(s) = sample {
                let mut raw = record(StreamKind::CalibBlob, CURRENT, s.raw.clone());
                raw.timestamp_us = s.observed;
                writer.write_record(&raw)?;
            }
            for (id, blob) in blobs {
                writer.write_record(&record(StreamKind::CalibBlob, *id, blob.clone()))?;
            }
            for frame in pair {
                writer.write_record(&frame.0)?;
                writer.write_record(&frame.1.to_record())?;
            }
            writer.write_end_record(scan_driver::monotonic_us())?;
            writer.flush()
        })
    }

    pub fn save(
        &mut self,
        frame: &Input,
        blobs: &[(u32, Vec<u8>)],
        context: &Value,
        (pose, quality): (&CalibrationPoseCapture, &Value),
        summary: &CapturedPoseSummary,
        laser: &LaserBoardEvaluation,
    ) -> Result<(), String> {
        self.cancel_burst();
        let (pair, meta) =
            Self::prepare(frame, blobs, context, (pose, quality), summary, laser, None)?;
        self.commit_pose(
            summary.slot_index,
            pair,
            blobs,
            &meta,
            frame.sample.as_ref(),
        )
        .map_err(|e| format!("CBR1 RAW: {e}"))
    }

    fn prepare<'a>(
        frame: &'a Input,
        blobs: &[(u32, Vec<u8>)],
        context: &Value,
        (pose, quality): (&CalibrationPoseCapture, &Value),
        summary: &CapturedPoseSummary,
        laser: &LaserBoardEvaluation,
        burst: Option<Value>,
    ) -> Result<(&'a Pair, Value), String> {
        let slot = summary.slot_index;
        if slot >= 9 {
            return Err("Invalid CBR1 slot".into());
        }
        let pair = frame
            .raw
            .as_ref()
            .ok_or("CBR1 RAW: original stereo pair unavailable; retry pose")?;
        // A pose must replay independently of entropy held by the live decoder.
        if pair[1].1.uvc_pts.is_none()
            && pair[1].0.fourcc == u32::from_le_bytes(*b"MJPG")
            && (frame.width, frame.height) == (1920, 1200)
            && decode_profile_ir2(&pair[1].0)? != frame.g2
        {
            return Err("CBR1: IR2 needs another frame for replay; restart capture".into());
        }
        let dots: Vec<_> = pose
            .dots
            .iter()
            .map(|d| json!([d.dot_index, d.board_mm, d.ir1_cal_uv, d.ir2_cal_uv]))
            .collect();
        let samples: Vec<_> = laser
            .samples
            .iter()
            .map(|s| {
                json!([
                    s.plane_index,
                    s.ir1_cal_uv,
                    s.ir2_cal_uv,
                    s.ir1_ray,
                    s.glass_point_ir1_mm,
                    s.board_xy_mm,
                    s.plane_signed_error_mm,
                    s.depth_signed_error_mm
                ])
            })
            .collect();
        let mut meta = json!({"schema":"CBR1-POSE-2","session":context,"slot":slot+1,"label":pose.label,
            "requested_exposure_us":frame.exposure_us,"distance_mm":summary.distance_mm,"tilt_deg":summary.tilt_deg,
            "factory_cmm_rms_mm":summary.factory_cmm_rms_mm,"dots":dots,"dot_quality":quality,"samples":samples,
            "solver_stride":1});
        if let Some(tag) = burst {
            meta["burst"] = tag;
        }
        meta["driver_precision"] = json!(frame.precision.map(|p| p.raw_tag()));
        if frame.direct_pair()?.is_some() {
            meta["laser_geometry"] = PROFILE.into();
        }
        let mut active = blobs
            .iter()
            .filter(|(id, _)| *id == ACTIVE_CALIBRATION_RECORD_ID);
        let cal = decode_active_calibration(&active.next().ok_or("Missing ACTCAL01")?.1)?;
        if active.next().is_some() || blobs.iter().any(|(id, _)| matches!(*id, CURRENT | UPDATE)) {
            return Err("CBR1: conflicting calibration records".into());
        }
        meta["acquisition"] = acquisition::describe(
            &meta,
            &cal,
            [&pair[0].0, &pair[1].0],
            [pair[0].1, pair[1].1],
            frame.sample.as_ref(),
        )
        .map_err(|e| e.to_string())?;
        Ok((pair, meta))
    }
}

/// Diagnostic observations in calibration order, including unmatched detections.
pub(super) fn dot_quality(
    eyes: [&[scan_cal::cbr1::IndexedCbr1Dot]; 2],
    stereo: &[scan_cal::cbr1::StereoIndexedCbr1Dot],
    swap: bool,
) -> Value {
    let cameras = eyes.map(|dots| {
        dots.iter()
            .map(|d| {
                json!({
                    "id":d.dot_index, "area_px":d.area_px, "peak_dn":d.peak_intensity,
                    "saturated_fraction":d.saturated_fraction, "cal_uv":d.cal_uv
                })
            })
            .collect::<Vec<_>>()
    });
    let matches: Vec<_> = stereo
        .iter()
        .map(|d| {
            json!({
                "id":d.dot_index, "ray_skew_mm":d.ray_skew_mm, "reprojection_px":d.stereo_reproj_px
            })
        })
        .collect();
    json!({"version":1, "transport_stream_for_cal_camera":if swap {[2,1]} else {[1,2]},
        "saturation_threshold_dn":252, "cameras":cameras, "stereo":matches})
}

pub(super) fn context(
    board: &CalibrationBoard,
    scanner: &str,
    driver: &str,
    cfg: &scan_driver::SessionConfig,
) -> Value {
    json!({"scanner":scanner,"driver":driver,"board":board.serial,"points_mm":board.points_mm,
        "reference_values":board.reference_values,"requested_gain":cfg.gain,"requested_laser_power":cfg.laser_power})
}

pub(super) const PROFILE: &str = "profile-v3";

impl Input {
    fn direct_pair(&self) -> Result<Option<&Pair>, String> {
        if self.precision != Some(scan_driver::traits::PrecisionGeometry::ProfileV3) {
            return Ok(None);
        }
        let pair = self
            .raw
            .as_ref()
            .ok_or("CBR1 RAW: original stereo pair unavailable; retry pose")?;
        match (pair[0].1.uvc_pts, pair[1].1.uvc_pts) {
            (Some(l), Some(r)) if l == r => Ok(Some(pair)),
            _ => Err("CBR1: mismatched direct stereo timing".into()),
        }
    }

    pub(super) fn profile_bits(&self) -> Result<Option<Vec<u8>>, String> {
        let Some(pair) = self.direct_pair()? else {
            return Ok(None);
        };
        let (gray, low) = decode_profile(&pair[0].0)?;
        if (self.width, self.height) != (1920, 1200) || gray != self.g1 {
            return Err("CBR1: direct IR1 does not match preview".into());
        }
        // The direct JPEG decoder can carry entropy across frames. A single-pose
        // archive cannot reproduce such an image from the current payload alone.
        if decode_profile_ir2(&pair[1].0)? != self.g2 {
            return Err("CBR1: IR2 needs another frame for replay; retry pose".into());
        }
        Ok(Some(low))
    }
}

pub(super) fn decode_profile_ir2(raw: &RawRecord) -> Result<Vec<u8>, String> {
    if raw.kind != StreamKind::Ir2
        || (raw.width, raw.height) != (1920, 1200)
        || raw.fourcc != u32::from_le_bytes(*b"MJPG")
        || !raw.payload.starts_with(&[0xff, 0xd8, 0xff])
    {
        return Err("CBR1: expected direct IR2 JPEG".into());
    }
    scan_driver::rle::decode_mjpg_gray(&raw.payload, 1920, 1200)
}

pub(super) fn decode_profile(raw: &RawRecord) -> Result<(Vec<u8>, Vec<u8>), String> {
    if raw.kind != StreamKind::Ir1
        || (raw.width, raw.height) != (1920, 1200)
        || raw.fourcc != u32::from_le_bytes(*b"MJPG")
        || raw.payload.starts_with(&[0xff, 0xd8, 0xff])
    {
        return Err("CBR1: expected direct IR1 RLE".into());
    }
    scan_driver::rle::extract_gray8_with_low2_from_rle(&raw.payload, 1920, 1200)
}

pub(super) struct Input {
    pub width: u32,
    pub height: u32,
    pub g1: Vec<u8>,
    pub g2: Vec<u8>,
    pub raw: Option<Pair>,
    pub sample: Option<acquisition::Sample>,
    pub precision: Option<scan_driver::traits::PrecisionGeometry>,
    pub exposure_us: u32,
}

#[cfg(test)]
mod tests;
