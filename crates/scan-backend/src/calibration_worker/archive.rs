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
                .find(|f| (f.0.sequence, f.0.timestamp_us) == keys[i])
                .cloned()
        };
        Some([get(0)?, get(1)?])
    }
}

pub(super) struct Archive {
    pub dir: PathBuf,
    slots: [Option<String>; 9],
    revision: usize,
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
        let mut dirs: Vec<_> = fs::read_dir(Self::root()?)?
            .filter_map(Result::ok)
            .filter(|e| {
                e.file_type().is_ok_and(|t| t.is_dir())
                    && e.file_name().to_string_lossy().starts_with("cbr1-")
            })
            .map(|e| e.path())
            .collect();
        dirs.sort();
        for dir in dirs.into_iter().rev() {
            if let Ok(a) = Self::open_complete(&dir) {
                let (meta, _, _) = a.read_pose(0)?;
                if meta["session"]["scanner"] == scanner && meta["session"]["board"] == board {
                    return Ok(a);
                }
            }
        }
        Err(io::Error::other(
            "Kein vollständiger RAW-Satz für diesen Scanner und diese Platte",
        ))
    }

    pub(super) fn open_complete(dir: &Path) -> io::Result<Self> {
        let data: Value = serde_json::from_reader(File::open(dir.join("current.json"))?)?;
        let slots: [Option<String>; 9] = serde_json::from_value(data["slots"].clone())?;
        if data["version"] != 1
            || !slots.iter().enumerate().all(|(i, f)| {
                f.as_ref().is_some_and(|s| {
                    s.starts_with(&format!("pose-{:02}-", i + 1))
                        && s.ends_with(".raptor-raw")
                        && !s.contains(['/', '\\'])
                        && dir
                            .join(s)
                            .symlink_metadata()
                            .is_ok_and(|m| m.is_file() && m.len() <= 64 * 1024 * 1024)
                })
            })
        {
            return Err(io::Error::other("Unvollständiger RAW-Satz"));
        }
        Ok(Self {
            dir: dir.to_owned(),
            slots,
            revision: 0,
        })
    }

    pub(super) fn read_pose(
        &self,
        slot: usize,
    ) -> io::Result<(Value, super::ScannerCalibration, [RawRecord; 2])> {
        use scan_io::raw_recording::{CaptureConfig, RawReader};
        let bad = || io::Error::other("Ungültige CBR1-Aufnahme");
        let name = self.slots[slot].as_ref().ok_or_else(bad)?;
        let mut reader = RawReader::open(io::BufReader::new(File::open(self.dir.join(name))?))?;
        if !reader.checksummed() {
            return Err(bad());
        }
        let mut cal = None;
        let mut meta = Value::Null;
        let mut frames = [None, None];
        let mut sealed = false;
        while let Some(r) = reader.next_record()? {
            match r.kind {
                StreamKind::CaptureConfig => {
                    meta = serde_json::from_slice(&CaptureConfig::decode(&r.payload)?.context)?
                }
                StreamKind::CalibBlob
                    if r.sequence == scan_cal::capture::ACTIVE_CALIBRATION_RECORD_ID =>
                {
                    cal = Some(
                        scan_cal::capture::decode_active_calibration(&r.payload)
                            .map_err(io::Error::other)?,
                    );
                }
                StreamKind::Ir1 | StreamKind::Ir2 => {
                    let idx = usize::from(r.kind == StreamKind::Ir2);
                    if frames[idx].replace(r).is_some() {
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
        if !sealed
            || meta["schema"] != "CBR1-POSE-1"
            || meta["slot"] != slot + 1
            || (a.width, a.height) != (1920, 1200)
            || (b.width, b.height) != (a.width, a.height)
            || a.timestamp_us.abs_diff(b.timestamp_us) > 15_000
        {
            return Err(bad());
        }
        Ok((meta, cal.ok_or_else(bad)?, [a, b]))
    }

    pub(super) fn copy_except(&self, dest: &mut Self, skip: usize) -> io::Result<()> {
        if skip >= 9 {
            return Err(io::Error::other("Ungültige Position"));
        }
        let mut slots = self.slots.clone();
        slots[skip] = None;
        for name in slots.iter().flatten() {
            dest.publish(name, |mut file| {
                io::copy(&mut File::open(self.dir.join(name))?, &mut file).map(|_| ())
            })?;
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
        fs::create_dir_all(root)?;
        let dir = root.join(format!("cbr1-{stamp}-{}", std::process::id()));
        fs::DirBuilder::new().mode(0o700).create(&dir)?;
        Ok(Self {
            dir,
            slots: Default::default(),
            revision: 0,
        })
    }

    fn publish(&self, name: &str, write: impl FnOnce(&File) -> io::Result<()>) -> io::Result<()> {
        let tmp = self.dir.join(format!(".{name}.part"));
        let file = File::create_new(&tmp)?;
        let result = (|| {
            write(&file)?;
            file.sync_all()?;
            fs::rename(&tmp, self.dir.join(name))
        })();
        if result.is_err() {
            let _ = fs::remove_file(tmp);
        }
        result
    }

    fn update(&mut self, slots: [Option<String>; 9]) -> io::Result<()> {
        self.publish("current.json", |f| {
            serde_json::to_writer_pretty(f, &json!({"version":1,"slots":slots}))?;
            Ok(())
        })?;
        self.slots = slots;
        Ok(())
    }

    pub fn clear(&mut self, slot: Option<usize>) -> io::Result<()> {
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
                &json!({"version":1,"slots":self.slots,
                "refine_stereo_extrinsics":refine_stereo}),
            )?;
            Ok(())
        })
    }

    fn commit(
        &mut self,
        slot: usize,
        pair: &Pair,
        blobs: &[(u32, Vec<u8>)],
        meta: &Value,
    ) -> io::Result<()> {
        self.revision += 1;
        let name = format!("pose-{:02}-{:04}.raptor-raw", slot + 1, self.revision);
        self.publish(&name, |file| {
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
            for (id, blob) in blobs {
                writer.write_record(&record(StreamKind::CalibBlob, *id, blob.clone()))?;
            }
            for frame in pair {
                writer.write_record(&frame.0)?;
                writer.write_record(&frame.1.to_record())?;
            }
            writer.write_end_record(scan_driver::monotonic_us())
        })?;
        let mut next = self.slots.clone();
        next[slot] = Some(name);
        self.update(next)
    }

    pub fn save(
        &mut self,
        frame: &Input,
        blobs: &[(u32, Vec<u8>)],
        context: &Value,
        pose: &CalibrationPoseCapture,
        summary: &CapturedPoseSummary,
        laser: &LaserBoardEvaluation,
    ) -> Result<(), String> {
        let slot = summary.slot_index;
        let pair = frame
            .raw
            .as_ref()
            .ok_or("CBR1 RAW: original stereo pair unavailable; retry pose")?;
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
        let meta = json!({"schema":"CBR1-POSE-1","session":context,"slot":slot+1,"label":pose.label,
            "requested_exposure_us":frame.exposure_us,"distance_mm":summary.distance_mm,"tilt_deg":summary.tilt_deg,
            "factory_cmm_rms_mm":summary.factory_cmm_rms_mm,"dots":dots,"samples":samples,
            "solver_stride":(laser.samples.len()/1200).max(1)});
        self.commit(slot, pair, blobs, &meta)
            .map_err(|e| format!("CBR1 RAW: {e}"))
    }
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

pub(super) struct Input {
    pub width: u32,
    pub height: u32,
    pub g1: Vec<u8>,
    pub g2: Vec<u8>,
    pub raw: Option<Pair>,
    pub exposure_us: u32,
}

#[cfg(test)]
mod tests;
