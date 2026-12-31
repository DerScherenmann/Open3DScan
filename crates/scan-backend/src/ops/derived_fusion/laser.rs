//! Opt-in, source-checked replay of full seven-line captures. No live policy changes.
use super::{check_reference, raw_reference_for};
mod branch;
pub use branch::*;
use scan_cal::capture::{ACTIVE_CALIBRATION_RECORD_ID, decode_active_calibration};
use scan_io::{
    derived::{DerivedReader, DerivedRecord, LaserSample, RawReference, Registration},
    raw_recording::{CaptureConfig, RawReader, StreamKind},
};
use scan_slam::{FusionWeighting, TsdfVolume};
use sha2::{Digest, Sha256};
use std::{
    collections::HashSet,
    fs::File,
    io::{self, BufReader, Read, Seek},
    path::Path,
};

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Source {
    pub raw_sha256: [u8; 32],
    pub raw: RawReference,
    pub derived_sha256: [u8; 32],
    pub calibration_sha256: [u8; 32],
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct ObservationId {
    pub derived_sha256: [u8; 32],
    pub ir1_seq: u32,
    pub timestamp_us: i64,
    pub point_index: u32,
}
/// Camera coordinates in mm, before pose; ray points from surface toward optical centre.
#[derive(Debug)]
pub struct Observation {
    pub id: ObservationId,
    pub ir2_seq: u32,
    pub ir2_timestamp_us: i64,
    pub stripe: LaserSample,
    pub position_mm: [f64; 3],
    pub view: [f64; 3],
    pub pose: [f32; 12],
    pub registration: Registration,
}
/// Externally validated normal-direction uncertainty including registration.
/// The normal is camera-local and oriented toward the visible side.
#[derive(Clone, Copy, Debug)]
pub struct Measurement {
    pub id: ObservationId,
    pub normal: [f64; 3],
    pub sigma_mm: f32,
    pub support_group: u64,
}

/// Trust boundary: caller supplies the validation record and deterministic lookup.
/// Return None outside its validated domain. No confidence-to-mm conversion here.
#[derive(Clone)]
pub struct CalibrationModel<'a> {
    pub source: Source,
    pub validation_id: &'a str,
    pub evaluate: &'a dyn Fn(&Observation) -> Option<Measurement>,
}
pub enum LaserMode<'a> {
    /// Explicit projective reference without surface normals or uncertainty.
    UniformRay,
    /// Same normal, selection and support policy as Robust, but unit contributions.
    UniformSurface(&'a CalibrationModel<'a>),
    Robust(&'a CalibrationModel<'a>, FusionWeighting),
}
/// Indexed slices for a single submitted frame, before any voxel-specific
/// robust rejection. World-space directions do not include translation.
pub struct EvidenceFrame<'a> {
    pub source: &'a Source,
    pub frame: &'a scan_io::derived::FrameDerived,
    pub laser: &'a scan_io::derived::LaserEvidence,
    pub group: Option<u64>,
    pub world_mm: &'a [[f64; 3]],
    pub views: &'a [[f64; 3]],
    pub surface_normals: Option<&'a [[f64; 3]]>,
    pub sigmas_mm: Option<&'a [f32]>,
    pub weighting: FusionWeighting,
    pub validation_id: Option<&'a str>,
}
pub struct LaserResult {
    /// Populated only for the paired surface comparisons (not legacy ray replay).
    pub splats: scan_slam::tsdf::SplatReport,
    pub volume: TsdfVolume,
    pub source: Source,
    pub frames: usize,
    pub untracked: usize,
    pub points: usize,
    pub correlated: usize,
    pub validation_id: Option<String>,
    pub weighting: FusionWeighting,
}
struct Hashed<R>(R, Sha256);
impl<R: Read> Read for Hashed<R> {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let n = self.0.read(buf)?;
        self.1.update(&buf[..n]);
        Ok(n)
    }
}
fn err(e: io::Error) -> String {
    e.to_string()
}

type FrameKey = (u32, i64);
pub struct LaserReplay {
    source: Source,
    derived: File,
    ir1: HashSet<FrameKey>,
    ir2: HashSet<FrameKey>,
    cal: scan_cal::ScannerCalibration,
    thermal: scan_cal::raptor_temperature::History,
}
impl LaserReplay {
    pub fn source(&self) -> &Source {
        &self.source
    }
    /// Validate sealed RAW, unique active calibration and capture mode. No image decoding.
    pub fn open(raw: &Path, derived: &Path) -> Result<Self, String> {
        let reference = raw_reference_for(raw)?;
        let mut raw_hash = Sha256::new();
        io::copy(&mut File::open(raw).map_err(err)?, &mut raw_hash).map_err(err)?;
        let mut reader =
            RawReader::open(BufReader::new(File::open(raw).map_err(err)?)).map_err(err)?;
        if !reader.integrity_protected() {
            return Err("laser replay requires checksummed RAW".into());
        }
        let (mut ir1, mut ir2) = (HashSet::new(), HashSet::new());
        let mut active = None;
        let mut thermal = scan_cal::raptor_temperature::History::default();
        let mut initial_sample = None;
        let mut sealed = false;
        let mut configured = false;
        while let Some(r) = reader.next_record().map_err(err)? {
            match r.kind {
                StreamKind::CalibBlob if r.sequence == scan_cal::raptor_temperature::CURRENT => {
                    initial_sample = Some(r.payload);
                }
                StreamKind::CalibBlob if r.sequence == scan_cal::raptor_temperature::UPDATE => {
                    thermal.push(r.timestamp_us, &r.payload)?;
                }
                StreamKind::CalibBlob if r.sequence == ACTIVE_CALIBRATION_RECORD_ID => {
                    if let Some(sample) = initial_sample.take() {
                        thermal.start(&sample, decode_active_calibration(&r.payload)?)?;
                    }
                    if active.replace(r.payload).is_some() {
                        return Err("ambiguous active calibration".into());
                    }
                }
                StreamKind::CaptureConfig => {
                    if CaptureConfig::decode(&r.payload).map_err(err)?.mode != 0 {
                        return Err("not exclusively seven-line capture".into());
                    }
                    configured = true;
                }
                StreamKind::Ir1 | StreamKind::Ir2 => {
                    let set = if r.kind == StreamKind::Ir1 {
                        &mut ir1
                    } else {
                        &mut ir2
                    };
                    if !set.insert((r.sequence, r.timestamp_us)) {
                        return Err("duplicate RAW frame identity".into());
                    }
                }
                StreamKind::RecordingEnd => sealed = true,
                _ => {}
            }
        }
        if !sealed || !configured {
            return Err("missing seven-line config or RAW seal".into());
        }
        let active = active.ok_or("missing active calibration")?;
        let cal = decode_active_calibration(&active)?;
        if cal.laser_planes.len() != 7 {
            return Err("expected seven calibrated planes".into());
        }
        let mut derived = File::open(derived).map_err(err)?;
        let mut hash = Sha256::new();
        io::copy(&mut derived, &mut hash).map_err(err)?;
        let source = Source {
            raw_sha256: raw_hash.finalize().into(),
            raw: reference,
            derived_sha256: hash.finalize().into(),
            calibration_sha256: Sha256::digest(active).into(),
        };
        Ok(Self {
            source,
            derived,
            ir1,
            ir2,
            cal,
            thermal,
        })
    }
    pub fn fuse(&mut self, voxel_mm: f32, mode: LaserMode) -> Result<LaserResult, String> {
        self.fuse_with_evidence(voxel_mm, mode, |_| Ok(()))
    }

    /// Stream the same evidence to downstream consumers. Stage results until
    /// success: a subsequent record or the final file digest may still fail.
    pub fn fuse_with_evidence(
        &mut self,
        voxel_mm: f32,
        mode: LaserMode,
        mut visit: impl FnMut(EvidenceFrame<'_>) -> Result<(), String>,
    ) -> Result<LaserResult, String> {
        if scan_api::resolution::normalize_voxel_mm(voxel_mm).effective_mm != voxel_mm {
            return Err("invalid voxel size".into());
        }
        self.derived.rewind().map_err(err)?;
        let mut hashed = Hashed(BufReader::new(&mut self.derived), Sha256::new());
        let mut reader = DerivedReader::open(&mut hashed).map_err(err)?;
        check_reference(&reader.reference, &self.source.raw)?;
        let (model, weighting) = match mode {
            LaserMode::UniformRay => (None, FusionWeighting::UNIFORM),
            LaserMode::UniformSurface(m) => (Some(m), FusionWeighting::UNIFORM),
            LaserMode::Robust(m, w) => {
                if w.mode == scan_slam::WeightingMode::Uniform {
                    return Err("robust replay requires Huber or Tukey".into());
                }
                (Some(m), w)
            }
        };
        if model.is_some_and(|m| m.source != self.source || m.validation_id.trim().is_empty()) {
            return Err("missing validation ID or model/source mismatch".into());
        }
        let mut groups = HashSet::new();
        let mut result = LaserResult {
            splats: Default::default(),
            source: self.source.clone(),
            volume: TsdfVolume::new(voxel_mm),
            frames: 0,
            untracked: 0,
            points: 0,
            correlated: 0,
            validation_id: model.map(|m| m.validation_id.into()),
            weighting,
        };
        let mut last = None;
        let (mut left, mut right) = (HashSet::new(), HashSet::new());
        while let Some((DerivedRecord::Frame(f), laser)) = reader.next_observed().map_err(err)? {
            let l = laser.ok_or("missing seven-line provenance (legacy or other mode)")?;
            let expected = self.thermal.at(f.timestamp_us).map_or(self.source.calibration_sha256, |cal| {
                Sha256::digest(scan_cal::capture::encode_active_calibration(cal)).into()
            });
            if l.calibration_sha256 != expected {
                return Err("active calibration mismatch".into());
            }
            if !self.ir1.contains(&(f.frame_seq, f.timestamp_us))
                || !self.ir2.contains(&(l.ir2_seq, l.ir2_timestamp_us))
            {
                return Err("stereo pair missing from RAW".into());
            }
            if !left.insert(f.frame_seq)
                || !right.insert(l.ir2_seq)
                || last.is_some_and(|(a, b)| f.timestamp_us <= a || l.ir2_timestamp_us <= b)
            {
                return Err("duplicate or unordered stereo frame".into());
            }
            last = Some((f.timestamp_us, l.ir2_timestamp_us));
            if l.registration == Registration::Unavailable {
                result.untracked += 1;
                continue;
            }
            if !rigid(&f.pose) || f.points.is_empty() {
                return Err(format!(
                    "invalid tracked pose or empty frame {}",
                    f.frame_seq
                ));
            }
            let mut points = Vec::with_capacity(f.points.len());
            let mut views = Vec::with_capacity(f.points.len());
            let mut normals = Vec::new();
            let mut sigmas = Vec::new();
            let mut group = None;
            for (i, (&p, &stripe)) in f.points.iter().zip(&l.samples).enumerate() {
                let plane = self
                    .cal
                    .laser_planes
                    .iter()
                    .find(|plane| plane.index == stripe.plane_index)
                    .ok_or("invalid laser index")?;
                if stripe.row >= self.cal.ir1_intrinsics.height {
                    return Err("invalid laser row".into());
                }
                let position_mm = p.map(f64::from);
                let length = norm(position_mm);
                if !length.is_finite() || position_mm[2] <= 0. {
                    return Err("invalid optical point".into());
                }
                // Algebraic consistency, not a sensor tolerance. Allow f32 storage
                // rounding and the small quadratic term elided by intersect_ray_plane.
                let [x, y, z] = position_mm;
                let terms = [
                    plane.a * x,
                    plane.b * y,
                    plane.c * z,
                    plane.d,
                    plane.cy2 * y * y,
                ];
                let residual = terms.iter().sum::<f64>();
                let roundoff =
                    4. * f64::from(f32::EPSILON) * terms.map(f64::abs).iter().sum::<f64>();
                if !residual.is_finite()
                    || !roundoff.is_finite()
                    || residual.abs() > roundoff + 1e-12 * z * z
                {
                    return Err(format!(
                        "point {i} in frame {} inconsistent with laser sheet",
                        f.frame_seq
                    ));
                }
                let obs = Observation {
                    id: ObservationId {
                        derived_sha256: self.source.derived_sha256,
                        ir1_seq: f.frame_seq,
                        timestamp_us: f.timestamp_us,
                        point_index: i as u32,
                    },
                    ir2_seq: l.ir2_seq,
                    ir2_timestamp_us: l.ir2_timestamp_us,
                    stripe,
                    position_mm,
                    view: position_mm.map(|v| -v / length),
                    pose: f.pose,
                    registration: l.registration,
                };
                if let Some(model) = model {
                    let m = (model.evaluate)(&obs).ok_or_else(|| {
                        format!("unknown measurement at frame {} point {i}", f.frame_seq)
                    })?;
                    let length = norm(m.normal);
                    if m.id != obs.id
                        || !length.is_finite()
                        || (length - 1.).abs() > 1e-4
                        || !m.sigma_mm.is_finite()
                        || m.sigma_mm <= 0.
                    {
                        return Err(format!(
                            "invalid ID, normal or sigma at frame {} point {i}",
                            f.frame_seq
                        ));
                    }
                    if group
                        .replace(m.support_group)
                        .is_some_and(|g| g != m.support_group)
                    {
                        return Err("inconsistent support group within frame".into());
                    }
                    normals.push(rotate(&f.pose, m.normal.map(|x| x / length)));
                    sigmas.push(m.sigma_mm);
                }
                let mut world = rotate(&f.pose, obs.position_mm);
                for (x, t) in world.iter_mut().zip(&f.pose[9..]) {
                    *x += f64::from(*t);
                    if x.abs() > f64::from(voxel_mm) * 99_999_900. {
                        return Err("world point outside replay domain".into());
                    }
                }
                points.push(world);
                views.push(rotate(&f.pose, obs.view));
            }
            // One complete representative per declared correlated burst, in archive order.
            if group.is_some_and(|g| !groups.insert(g)) {
                result.correlated += 1;
                continue;
            }
            let axes = if model.is_some() { &normals } else { &views };
            let sigma =
                (weighting.mode != scan_slam::WeightingMode::Uniform).then_some(sigmas.as_slice());
            result
                .volume
                .integrate_frame_reported(
                    &points,
                    axes,
                    None,
                    Some(&views),
                    sigma,
                    2.5,
                    &weighting,
                    model.map(|_| &mut result.splats),
                )
                .map_err(|e| e.to_string())?;
            visit(EvidenceFrame {
                source: &self.source,
                frame: &f,
                laser: &l,
                group,
                world_mm: &points,
                views: &views,
                surface_normals: model.map(|_| normals.as_slice()),
                sigmas_mm: model.map(|_| sigmas.as_slice()),
                weighting,
                validation_id: result.validation_id.as_deref(),
            })?;
            result.frames += 1;
            result.points += points.len();
        }
        if <[u8; 32]>::from(hashed.1.finalize()) != self.source.derived_sha256 {
            return Err("derived changed during replay".into());
        }
        if result.frames == 0 {
            return Err(format!(
                "no registered frames; {} untracked",
                result.untracked
            ));
        }
        Ok(result)
    }
}
fn norm(v: [f64; 3]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}
fn rotate(p: &[f32; 12], v: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| (0..3).map(|j| f64::from(p[j * 3 + i]) * v[j]).sum())
}
fn rigid(p: &[f32; 12]) -> bool {
    if !p.iter().all(|v| v.is_finite()) {
        return false;
    }
    let [a, b, c, d, e, f, g, h, i, ..] = p.map(f64::from);
    let det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
    (det - 1.).abs() < 1e-4
        && (0..3).all(|x| {
            (0..3).all(|y| {
                let dot = (0..3)
                    .map(|j| f64::from(p[3 * x + j]) * f64::from(p[3 * y + j]))
                    .sum::<f64>();
                (dot - if x == y { 1. } else { 0. }).abs() < 1e-4
            })
        })
}
