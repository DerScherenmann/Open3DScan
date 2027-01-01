//! Frame journal of actually integrated fixed-grid laser measurements. Parent indices
//! make a cut reversible even after appending measurements and saving the project.
use flate2::{Compression, bufread::ZlibDecoder, write::ZlibEncoder};
use scan_api::NoiseFilter;
use scan_slam::{MarkerHole, TsdfVolume};
use std::{
    io::{self, Read, Write},
    sync::{Arc, Mutex},
};

mod balance;
mod journal;
#[cfg(test)]
mod tests;

pub(crate) type Shared = Arc<Mutex<Timeline>>;
pub(crate) struct Stamp {
    pub log: Shared,
    pub timestamp: i64,
    pub markers: Vec<MarkerHole>,
    pub laser: Option<Box<LaserDetail>>,
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct LaserDetail {
    /// Optical to fusion space: three rotation columns, then translation in mm.
    pub pose: [f64; 12],
    /// Current marker fit only; not a per-point uncertainty.
    pub marker_rms_mm: Option<f64>,
    pub ids: Vec<u8>,
}

impl LaserDetail {
    pub(crate) fn valid(&self, n: usize) -> bool {
        self.ids.len() == n
            && self.ids.iter().all(|&id| id < 7)
            && self.pose.iter().all(|v| v.is_finite() && v.abs() <= 1e6)
            && self.marker_rms_mm.is_none_or(|v| (0.0..=1e6).contains(&v))
    }

    fn summary(&self) -> scan_api::LaserSummary {
        let mut counts = [0; 7];
        for &id in &self.ids {
            counts[id as usize] += 1;
        }
        scan_api::LaserSummary {
            counts,
            marker_rms_mm: self.marker_rms_mm,
            camera_mm: [self.pose[9], self.pose[10], self.pose[11]],
        }
    }
}

pub(crate) struct Frame {
    pub parent: usize,
    pub timestamp: i64,
    pub(crate) prune: bool,
    pub(crate) points: Vec<[f64; 3]>,
    pub(crate) rays: Vec<[f64; 3]>,
    pub(crate) colors: Option<Vec<[u8; 3]>>,
    pub markers: Vec<MarkerHole>,
    pub(crate) laser: Option<Box<LaserDetail>>,
}

#[derive(Clone)]
pub(crate) struct Timeline {
    pub voxel: f32,
    pub trunc: f32,
    pub binding: [u8; 32],
    pub noise: NoiseFilter,
    pub frames: Vec<Arc<Frame>>,
    pub cursor: usize,
    pub geometry: [u8; 32],
    preview: std::sync::OnceLock<Arc<Vec<scan_api::ScanStep>>>,
    journal: journal::Journal,
    // Stop can bridge additional stereo footprints not admitted to the tracker.
    // These describe the final surface only, never registration correspondences.
    pub(crate) final_holes: Option<Arc<[MarkerHole]>>,
}

impl Timeline {
    pub fn new(voxel: f32, trunc: f32, binding: [u8; 32], noise: NoiseFilter) -> Self {
        Self {
            voxel,
            trunc,
            binding,
            noise,
            frames: vec![],
            cursor: 0,
            geometry: [0; 32],
            preview: Default::default(),
            journal: Default::default(),
            final_holes: None,
        }
    }
    #[allow(clippy::too_many_arguments)]
    pub fn push(
        &mut self,
        timestamp: i64,
        prune: bool,
        points: Vec<[f64; 3]>,
        rays: Vec<[f64; 3]>,
        colors: Option<Vec<[u8; 3]>>,
        markers: Vec<MarkerHole>,
        laser: Option<Box<LaserDetail>>,
    ) {
        self.preview.take();
        self.frames.push(Arc::new(Frame {
            parent: self.cursor,
            timestamp,
            prune,
            points,
            rays,
            colors,
            markers,
            laser,
        }));
        self.cursor = self.frames.len();
        let _ = self.enqueue(false); // journal_error retains failures for the UI
    }
    pub fn preview(&self) -> Arc<Vec<scan_api::ScanStep>> {
        self.preview
            .get_or_init(|| {
                let per_frame = (250_000 / self.frames.len().max(1)).clamp(1, 256);
                Arc::new(
                    self.frames
                        .iter()
                        .map(|f| scan_api::ScanStep {
                            parent: f.parent,
                            timestamp_us: f.timestamp,
                            laser: f.laser.as_deref().map(LaserDetail::summary),
                            sample: f
                                .points
                                .iter()
                                .step_by(f.points.len().div_ceil(per_frame).max(1))
                                .map(|p| p.map(|x| x as f32))
                                .collect(),
                        })
                        .collect(),
                )
            })
            .clone()
    }

    pub fn thresholds(&self) -> (f32, u16, usize) {
        // Match live fusion for both pruning and surface extraction at every pitch.
        self.noise.thresholds()
    }
    pub(crate) fn path(&self, mut cursor: usize) -> Result<Vec<(usize, &Frame)>, String> {
        if cursor == 0 || cursor > self.frames.len() {
            return Err("Unbekannter Messstand".into());
        }
        let mut path = Vec::new();
        while cursor > 0 {
            let f = &self.frames[cursor - 1];
            path.push((cursor, f.as_ref()));
            cursor = f.parent;
        }
        path.reverse();
        Ok(path)
    }
    pub fn rebuild(&self, cursor: usize) -> Result<TsdfVolume, String> {
        self.rebuild_bounded(cursor, usize::MAX)
    }
    pub(crate) fn rebuild_bounded(&self, cursor: usize, budget: usize) -> Result<TsdfVolume, String> {
        let mut v = TsdfVolume::new(self.voxel);
        v.set_metric_noise(self.noise == NoiseFilter::Adaptive);
        for (_, f) in self.path(cursor)? {
            if f.prune {
                v.prune_noise_voxels(self.thresholds().0, 180);
            }
            // Laser SDF normals and view directions are the same world-space rays.
            v.integrate_points_world(
                &f.points,
                &f.rays,
                f.colors.as_deref(),
                Some(&f.rays),
                self.trunc,
            )
            .map_err(|e| e.to_string())?;
            if v.chunk_bytes() > budget {
                return Err("Speicherbudget für Wiederherstellung überschritten".into());
            }
        }
        Ok(v)
    }
}

pub(crate) const MAGIC: &[u8; 8] = b"SCNTIME1";
pub(crate) const LASER_MAGIC: &[u8; 8] = b"SCNTIME2";
fn bad() -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, "Invalid scan timeline")
}
const MAX_SOURCE: u64 = 16 * 1024 * 1024 * 1024;
const MAX_FRAMES: usize = 1_000_000;

// Keep the original SCNSRC01 source byte-for-byte; old projects stay readable.
pub(crate) fn pack(source: &[u8], t: &Timeline) -> io::Result<Vec<u8>> {
    if source.len() as u64 > MAX_SOURCE || t.frames.len() > MAX_FRAMES {
        return Err(bad());
    }
    let extended = t.frames.iter().any(|f| f.laser.is_some());
    let magic = if extended { LASER_MAGIC } else { MAGIC };
    let mut z = io::BufWriter::with_capacity(
        128 * 1024,
        ZlibEncoder::new(magic.to_vec(), Compression::fast()),
    );
    Header::from(t).write(&mut z)?;
    for f in &t.frames {
        write_frame(&mut z, f, extended)?;
    }
    z.write_all(&(source.len() as u64).to_le_bytes())?;
    z.write_all(source)?;
    let mut out = z.into_inner().map_err(|e| e.into_error())?.finish()?;
    out.extend_from_slice(if extended { b"ENDTIME2" } else { b"ENDTIME1" });
    Ok(out)
}

#[derive(Clone, Copy)]
struct Header {
    binding: [u8; 32],
    geometry: [u8; 32],
    voxel: f32,
    trunc: f32,
    noise: NoiseFilter,
    cursor: usize,
    count: usize,
}

impl From<&Timeline> for Header {
    fn from(t: &Timeline) -> Self {
        Self {
            binding: t.binding,
            geometry: t.geometry,
            voxel: t.voxel,
            trunc: t.trunc,
            noise: t.noise,
            cursor: t.cursor,
            count: t.frames.len(),
        }
    }
}

impl Header {
    fn write(self, z: &mut impl Write) -> io::Result<()> {
        let t = self;
        z.write_all(&t.binding)?;
        z.write_all(&t.geometry)?;
        z.write_all(&t.voxel.to_le_bytes())?;
        z.write_all(&t.trunc.to_le_bytes())?;
        z.write_all(&[match t.noise {
            NoiseFilter::Off => 0,
            NoiseFilter::Classic => 1,
            NoiseFilter::Adaptive => 2,
            NoiseFilter::Strict => 3,
        }])?;
        z.write_all(&(t.cursor as u32).to_le_bytes())?;
        z.write_all(&(t.count as u32).to_le_bytes())?;
        Ok(())
    }

    fn read(mut r: &mut impl Read) -> io::Result<Self> {
        let binding = bytes(&mut r)?;
        let geometry = bytes(&mut r)?;
        let voxel = f32::from_le_bytes(bytes(&mut r)?);
        let trunc = f32::from_le_bytes(bytes(&mut r)?);
        if !(0.02..=2.).contains(&voxel) || !(0.5..=8.).contains(&trunc) {
            return Err(bad());
        }
        let noise = match bytes::<1>(&mut r)?[0] {
            0 => NoiseFilter::Off,
            1 => NoiseFilter::Classic,
            2 => NoiseFilter::Adaptive,
            3 => NoiseFilter::Strict,
            _ => return Err(bad()),
        };
        let cursor = u32::from_le_bytes(bytes(&mut r)?) as usize;
        let count = u32::from_le_bytes(bytes(&mut r)?) as usize;
        if count > MAX_FRAMES || cursor > count || (count != 0 && cursor == 0) {
            return Err(bad());
        }
        Ok(Self {
            binding,
            geometry,
            voxel,
            trunc,
            noise,
            cursor,
            count,
        })
    }
}

fn write_frame(z: &mut impl Write, f: &Frame, extended: bool) -> io::Result<()> {
    if f.points.len() > 1_000_000
        || f.markers.len() > 65535
        || f.rays.len() != f.points.len()
        || f.colors.as_ref().is_some_and(|c| c.len() != f.points.len())
    {
        return Err(bad());
    }
    z.write_all(&(f.parent as u32).to_le_bytes())?;
    z.write_all(&f.timestamp.to_le_bytes())?;
    z.write_all(&[u8::from(f.prune), u8::from(f.colors.is_some())])?;
    z.write_all(&(f.points.len() as u32).to_le_bytes())?;
    z.write_all(&(f.markers.len() as u16).to_le_bytes())?;
    for v in f.points.iter().chain(&f.rays).flatten() {
        z.write_all(&v.to_le_bytes())?;
    }
    if let Some(colors) = &f.colors {
        z.write_all(colors.as_flattened())?;
    }
    if extended {
        z.write_all(&[u8::from(f.laser.is_some())])?;
        if let Some(d) = &f.laser {
            if !d.valid(f.points.len()) {
                return Err(bad());
            }
            for v in d.pose {
                z.write_all(&v.to_le_bytes())?;
            }
            z.write_all(&[u8::from(d.marker_rms_mm.is_some())])?;
            if let Some(v) = d.marker_rms_mm {
                z.write_all(&v.to_le_bytes())?;
            }
            z.write_all(&d.ids)?;
        }
    }
    write_holes(z, &f.markers)
}

fn write_holes(z: &mut impl Write, holes: &[MarkerHole]) -> io::Result<()> {
    for m in holes {
        for v in m
            .center_mm
            .into_iter()
            .chain(m.normal)
            .chain([m.inner_diameter_mm])
        {
            z.write_all(&v.to_le_bytes())?;
        }
    }
    Ok(())
}

fn read_frame(mut r: &mut impl Read, i: usize, extended: bool) -> io::Result<Frame> {
    let parent = u32::from_le_bytes(bytes(&mut r)?) as usize;
    if parent > i || (i != 0 && parent == 0) {
        return Err(bad());
    }
    let timestamp = i64::from_le_bytes(bytes(&mut r)?);
    let prune = flag(&mut r)?;
    let colored = flag(&mut r)?;
    let n = u32::from_le_bytes(bytes(&mut r)?) as usize;
    let m = u16::from_le_bytes(bytes(&mut r)?) as usize;
    if n == 0 || n > 1_000_000 {
        return Err(bad());
    }
    let points = (0..n)
        .map(|_| xyz(&mut r))
        .collect::<io::Result<Vec<_>>>()?;
    let rays = (0..n)
        .map(|_| xyz(&mut r))
        .collect::<io::Result<Vec<_>>>()?;
    let colors = if colored {
        let mut v = vec![[0; 3]; n];
        r.read_exact(v.as_flattened_mut())?;
        Some(v)
    } else {
        None
    };
    let laser = if extended && flag(&mut r)? {
        let mut pose = [0.; 12];
        for v in &mut pose {
            *v = scalar(&mut r)?;
        }
        let marker_rms_mm = if flag(&mut r)? {
            Some(scalar(&mut r)?)
        } else {
            None
        };
        let mut ids = vec![0; n];
        r.read_exact(&mut ids)?;
        let d = LaserDetail {
            pose,
            marker_rms_mm,
            ids,
        };
        if !d.valid(n) {
            return Err(bad());
        }
        Some(Box::new(d))
    } else {
        None
    };
    let markers = read_holes(r, m)?;
    Ok(Frame {
        parent,
        timestamp,
        prune,
        points,
        rays,
        colors,
        markers,
        laser,
    })
}

fn read_holes(mut r: &mut impl Read, m: usize) -> io::Result<Vec<MarkerHole>> {
    let mut markers = Vec::new();
    for _ in 0..m {
        let center_mm = xyz(&mut r)?;
        let normal = xyz(&mut r)?;
        let inner_diameter_mm = scalar(&mut r)?;
        if !(0.5..=20.).contains(&inner_diameter_mm) {
            return Err(bad());
        }
        markers.push(MarkerHole {
            center_mm,
            normal,
            inner_diameter_mm,
        });
    }
    Ok(markers)
}

fn bytes<const N: usize>(r: &mut impl Read) -> io::Result<[u8; N]> {
    let mut b = [0; N];
    r.read_exact(&mut b)?;
    Ok(b)
}
fn scalar(r: &mut impl Read) -> io::Result<f64> {
    let f = f64::from_le_bytes(bytes(r)?);
    if !f.is_finite() || f.abs() > 1e6 {
        return Err(bad());
    }
    Ok(f)
}
fn xyz(r: &mut impl Read) -> io::Result<[f64; 3]> {
    Ok([scalar(r)?, scalar(r)?, scalar(r)?])
}
fn flag(r: &mut impl Read) -> io::Result<bool> {
    match bytes::<1>(r)?[0] {
        0 => Ok(false),
        1 => Ok(true),
        _ => Err(bad()),
    }
}

pub(crate) fn unpack(data: &[u8]) -> io::Result<(Vec<u8>, Timeline)> {
    let extended = data.starts_with(LASER_MAGIC);
    let payload = data
        .strip_prefix(if extended { LASER_MAGIC } else { MAGIC })
        .and_then(|b| b.strip_suffix(if extended { b"ENDTIME2" } else { b"ENDTIME1" }))
        .ok_or_else(bad)?;
    let mut r = io::BufReader::new(ZlibDecoder::new(payload).take(MAX_SOURCE * 2));
    let Header {
        binding,
        geometry,
        voxel,
        trunc,
        noise,
        cursor,
        count,
    } = Header::read(&mut r)?;
    let mut t = Timeline::new(voxel, trunc, binding, noise);
    t.geometry = geometry;
    for i in 0..count {
        t.frames.push(Arc::new(read_frame(&mut r, i, extended)?));
    }
    t.cursor = cursor;
    let len = u64::from_le_bytes(bytes(&mut r)?);
    if len > MAX_SOURCE {
        return Err(bad());
    }
    let mut source = Vec::new();
    let got = (&mut r).take(len).read_to_end(&mut source)?;
    if got as u64 != len || r.read(&mut [0])? != 0 || !r.get_ref().get_ref().get_ref().is_empty() {
        return Err(bad());
    }
    Ok((source, t))
}
