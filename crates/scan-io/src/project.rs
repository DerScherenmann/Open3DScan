//! Multi-scan `.raptor-proj` binary project container for saving & restoring full
//! scanning sessions (multiple point clouds, fused meshes, CAD references,
//! cross-sections, 3D markers, poses/transforms, UVs, deviations, and visibility flags).

use sha2::{Digest, Sha256};
use std::io::{self, Read, Write};
use std::sync::Arc;

mod color;
pub mod preview;
pub use color::{ColorKeyframe, ColorPixels};

pub const PROJECT_MAGIC: &[u8; 8] = b"RAPTPRJ1";
pub const PROJECT_VERSION: u32 = 5;
#[cfg(test)]
#[path = "project_legacy_fixtures.rs"]
mod literal_legacy_fixtures;

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProjectNodeKind {
    PointCloud = 1,
    Mesh = 2,
    CadReference = 3,
    FittedPrimitive = 4,
    CrossSection = 5,
}

impl ProjectNodeKind {
    fn from_u8(v: u8) -> Option<Self> {
        match v {
            1 => Some(Self::PointCloud),
            2 => Some(Self::Mesh),
            3 => Some(Self::CadReference),
            4 => Some(Self::FittedPrimitive),
            5 => Some(Self::CrossSection),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct ProjectMarker {
    pub position_mm: [f32; 3],
    pub normal: [f32; 3],
    pub diameter_mm: f32,
    pub visible: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ProjectNode {
    pub id: u64,
    pub name: String,
    pub kind: ProjectNodeKind,
    pub visible: bool,
    pub locked: bool,
    /// Column-major 4x4 model matrix.
    pub transform: [[f32; 4]; 4],
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub colors: Vec<[u8; 3]>,
    pub indices: Vec<[u32; 3]>,
    pub uvs: Vec<[f32; 2]>,
    pub point_spacing_mm: f32,
    pub markers: Vec<ProjectMarker>,
    pub deviation_mm: Option<Vec<f32>>,
    pub cross_section: Vec<[f64; 2]>,
    /// Versioned backend reconstruction payload; opaque to keep crate boundaries.
    pub reconstruction: Vec<u8>,
    pub quality: Option<Vec<f32>>,
    pub quads: Vec<[u32; 4]>,
    /// Reconstruction iteration history (T7): every goal-directed reconstruction
    /// appends one record; previous iterations are preserved verbatim. Empty for
    /// projects saved before v4 (explicitly "no iterations stored", never
    /// invented defaults).
    pub iterations: Vec<ProjectIteration>,
}

/// One persisted reconstruction iteration (T7).
#[derive(Debug, Clone, PartialEq)]
pub struct ProjectIteration {
    /// Unique, monotonically increasing iteration id.
    pub id: u64,
    /// Host creation timestamp in µs (monotonic clock).
    pub created_us: i64,
    /// Algorithm identity + version, e.g. `goal-mesh/1:DualContouring:Quads`.
    pub algorithm: String,
    /// Calibration set the iteration ran against (scanner + firmware).
    pub calibration_ref: String,
    /// Raw recording this iteration derived from, if any.
    pub source_raw: Option<String>,
    /// The eight goal axes in `MeshGoals::AXIS` order.
    pub goals: [f32; 8],
    pub vertex_count: u32,
    pub face_count: u32,
    /// RMS deviation against the original scan surface (mm).
    pub deviation_rms_mm: f32,
    /// Mean dihedral across classified edges (deg).
    pub edge_dihedral_deg: f32,
    /// v5 retained-source archive detail. `None` deliberately means legacy or
    /// unarchived provenance; readers must not manufacture current defaults.
    pub detail: Option<ProjectIterationDetail>,
}

/// Only versioned compressed TSDF snapshots may exceed the legacy 512 MiB cap.
pub const PACKED_SOURCE_MAGIC: &[u8; 8] = b"SCNZLIB1";
pub const RAW_SOURCE_LIMIT: usize = 512 * 1024 * 1024;
pub const PACKED_SOURCE_LIMIT: usize = u32::MAX as usize;

/// Versioned, result-owned retained-TSDF archive data. The byte payloads are
/// canonical backend encodings; scan-io intentionally does not depend on API
/// recipe/report types.
#[derive(Debug, Clone, PartialEq)]
pub struct ProjectIterationDetail {
    pub version: u8,
    pub result_node_id: u64,
    pub source_node_id: u64,
    /// Revision observed from the source object, if that object exposes one.
    /// `None` is an explicit historical unknown, never a manufactured value.
    pub source_revision: Option<u64>,
    pub algorithm_version: String,
    /// Exact extraction input (`SCNSRC01`, optionally wrapped in `SCNZLIB1`).
    pub frozen_sources: Arc<[u8]>,
    pub input_sha256: [u8; 32],
    pub parameter_sha256: [u8; 32],
    pub result_sha256: [u8; 32],
    /// Canonical requested/effective recipe bytes, never Debug text.
    pub parameters: Vec<u8>,
    /// Canonical actual report bytes, including observed/unknown support.
    pub report: Vec<u8>,
}

impl ProjectIterationDetail {
    /// Validate complete consumer representability before publishing a candidate.
    pub fn validate(&self) -> io::Result<()> {
        validate_iteration_detail(self, false)
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct RaptorProject {
    pub active_node_id: Option<u64>,
    pub nodes: Vec<ProjectNode>,
}

/// Optional capture trailer. Projects without keyframes keep RAPTCAP1; RAPTCAP2
/// requires a color-aware metadata reader. No trailer means no capture metadata.
/// Paths are relative to the project directory (portable export rewrites them).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ProjectCaptureMetadata {
    pub dependencies: Vec<ProjectDependency>,
    pub integrity_report: Option<String>,
    /// Original images in capture coordinates, not baked vertex colors.
    pub color_keyframes: Vec<ColorKeyframe>,
    /// Optional versioned offline measurement archive, independent of capture history.
    pub cylinders: Vec<u8>,
}
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ProjectDependency {
    pub path: String,
    pub kind: crate::archive::ArchiveEntryKind,
}
const CAPTURE_MAGIC: &[u8; 8] = b"RAPTCAP1";
const COLOR_CAPTURE_MAGIC: &[u8; 8] = b"RAPTCAP2";
pub const MAX_CYLINDER_BYTES: usize = 128 * 1024 * 1024;
fn capture_string(r: &mut impl Read) -> io::Result<String> {
    let n = read_u32(r)? as usize;
    if n > 4 * 1024 * 1024 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "capture metadata string too long",
        ));
    }
    let mut b = vec![0; n];
    r.read_exact(&mut b)?;
    String::from_utf8(b)
        .map_err(|_| io::Error::new(io::ErrorKind::InvalidData, "capture metadata is not UTF-8"))
}
fn write_capture_string(w: &mut impl Write, value: &str) -> io::Result<()> {
    if value.len() > 4 * 1024 * 1024 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "capture metadata string too long",
        ));
    }
    w.write_all(&(value.len() as u32).to_le_bytes())?;
    w.write_all(value.as_bytes())
}
impl RaptorProject {
    /// IDs share one namespace across every node kind and associated payload map.
    pub fn validate_node_ids(&self) -> io::Result<()> {
        let mut ids = std::collections::HashSet::new();
        for node in &self.nodes {
            if !ids.insert(node.id) {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("duplicate node id {}", node.id),
                ));
            }
        }
        Ok(())
    }

    pub fn save_with_metadata(
        &self,
        mut w: impl Write,
        metadata: &ProjectCaptureMetadata,
    ) -> io::Result<()> {
        if metadata.dependencies.len() > 4096 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "too many capture dependencies",
            ));
        }
        color::validate(&metadata.color_keyframes)
            .map_err(|err| io::Error::new(io::ErrorKind::InvalidInput, err))?;
        let has_color = !metadata.color_keyframes.is_empty();
        self.save(&mut w)?;
        w.write_all(if has_color { COLOR_CAPTURE_MAGIC } else { CAPTURE_MAGIC })?;
        w.write_all(&(metadata.dependencies.len() as u32).to_le_bytes())?;
        for d in &metadata.dependencies {
            w.write_all(&[d.kind as u8])?;
            write_capture_string(&mut w, &d.path)?;
        }
        w.write_all(&[u8::from(metadata.integrity_report.is_some())])?;
        if let Some(report) = &metadata.integrity_report {
            write_capture_string(&mut w, report)?;
        }
        if has_color {
            w.write_all(&[u8::from(!metadata.cylinders.is_empty())])?;
            color::write(&mut w, &metadata.color_keyframes)?;
        }
        if !metadata.cylinders.is_empty() {
            use sha2::{Digest, Sha256};
            if metadata.cylinders.len() > MAX_CYLINDER_BYTES {
                return Err(io::Error::other("measurement archive too large"));
            }
            w.write_all(b"RAPTCYL1")?;
            w.write_all(&(metadata.cylinders.len() as u32).to_le_bytes())?;
            w.write_all(&Sha256::digest(&metadata.cylinders))?;
            w.write_all(&metadata.cylinders)?;
        }
        w.flush()
    }
    pub fn load_with_metadata(mut r: impl Read) -> io::Result<(Self, ProjectCaptureMetadata)> {
        let project = Self::load(&mut r)?;
        let mut magic = [0; 8];
        if r.read(&mut magic[..1])? == 0 {
            return Ok((project, ProjectCaptureMetadata::default()));
        }
        r.read_exact(&mut magic[1..])?;
        let has_color = &magic == COLOR_CAPTURE_MAGIC;
        if !has_color && &magic != CAPTURE_MAGIC {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "unknown project metadata trailer",
            ));
        }
        let count = read_u32(&mut r)?;
        if count > 4096 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "too many capture dependencies",
            ));
        }
        let mut metadata = ProjectCaptureMetadata::default();
        for _ in 0..count {
            let mut k = [0];
            r.read_exact(&mut k)?;
            use crate::archive::ArchiveEntryKind as K;
            let kind = match k[0] {
                2 => K::RawRecording,
                3 => K::Derived,
                4 => K::Other,
                _ => {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidData,
                        "invalid dependency kind",
                    ));
                }
            };
            metadata.dependencies.push(ProjectDependency {
                path: capture_string(&mut r)?,
                kind,
            });
        }
        let mut flag = [0];
        r.read_exact(&mut flag)?;
        match flag[0] {
            0 => (),
            1 => metadata.integrity_report = Some(capture_string(&mut r)?),
            _ => {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "invalid integrity report flag",
                ));
            }
        }
        if has_color {
            r.read_exact(&mut flag)?;
            if flag[0] > 1 {
                return Err(io::Error::new(io::ErrorKind::InvalidData, "invalid measurement flag"));
            }
            metadata.color_keyframes = color::read(&mut r)?;
        }
        let has_measurements = r.read(&mut magic[..1])? != 0;
        if has_color && has_measurements != (flag[0] == 1) {
            return Err(io::Error::new(io::ErrorKind::InvalidData, "measurement trailer mismatch"));
        }
        if has_measurements {
            use sha2::{Digest, Sha256};
            r.read_exact(&mut magic[1..])?;
            let len = read_u32(&mut r)? as usize;
            if &magic != b"RAPTCYL1" || !(1..=MAX_CYLINDER_BYTES).contains(&len) {
                return Err(io::Error::new(io::ErrorKind::InvalidData, "invalid measurement trailer"));
            }
            let mut checksum = [0; 32];
            r.read_exact(&mut checksum)?;
            r.by_ref().take(len as u64).read_to_end(&mut metadata.cylinders)?;
            if metadata.cylinders.len() != len || Sha256::digest(&metadata.cylinders)[..] != checksum
                || r.read(&mut flag)? != 0 {
                return Err(io::Error::new(io::ErrorKind::InvalidData, "damaged measurement archive"));
            }
        }
        Ok((project, metadata))
    }

    pub fn save<W: Write>(&self, mut w: W) -> io::Result<()> {
        self.validate_node_ids()?;
        w.write_all(PROJECT_MAGIC)?;
        w.write_all(&PROJECT_VERSION.to_le_bytes())?;
        w.write_all(&(self.nodes.len() as u32).to_le_bytes())?;
        w.write_all(&self.active_node_id.unwrap_or(0).to_le_bytes())?;

        for node in &self.nodes {
            w.write_all(&node.id.to_le_bytes())?;
            let name_bytes = node.name.as_bytes();
            w.write_all(&(name_bytes.len() as u32).to_le_bytes())?;
            w.write_all(name_bytes)?;
            w.write_all(&[
                node.kind as u8,
                u8::from(node.visible),
                u8::from(node.locked),
                0,
            ])?;
            for col in &node.transform {
                for &v in col {
                    w.write_all(&v.to_le_bytes())?;
                }
            }
            write_vec_f32x3(&mut w, &node.positions)?;
            write_vec_f32x3(&mut w, &node.normals)?;
            w.write_all(&(node.colors.len() as u32).to_le_bytes())?;
            for c in &node.colors {
                w.write_all(c)?;
            }
            w.write_all(&(node.indices.len() as u32).to_le_bytes())?;
            for tri in &node.indices {
                for &i in tri {
                    w.write_all(&i.to_le_bytes())?;
                }
            }
            // v2 extensions
            w.write_all(&(node.uvs.len() as u32).to_le_bytes())?;
            for uv in &node.uvs {
                w.write_all(&uv[0].to_le_bytes())?;
                w.write_all(&uv[1].to_le_bytes())?;
            }
            w.write_all(&node.point_spacing_mm.to_le_bytes())?;
            w.write_all(&(node.markers.len() as u32).to_le_bytes())?;
            for m in &node.markers {
                for &v in &m.position_mm {
                    w.write_all(&v.to_le_bytes())?;
                }
                for &v in &m.normal {
                    w.write_all(&v.to_le_bytes())?;
                }
                w.write_all(&m.diameter_mm.to_le_bytes())?;
                w.write_all(&[u8::from(m.visible)])?;
            }
            match &node.deviation_mm {
                Some(dev) => {
                    w.write_all(&[1u8])?;
                    w.write_all(&(dev.len() as u32).to_le_bytes())?;
                    for &d in dev {
                        w.write_all(&d.to_le_bytes())?;
                    }
                }
                None => w.write_all(&[0u8])?,
            }
            w.write_all(&(node.cross_section.len() as u32).to_le_bytes())?;
            for pt in &node.cross_section {
                w.write_all(&pt[0].to_le_bytes())?;
                w.write_all(&pt[1].to_le_bytes())?;
            }
            w.write_all(&(node.reconstruction.len() as u64).to_le_bytes())?;
            w.write_all(&node.reconstruction)?;
            w.write_all(&[u8::from(node.quality.is_some())])?;
            if let Some(q) = &node.quality {
                w.write_all(&(q.len() as u32).to_le_bytes())?;
                for v in q {
                    w.write_all(&v.to_le_bytes())?;
                }
            }
            w.write_all(&(node.quads.len() as u32).to_le_bytes())?;
            for f in &node.quads {
                for i in f {
                    w.write_all(&i.to_le_bytes())?;
                }
            }
            // v4: reconstruction iteration history (T7).
            w.write_all(&(node.iterations.len() as u32).to_le_bytes())?;
            for it in &node.iterations {
                w.write_all(&it.id.to_le_bytes())?;
                w.write_all(&it.created_us.to_le_bytes())?;
                for s in [&it.algorithm, &it.calibration_ref] {
                    let b = s.as_bytes();
                    w.write_all(&(b.len() as u32).to_le_bytes())?;
                    w.write_all(b)?;
                }
                w.write_all(&[u8::from(it.source_raw.is_some())])?;
                if let Some(raw) = &it.source_raw {
                    let b = raw.as_bytes();
                    w.write_all(&(b.len() as u32).to_le_bytes())?;
                    w.write_all(b)?;
                }
                for g in it.goals {
                    w.write_all(&g.to_le_bytes())?;
                }
                w.write_all(&it.vertex_count.to_le_bytes())?;
                w.write_all(&it.face_count.to_le_bytes())?;
                w.write_all(&it.deviation_rms_mm.to_le_bytes())?;
                w.write_all(&it.edge_dihedral_deg.to_le_bytes())?;
                // v5: optional, explicitly versioned retained-source archive.
                w.write_all(&[u8::from(it.detail.is_some())])?;
                if let Some(d) = &it.detail {
                    validate_iteration_detail(d, false)?;
                    w.write_all(&[d.version])?;
                    w.write_all(&d.result_node_id.to_le_bytes())?;
                    w.write_all(&d.source_node_id.to_le_bytes())?;
                    match d.source_revision {
                        Some(revision) => {
                            w.write_all(&[1])?;
                            w.write_all(&revision.to_le_bytes())?;
                        }
                        None => w.write_all(&[0])?,
                    }
                    write_iteration_string(&mut w, &d.algorithm_version)?;
                    for bytes in [
                        &*d.frozen_sources,
                        d.parameters.as_slice(),
                        d.report.as_slice(),
                    ] {
                        w.write_all(&(bytes.len() as u64).to_le_bytes())?;
                        w.write_all(bytes)?;
                    }
                    for digest in [&d.input_sha256, &d.parameter_sha256, &d.result_sha256] {
                        w.write_all(digest)?;
                    }
                }
            }
        }
        w.flush()
    }

    pub fn load<R: Read>(mut r: R) -> io::Result<Self> {
        let mut magic = [0u8; 8];
        r.read_exact(&mut magic)?;
        if &magic != PROJECT_MAGIC {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "invalid .raptor-proj magic",
            ));
        }
        let ver = read_u32(&mut r)?;
        if !(1..=PROJECT_VERSION).contains(&ver) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("unsupported .raptor-proj version {ver}"),
            ));
        }
        let node_count = read_u32(&mut r)? as usize;
        let active_node_id = if ver >= 2 {
            let raw = read_u64(&mut r)?;
            (raw != 0).then_some(raw)
        } else {
            None
        };
        let mut nodes = Vec::with_capacity(node_count);

        for _ in 0..node_count {
            let id = read_u64(&mut r)?;

            let name_len = read_u32(&mut r)? as usize;
            let mut name_b = vec![0u8; name_len];
            r.read_exact(&mut name_b)?;
            let name = String::from_utf8_lossy(&name_b).to_string();

            let mut flags = [0u8; 4];
            r.read_exact(&mut flags)?;
            let kind = ProjectNodeKind::from_u8(flags[0]).ok_or_else(|| {
                io::Error::new(io::ErrorKind::InvalidData, "invalid project node kind")
            })?;
            let visible = flags[1] != 0;
            let locked = flags[2] != 0;

            let mut transform = [[0.0f32; 4]; 4];
            for col in &mut transform {
                for cell in col.iter_mut() {
                    *cell = read_f32(&mut r)?;
                }
            }

            let positions = read_vec_f32x3(&mut r)?;
            let normals = read_vec_f32x3(&mut r)?;

            let col_count = read_u32(&mut r)? as usize;
            let mut colors = Vec::with_capacity(col_count);
            for _ in 0..col_count {
                let mut c = [0u8; 3];
                r.read_exact(&mut c)?;
                colors.push(c);
            }

            let idx_count = read_u32(&mut r)? as usize;
            let mut indices = Vec::with_capacity(idx_count);
            for _ in 0..idx_count {
                indices.push([read_u32(&mut r)?, read_u32(&mut r)?, read_u32(&mut r)?]);
            }

            let (uvs, point_spacing_mm, markers, deviation_mm, cross_section) = if ver >= 2 {
                let uv_count = read_u32(&mut r)? as usize;
                let mut uvs = Vec::with_capacity(uv_count);
                for _ in 0..uv_count {
                    uvs.push([read_f32(&mut r)?, read_f32(&mut r)?]);
                }
                let spacing = read_f32(&mut r)?;
                let m_count = read_u32(&mut r)? as usize;
                let mut markers = Vec::with_capacity(m_count);
                for _ in 0..m_count {
                    let pos = [read_f32(&mut r)?, read_f32(&mut r)?, read_f32(&mut r)?];
                    let nrm = [read_f32(&mut r)?, read_f32(&mut r)?, read_f32(&mut r)?];
                    let diam = read_f32(&mut r)?;
                    let mut vis = [0u8; 1];
                    r.read_exact(&mut vis)?;
                    markers.push(ProjectMarker {
                        position_mm: pos,
                        normal: nrm,
                        diameter_mm: diam,
                        visible: vis[0] != 0,
                    });
                }
                let mut has_dev = [0u8; 1];
                r.read_exact(&mut has_dev)?;
                let dev = if has_dev[0] != 0 {
                    let dev_count = read_u32(&mut r)? as usize;
                    let mut v = Vec::with_capacity(dev_count);
                    for _ in 0..dev_count {
                        v.push(read_f32(&mut r)?);
                    }
                    Some(v)
                } else {
                    None
                };
                let cs_count = read_u32(&mut r)? as usize;
                let mut cs = Vec::with_capacity(cs_count);
                for _ in 0..cs_count {
                    cs.push([read_f64(&mut r)?, read_f64(&mut r)?]);
                }
                (uvs, spacing, markers, dev, cs)
            } else {
                (Vec::new(), 0.0, Vec::new(), None, Vec::new())
            };

            let mut reconstruction = Vec::new();
            let mut quality = None;
            let mut quads = Vec::new();
            if ver >= 3 {
                let len = read_u64(&mut r)?;
                let read = r.by_ref().take(len).read_to_end(&mut reconstruction)?;
                if read as u64 != len {
                    return Err(io::Error::new(
                        io::ErrorKind::UnexpectedEof,
                        "truncated reconstruction",
                    ));
                }
                let mut flag = [0];
                r.read_exact(&mut flag)?;
                if flag[0] > 1 {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidData,
                        "invalid quality flag",
                    ));
                }
                if flag[0] == 1 {
                    let n = read_u32(&mut r)?;
                    let mut q = Vec::new();
                    for _ in 0..n {
                        q.push(read_f32(&mut r)?);
                    }
                    quality = Some(q);
                }
                let n = read_u32(&mut r)?;
                for _ in 0..n {
                    quads.push([
                        read_u32(&mut r)?,
                        read_u32(&mut r)?,
                        read_u32(&mut r)?,
                        read_u32(&mut r)?,
                    ]);
                }
                if quality.as_ref().is_some_and(|q| {
                    q.len() != positions.len()
                        || q.iter().any(|v| !v.is_finite() || !(0.0..=1.0).contains(v))
                }) {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidData,
                        "invalid vertex quality",
                    ));
                }
                if quads
                    .iter()
                    .flatten()
                    .any(|&i| i as usize >= positions.len())
                {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidData,
                        "quad index out of bounds",
                    ));
                }
            }
            // v4 (T7): reconstruction iteration history. Older versions have no
            // field — that is "no iterations stored", never an invented default.
            let mut iterations = Vec::new();
            if ver >= 4 {
                let count = read_u32(&mut r)? as usize;
                if count > 1024 {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidData,
                        "implausible iteration count",
                    ));
                }
                for _ in 0..count {
                    let id = read_u64(&mut r)?;
                    let created_us = read_i64(&mut r)?;
                    let mut read_str = |r: &mut R| -> io::Result<String> {
                        let len = read_u32(r)? as usize;
                        if len > 4096 {
                            return Err(io::Error::new(
                                io::ErrorKind::InvalidData,
                                "implausible string length in iteration",
                            ));
                        }
                        let mut b = vec![0u8; len];
                        r.read_exact(&mut b)?;
                        String::from_utf8(b).map_err(|_| {
                            io::Error::new(io::ErrorKind::InvalidData, "iteration string not UTF-8")
                        })
                    };
                    let algorithm = read_str(&mut r)?;
                    let calibration_ref = read_str(&mut r)?;
                    let mut flag = [0u8; 1];
                    r.read_exact(&mut flag)?;
                    if flag[0] > 1 {
                        return Err(io::Error::new(
                            io::ErrorKind::InvalidData,
                            "invalid source_raw flag",
                        ));
                    }
                    let source_raw = if flag[0] == 1 {
                        Some(read_str(&mut r)?)
                    } else {
                        None
                    };
                    let mut goals = [0f32; 8];
                    for g in goals.iter_mut() {
                        *g = read_f32(&mut r)?;
                    }
                    let vertex_count = read_u32(&mut r)?;
                    let face_count = read_u32(&mut r)?;
                    let deviation_rms_mm = read_f32(&mut r)?;
                    let edge_dihedral_deg = read_f32(&mut r)?;
                    if !goals.iter().all(|g| g.is_finite())
                        || !deviation_rms_mm.is_finite()
                        || !edge_dihedral_deg.is_finite()
                    {
                        return Err(io::Error::new(
                            io::ErrorKind::InvalidData,
                            "non-finite iteration metrics",
                        ));
                    }
                    iterations.push(ProjectIteration {
                        id,
                        created_us,
                        algorithm,
                        calibration_ref,
                        source_raw,
                        goals,
                        vertex_count,
                        face_count,
                        deviation_rms_mm,
                        edge_dihedral_deg,
                        detail: if ver >= 5 {
                            let mut flag = [0];
                            r.read_exact(&mut flag)?;
                            match flag[0] {
                                0 => None,
                                1 => {
                                    let version = bytes::<1>(&mut r)?[0];
                                    let result_node_id = read_u64(&mut r)?;
                                    let source_node_id = read_u64(&mut r)?;
                                    let source_revision = match bytes::<1>(&mut r)?[0] {
                                        0 => None,
                                        1 => Some(read_u64(&mut r)?),
                                        _ => {
                                            return Err(io::Error::new(
                                                io::ErrorKind::InvalidData,
                                                "invalid source revision presence",
                                            ));
                                        }
                                    };
                                    let algorithm_version = read_iteration_string(&mut r)?;
                                    let frozen_sources: Arc<[u8]> =
                                        Arc::from(read_iteration_blob(&mut r, PACKED_SOURCE_LIMIT)?);
                                    let parameters = read_iteration_blob(&mut r, 1024 * 1024)?;
                                    let report = read_iteration_blob(&mut r, 1024 * 1024)?;
                                    let detail = ProjectIterationDetail {
                                        version,
                                        result_node_id,
                                        source_node_id,
                                        source_revision,
                                        algorithm_version,
                                        frozen_sources,
                                        parameters,
                                        report,
                                        input_sha256: bytes::<32>(&mut r)?,
                                        parameter_sha256: bytes::<32>(&mut r)?,
                                        result_sha256: bytes::<32>(&mut r)?,
                                    };
                                    validate_iteration_detail(&detail, true)?;
                                    Some(detail)
                                }
                                _ => {
                                    return Err(io::Error::new(
                                        io::ErrorKind::InvalidData,
                                        "invalid iteration detail flag",
                                    ));
                                }
                            }
                        } else {
                            None
                        },
                    });
                }
            }
            nodes.push(ProjectNode {
                id,
                name,
                kind,
                visible,
                locked,
                transform,
                positions,
                normals,
                colors,
                indices,
                uvs,
                point_spacing_mm,
                markers,
                deviation_mm,
                cross_section,
                reconstruction,
                quality,
                quads,
                iterations,
            });
        }

        let project = Self {
            active_node_id,
            nodes,
        };
        project.validate_node_ids()?;
        Ok(project)
    }
}

fn read_u32<R: Read>(r: &mut R) -> io::Result<u32> {
    let mut b = [0u8; 4];
    r.read_exact(&mut b)?;
    Ok(u32::from_le_bytes(b))
}

fn read_i64<R: Read>(r: &mut R) -> io::Result<i64> {
    let mut b = [0u8; 8];
    r.read_exact(&mut b)?;
    Ok(i64::from_le_bytes(b))
}

fn read_u64<R: Read>(r: &mut R) -> io::Result<u64> {
    let mut b = [0u8; 8];
    r.read_exact(&mut b)?;
    Ok(u64::from_le_bytes(b))
}

fn read_f32<R: Read>(r: &mut R) -> io::Result<f32> {
    let mut b = [0u8; 4];
    r.read_exact(&mut b)?;
    Ok(f32::from_le_bytes(b))
}

fn read_f64<R: Read>(r: &mut R) -> io::Result<f64> {
    let mut b = [0u8; 8];
    r.read_exact(&mut b)?;
    Ok(f64::from_le_bytes(b))
}

fn bytes<const N: usize>(r: &mut impl Read) -> io::Result<[u8; N]> {
    let mut out = [0; N];
    r.read_exact(&mut out)?;
    Ok(out)
}
fn write_iteration_string(w: &mut impl Write, value: &str) -> io::Result<()> {
    if value.len() > 4096 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "iteration string too long",
        ));
    }
    w.write_all(&(value.len() as u32).to_le_bytes())?;
    w.write_all(value.as_bytes())
}
fn read_iteration_string(r: &mut impl Read) -> io::Result<String> {
    let len = read_u32(r)? as usize;
    if len > 4096 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "implausible string length in iteration",
        ));
    }
    let mut b = vec![0; len];
    r.read_exact(&mut b)?;
    String::from_utf8(b)
        .map_err(|_| io::Error::new(io::ErrorKind::InvalidData, "iteration string not UTF-8"))
}
fn read_iteration_blob(r: &mut impl Read, max: usize) -> io::Result<Vec<u8>> {
    let len = read_u64(r)?;
    if len > max as u64 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "iteration blob too large",
        ));
    }
    // A truncated input claiming GiBs must not allocate its advertised length.
    let mut b = Vec::new();
    if len > RAW_SOURCE_LIMIT as u64 {
        let tag = bytes::<8>(r)?;
        if &tag != PACKED_SOURCE_MAGIC {
            return Err(io::Error::new(io::ErrorKind::InvalidData, "oversize uncompressed mesh source"));
        }
        b.extend_from_slice(&tag);
    }
    r.take(len - b.len() as u64).read_to_end(&mut b)?;
    if b.len() as u64 != len {
        return Err(io::Error::new(io::ErrorKind::UnexpectedEof, "truncated iteration blob"));
    }
    Ok(b)
}
fn validate_iteration_detail(d: &ProjectIterationDetail, on_read: bool) -> io::Result<()> {
    if d.version != 2 {
        return Err(io::Error::new(
            if on_read {
                io::ErrorKind::InvalidData
            } else {
                io::ErrorKind::InvalidInput
            },
            "unsupported iteration detail version",
        ));
    }
    if d.result_node_id == 0
        || d.source_node_id == 0
        || d.algorithm_version.is_empty()
        || d.algorithm_version.len() > 4096
    {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "invalid iteration detail binding",
        ));
    }
    let limit = if d.frozen_sources.starts_with(PACKED_SOURCE_MAGIC) { PACKED_SOURCE_LIMIT } else { RAW_SOURCE_LIMIT };
    for (name, size, max) in [
        ("TSDF source", d.frozen_sources.len(), limit),
        ("parameters", d.parameters.len(), 1024 * 1024),
        ("report", d.report.len(), 1024 * 1024),
    ] {
        if size == 0 || size > max {
            return Err(io::Error::new(io::ErrorKind::InvalidData,
                format!("invalid mesh archive {name} length: {size} bytes (limit {max})")));
        }
    }
    if Sha256::digest(&d.frozen_sources).as_slice() != d.input_sha256
        || Sha256::digest(&d.parameters).as_slice() != d.parameter_sha256
    {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "iteration detail digest mismatch",
        ));
    }
    let p = crate::variant_codec::Parameters::decode(&d.parameters)?;
    let r = crate::variant_codec::Report::decode(&d.report)?;
    let repairs: Vec<_> = r
        .safety_attempts
        .iter()
        .filter(|a| a.stage == "repair")
        .collect();
    let accepted: Vec<_> = repairs.iter().filter(|a| a.accepted).collect();
    if repairs.len() != p.repair_attempts.len()
        || accepted.len() != usize::from(p.applied_repair.is_some())
        || repairs
            .iter()
            .zip(&p.repair_attempts)
            .enumerate()
            .any(|(i, (a, settings))| {
                a.attempt != i as u64
                    || a.parameter != settings.smooth_iterations_flat as f32
                    || (a.accepted && i + 1 != repairs.len())
            })
    {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "archive repair attempt/status mismatch",
        ));
    }
    let applied = p.applied_repair.as_ref();
    if p.effective.smooth_iterations_flat != applied.map_or(0, |v| v.smooth_iterations_flat)
        || p.effective.smooth_iterations_round != applied.map_or(0, |v| v.smooth_iterations_round)
        || p.effective.sharpen_iterations != applied.map_or(0, |v| v.sharpen_iterations)
        || p.effective.spike_max_pull_mm != applied.map_or(0.0, |v| v.spike_max_pull_mm)
        || p.effective.sharpen_max_snap_mm != applied.map_or(0.0, |v| v.sharpen_max_snap_mm)
    {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "archive effective repair mismatch",
        ));
    }
    if p.goals != r.requested_goals
        || Some(p.requested) != r.requested_recipe
        || Some(p.effective) != r.effective_recipe
        || p.voxel_mm != r.voxel_mm
        || p.method != r.method
        || p.topology != r.topology
    {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "archive report/settings mismatch",
        ));
    }
    Ok(())
}

#[cfg(test)]
mod iteration_detail_validation_regressions {
    use crate::variant_codec::{
        Parameters,
        tests::{parameters, rehash},
    };
    #[test]
    fn rejected_repair_cannot_be_archived_as_applied() {
        use super::*;
        let mut p = parameters();
        p.repair_attempts.push(p.requested_repair.clone());
        p.applied_repair = Some(p.requested_repair.clone());
        let mut report = crate::variant_codec::tests::report();
        report.safety_attempts[0].parameter = p.requested_repair.smooth_iterations_flat as f32;
        let parameters = p.encode();
        let frozen_sources: Arc<[u8]> = Arc::from([1u8]);
        let d = ProjectIterationDetail {
            version: 2,
            result_node_id: 1,
            source_node_id: 2,
            source_revision: None,
            algorithm_version: "test/1".into(),
            input_sha256: Sha256::digest(&frozen_sources).into(),
            parameter_sha256: Sha256::digest(&parameters).into(),
            result_sha256: [0; 32],
            frozen_sources,
            parameters,
            report: report.encode(),
        };
        assert!(
            validate_iteration_detail(&d, true).is_err(),
            "rejected repair was fabricated as applied"
        );
    }
    #[test]
    fn archive_parameters_reject_invalid_enum() {
        let mut p = parameters();
        p.topology.0 = 255;
        assert!(Parameters::decode(&p.encode()).is_err());
    }
    #[test]
    fn archive_parameters_reject_missing_integer_tail() {
        // Codec v2 interleaves typed fields. Remove the required u32 empty
        // repair-attempt count, retaining all floats/enums and a VALID checksum:
        // a finite scalar prefix is still not a complete historical recipe.
        let p = parameters();
        let mut bytes = p.encode();
        assert_eq!(Parameters::decode(&bytes).unwrap(), p);
        let count_offset = bytes.len() - 32 - 1 - 4 - 4;
        bytes.drain(count_offset..count_offset + 4);
        assert!(
            Parameters::decode(&rehash(bytes)).is_err(),
            "archive accepted a parameter payload without its required integer tail"
        );
    }
}

fn write_vec_f32x3<W: Write>(w: &mut W, data: &[[f32; 3]]) -> io::Result<()> {
    w.write_all(&(data.len() as u32).to_le_bytes())?;
    for v in data {
        for &c in v {
            w.write_all(&c.to_le_bytes())?;
        }
    }
    Ok(())
}

fn read_vec_f32x3<R: Read>(r: &mut R) -> io::Result<Vec<[f32; 3]>> {
    let n = read_u32(r)? as usize;
    let mut out = Vec::with_capacity(n);
    for _ in 0..n {
        out.push([read_f32(r)?, read_f32(r)?, read_f32(r)?]);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    #[test]
    fn capture_metadata_roundtrips_and_legacy_has_none() {
        let project = RaptorProject::default();
        let metadata = ProjectCaptureMetadata {
            color_keyframes: Vec::new(),
            dependencies: vec![ProjectDependency {
                path: "take.raptor-raw".into(),
                kind: crate::archive::ArchiveEntryKind::RawRecording,
            }],
            cylinders: vec![1, 2, 3],
            integrity_report: Some("RawRecordReplay: PASS\nRGB: MISSING".into()),
        };
        let mut bytes = Vec::new();
        project.save_with_metadata(&mut bytes, &metadata).unwrap();
        let (loaded, capture) = RaptorProject::load_with_metadata(bytes.as_slice()).unwrap();
        assert_eq!(loaded, project);
        let mut damaged = bytes.clone();
        *damaged.last_mut().unwrap() ^= 1;
        assert!(RaptorProject::load_with_metadata(damaged.as_slice()).is_err());
        assert!(RaptorProject::load_with_metadata(&bytes[..bytes.len()-1]).is_err());
        assert_eq!(capture, metadata);
        assert_eq!(RaptorProject::load(bytes.as_slice()).unwrap(), project);
        let mut legacy = Vec::new();
        project.save(&mut legacy).unwrap();
        assert_eq!(
            RaptorProject::load_with_metadata(legacy.as_slice())
                .unwrap()
                .1,
            ProjectCaptureMetadata::default()
        );
        bytes.pop();
        assert!(RaptorProject::load_with_metadata(bytes.as_slice()).is_err());
    }

    // Independent historical-format fixture: do not use the current v3 writer.
    fn legacy_project(version: u32) -> Vec<u8> {
        let mut b = PROJECT_MAGIC.to_vec();
        b.extend_from_slice(&version.to_le_bytes());
        b.extend_from_slice(&1u32.to_le_bytes());
        if version == 2 {
            b.extend_from_slice(&7u64.to_le_bytes());
        }
        b.extend_from_slice(&7u64.to_le_bytes());
        b.extend_from_slice(&3u32.to_le_bytes());
        b.extend_from_slice(b"old");
        b.extend_from_slice(&[1, 1, 0, 0]);
        for col in 0..4 {
            for row in 0..4 {
                b.extend_from_slice(&(if col == row { 1.0f32 } else { 0.0 }).to_le_bytes());
            }
        }
        write_vec_f32x3(&mut b, &[[1.0, 2.0, 3.0]]).unwrap();
        write_vec_f32x3(&mut b, &[]).unwrap();
        b.extend_from_slice(&0u32.to_le_bytes()); // colors
        b.extend_from_slice(&0u32.to_le_bytes()); // triangles
        if version == 2 {
            b.extend_from_slice(&0u32.to_le_bytes()); // UVs
            b.extend_from_slice(&0.25f32.to_le_bytes());
            b.extend_from_slice(&0u32.to_le_bytes()); // markers
            b.push(0); // deviations
            b.extend_from_slice(&0u32.to_le_bytes()); // cross-sections
        }
        b
    }

    #[test]
    fn preview_reads_legacy_and_skips_empty_nodes_and_reconstruction() {
        use std::io::Cursor;
        for v in [1, 2] {
            let p = preview::sample(Cursor::new(legacy_project(v))).unwrap().unwrap();
            assert_eq!(p.positions, [[1.0, 2.0, 3.0]]);
        }
        let mut project = RaptorProject::load(legacy_project(2).as_slice()).unwrap();
        let mut first = project.nodes[0].clone();
        first.id = 1;
        first.positions.clear();
        first.reconstruction = vec![3; 1 << 20];
        project.nodes.insert(0, first);
        project.nodes[1].positions = (0..200_000).map(|i| [i as f32, 1., 0.]).collect();
        let mut buf = vec![];
        project.save(&mut buf).unwrap();
        let p = preview::sample(Cursor::new(&buf)).unwrap().unwrap();
        assert_eq!(p.count, 200_000);
        assert!(p.positions.len() <= 65536 && p.positions.last().unwrap()[0] > 199_000.);
        assert!(preview::sample(Cursor::new(&buf[..100])).is_err());
        assert!(preview::sample(Cursor::new(b"not a project")).is_err());
    }

    #[test]
    fn preview_prefers_visible_scans_and_ignores_invalid_points() {
        let mut project = RaptorProject::load(legacy_project(2).as_slice()).unwrap();
        let mut cloud = project.nodes[0].clone();
        cloud.id = 42;
        cloud.positions.push([f32::NAN; 3]);
        project.nodes[0].kind = ProjectNodeKind::Mesh;
        project.nodes.push(cloud);
        for visible in [true, false] {
            project.nodes[1].visible = visible;
            let mut buf = Vec::new();
            project.save(&mut buf).unwrap();
            let sample = preview::sample(std::io::Cursor::new(buf)).unwrap().unwrap();
            assert_eq!(sample.kind == ProjectNodeKind::PointCloud, visible);
            assert_eq!(sample.positions, [[1.0, 2.0, 3.0]]);
        }
    }

    #[test]
    fn legacy_v1_v2_projects_load_without_inventing_fusion_history() {
        for version in [1, 2] {
            let p = RaptorProject::load(legacy_project(version).as_slice()).unwrap();
            assert_eq!(p.nodes[0].positions, vec![[1.0, 2.0, 3.0]]);
            assert_eq!(p.active_node_id, (version == 2).then_some(7));
            assert!(p.nodes[0].reconstruction.is_empty());
            assert!(p.nodes[0].quality.is_none());
            assert!(p.nodes[0].quads.is_empty());
        }
    }

    #[test]
    fn v3_rejects_misaligned_quality_and_out_of_bounds_quads() {
        let mut p = RaptorProject::load(legacy_project(2).as_slice()).unwrap();
        p.nodes[0].quality = Some(vec![0.2, 0.4]);
        let mut b = Vec::new();
        p.save(&mut b).unwrap();
        assert!(
            RaptorProject::load(b.as_slice()).is_err(),
            "quality must match the vertices"
        );
        p.nodes[0].quality = None;
        p.nodes[0].quads = vec![[0, 1, 2, 3]];
        b.clear();
        p.save(&mut b).unwrap();
        assert!(
            RaptorProject::load(b.as_slice()).is_err(),
            "quad indices must reference existing vertices"
        );
    }

    #[test]
    fn raptor_project_save_and_load_roundtrip() {
        let proj = RaptorProject {
            active_node_id: Some(2),
            nodes: vec![
                ProjectNode {
                    id: 1,
                    name: "Top_Scan".into(),
                    kind: ProjectNodeKind::PointCloud,
                    visible: true,
                    locked: false,
                    transform: [
                        [1.0, 0.0, 0.0, 0.0],
                        [0.0, 1.0, 0.0, 0.0],
                        [0.0, 0.0, 1.0, 0.0],
                        [10.0, -5.0, 0.0, 1.0],
                    ],
                    positions: vec![[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]],
                    normals: vec![[0.0, 0.0, 1.0], [0.0, 0.0, 1.0]],
                    colors: vec![[255, 0, 0], [0, 255, 0]],
                    indices: vec![],
                    uvs: vec![],
                    point_spacing_mm: 0.25,
                    markers: vec![ProjectMarker {
                        position_mm: [1.0, 2.0, 3.0],
                        normal: [0.0, 1.0, 0.0],
                        diameter_mm: 6.0,
                        visible: true,
                    }],
                    deviation_mm: Some(vec![0.05, -0.12]),
                    cross_section: vec![],
                    reconstruction: vec![],
                    quality: Some(vec![0.3, 0.9]),
                    quads: vec![],
                    iterations: vec![],
                },
                ProjectNode {
                    id: 2,
                    name: "Merged_Mesh".into(),
                    kind: ProjectNodeKind::Mesh,
                    visible: false,
                    locked: true,
                    transform: [
                        [1.0, 0.0, 0.0, 0.0],
                        [0.0, 1.0, 0.0, 0.0],
                        [0.0, 0.0, 1.0, 0.0],
                        [0.0, 0.0, 0.0, 1.0],
                    ],
                    positions: vec![
                        [0.0, 0.0, 0.0],
                        [1.0, 0.0, 0.0],
                        [0.0, 1.0, 0.0],
                        [1.0, 1.0, 0.0],
                    ],
                    normals: vec![],
                    colors: vec![],
                    indices: vec![[0, 1, 2]],
                    uvs: vec![[0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0]],
                    point_spacing_mm: 0.0,
                    markers: vec![],
                    deviation_mm: None,
                    cross_section: vec![],
                    reconstruction: vec![1, 2, 3],
                    quality: None,
                    quads: vec![[0, 1, 3, 2]],
                    iterations: vec![
                        ProjectIteration {
                            id: 1,
                            created_us: 42_000,
                            algorithm: "goal-mesh/1:DualContouring:Quads".into(),
                            calibration_ref: "CR-Scan Raptor FW 1.5.9".into(),
                            source_raw: Some("scan_01.raptor-raw".into()),
                            goals: [0.9, 0.3, 0.8, 0.7, 0.9, 0.5, 0.4, 0.1],
                            vertex_count: 1234,
                            face_count: 2200,
                            deviation_rms_mm: 0.021,
                            edge_dihedral_deg: 88.5,
                            detail: None,
                        },
                        ProjectIteration {
                            id: 2,
                            created_us: 99_000,
                            algorithm: "goal-mesh/1:SurfaceNets:Triangles".into(),
                            calibration_ref: "CR-Scan Raptor FW 1.5.9".into(),
                            source_raw: Some("scan_01.raptor-raw".into()),
                            goals: [0.2, 0.9, 0.6, 0.3, 0.6, 0.8, 0.9, 0.2],
                            vertex_count: 1100,
                            face_count: 2050,
                            deviation_rms_mm: 0.035,
                            edge_dihedral_deg: 61.2,
                            detail: None,
                        },
                    ],
                },
            ],
        };

        let mut buf = Vec::new();
        proj.save(&mut buf).unwrap();
        let loaded = RaptorProject::load(Cursor::new(buf)).unwrap();
        assert_eq!(proj, loaded);
    }
}

#[cfg(test)]
mod t13_migration_tests {
    use super::*;

    /// A version-3 project (reconstruction + quality + quads, NO iterations
    /// field) must load with an explicitly empty iteration history.
    #[test]
    fn t13_v3_project_without_iterations_loads_with_empty_history() {
        let mut b = PROJECT_MAGIC.to_vec();
        b.extend_from_slice(&3u32.to_le_bytes());
        b.extend_from_slice(&1u32.to_le_bytes()); // node count
        b.extend_from_slice(&0u64.to_le_bytes()); // active_node_id: none
        b.extend_from_slice(&7u64.to_le_bytes()); // id
        b.extend_from_slice(&3u32.to_le_bytes()); // name "old"
        b.extend_from_slice(b"old");
        b.extend_from_slice(&[1, 1, 0, 0]); // PointCloud, visible, !locked
        for col in 0..4 {
            for row in 0..4 {
                b.extend_from_slice(&(if col == row { 1.0f32 } else { 0.0 }).to_le_bytes());
            }
        }
        write_vec_f32x3(&mut b, &[[1.0, 2.0, 3.0]]).unwrap();
        write_vec_f32x3(&mut b, &[]).unwrap();
        b.extend_from_slice(&0u32.to_le_bytes()); // colors
        b.extend_from_slice(&0u32.to_le_bytes()); // triangles
        // v2 fields
        b.extend_from_slice(&0u32.to_le_bytes()); // UVs
        b.extend_from_slice(&0.25f32.to_le_bytes());
        b.extend_from_slice(&0u32.to_le_bytes()); // markers
        b.push(0); // deviations
        b.extend_from_slice(&0u32.to_le_bytes()); // cross-sections
        // v3 fields
        b.extend_from_slice(&0u64.to_le_bytes()); // reconstruction: empty blob
        b.push(0); // quality: absent
        b.extend_from_slice(&0u32.to_le_bytes()); // quads

        let p = RaptorProject::load(b.as_slice()).unwrap();
        assert_eq!(p.nodes.len(), 1);
        assert!(
            p.nodes[0].iterations.is_empty(),
            "v3 projects carry no iteration history — explicit empty, never invented"
        );
    }
}
