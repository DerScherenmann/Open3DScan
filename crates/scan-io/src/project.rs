//! Multi-scan `.raptor-proj` binary project container for saving & restoring full
//! scanning sessions (multiple point clouds, fused meshes, CAD references,
//! cross-sections, 3D markers, poses/transforms, UVs, deviations, and visibility flags).

use std::io::{self, Read, Write};

pub const PROJECT_MAGIC: &[u8; 8] = b"RAPTPRJ1";
pub const PROJECT_VERSION: u32 = 2;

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
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct RaptorProject {
    pub active_node_id: Option<u64>,
    pub nodes: Vec<ProjectNode>,
}

impl RaptorProject {
    pub fn save<W: Write>(&self, mut w: W) -> io::Result<()> {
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
        if ver != 1 && ver != PROJECT_VERSION {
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
            });
        }

        Ok(Self {
            active_node_id,
            nodes,
        })
    }
}

fn read_u32<R: Read>(r: &mut R) -> io::Result<u32> {
    let mut b = [0u8; 4];
    r.read_exact(&mut b)?;
    Ok(u32::from_le_bytes(b))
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
                    positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                    normals: vec![],
                    colors: vec![],
                    indices: vec![[0, 1, 2]],
                    uvs: vec![[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]],
                    point_spacing_mm: 0.0,
                    markers: vec![],
                    deviation_mm: None,
                    cross_section: vec![],
                },
            ],
        };

        let mut buf = Vec::new();
        proj.save(&mut buf).unwrap();
        let loaded = RaptorProject::load(Cursor::new(buf)).unwrap();
        assert_eq!(proj, loaded);
    }
}
