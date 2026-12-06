//! Multi-scan `.raptor-proj` binary project container for saving & restoring full
//! scanning sessions (multiple point clouds, fused meshes, poses, and visibility flags).

use std::io::{self, Read, Write};

pub const PROJECT_MAGIC: &[u8; 8] = b"RAPTPRJ1";
pub const PROJECT_VERSION: u32 = 1;

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProjectNodeKind {
    PointCloud = 1,
    Mesh = 2,
    CadReference = 3,
}

impl ProjectNodeKind {
    fn from_u8(v: u8) -> Option<Self> {
        match v {
            1 => Some(Self::PointCloud),
            2 => Some(Self::Mesh),
            3 => Some(Self::CadReference),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct ProjectNode {
    pub id: u64,
    pub name: String,
    pub kind: ProjectNodeKind,
    pub visible: bool,
    /// Column-major 4x4 model matrix.
    pub transform: [[f32; 4]; 4],
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub colors: Vec<[u8; 3]>,
    pub indices: Vec<[u32; 3]>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct RaptorProject {
    pub nodes: Vec<ProjectNode>,
}

impl RaptorProject {
    pub fn save<W: Write>(&self, mut w: W) -> io::Result<()> {
        w.write_all(PROJECT_MAGIC)?;
        w.write_all(&PROJECT_VERSION.to_le_bytes())?;
        w.write_all(&(self.nodes.len() as u32).to_le_bytes())?;

        for node in &self.nodes {
            w.write_all(&node.id.to_le_bytes())?;
            let name_bytes = node.name.as_bytes();
            w.write_all(&(name_bytes.len() as u32).to_le_bytes())?;
            w.write_all(name_bytes)?;
            w.write_all(&[node.kind as u8, u8::from(node.visible), 0, 0])?;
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
        if ver != PROJECT_VERSION {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("unsupported .raptor-proj version {ver}"),
            ));
        }
        let node_count = read_u32(&mut r)? as usize;
        let mut nodes = Vec::with_capacity(node_count);

        for _ in 0..node_count {
            let mut id_b = [0u8; 8];
            r.read_exact(&mut id_b)?;
            let id = u64::from_le_bytes(id_b);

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

            nodes.push(ProjectNode {
                id,
                name,
                kind,
                visible,
                transform,
                positions,
                normals,
                colors,
                indices,
            });
        }

        Ok(Self { nodes })
    }
}

fn read_u32<R: Read>(r: &mut R) -> io::Result<u32> {
    let mut b = [0u8; 4];
    r.read_exact(&mut b)?;
    Ok(u32::from_le_bytes(b))
}

fn read_f32<R: Read>(r: &mut R) -> io::Result<f32> {
    let mut b = [0u8; 4];
    r.read_exact(&mut b)?;
    Ok(f32::from_le_bytes(b))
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
            nodes: vec![
                ProjectNode {
                    id: 1,
                    name: "Top_Scan".into(),
                    kind: ProjectNodeKind::PointCloud,
                    visible: true,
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
                },
                ProjectNode {
                    id: 2,
                    name: "Merged_Mesh".into(),
                    kind: ProjectNodeKind::Mesh,
                    visible: false,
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
                },
            ],
        };

        let mut buf = Vec::new();
        proj.save(&mut buf).unwrap();
        let loaded = RaptorProject::load(Cursor::new(buf)).unwrap();
        assert_eq!(proj, loaded);
    }
}
