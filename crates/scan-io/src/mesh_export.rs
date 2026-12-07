//! Fast, zero-dependency binary PLY (point cloud / mesh) and binary STL exporters.

use std::io::{self, Write};

/// Write a binary little-endian PLY point cloud (`x y z` + optional `nx ny nz` + optional `r g b`).
pub fn write_ply_points<W: Write>(
    mut w: W,
    positions: &[[f32; 3]],
    normals: Option<&[[f32; 3]]>,
    colors: Option<&[[u8; 3]]>,
) -> io::Result<()> {
    if let Some(n) = normals
        && n.len() != positions.len()
    {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "normals length mismatch",
        ));
    }
    if let Some(c) = colors
        && c.len() != positions.len()
    {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "colors length mismatch",
        ));
    }

    writeln!(w, "ply")?;
    writeln!(w, "format binary_little_endian 1.0")?;
    writeln!(w, "element vertex {}", positions.len())?;
    writeln!(w, "property float x")?;
    writeln!(w, "property float y")?;
    writeln!(w, "property float z")?;
    if normals.is_some() {
        writeln!(w, "property float nx")?;
        writeln!(w, "property float ny")?;
        writeln!(w, "property float nz")?;
    }
    if colors.is_some() {
        writeln!(w, "property uchar red")?;
        writeln!(w, "property uchar green")?;
        writeln!(w, "property uchar blue")?;
    }
    writeln!(w, "end_header")?;

    for (i, p) in positions.iter().enumerate() {
        for &c in p {
            w.write_all(&c.to_le_bytes())?;
        }
        if let Some(ns) = normals {
            for &c in &ns[i] {
                w.write_all(&c.to_le_bytes())?;
            }
        }
        if let Some(cs) = colors {
            w.write_all(&cs[i])?;
        }
    }
    w.flush()
}

/// Write a binary little-endian STL triangle mesh.
pub fn write_stl_binary<W: Write>(
    mut w: W,
    vertices: &[[f32; 3]],
    indices: &[[u32; 3]],
) -> io::Result<()> {
    let mut header = [0u8; 80];
    let tag = b"CrealityRaptorReverse Binary STL";
    header[..tag.len()].copy_from_slice(tag);
    w.write_all(&header)?;
    w.write_all(&(indices.len() as u32).to_le_bytes())?;

    for &[i0, i1, i2] in indices {
        let v0 = vertices[i0 as usize];
        let v1 = vertices[i1 as usize];
        let v2 = vertices[i2 as usize];
        let normal = face_normal(v0, v1, v2);
        for v in [normal, v0, v1, v2] {
            for c in v {
                w.write_all(&c.to_le_bytes())?;
            }
        }
        w.write_all(&0u16.to_le_bytes())?;
    }
    w.flush()
}

fn face_normal(v0: [f32; 3], v1: [f32; 3], v2: [f32; 3]) -> [f32; 3] {
    let ux = v1[0] - v0[0];
    let uy = v1[1] - v0[1];
    let uz = v1[2] - v0[2];
    let vx = v2[0] - v0[0];
    let vy = v2[1] - v0[1];
    let vz = v2[2] - v0[2];
    let nx = uy * vz - uz * vy;
    let ny = uz * vx - ux * vz;
    let nz = ux * vy - uy * vx;
    let len = (nx * nx + ny * ny + nz * nz).sqrt();
    if len > 1e-12 {
        [nx / len, ny / len, nz / len]
    } else {
        [0.0, 0.0, 0.0]
    }
}

/// Write a Wavefront OBJ triangle mesh (with optional vertex normals).
pub fn write_obj_mesh<W: Write>(
    mut w: W,
    vertices: &[[f32; 3]],
    normals: Option<&[[f32; 3]]>,
    indices: &[[u32; 3]],
) -> io::Result<()> {
    writeln!(w, "# CrealityRaptorReverse OBJ export")?;
    for v in vertices {
        writeln!(w, "v {:.6} {:.6} {:.6}", v[0], v[1], v[2])?;
    }
    if let Some(ns) = normals {
        for n in ns {
            writeln!(w, "vn {:.6} {:.6} {:.6}", n[0], n[1], n[2])?;
        }
        for &[i0, i1, i2] in indices {
            writeln!(
                w,
                "f {}//{} {}//{} {}//{}",
                i0 + 1,
                i0 + 1,
                i1 + 1,
                i1 + 1,
                i2 + 1,
                i2 + 1
            )?;
        }
    } else {
        for &[i0, i1, i2] in indices {
            writeln!(w, "f {} {} {}", i0 + 1, i1 + 1, i2 + 1)?;
        }
    }
    w.flush()
}

/// Write a 2D cross-section point/polyline slice as standard ASCII DXF (CAD import ready).
pub fn write_dxf_cross_section<W: Write>(mut w: W, points_2d: &[[f64; 2]]) -> io::Result<()> {
    writeln!(w, "0\nSECTION\n2\nENTITIES")?;
    for p in points_2d {
        writeln!(
            w,
            "0\nPOINT\n8\nCROSS_SECTION\n10\n{:.6}\n20\n{:.6}\n30\n0.0",
            p[0], p[1]
        )?;
    }
    writeln!(w, "0\nENDSEC\n0\nEOF")?;
    w.flush()
}

/// Write a self-contained binary glTF 2.0 (`.glb`) triangle mesh (compatible with Blender,
/// Three.js, and standard 3D viewers).
pub fn write_glb_mesh<W: Write>(
    mut w: W,
    vertices: &[[f32; 3]],
    normals: Option<&[[f32; 3]]>,
    indices: &[[u32; 3]],
) -> io::Result<()> {
    let mut min_p = [f32::INFINITY; 3];
    let mut max_p = [f32::NEG_INFINITY; 3];
    for p in vertices {
        for k in 0..3 {
            min_p[k] = min_p[k].min(p[k]);
            max_p[k] = max_p[k].max(p[k]);
        }
    }
    if vertices.is_empty() {
        min_p = [0.0; 3];
        max_p = [0.0; 3];
    }

    let pos_bytes = vertices.len() * 12;
    let has_normals = normals.is_some_and(|n| n.len() == vertices.len());
    let nrm_bytes = if has_normals { vertices.len() * 12 } else { 0 };
    let idx_count = indices.len() * 3;
    let idx_bytes = idx_count * 4;

    let mut bin = Vec::with_capacity(pos_bytes + nrm_bytes + idx_bytes + 4);
    for p in vertices {
        for &c in p {
            bin.extend_from_slice(&c.to_le_bytes());
        }
    }
    let nrm_off = bin.len();
    if let Some(ns) = normals.filter(|_| has_normals) {
        for n in ns {
            for &c in n {
                bin.extend_from_slice(&c.to_le_bytes());
            }
        }
    }
    let idx_off = bin.len();
    for tri in indices {
        for &i in tri {
            bin.extend_from_slice(&i.to_le_bytes());
        }
    }
    while !bin.len().is_multiple_of(4) {
        bin.push(0);
    }

    let json = if has_normals {
        format!(
            r#"{{"asset":{{"version":"2.0","generator":"CrealityRaptorReverse"}},"scene":0,"scenes":[{{"nodes":[0]}}],"nodes":[{{"mesh":0}}],"meshes":[{{"primitives":[{{"attributes":{{"POSITION":0,"NORMAL":1}},"indices":2}}]}}],"buffers":[{{"byteLength":{}}}],"bufferViews":[{{"buffer":0,"byteOffset":0,"byteLength":{},"target":34962}},{{"buffer":0,"byteOffset":{},"byteLength":{},"target":34962}},{{"buffer":0,"byteOffset":{},"byteLength":{},"target":34963}}],"accessors":[{{"bufferView":0,"componentType":5126,"count":{},"type":"VEC3","min":[{},{},{}],"max":[{},{},{}]}},{{"bufferView":1,"componentType":5126,"count":{},"type":"VEC3"}},{{"bufferView":2,"componentType":5125,"count":{},"type":"SCALAR"}}]}}"#,
            bin.len(),
            pos_bytes,
            nrm_off,
            nrm_bytes,
            idx_off,
            idx_bytes,
            vertices.len(),
            min_p[0],
            min_p[1],
            min_p[2],
            max_p[0],
            max_p[1],
            max_p[2],
            vertices.len(),
            idx_count
        )
    } else {
        format!(
            r#"{{"asset":{{"version":"2.0","generator":"CrealityRaptorReverse"}},"scene":0,"scenes":[{{"nodes":[0]}}],"nodes":[{{"mesh":0}}],"meshes":[{{"primitives":[{{"attributes":{{"POSITION":0}},"indices":1}}]}}],"buffers":[{{"byteLength":{}}}],"bufferViews":[{{"buffer":0,"byteOffset":0,"byteLength":{},"target":34962}},{{"buffer":0,"byteOffset":{},"byteLength":{},"target":34963}}],"accessors":[{{"bufferView":0,"componentType":5126,"count":{},"type":"VEC3","min":[{},{},{}],"max":[{},{},{}]}},{{"bufferView":1,"componentType":5125,"count":{},"type":"SCALAR"}}]}}"#,
            bin.len(),
            pos_bytes,
            idx_off,
            idx_bytes,
            vertices.len(),
            min_p[0],
            min_p[1],
            min_p[2],
            max_p[0],
            max_p[1],
            max_p[2],
            idx_count
        )
    };

    let mut json_bytes = json.into_bytes();
    while !json_bytes.len().is_multiple_of(4) {
        json_bytes.push(b' ');
    }

    let total_len = 12 + 8 + json_bytes.len() + 8 + bin.len();
    w.write_all(b"glTF")?;
    w.write_all(&2u32.to_le_bytes())?;
    w.write_all(&(total_len as u32).to_le_bytes())?;
    // JSON chunk
    w.write_all(&(json_bytes.len() as u32).to_le_bytes())?;
    w.write_all(&0x4E4F_534Au32.to_le_bytes())?; // "JSON"
    w.write_all(&json_bytes)?;
    // BIN chunk
    w.write_all(&(bin.len() as u32).to_le_bytes())?;
    w.write_all(&0x004E_4942u32.to_le_bytes())?; // "BIN\0"
    w.write_all(&bin)?;
    w.flush()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn binary_ply_header_and_size() {
        let pts = [[1.0f32, 2.0, 3.0], [4.0, 5.0, 6.0]];
        let cols = [[255u8, 0, 128], [0, 255, 64]];
        let mut out = Vec::new();
        write_ply_points(&mut out, &pts, None, Some(&cols)).unwrap();
        let marker = b"end_header\n";
        let pos = out.windows(marker.len()).position(|w| w == marker).unwrap();
        let body_len = out.len() - (pos + marker.len());
        assert_eq!(body_len, 2 * (12 + 3));
    }

    #[test]
    fn binary_stl_size() {
        let verts = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        let tris = [[0, 1, 2]];
        let mut out = Vec::new();
        write_stl_binary(&mut out, &verts, &tris).unwrap();
        assert_eq!(out.len(), 80 + 4 + 50);
    }

    #[test]
    fn binary_glb_magic_and_total_length() {
        let verts = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        let nrms = [[0.0, 0.0, 1.0]; 3];
        let tris = [[0, 1, 2]];
        let mut out = Vec::new();
        write_glb_mesh(&mut out, &verts, Some(&nrms), &tris).unwrap();
        assert_eq!(&out[0..4], b"glTF");
        let declared = u32::from_le_bytes([out[8], out[9], out[10], out[11]]) as usize;
        assert_eq!(declared, out.len());
    }
}
