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
}
