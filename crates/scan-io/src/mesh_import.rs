//! Importers for binary/ASCII PLY point clouds, binary STL meshes, and Wavefront OBJ meshes.

use std::io::{self, BufRead, BufReader, Read};

#[derive(Debug, Clone, Default)]
pub struct ImportedPointCloud {
    pub positions: Vec<[f32; 3]>,
    pub normals: Option<Vec<[f32; 3]>>,
    pub colors: Option<Vec<[u8; 3]>>,
}

#[derive(Debug, Clone, Default)]
pub struct ImportedMesh {
    pub vertices: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub indices: Vec<[u32; 3]>,
}

/// Read a binary little-endian or ASCII PLY point cloud (`x, y, z` + optional `nx, ny, nz` + `r, g, b`).
pub fn read_ply_points<R: Read>(reader: R) -> io::Result<ImportedPointCloud> {
    let mut br = BufReader::new(reader);
    let mut is_binary_le = false;
    let mut is_ascii = false;
    let mut vertex_count = 0usize;
    let mut in_vertex_elem = false;
    let mut props: Vec<(String, String)> = Vec::new();

    loop {
        let mut line = String::new();
        if br.read_line(&mut line)? == 0 {
            return Err(io::Error::new(
                io::ErrorKind::UnexpectedEof,
                "unterminated PLY header",
            ));
        }
        let trimmed = line.trim();
        if trimmed == "end_header" {
            break;
        }
        let parts: Vec<&str> = trimmed.split_whitespace().collect();
        if parts.is_empty() {
            continue;
        }
        match parts[0] {
            "format" if parts.len() >= 2 => {
                if parts[1] == "binary_little_endian" {
                    is_binary_le = true;
                } else if parts[1] == "ascii" {
                    is_ascii = true;
                }
            }
            "element" if parts.len() >= 3 => {
                in_vertex_elem = parts[1] == "vertex";
                if in_vertex_elem {
                    vertex_count = parts[2].parse().unwrap_or(0);
                }
            }
            "property" if in_vertex_elem && parts.len() >= 3 => {
                props.push((parts[1].to_string(), parts[2].to_string()));
            }
            _ => {}
        }
    }

    if !is_binary_le && !is_ascii {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "unsupported PLY format (expected binary_little_endian or ascii)",
        ));
    }

    let has_normals = props.iter().any(|(_, n)| n == "nx");
    let has_colors = props.iter().any(|(_, n)| n == "red");

    let mut positions = Vec::with_capacity(vertex_count);
    let mut normals = has_normals.then(|| Vec::with_capacity(vertex_count));
    let mut colors = has_colors.then(|| Vec::with_capacity(vertex_count));

    if is_binary_le {
        let mut buf4 = [0u8; 4];
        let mut buf8 = [0u8; 8];
        let mut buf1 = [0u8; 1];
        for _ in 0..vertex_count {
            let mut p = [0.0f32; 3];
            let mut n = [0.0f32; 3];
            let mut c = [200u8; 3];
            for (ty, name) in &props {
                let fval = match ty.as_str() {
                    "float" | "float32" => {
                        br.read_exact(&mut buf4)?;
                        f32::from_le_bytes(buf4)
                    }
                    "double" | "float64" => {
                        br.read_exact(&mut buf8)?;
                        f64::from_le_bytes(buf8) as f32
                    }
                    "uchar" | "uint8" => {
                        br.read_exact(&mut buf1)?;
                        buf1[0] as f32
                    }
                    "int" | "int32" | "uint" | "uint32" => {
                        br.read_exact(&mut buf4)?;
                        i32::from_le_bytes(buf4) as f32
                    }
                    _ => {
                        br.read_exact(&mut buf4)?;
                        0.0
                    }
                };
                match name.as_str() {
                    "x" => p[0] = fval,
                    "y" => p[1] = fval,
                    "z" => p[2] = fval,
                    "nx" => n[0] = fval,
                    "ny" => n[1] = fval,
                    "nz" => n[2] = fval,
                    "red" => c[0] = fval.clamp(0.0, 255.0) as u8,
                    "green" => c[1] = fval.clamp(0.0, 255.0) as u8,
                    "blue" => c[2] = fval.clamp(0.0, 255.0) as u8,
                    _ => {}
                }
            }
            positions.push(p);
            if let Some(ref mut ns) = normals {
                ns.push(n);
            }
            if let Some(ref mut cs) = colors {
                cs.push(c);
            }
        }
    } else {
        for _ in 0..vertex_count {
            let mut line = String::new();
            br.read_line(&mut line)?;
            let vals: Vec<&str> = line.split_whitespace().collect();
            let mut p = [0.0f32; 3];
            let mut n = [0.0f32; 3];
            let mut c = [200u8; 3];
            for (idx, (_, name)) in props.iter().enumerate() {
                let Some(tok) = vals.get(idx) else { continue };
                let fval: f32 = tok.parse().unwrap_or(0.0);
                match name.as_str() {
                    "x" => p[0] = fval,
                    "y" => p[1] = fval,
                    "z" => p[2] = fval,
                    "nx" => n[0] = fval,
                    "ny" => n[1] = fval,
                    "nz" => n[2] = fval,
                    "red" => c[0] = fval.clamp(0.0, 255.0) as u8,
                    "green" => c[1] = fval.clamp(0.0, 255.0) as u8,
                    "blue" => c[2] = fval.clamp(0.0, 255.0) as u8,
                    _ => {}
                }
            }
            positions.push(p);
            if let Some(ref mut ns) = normals {
                ns.push(n);
            }
            if let Some(ref mut cs) = colors {
                cs.push(c);
            }
        }
    }

    Ok(ImportedPointCloud {
        positions,
        normals,
        colors,
    })
}

/// Read a binary little-endian STL file into an [`ImportedMesh`].
pub fn read_stl_binary<R: Read>(mut r: R) -> io::Result<ImportedMesh> {
    let mut header = [0u8; 80];
    r.read_exact(&mut header)?;
    let mut count_buf = [0u8; 4];
    r.read_exact(&mut count_buf)?;
    let tri_count = u32::from_le_bytes(count_buf) as usize;

    let mut vertices = Vec::with_capacity(tri_count * 3);
    let mut normals = Vec::with_capacity(tri_count * 3);
    let mut indices = Vec::with_capacity(tri_count);
    let mut rec = [0u8; 50];

    let f = |b: &[u8], off: usize| -> f32 {
        f32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
    };

    for _ in 0..tri_count {
        r.read_exact(&mut rec)?;
        let n = [f(&rec, 0), f(&rec, 4), f(&rec, 8)];
        let base = vertices.len() as u32;
        for k in 0..3 {
            let off = 12 + k * 12;
            vertices.push([f(&rec, off), f(&rec, off + 4), f(&rec, off + 8)]);
            normals.push(n);
        }
        indices.push([base, base + 1, base + 2]);
    }

    Ok(ImportedMesh {
        vertices,
        normals,
        indices,
    })
}

/// Read a Wavefront OBJ mesh (supports triangles, quads, and n-gons via fan triangulation).
pub fn read_obj_mesh<R: Read>(reader: R) -> io::Result<ImportedMesh> {
    let br = BufReader::new(reader);
    let mut vertices = Vec::new();
    let mut normals = Vec::new();
    let mut indices = Vec::new();

    for line in br.lines() {
        let line = line?;
        let t = line.trim();
        if t.is_empty() || t.starts_with('#') {
            continue;
        }
        let parts: Vec<&str> = t.split_whitespace().collect();
        match parts[0] {
            "v" if parts.len() >= 4 => {
                let x = parts[1].parse().unwrap_or(0.0);
                let y = parts[2].parse().unwrap_or(0.0);
                let z = parts[3].parse().unwrap_or(0.0);
                vertices.push([x, y, z]);
            }
            "vn" if parts.len() >= 4 => {
                let x = parts[1].parse().unwrap_or(0.0);
                let y = parts[2].parse().unwrap_or(0.0);
                let z = parts[3].parse().unwrap_or(0.0);
                normals.push([x, y, z]);
            }
            "f" if parts.len() >= 4 => {
                let mut face_idx = Vec::with_capacity(parts.len() - 1);
                for tok in &parts[1..] {
                    let v_str = tok.split('/').next().unwrap_or("0");
                    if let Ok(raw_i) = v_str.parse::<i64>() {
                        let resolved = if raw_i > 0 {
                            (raw_i - 1) as u32
                        } else {
                            (vertices.len() as i64 + raw_i).max(0) as u32
                        };
                        face_idx.push(resolved);
                    }
                }
                for k in 1..(face_idx.len().saturating_sub(1)) {
                    indices.push([face_idx[0], face_idx[k], face_idx[k + 1]]);
                }
            }
            _ => {}
        }
    }

    Ok(ImportedMesh {
        vertices,
        normals,
        indices,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh_export::{write_obj_mesh, write_ply_points, write_stl_binary};
    use std::io::Cursor;

    #[test]
    fn ply_stl_obj_roundtrips() {
        let pts = [[1.0f32, 2.0, 3.0], [4.0, 5.0, 6.0], [7.0, 8.0, 9.0]];
        let cols = [[10u8, 20, 30], [40, 50, 60], [70, 80, 90]];
        let mut ply_buf = Vec::new();
        write_ply_points(&mut ply_buf, &pts, None, Some(&cols)).unwrap();
        let cloud = read_ply_points(Cursor::new(ply_buf)).unwrap();
        assert_eq!(cloud.positions, pts);
        assert_eq!(cloud.colors.unwrap(), cols);

        let tris = [[0u32, 1, 2]];
        let mut stl_buf = Vec::new();
        write_stl_binary(&mut stl_buf, &pts, &tris).unwrap();
        let stl = read_stl_binary(Cursor::new(stl_buf)).unwrap();
        assert_eq!(stl.indices.len(), 1);
        assert_eq!(stl.vertices[2], [7.0, 8.0, 9.0]);

        let mut obj_buf = Vec::new();
        write_obj_mesh(&mut obj_buf, &pts, None, &tris).unwrap();
        let obj = read_obj_mesh(Cursor::new(obj_buf)).unwrap();
        assert_eq!(obj.vertices.len(), 3);
        assert_eq!(obj.indices, tris);
    }
}
