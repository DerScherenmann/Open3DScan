//! Exact binary XYZ + normal layout observed in Windows result files.
use super::*;
use std::io::BufRead;

pub struct Cloud {
    pub count: usize,
    reader: BufReader<File>,
}
impl Cloud {
    pub fn open(path: &Path) -> io::Result<Self> {
        let file = File::open(path)?;
        let len = file.metadata()?.len();
        let mut reader = BufReader::new(file);
        let mut header = String::new();
        let mut limited = (&mut reader).take(8192);
        loop {
            if limited.read_line(&mut header)? == 0 {
                return Err(invalid("PLY-Header fehlt oder zu lang"));
            }
            if header.ends_with("end_header\n") || header.ends_with("end_header\r\n") {
                break;
            }
        }
        let mut lines = header.lines().filter(|l| !l.starts_with("comment "));
        let mut expect = |s: &str| {
            if lines.next() == Some(s) {
                Ok(())
            } else {
                Err(invalid(format!("PLY: erwartet {s}")))
            }
        };
        expect("ply")?;
        expect("format binary_little_endian 1.0")?;
        let number = |line: &str, prefix: &str| {
            line.strip_prefix(prefix)
                .and_then(|n| n.parse::<u32>().ok())
                .ok_or_else(|| invalid(format!("PLY: erwartet {prefix}<Anzahl>")))
        };
        let count = number(lines.next().unwrap_or_default(), "element vertex ")?;
        for field in ["x", "y", "z", "nx", "ny", "nz"] {
            if lines.next() != Some(format!("property float {field}").as_str()) {
                return Err(invalid("PLY: float XYZ und Normalen erforderlich"));
            }
        }
        // Face records are not imported. The observed trailer is 13 bytes per triangle.
        let faces = match lines.next() {
            Some("end_header") => 0,
            Some(line) => {
                let n = number(line, "element face ")?;
                if lines.next() != Some("property list uchar int vertex_indices")
                    || lines.next() != Some("end_header")
                {
                    return Err(invalid("PLY: unbekanntes Flächenformat"));
                }
                n
            }
            None => return Err(invalid("PLY: Header unvollständig")),
        };
        if count == 0 || len != header.len() as u64 + 24 * u64::from(count) + 13 * u64::from(faces)
        {
            return Err(invalid("PLY: leer oder falsche Dateilänge"));
        }
        Ok(Self {
            count: count as usize,
            reader,
        })
    }
    pub fn node(mut self, id: u64, name: String) -> io::Result<ProjectNode> {
        let mut positions = Vec::with_capacity(self.count);
        let mut normals = Vec::with_capacity(self.count);
        for _ in 0..self.count {
            let mut bytes = [0; 24];
            self.reader.read_exact(&mut bytes)?;
            let [x, y, z, nx, ny, nz] = std::array::from_fn(|i| {
                f32::from_le_bytes(bytes[i * 4..i * 4 + 4].try_into().unwrap())
            });
            if ![x, y, z, nx, ny, nz].into_iter().all(f32::is_finite) {
                return Err(invalid(format!("{name}: nicht endlicher Wert")));
            }
            positions.push([x, y, z]);
            normals.push([nx, ny, nz]);
        }
        Ok(ProjectNode {
            id,
            name,
            kind: ProjectNodeKind::PointCloud,
            visible: true,
            locked: false,
            // No registration inferred. Leave the model coordinates untouched.
            transform: [
                [1., 0., 0., 0.],
                [0., 1., 0., 0.],
                [0., 0., 1., 0.],
                [0., 0., 0., 1.],
            ],
            positions,
            normals,
            colors: vec![],
            indices: vec![],
            uvs: vec![],
            point_spacing_mm: 0.,
            markers: vec![],
            deviation_mm: None,
            cross_section: vec![],
            reconstruction: vec![],
            quality: None,
            quads: vec![],
            iterations: vec![],
        })
    }
}
