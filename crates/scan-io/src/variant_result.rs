//! Canonical typed geometry content identity (not appearance/UV identity).
use sha2::{Digest, Sha256};
use std::io;
fn bad() -> io::Error {
    io::Error::new(
        io::ErrorKind::InvalidData,
        "invalid archived result geometry",
    )
}
pub struct ResultMesh<'a> {
    pub positions: &'a [[f32; 3]],
    pub normals: &'a [[f32; 3]],
    pub triangles: &'a [[u32; 3]],
    pub quads: &'a [[u32; 4]],
    pub deviation: Option<&'a [f32]>,
}
impl ResultMesh<'_> {
    pub fn digest(&self) -> io::Result<[u8; 32]> {
        if self.normals.len() != self.positions.len()
            || self
                .deviation
                .is_some_and(|d| !d.is_empty() && d.len() != self.positions.len())
        {
            return Err(bad());
        }
        let mut h = Sha256::new();
        h.update(b"RAPTVARRES2");
        for n in [
            self.positions.len(),
            self.normals.len(),
            self.triangles.len(),
            self.quads.len(),
        ] {
            h.update((n as u64).to_le_bytes());
        }
        // Project storage normalizes empty options. All NaNs mean unknown deviation.
        let deviation = self.deviation.filter(|d| !d.is_empty());
        h.update([u8::from(deviation.is_some())]);
        if let Some(d) = deviation {
            h.update((d.len() as u64).to_le_bytes());
        }
        for v in self.positions.iter().chain(self.normals).flatten() {
            if !v.is_finite() {
                return Err(bad());
            }
            h.update(v.to_le_bytes());
        }
        for i in self
            .triangles
            .iter()
            .flatten()
            .chain(self.quads.iter().flatten())
        {
            if *i as usize >= self.positions.len() {
                return Err(bad());
            }
            h.update(i.to_le_bytes());
        }
        if let Some(d) = deviation {
            for v in d {
                if v.is_infinite() {
                    return Err(bad());
                }
                h.update(if v.is_nan() {
                    0x7fc00000u32.to_le_bytes()
                } else {
                    v.to_le_bytes()
                });
            }
        }
        Ok(h.finalize().into())
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn unknown_deviation_and_empty_options_are_canonical() {
        let positions = [[0.0, 1.0, 2.0]];
        let normals = [[0.0, 0.0, 1.0]];
        let d1 = [f32::NAN];
        let d2 = [f32::from_bits(0xffc01234)];
        let mut m = ResultMesh {
            positions: &positions,
            normals: &normals,
            triangles: &[],
            quads: &[],
            deviation: Some(&d1),
        };
        let a = m.digest().unwrap();
        m.deviation = Some(&d2);
        assert_eq!(a, m.digest().unwrap());
        m.deviation = None;
        let b = m.digest().unwrap();
        assert_ne!(a, b);
        m.deviation = Some(&[]);
        assert_eq!(b, m.digest().unwrap());
        m.deviation = Some(&[f32::INFINITY]);
        assert!(m.digest().is_err());
        m.deviation = None;
        m.triangles = &[[0, 0, 1]];
        assert!(m.digest().is_err());
    }
}
