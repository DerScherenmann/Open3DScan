use super::{FrameDerived, io};

/// Matched stripe in the active calibration, not a display ordinal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LaserSample {
    /// Absolute IR2 stripe reprojection residual in pixels, never a metric sigma.
    pub match_error_px: f32,
    pub plane_index: u8,
    pub row: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Registration {
    Unavailable = 0,
    Marker = 1,
    Geometry = 2,
}

/// v3, bit 2: seven-line stereo capture before working-volume/line selection.
/// IR1 sequence/time and optical coordinates live in the enclosing frame.
#[derive(Clone, Debug, PartialEq)]
pub struct LaserEvidence {
    pub calibration_sha256: [u8; 32],
    pub ir2_seq: u32,
    pub ir2_timestamp_us: i64,
    pub registration: Registration,
    pub samples: Vec<LaserSample>,
}

impl LaserEvidence {
    fn validate(&self, frame: &FrameDerived, kind: io::ErrorKind) -> io::Result<()> {
        let accepted = self.registration != Registration::Unavailable;
        if self.samples.len() != frame.points.len()
            || self
                .samples
                .iter()
                .any(|s| !s.match_error_px.is_finite() || s.match_error_px < 0.)
            || frame.tracking_quality != u8::from(accepted) as f32
            || !frame.sigmas_mm.is_empty()
            || !frame.normals.is_empty()
        {
            return Err(io::Error::new(kind, "inconsistent laser evidence"));
        }
        Ok(())
    }
    pub(super) fn append(&self, frame: &FrameDerived, p: &mut Vec<u8>) -> io::Result<()> {
        self.validate(frame, io::ErrorKind::InvalidInput)?;
        p.extend_from_slice(&self.calibration_sha256);
        p.extend_from_slice(&self.ir2_seq.to_le_bytes());
        p.extend_from_slice(&self.ir2_timestamp_us.to_le_bytes());
        p.push(self.registration as u8);
        for sample in &self.samples {
            p.push(sample.plane_index);
            p.extend_from_slice(&sample.row.to_le_bytes());
            p.extend_from_slice(&sample.match_error_px.to_le_bytes());
        }
        Ok(())
    }
    pub(super) fn decode(frame: &FrameDerived, p: &[u8]) -> io::Result<Self> {
        if p.len() != 45 + 9 * frame.points.len() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "invalid laser evidence length",
            ));
        }
        let registration = match p[44] {
            0 => Registration::Unavailable,
            1 => Registration::Marker,
            2 => Registration::Geometry,
            _ => {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "invalid registration source",
                ));
            }
        };
        let value = Self {
            calibration_sha256: p[..32].try_into().unwrap(),
            ir2_seq: u32::from_le_bytes(p[32..36].try_into().unwrap()),
            ir2_timestamp_us: i64::from_le_bytes(p[36..44].try_into().unwrap()),
            registration,
            samples: p[45..]
                .as_chunks::<9>()
                .0
                .iter()
                .map(|s| LaserSample {
                    plane_index: s[0],
                    row: u32::from_le_bytes(s[1..5].try_into().unwrap()),
                    match_error_px: f32::from_le_bytes(s[5..].try_into().unwrap()),
                })
                .collect(),
        };
        value.validate(frame, io::ErrorKind::InvalidData)?;
        Ok(value)
    }
}
