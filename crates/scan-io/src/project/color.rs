//! Capture-owned images, not point attributes. Geometry edits never resample them.
use super::{read_f32, read_i64, read_u32, read_u64};
use sha2::{Digest, Sha256};
use std::collections::HashSet;
use std::io::{self, Read, Write};
use std::sync::Arc;

const MAGIC: &[u8; 8] = b"RAPTRGB1";
const MAX_FRAMES: usize = 4096;
const MAX_IMAGE: usize = 32 * 1024 * 1024;
const MAX_TOTAL: usize = 512 * 1024 * 1024;

/// Packed rows, no padding. Preserve native YUYV, including chroma shared by each pair.
#[derive(Debug, Clone, PartialEq)]
pub enum ColorPixels {
    Rgb8(Arc<[u8]>),
    Yuyv422(Arc<[u8]>),
}

/// Independent color observation. A missing exposure timestamp is NOT a synced frame.
#[derive(Debug, Clone, PartialEq)]
pub struct ColorKeyframe {
    /// Immutable capture identity, not a mutable scene node or point index.
    pub source_id: [u8; 32],
    pub frame_id: u64,
    pub host_timestamp_us: i64,
    /// Exposure onset mapped onto the capture's monotonic clock, only if verified.
    pub exposure_start_us: Option<i64>,
    pub exposure_us: Option<u32>,
    /// Measured optical pulse duration, not a command or an acknowledgement.
    pub white_pulse_us: Option<u32>,
    pub calibration_sha256: Option<[u8; 32]>,
    /// RGB-optical to original capture coordinates: unit quaternion xyzw, then xyz mm.
    pub camera_to_source: Option<[f32; 7]>,
    /// Relative image confidence [0,1], never a geometric weight or visibility test.
    pub color_confidence: Option<f32>,
    pub width: u32,
    pub height: u32,
    pub pixels: ColorPixels,
}

fn invalid() -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, "invalid RGB keyframe archive")
}

fn image_len(width: u32, height: u32, format: u8) -> io::Result<usize> {
    let bpp = match format {
        1 => 3,
        2 if width.is_multiple_of(2) => 2,
        _ => return Err(invalid()),
    };
    (width as usize)
        .checked_mul(height as usize)
        .and_then(|n| n.checked_mul(bpp))
        .filter(|n| (1..=MAX_IMAGE).contains(n))
        .ok_or_else(invalid)
}

impl ColorKeyframe {
    fn packed(&self) -> (u8, &[u8]) {
        match &self.pixels {
            ColorPixels::Rgb8(data) => (1, data),
            ColorPixels::Yuyv422(data) => (2, data),
        }
    }

    fn valid(&self) -> bool {
        self.source_id != [0; 32]
            && self.calibration_sha256 != Some([0; 32])
            && self.exposure_us != Some(0)
            && self.white_pulse_us != Some(0)
            && self
                .color_confidence
                .is_none_or(|q| (0.0..=1.0).contains(&q))
            && self.camera_to_source.is_none_or(|p| {
                p.iter().all(|v| v.is_finite())
                    && (p[..4].iter().map(|x| x * x).sum::<f32>() - 1.).abs() <= 1e-4
            })
    }

    fn header(&self) -> Vec<u8> {
        let mut h = Vec::with_capacity(144);
        h.extend(self.source_id);
        h.extend(self.frame_id.to_le_bytes());
        h.extend(self.host_timestamp_us.to_le_bytes());
        h.extend(self.width.to_le_bytes());
        h.extend(self.height.to_le_bytes());
        h.push(self.packed().0);
        let flags = h.len();
        h.push(0);
        let mut optional = |bit, data: &[u8]| {
            h[flags] |= bit;
            h.extend_from_slice(data);
        };
        if let Some(t) = self.exposure_start_us {
            optional(1, &t.to_le_bytes());
        }
        if let Some(t) = self.exposure_us {
            optional(2, &t.to_le_bytes());
        }
        if let Some(t) = self.white_pulse_us {
            optional(4, &t.to_le_bytes());
        }
        if let Some(hash) = self.calibration_sha256 {
            optional(8, &hash);
        }
        if let Some(pose) = self.camera_to_source {
            optional(16, pose.map(f32::to_le_bytes).as_flattened());
        }
        if let Some(q) = self.color_confidence {
            optional(32, &q.to_le_bytes());
        }
        h
    }
}

pub(super) fn validate(frames: &[ColorKeyframe]) -> io::Result<()> {
    let mut ids = HashSet::new();
    let mut remaining = MAX_TOTAL;
    if frames.len() > MAX_FRAMES {
        return Err(invalid());
    }
    for f in frames {
        let (format, bytes) = f.packed();
        if !f.valid()
            || !ids.insert((f.source_id, f.frame_id))
            || bytes.len() != image_len(f.width, f.height, format)?
        {
            return Err(invalid());
        }
        remaining = remaining.checked_sub(bytes.len()).ok_or_else(invalid)?;
    }
    Ok(())
}

pub(super) fn write(w: &mut impl Write, frames: &[ColorKeyframe]) -> io::Result<()> {
    w.write_all(MAGIC)?;
    w.write_all(&(frames.len() as u32).to_le_bytes())?;
    for frame in frames {
        let header = frame.header();
        let pixels = frame.packed().1;
        w.write_all(&header)?;
        w.write_all(pixels)?;
        w.write_all(
            &Sha256::new()
                .chain_update(header)
                .chain_update(pixels)
                .finalize(),
        )?;
    }
    Ok(())
}

fn bytes<const N: usize>(r: &mut impl Read) -> io::Result<[u8; N]> {
    let mut b = [0; N];
    r.read_exact(&mut b)?;
    Ok(b)
}

pub(super) fn read(r: &mut impl Read) -> io::Result<Vec<ColorKeyframe>> {
    if &bytes::<8>(r)? != MAGIC {
        return Err(invalid());
    }
    let count = read_u32(r)? as usize;
    if !(1..=MAX_FRAMES).contains(&count) {
        return Err(invalid());
    }
    let mut frames = Vec::with_capacity(count);
    let mut remaining = MAX_TOTAL;
    for _ in 0..count {
        let source_id = bytes(r)?;
        let frame_id = read_u64(r)?;
        let host_timestamp_us = read_i64(r)?;
        let width = read_u32(r)?;
        let height = read_u32(r)?;
        let [format, flags] = bytes(r)?;
        if flags & !63 != 0 {
            return Err(invalid());
        }
        let size = image_len(width, height, format)?;
        remaining = remaining.checked_sub(size).ok_or_else(invalid)?;
        let exposure_start_us = (flags & 1 != 0).then(|| read_i64(r)).transpose()?;
        let exposure_us = (flags & 2 != 0).then(|| read_u32(r)).transpose()?;
        let white_pulse_us = (flags & 4 != 0).then(|| read_u32(r)).transpose()?;
        let calibration_sha256 = (flags & 8 != 0).then(|| bytes(r)).transpose()?;
        let camera_to_source = if flags & 16 != 0 {
            let mut pose = [0.; 7];
            for v in &mut pose {
                *v = read_f32(r)?;
            }
            Some(pose)
        } else {
            None
        };
        let color_confidence = (flags & 32 != 0).then(|| read_f32(r)).transpose()?;
        let mut data = vec![0; size];
        r.read_exact(&mut data)?;
        let pixels = match format {
            1 => ColorPixels::Rgb8(data.into()),
            2 => ColorPixels::Yuyv422(data.into()),
            _ => return Err(invalid()),
        };
        let frame = ColorKeyframe {
            source_id,
            frame_id,
            host_timestamp_us,
            exposure_start_us,
            exposure_us,
            white_pulse_us,
            calibration_sha256,
            camera_to_source,
            color_confidence,
            width,
            height,
            pixels,
        };
        let hash = Sha256::new()
            .chain_update(frame.header())
            .chain_update(frame.packed().1)
            .finalize();
        if hash[..] != bytes::<32>(r)? {
            return Err(invalid());
        }
        frames.push(frame);
    }
    validate(&frames)?;
    Ok(frames)
}
