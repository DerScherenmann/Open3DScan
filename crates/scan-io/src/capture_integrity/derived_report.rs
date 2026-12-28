use super::CaptureIntegrityReport;
use crate::derived::{DerivedReader, DerivedWriter};
use std::{
    fs::File,
    io::{self, BufReader, Cursor, Read},
    path::Path,
};

#[derive(Debug, Clone, Default)]
pub struct DerivedReport {
    pub available: bool,
    pub raw_reference_matches: bool,
    /// Real persisted records are re-encoded and decoded, not synthetic substitutes.
    pub replay_passed: bool,
    pub frames: u64,
    pub points: u64,
    pub normals: u64,
    pub known_sigma_points: u64,
    pub unknown_sigma_points: u64,
    pub tracked_frames: u64,
    pub lost_tracking_frames: u64,
    pub invalid_values: u64,
}

/// IEEE CRC32 over the actual file, one 64-KiB block at a time.
/// Lookup table avoids the bit-at-a-time per-byte cost on multi-GB recordings.
pub(super) fn fingerprint(path: &Path) -> io::Result<(u64, u32)> {
    let mut table = [0u32; 256];
    for (i, entry) in table.iter_mut().enumerate() {
        let mut c = i as u32;
        for _ in 0..8 {
            c = (c >> 1) ^ (0xedb8_8320 & (c & 1).wrapping_neg());
        }
        *entry = c;
    }
    let mut reader = File::open(path)?;
    let mut buf = [0u8; 65536];
    let mut size = 0;
    let mut crc = !0u32;
    loop {
        let n = reader.read(&mut buf)?;
        if n == 0 {
            break;
        }
        size += n as u64;
        for b in &buf[..n] {
            crc = (crc >> 8) ^ table[((crc ^ u32::from(*b)) & 255) as usize];
        }
    }
    Ok((size, !crc))
}

pub(super) fn inspect(report: &mut CaptureIntegrityReport, raw: &Path, path: Option<&Path>) {
    let Some(path) = path else {
        report.warn("derived attributes MISSING: points/normals/sigma/pose/tracking unavailable; scanner reconstruction replay NOT RUN");
        return;
    };
    let result = (|| -> io::Result<()> {
        let mut reader = DerivedReader::open(BufReader::new(File::open(path)?))?;
        report.derived.available = true;
        let (size, crc) = fingerprint(raw)?;
        report.raw_size_bytes = size;
        report.raw_crc32 = Some(crc);
        report.derived.raw_reference_matches = size == reader.reference.size_bytes
            && crc == reader.reference.crc32
            && raw.file_name().and_then(|n| n.to_str()) == Some(reader.reference.name.as_str());
        if !report.derived.raw_reference_matches {
            report.error("derived raw reference name/size/CRC mismatch");
        }
        while let Some((record, laser)) = reader.next_observed()? {
            // Exercise the real encoder and decoder on the just-read record. Bounded by
            // one derived payload; never accumulate all records in memory.
            let mut cursor = Cursor::new(Vec::new());
            let mut writer = DerivedWriter::create(&mut cursor, &reader.reference)?;
            writer.write_observed(&record, laser.as_ref())?;
            writer.finish()?;
            cursor.set_position(0);
            let mut replay = DerivedReader::open(Cursor::new(cursor.get_ref().as_slice()))?;
            let (replayed, replayed_laser) = replay
                .next_observed()?
                .ok_or_else(|| io::Error::other("missing derived replay record"))?;
            if replay.next_record()?.is_some() {
                return Err(io::Error::other("extra derived replay record"));
            }
            // Compare the canonical serialized bytes, preserving every float bit.
            // PartialEq treats even identical NaN payloads as unequal; untracked
            // frames legitimately represent the unavailable pose using NaNs.
            let mut replay_bytes = Cursor::new(Vec::new());
            let mut writer = DerivedWriter::create(&mut replay_bytes, &reader.reference)?;
            writer.write_observed(&replayed, replayed_laser.as_ref())?;
            writer.finish()?;
            if replay_bytes.get_ref() != cursor.get_ref() {
                return Err(io::Error::other(
                    "derived bitwise roundtrip replay mismatch",
                ));
            }
            if let Some(frame) = record.frame() {
                let d = &mut report.derived;
                d.frames += 1;
                d.points += frame.points.len() as u64;
                d.normals += frame.normals.len() as u64;
                for (i, point) in frame.points.iter().enumerate() {
                    if point.iter().any(|v| !v.is_finite()) {
                        d.invalid_values += 1;
                    }
                    match frame.sigmas_mm.get(i) {
                        Some(sigma) if sigma.is_finite() && *sigma > 0.0 => {
                            d.known_sigma_points += 1
                        }
                        _ => d.unknown_sigma_points += 1,
                    }
                }
                if frame.normals.iter().any(|v| {
                    v.iter().any(|c| !c.is_finite()) || v.iter().map(|c| c * c).sum::<f32>() < 0.5
                }) {
                    d.invalid_values += 1;
                }
                if !frame.tracking_quality.is_finite()
                    || !(0.0..=1.0).contains(&frame.tracking_quality)
                    || (frame.tracking_quality > 0.0
                        && (frame.pose.iter().any(|v| !v.is_finite())
                            || frame.pose[..9].iter().all(|v| *v == 0.0)))
                {
                    d.invalid_values += 1;
                }
                if frame.tracking_quality > 0.0 {
                    d.tracked_frames += 1;
                } else {
                    d.lost_tracking_frames += 1;
                }
            }
        }
        report.derived.replay_passed = true;
        Ok(())
    })();
    if let Err(e) = result {
        report.error(format!("derived integrity/replay: {e}"));
    }
    if report.derived.frames == 0 {
        report.warn("derived points/normals/sigma/pose/tracking: no frame records");
    }
    if report.derived.unknown_sigma_points > 0 {
        report.warn("derived sigma UNKNOWN: absent, zero, negative or nonfinite is not measured uncertainty");
    }
    if report.derived.points == 0 {
        report.warn("derived points and normals MISSING/empty");
    }
    if report.derived.normals < report.derived.points {
        report.warn("derived normals MISSING for some points: unavailable normals are not measured surface orientation");
    }
    if report.derived.invalid_values > 0 {
        report.error("derived attributes contain invalid values");
    }
    if report.derived.lost_tracking_frames > 0 {
        report.warn("derived tracking lost in recorded frames; pose UNAVAILABLE for untracked frames (NaN is explicit absence, not measured pose)");
    }
}
