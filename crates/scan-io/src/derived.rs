//! Derived-measurement side format (`RAPTDERV1`, T6).
//!
//! Versioned, chunked side file NEXT to a `.raptor-raw` recording — never inside
//! it (raw immutability, handover T5/T6). It stores the derived per-frame
//! measurement data that later reconstructions consume as σ-sources for
//! `integrate_points_world_weighted`: triangulated 3D points, per-point
//! measurement uncertainty, normals, poses, and tracking quality.
//!
//! Layout (little-endian):
//! - Header: 8-byte magic `RAPTDERV` + `u32` version (1..=3) + `u32` record count
//!   + `u64` raw file size + `u32` raw CRC32 + `u16` raw-name length + raw name
//! - Records: `u8` kind (`1 = Frame`) + `u32` payload length + payload + `u32`
//!   payload CRC32 (IEEE). The reader verifies every CRC and the record count;
//!   corruption is an error, never silently skipped.

use std::io::{self, Read, Seek, SeekFrom, Write};

pub const DERV_MAGIC: &[u8; 8] = b"RAPTDERV";
pub const DERV_VERSION: u32 = 3;
const MAX_FRAME_POINTS: usize = 1_200_000;
mod laser;
pub use laser::{LaserEvidence, LaserSample, Registration};

const RECORD_FRAME: u8 = 1;

/// IEEE CRC32 (reflected, poly 0xEDB88320) — dependency-free.
pub fn crc32(data: &[u8]) -> u32 {
    !update_crc32(!0u32, data)
}

fn update_crc32(mut crc: u32, data: &[u8]) -> u32 {
    const TABLE: [u32;256] = {
        let mut table = [0;256];
        let mut i=0;
        while i<256 {
            let mut crc=i as u32;
            let mut bit=0;
            while bit<8 { crc=(crc>>1) ^ (0xedb88320 & (crc&1).wrapping_neg()); bit+=1; }
            table[i]=crc; i+=1;
        }
        table
    };
    for &byte in data { crc=(crc>>8) ^ TABLE[((crc as u8)^byte) as usize]; }
    crc
}

/// Hash a multi-gigabyte recording without loading it into memory. The length
/// returned is the number of bytes actually included in the CRC.
pub fn crc32_reader(mut reader: impl Read) -> io::Result<(u64, u32)> {
    let mut buffer = [0; 64 * 1024];
    let mut bytes = 0u64;
    let mut crc = !0u32;
    loop {
        match reader.read(&mut buffer) {
            Ok(0) => return Ok((bytes, !crc)),
            Ok(n) => {
                bytes = bytes.checked_add(n as u64)
                    .ok_or_else(|| io::Error::other("raw length exceeds u64"))?;
                crc = update_crc32(crc, &buffer[..n]);
            }
            Err(error) if error.kind() == io::ErrorKind::Interrupted => continue,
            Err(error) => return Err(error),
        }
    }
}

/// Derived measurements for one frame (T6 record kind 1).
#[derive(Debug, Clone, PartialEq)]
pub struct FrameDerived {
    pub frame_seq: u32,
    pub timestamp_us: i64,
    /// Column-major 3×4 pose (rotation + translation) of the scanner.
    pub pose: [f32; 12],
    /// Tracking confidence `0..=1` for the pose.
    pub tracking_quality: f32,
    /// Triangulated surface points in the scanner frame.
    pub points: Vec<[f32; 3]>,
    /// Per-point measurement standard uncertainty in mm (σ source for
    /// `integrate_points_world_weighted`). Zero denotes an unknown entry, not a
    /// valid fusion input. Same length as `points`, or empty when unknown (v2+).
    pub sigmas_mm: Vec<f32>,
    /// Per-point surface normals. Same length as `points`, or empty when unavailable (v2).
    pub normals: Vec<[f32; 3]>,
}

impl FrameDerived {
    fn encode(&self, laser: Option<&LaserEvidence>) -> io::Result<Vec<u8>> {
        let n = self.points.len();
        if self.sigmas_mm.iter().any(|s| !s.is_finite() || *s < 0.) {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "invalid sigma"));
        }
        if n > MAX_FRAME_POINTS {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "oversized frame"));
        }
        if (!self.sigmas_mm.is_empty() && self.sigmas_mm.len() != n) || (!self.normals.is_empty() && self.normals.len() != n) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "FrameDerived attribute length mismatch",
            ));
        }
        let mut p = Vec::with_capacity(28 + n * 28);
        p.extend_from_slice(&self.frame_seq.to_le_bytes());
        p.extend_from_slice(&self.timestamp_us.to_le_bytes());
        for v in self.pose {
            p.extend_from_slice(&v.to_le_bytes());
        }
        p.extend_from_slice(&self.tracking_quality.to_le_bytes());
        p.extend_from_slice(&(n as u32).to_le_bytes());
        p.push(u8::from(!self.sigmas_mm.is_empty()) | (u8::from(!self.normals.is_empty()) << 1) | (u8::from(laser.is_some()) << 2));
        for pt in &self.points {
            for c in pt {
                p.extend_from_slice(&c.to_le_bytes());
            }
        }
        for s in &self.sigmas_mm {
            p.extend_from_slice(&s.to_le_bytes());
        }
        for nrm in &self.normals {
            for c in nrm {
                p.extend_from_slice(&c.to_le_bytes());
            }
        }
        if let Some(l) = laser { l.append(self, &mut p)?; }
        Ok(p)
    }

    fn decode(payload: &[u8], version: u32) -> io::Result<(Self, Option<LaserEvidence>)> {
        fn take<'a>(p: &mut &'a [u8], n: usize) -> io::Result<&'a [u8]> {
            if p.len() < n {
                return Err(io::Error::new(
                    io::ErrorKind::UnexpectedEof,
                    "truncated FrameDerived payload",
                ));
            }
            let (head, tail) = p.split_at(n);
            *p = tail;
            Ok(head)
        }
        fn f32_at(p: &mut &[u8]) -> io::Result<f32> {
            Ok(f32::from_le_bytes(take(p, 4)?.try_into().unwrap()))
        }
        let mut p: &[u8] = payload;
        let frame_seq = u32::from_le_bytes(take(&mut p, 4)?.try_into().unwrap());
        let timestamp_us = i64::from_le_bytes(take(&mut p, 8)?.try_into().unwrap());
        let mut pose = [0f32; 12];
        for v in pose.iter_mut() {
            *v = f32_at(&mut p)?;
        }
        let tracking_quality = f32_at(&mut p)?;
        let n = u32::from_le_bytes(take(&mut p, 4)?.try_into().unwrap()) as usize;
        // Hard bound: 32 MiB payload implies at most ~1.2 M points.
        if n > MAX_FRAME_POINTS {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "FrameDerived point count exceeds bound",
            ));
        }
        let flags = if version >= 2 { take(&mut p, 1)?[0] } else { 3 };
        if flags > 3 && !(version == 3 && flags == 4) { return Err(io::Error::new(io::ErrorKind::InvalidData, "invalid attribute presence flags")); }
        let has_sigmas = flags & 1 != 0;
        let has_normals = flags & 2 != 0;
        let mut points = Vec::with_capacity(n);
        for _ in 0..n {
            points.push([f32_at(&mut p)?, f32_at(&mut p)?, f32_at(&mut p)?]);
        }
        let mut sigmas_mm = Vec::with_capacity(if has_sigmas { n } else { 0 });
        for _ in 0..if has_sigmas { n } else { 0 } {
            let sigma = f32_at(&mut p)?;
            if !sigma.is_finite() || sigma < 0. {
                return Err(io::Error::new(io::ErrorKind::InvalidData, "invalid sigma"));
            }
            sigmas_mm.push(sigma);
        }
        let mut normals = Vec::with_capacity(if has_normals { n } else { 0 });
        for _ in 0..if has_normals { n } else { 0 } {
            normals.push([f32_at(&mut p)?, f32_at(&mut p)?, f32_at(&mut p)?]);
        }
        if flags != 4 && !p.is_empty() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "trailing bytes in FrameDerived payload",
            ));
        }
        let frame = Self {
            frame_seq,
            timestamp_us,
            pose,
            tracking_quality,
            points,
            sigmas_mm,
            normals,
        };
        let laser = (flags == 4).then(|| LaserEvidence::decode(&frame,p)).transpose()?;
        Ok((frame,laser))
    }
}

/// One derived record: a [`FrameDerived`] or a stream-position anchor.
#[derive(Debug, Clone, PartialEq)]
pub enum DerivedRecord {
    Frame(FrameDerived),
}

impl DerivedRecord {
    pub fn frame(&self) -> Option<&FrameDerived> {
        match self {
            Self::Frame(f) => Some(f),
        }
    }
}

/// Reference to the raw recording this derived file belongs to.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RawReference {
    pub name: String,
    pub size_bytes: u64,
    pub crc32: u32,
}

pub struct DerivedWriter<W: Write> {
    inner: W,
    records_written: u32,
}

impl<W: Write + Seek> DerivedWriter<W> {
    /// Create the side file. `raw` identifies the immutable `.raptor-raw`
    /// recording this data derives from (name, size, CRC32 of its full content).
    pub fn create(mut inner: W, raw: &RawReference) -> io::Result<Self> {
        let name_bytes = raw.name.as_bytes();
        if name_bytes.len() > 1024 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "raw reference name too long",
            ));
        }
        inner.write_all(DERV_MAGIC)?;
        inner.write_all(&DERV_VERSION.to_le_bytes())?;
        inner.write_all(&0u32.to_le_bytes())?; // record count, patched on finish
        inner.write_all(&raw.size_bytes.to_le_bytes())?;
        inner.write_all(&raw.crc32.to_le_bytes())?;
        inner.write_all(&(name_bytes.len() as u16).to_le_bytes())?;
        inner.write_all(name_bytes)?;
        Ok(Self {
            inner,
            records_written: 0,
        })
    }

    pub fn write_record(&mut self, rec: &DerivedRecord) -> io::Result<()> {
        self.write_observed(rec, None)
    }

    pub fn write_observed(&mut self, rec: &DerivedRecord, laser: Option<&LaserEvidence>) -> io::Result<()> {
        let (kind, payload) = match rec {
            DerivedRecord::Frame(f) => (RECORD_FRAME, f.encode(laser)?),
        };
        self.inner.write_all(&[kind])?;
        self.inner
            .write_all(&(payload.len() as u32).to_le_bytes())?;
        self.inner.write_all(&payload)?;
        self.inner.write_all(&crc32(&payload).to_le_bytes())?;
        self.records_written += 1;
        Ok(())
    }

    /// Seal against the final immutable raw content without buffering or rewriting records.
    pub fn finish_with_raw(mut self, size_bytes: u64, crc32: u32) -> io::Result<()> {
        self.inner.seek(SeekFrom::Start(16))?;
        self.inner.write_all(&size_bytes.to_le_bytes())?;
        self.inner.write_all(&crc32.to_le_bytes())?;
        self.finish()
    }

    /// Patch the declared record count into the header and flush.
    pub fn finish(mut self) -> io::Result<()> {
        let count = self.records_written;
        let resume = self.inner.stream_position()?;
        self.inner.seek(SeekFrom::Start(12))?;
        self.inner.write_all(&count.to_le_bytes())?;
        self.inner.seek(SeekFrom::Start(resume))?;
        self.inner.flush()?;
        Ok(())
    }

    pub fn records_written(&self) -> u32 {
        self.records_written
    }
}

pub struct DerivedReader<R: Read> {
    inner: R,
    pub reference: RawReference,
    version: u32,
    expected_records: u32,
    records_read: u32,
}

impl<R: Read> DerivedReader<R> {
    pub fn open(mut inner: R) -> io::Result<Self> {
        let mut magic = [0u8; 8];
        inner.read_exact(&mut magic)?;
        if &magic != DERV_MAGIC {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "invalid .raptor-derv magic",
            ));
        }
        let mut u32b = [0u8; 4];
        inner.read_exact(&mut u32b)?;
        let version = u32::from_le_bytes(u32b);
        if !(1..=DERV_VERSION).contains(&version) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("unsupported .raptor-derv version {version}"),
            ));
        }
        inner.read_exact(&mut u32b)?;
        let expected_records = u32::from_le_bytes(u32b);
        let mut u64b = [0u8; 8];
        inner.read_exact(&mut u64b)?;
        let size_bytes = u64::from_le_bytes(u64b);
        inner.read_exact(&mut u32b)?;
        let crc = u32::from_le_bytes(u32b);
        let mut nb = [0u8; 2];
        inner.read_exact(&mut nb)?;
        let name_len = u16::from_le_bytes(nb) as usize;
        if name_len > 1024 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "raw reference name too long",
            ));
        }
        let mut name = vec![0u8; name_len];
        inner.read_exact(&mut name)?;
        Ok(Self {
            inner,
            reference: RawReference {
                name: String::from_utf8(name).map_err(|_| {
                    io::Error::new(io::ErrorKind::InvalidData, "raw reference name not UTF-8")
                })?,
                size_bytes,
                crc32: crc,
            },
            version,
            expected_records,
            records_read: 0,
        })
    }

    /// Next record; verifies the per-record CRC. `Ok(None)` requires that the
    /// declared record count was fully read — a short file is an error.
    pub fn next_record(&mut self) -> io::Result<Option<DerivedRecord>> {
        Ok(self.next_observed()?.map(|(record, _)| record))
    }

    /// Full fidelity read. Legacy frames carry no stripe provenance.
    pub fn next_observed(&mut self) -> io::Result<Option<(DerivedRecord, Option<LaserEvidence>)>> {
        if self.records_read >= self.expected_records {
            // Any trailing bytes after the declared count are corruption.
            let mut probe = [0u8; 1];
            return match self.inner.read(&mut probe)? {
                0 => Ok(None),
                _ => Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "trailing bytes after declared derived record count",
                )),
            };
        }
        let mut kind_b = [0u8; 1];
        match self.inner.read(&mut kind_b)? {
            0 => {
                return Err(io::Error::new(
                    io::ErrorKind::UnexpectedEof,
                    "derived file ended before declared record count",
                ))
            }
            _ => {}
        }
        let mut u32b = [0u8; 4];
        inner_read_exact(&mut self.inner, &mut u32b)?;
        let payload_len = u32::from_le_bytes(u32b) as usize;
        if payload_len > 64 * 1024 * 1024 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "derived payload exceeds 64 MiB",
            ));
        }
        let mut payload = vec![0u8; payload_len];
        inner_read_exact(&mut self.inner, &mut payload)?;
        inner_read_exact(&mut self.inner, &mut u32b)?;
        let declared_crc = u32::from_le_bytes(u32b);
        let actual_crc = crc32(&payload);
        if declared_crc != actual_crc {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!(
                    "derived record CRC mismatch (declared {declared_crc:08x}, actual {actual_crc:08x})"
                ),
            ));
        }
        let rec = match kind_b[0] {
            RECORD_FRAME => {
                let (frame, laser) = FrameDerived::decode(&payload, self.version)?;
                (DerivedRecord::Frame(frame), laser)
            }
            other => {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("unknown derived record kind {other}"),
                ))
            }
        };
        self.records_read += 1;
        Ok(Some(rec))
    }
}

fn inner_read_exact<R: Read>(r: &mut R, buf: &mut [u8]) -> io::Result<()> {
    r.read_exact(buf)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    fn sample_frame(seq: u32, n: usize) -> FrameDerived {
        FrameDerived {
            frame_seq: seq,
            timestamp_us: 1_000 * i64::from(seq),
            pose: [
                1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 5.0 * seq as f32,
            ],
            tracking_quality: 0.9,
            points: (0..n).map(|i| [i as f32, 0.5, -1.0]).collect(),
            sigmas_mm: (0..n).map(|i| 0.02 + i as f32 * 0.001).collect(),
            normals: (0..n).map(|_| [0.0, 0.0, 1.0]).collect(),
        }
    }

    #[test]
    fn t6_roundtrip_with_reference_and_crc() {
        let raw = RawReference {
            name: "scan_2026.raptor-raw".into(),
            size_bytes: 12_345,
            crc32: 0xDEAD_BEEF,
        };
        let frames = vec![sample_frame(1, 4), sample_frame(2, 9)];
        let mut cursor = Cursor::new(Vec::new());
        {
            let mut w = DerivedWriter::create(&mut cursor, &raw).unwrap();
            for f in &frames {
                w.write_record(&DerivedRecord::Frame(f.clone())).unwrap();
            }
            assert_eq!(w.records_written(), 2);
            w.finish().unwrap();
        }
        let buf = cursor.into_inner();
        let mut r = DerivedReader::open(Cursor::new(&buf)).unwrap();
        assert_eq!(r.reference, raw);
        for f in &frames {
            match r.next_record().unwrap().unwrap() {
                DerivedRecord::Frame(got) => assert_eq!(&got, f),
            }
        }
        assert!(r.next_record().unwrap().is_none());
    }

    #[test]
    fn t6_bitflip_is_detected_by_crc() {
        let raw = RawReference {
            name: "x.raw".into(),
            size_bytes: 1,
            crc32: 0,
        };
        let mut cursor = Cursor::new(Vec::new());
        {
            let mut w = DerivedWriter::create(&mut cursor, &raw).unwrap();
            w.write_record(&DerivedRecord::Frame(sample_frame(7, 3)))
                .unwrap();
            w.finish().unwrap();
        }
        let mut buf = cursor.into_inner();
        // Flip one bit inside the first record payload (offset: header is
        // 8+4+4+8+4+2+5 = 35 bytes; +1 kind +4 len).
        let idx = 35 + 5 + 10;
        buf[idx] ^= 0x01;
        let mut r = DerivedReader::open(Cursor::new(&buf)).unwrap();
        let err = r.next_record().unwrap_err();
        assert_eq!(err.kind(), io::ErrorKind::InvalidData);
        assert!(err.to_string().contains("CRC mismatch"));
    }

    #[test]
    fn t6_short_file_before_declared_count_is_an_error() {
        let raw = RawReference {
            name: "x.raw".into(),
            size_bytes: 1,
            crc32: 0,
        };
        let mut cursor = Cursor::new(Vec::new());
        {
            let mut w = DerivedWriter::create(&mut cursor, &raw).unwrap();
            w.write_record(&DerivedRecord::Frame(sample_frame(1, 2)))
                .unwrap();
            w.finish().unwrap();
        }
        let mut buf = cursor.into_inner();
        // Claim more records than exist by patching the count field (offset 12).
        buf[12] = 9;
        let mut r = DerivedReader::open(Cursor::new(&buf)).unwrap();
        assert!(r.next_record().unwrap().is_some());
        let err = r.next_record().unwrap_err();
        assert_eq!(err.kind(), io::ErrorKind::UnexpectedEof);
    }

    #[test]
    fn sealed_raw_reference_is_patched_without_rewriting_frames() {
        let raw = RawReference { name: "x.raw".into(), size_bytes: 0, crc32: 0 };
        let mut cursor = Cursor::new(Vec::new());
        let mut writer = DerivedWriter::create(&mut cursor, &raw).unwrap();
        writer.write_record(&DerivedRecord::Frame(sample_frame(1, 2))).unwrap();
        writer.finish_with_raw(12345, 0x12345678).unwrap();
        let mut reader = DerivedReader::open(Cursor::new(cursor.into_inner())).unwrap();
        assert_eq!(reader.reference.size_bytes, 12345);
        assert_eq!(reader.reference.crc32, 0x12345678);
        assert!(reader.next_record().unwrap().is_some());
        assert!(reader.next_record().unwrap().is_none());
    }

    #[test]
    fn absent_uncertainty_roundtrips_without_inventing_zero() {
        let raw = RawReference { name: "x.raw".into(), size_bytes: 0, crc32: 0 };
        let mut frame = sample_frame(1, 3);
        frame.sigmas_mm.clear();
        frame.normals.clear();
        let mut cursor = Cursor::new(Vec::new());
        let mut writer = DerivedWriter::create(&mut cursor, &raw).unwrap();
        writer.write_record(&DerivedRecord::Frame(frame.clone())).unwrap();
        writer.finish().unwrap();
        let mut reader = DerivedReader::open(Cursor::new(cursor.into_inner())).unwrap();
        assert_eq!(reader.next_record().unwrap(), Some(DerivedRecord::Frame(frame)));
    }

    #[test]
    fn t6_crc32_known_vectors() {
        assert_eq!(crc32(b""), 0x0000_0000);
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        assert_eq!(crc32(b"The quick brown fox jumps over the lazy dog"), 0x414F_A339);
    }
}
