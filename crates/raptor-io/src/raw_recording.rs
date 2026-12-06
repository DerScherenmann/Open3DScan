//! Deterministic `.raptor-raw` binary recording container for offline replay & testing.
//!
//! File layout (little-endian):
//! - Header: 8-byte magic `"RAPTRAW1"` + `u32` version (`1`) + `u32` reserved (`0`)
//! - Sequence of framed records:
//!   - `u8` stream kind (`1=Ir1`, `2=Ir2`, `3=Rgb`, `4=Imu`, `5=CalibBlob`)
//!   - `u8` flags / reserved
//!   - `u16` width (0 for non-image)
//!   - `u16` height (0 for non-image)
//!   - `u16` reserved
//!   - `u32` pixel_fourcc (0 for non-image)
//!   - `u32` sequence
//!   - `i64` timestamp_us
//!   - `u32` payload_len
//!   - `[u8; payload_len]` payload

use std::io::{self, Read, Write};

pub const RAW_MAGIC: &[u8; 8] = b"RAPTRAW1";
pub const RAW_VERSION: u32 = 1;

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StreamKind {
    Ir1 = 1,
    Ir2 = 2,
    Rgb = 3,
    Imu = 4,
    CalibBlob = 5,
}

impl StreamKind {
    pub fn from_u8(v: u8) -> Option<Self> {
        match v {
            1 => Some(Self::Ir1),
            2 => Some(Self::Ir2),
            3 => Some(Self::Rgb),
            4 => Some(Self::Imu),
            5 => Some(Self::CalibBlob),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RawRecord {
    pub kind: StreamKind,
    pub width: u16,
    pub height: u16,
    pub fourcc: u32,
    pub sequence: u32,
    pub timestamp_us: i64,
    pub payload: Vec<u8>,
}

pub struct RawWriter<W: Write> {
    inner: W,
}

impl<W: Write> RawWriter<W> {
    pub fn create(mut inner: W) -> io::Result<Self> {
        inner.write_all(RAW_MAGIC)?;
        inner.write_all(&RAW_VERSION.to_le_bytes())?;
        inner.write_all(&0u32.to_le_bytes())?;
        Ok(Self { inner })
    }

    pub fn write_record(&mut self, rec: &RawRecord) -> io::Result<()> {
        let mut hdr = [0u8; 28];
        hdr[0] = rec.kind as u8;
        hdr[2..4].copy_from_slice(&rec.width.to_le_bytes());
        hdr[4..6].copy_from_slice(&rec.height.to_le_bytes());
        hdr[8..12].copy_from_slice(&rec.fourcc.to_le_bytes());
        hdr[12..16].copy_from_slice(&rec.sequence.to_le_bytes());
        hdr[16..24].copy_from_slice(&rec.timestamp_us.to_le_bytes());
        hdr[24..28].copy_from_slice(&(rec.payload.len() as u32).to_le_bytes());
        self.inner.write_all(&hdr)?;
        self.inner.write_all(&rec.payload)
    }

    pub fn flush(&mut self) -> io::Result<()> {
        self.inner.flush()
    }
}

pub struct RawReader<R: Read> {
    inner: R,
}

impl<R: Read> RawReader<R> {
    pub fn open(mut inner: R) -> io::Result<Self> {
        let mut hdr = [0u8; 16];
        inner.read_exact(&mut hdr)?;
        if &hdr[0..8] != RAW_MAGIC {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "invalid .raptor-raw magic",
            ));
        }
        let version = u32::from_le_bytes([hdr[8], hdr[9], hdr[10], hdr[11]]);
        if version != RAW_VERSION {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("unsupported .raptor-raw version {version}"),
            ));
        }
        Ok(Self { inner })
    }

    pub fn next_record(&mut self) -> io::Result<Option<RawRecord>> {
        let mut hdr = [0u8; 28];
        match self.inner.read_exact(&mut hdr) {
            Ok(()) => {}
            Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => return Ok(None),
            Err(e) => return Err(e),
        }
        let kind = StreamKind::from_u8(hdr[0]).ok_or_else(|| {
            io::Error::new(io::ErrorKind::InvalidData, format!("unknown kind {}", hdr[0]))
        })?;
        let width = u16::from_le_bytes([hdr[2], hdr[3]]);
        let height = u16::from_le_bytes([hdr[4], hdr[5]]);
        let fourcc = u32::from_le_bytes([hdr[8], hdr[9], hdr[10], hdr[11]]);
        let sequence = u32::from_le_bytes([hdr[12], hdr[13], hdr[14], hdr[15]]);
        let timestamp_us = i64::from_le_bytes([
            hdr[16], hdr[17], hdr[18], hdr[19], hdr[20], hdr[21], hdr[22], hdr[23],
        ]);
        let payload_len = u32::from_le_bytes([hdr[24], hdr[25], hdr[26], hdr[27]]) as usize;
        let mut payload = vec![0u8; payload_len];
        self.inner.read_exact(&mut payload)?;

        Ok(Some(RawRecord {
            kind,
            width,
            height,
            fourcc,
            sequence,
            timestamp_us,
            payload,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    #[test]
    fn raw_recording_roundtrip() {
        let mut buf = Vec::new();
        let rec1 = RawRecord {
            kind: StreamKind::Ir1,
            width: 1280,
            height: 800,
            fourcc: u32::from_le_bytes(*b"GREY"),
            sequence: 7,
            timestamp_us: 123_456_789,
            payload: vec![1, 2, 3, 4, 5],
        };
        let rec2 = RawRecord {
            kind: StreamKind::Imu,
            width: 0,
            height: 0,
            fourcc: 0,
            sequence: 8,
            timestamp_us: 123_457_789,
            payload: vec![0xAA; 248],
        };

        {
            let mut w = RawWriter::create(&mut buf).unwrap();
            w.write_record(&rec1).unwrap();
            w.write_record(&rec2).unwrap();
            w.flush().unwrap();
        }

        let mut r = RawReader::open(Cursor::new(buf)).unwrap();
        assert_eq!(r.next_record().unwrap(), Some(rec1));
        assert_eq!(r.next_record().unwrap(), Some(rec2));
        assert_eq!(r.next_record().unwrap(), None);
    }
}
