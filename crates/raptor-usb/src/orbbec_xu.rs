//! Verified Orbbec vendor command protocol over UVC Extension Unit 4 (Selectors 1, 2, 3).
//!
//! Protocol verified via live `usbmon` capture of CR-Scan Raptor (`2bc5:06a8`, FW 1.5.7):
//! - Requests <= 56B payload go on Selector 2 (64B); > 56B go on Selector 1 (512B).
//! - Request header: `"GM"` (`0x47, 0x4D`), `size_words: u16`, `opcode: u16`, `req_id: u16`.
//! - Response header: `"RB"` (`0x52, 0x42`), `size_words: u16`, `opcode: u16`, `req_id: u16`, `status: u16`.
//! - Responses arrive on Selector 2 (64B), Selector 1 (512B), or Selector 3 (1024B).

use std::io;
use std::sync::atomic::{AtomicU16, Ordering};

use crate::xu::XuHandle;

pub const ORBBEC_XU_UNIT: u8 = 4;
pub const XU_SEL_512: u8 = 1;
pub const XU_SEL_64: u8 = 2;
pub const XU_SEL_1024: u8 = 3;

pub const MAGIC_HOST_REQ: u16 = 0x4D47; // "GM" little-endian
pub const MAGIC_DEV_RESP: u16 = 0x4252; // "RB" little-endian

// Verified Orbbec XU opcodes
pub const OP_GET_INT_PROP: u16 = 0x0001;
pub const OP_SET_INT_PROP: u16 = 0x0002;
pub const OP_GET_STRUCT_PROP: u16 = 0x0003;
pub const OP_SET_STRUCT_PROP: u16 = 0x0004;
pub const OP_READ_FLASH: u16 = 0x0019;
pub const OP_GET_STRUCT_EXT: u16 = 0x001b;
pub const OP_SET_STRUCT_EXT: u16 = 0x001c;
pub const OP_INIT_RAW_READ: u16 = 0x001d;
pub const OP_READ_RAW_CHUNK: u16 = 0x001e;
pub const OP_FINISH_RAW_READ: u16 = 0x001f;

// Verified CR-Scan Raptor property IDs
pub const PROP_EMITTER_ENABLE: u32 = 3;
pub const PROP_SYNC_CONFIG: u32 = 5;
pub const PROP_LASER_STROBE: u32 = 151;
pub const PROP_IR_LED_ENABLE: u32 = 157;
pub const PROP_BLUE_LASER_MODE: u32 = 158;
/// Distance / status ring LED color & mode (`0` = off, `2..=6` = status colors).
pub const PROP_LED_LEVEL: u32 = 164;
/// Start button light ring (`0` = off, `1` = on; pulsed in standby, solid ON while scanning).
pub const PROP_BUTTON_LED: u32 = 183;
/// 12 white texture LEDs brightness (`0` = off, `1..=4` = on). Kept `0` in pure blue-laser mode.
pub const PROP_WHITE_LED_LEVEL: u32 = 192;
/// Backwards-compatible alias for `PROP_WHITE_LED_LEVEL`.
pub const PROP_LASER_POWER: u32 = 192;
pub const PROP_LASER_ENABLE: u32 = 239;
pub const PROP_LASER_STREAM_SYNC: u32 = 2020;
pub const PROP_LASER_EXPOSURE: u32 = 2026;
pub const PROP_VERSION_INFO: u32 = 1000;
pub const PROP_WORK_MODE: u32 = 1043;
pub const PROP_RAW_IMU_CFG: u32 = 4024;
pub const PROP_RAW_BASELINE: u32 = 4026;
pub const PROP_RAW_CALIB_TABLE: u32 = 4027;
pub const PROP_RAW_MODE_PARAMS: u32 = 4034;

/// Verified CR-Scan Raptor firmware work modes (`op = 0x001c`, `prop = 1043`, 54-byte payload).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WorkMode {
    /// 7-line blue laser metrology mode (`1920x1200` / `1520x1200`).
    LaserLines,
    /// Full-resolution NIR structured light speckle mode.
    ChipScaleSpeckle,
    /// Binned high-speed NIR structured light mode.
    SensorBinnedSpeckle,
}

impl WorkMode {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::LaserLines => "Laser Lines Scan",
            Self::ChipScaleSpeckle => "Chip Scale Speckle Scan",
            Self::SensorBinnedSpeckle => "Sensor Binned Speckle Scan",
        }
    }

    pub fn payload_bytes(self) -> [u8; 54] {
        match self {
            Self::LaserLines => [
                0x00, 0x00, 0x55, 0x1c, 0xc6, 0xb7, 0x85, 0xdf, 0x98, 0x8e, 0x24, 0x3c, 0x44, 0x9d,
                0x3d, 0x38, 0x08, 0x6c, b'L', b'a', b's', b'e', b'r', b' ', b'L', b'i', b'n', b'e',
                b's', b' ', b'S', b'c', b'a', b'n', 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                0x2e, 0x00, 0x00, 0x00,
            ],
            Self::ChipScaleSpeckle => [
                0x00, 0x00, 0x38, 0xe1, 0xe9, 0x89, 0x63, 0xed, 0x54, 0xbb, 0x3d, 0x48, 0xe6, 0xa1,
                0x8e, 0xd2, 0x8d, 0xd2, b'C', b'h', b'i', b'p', b' ', b'S', b'c', b'a', b'l', b'e',
                b' ', b'S', b'p', b'e', b'c', b'k', b'l', b'e', b' ', b'S', b'c', b'a', b'n', 0, 0,
                0, 0, 0, 0, 0, 0, 0, 0x0a, 0x00, 0x00, 0x00,
            ],
            Self::SensorBinnedSpeckle => [
                0x00, 0x00, 0x9b, 0x5f, 0x83, 0x17, 0x39, 0x3d, 0xf8, 0xbe, 0x13, 0x81, 0x05, 0x53,
                0x0b, 0x83, 0xdb, 0x76, b'S', b'e', b'n', b's', b'o', b'r', b' ', b'B', b'i', b'n',
                b'n', b'e', b'd', b' ', b'S', b'p', b'e', b'c', b'k', b'l', b'e', b' ', b'S', b'c',
                b'a', b'n', 0, 0, 0, 0, 0, 0, 0x0a, 0x00, 0x00, 0x00,
            ],
        }
    }
}

#[derive(Debug, Clone)]
pub struct XuResponse {
    pub magic: u16,
    pub size_words: u16,
    pub opcode: u16,
    pub req_id: u16,
    pub status: u16,
    pub payload: Vec<u8>,
}

pub struct OrbbecXuClient<'a> {
    xu: &'a XuHandle,
    next_id: AtomicU16,
}

impl<'a> OrbbecXuClient<'a> {
    pub fn new(xu: &'a XuHandle) -> Self {
        Self {
            xu,
            next_id: AtomicU16::new(0),
        }
    }

    /// Execute one request/response transaction on Unit 4.
    pub fn transact(&self, opcode: u16, payload: &[u8], resp_sel: u8) -> io::Result<XuResponse> {
        let (req_sel, req_cap) = if payload.len() + 8 <= 64 {
            (XU_SEL_64, 64usize)
        } else if payload.len() + 8 <= 512 {
            (XU_SEL_512, 512usize)
        } else {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "XU request payload exceeds 504 bytes",
            ));
        };

        let resp_cap: u16 = match resp_sel {
            XU_SEL_64 => 64,
            XU_SEL_512 => 512,
            XU_SEL_1024 => 1024,
            _ => {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    "invalid XU response selector",
                ));
            }
        };

        let req_id = self.next_id.fetch_add(1, Ordering::Relaxed);
        let size_words = payload.len().div_ceil(2) as u16;

        let mut tx = vec![0u8; req_cap];
        tx[0..2].copy_from_slice(&MAGIC_HOST_REQ.to_le_bytes());
        tx[2..4].copy_from_slice(&size_words.to_le_bytes());
        tx[4..6].copy_from_slice(&opcode.to_le_bytes());
        tx[6..8].copy_from_slice(&req_id.to_le_bytes());
        tx[8..8 + payload.len()].copy_from_slice(payload);

        self.xu.set_cur(ORBBEC_XU_UNIT, req_sel, &tx)?;
        let rx = self.xu.get_cur(ORBBEC_XU_UNIT, resp_sel, resp_cap)?;

        let r_magic = u16::from_le_bytes([rx[0], rx[1]]);
        if r_magic != MAGIC_DEV_RESP {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("unexpected XU response magic 0x{r_magic:04x} (expected 0x{MAGIC_DEV_RESP:04x})"),
            ));
        }

        let r_size_words = u16::from_le_bytes([rx[2], rx[3]]);
        let r_opcode = u16::from_le_bytes([rx[4], rx[5]]);
        let r_req_id = u16::from_le_bytes([rx[6], rx[7]]);
        let r_status = u16::from_le_bytes([rx[8], rx[9]]);

        let payload_bytes = ((r_size_words as usize) * 2).min(rx.len().saturating_sub(10));
        let r_payload = rx[10..10 + payload_bytes].to_vec();

        Ok(XuResponse {
            magic: r_magic,
            size_words: r_size_words,
            opcode: r_opcode,
            req_id: r_req_id,
            status: r_status,
            payload: r_payload,
        })
    }

    pub fn get_int(&self, prop_id: u32) -> io::Result<i32> {
        let resp = self.transact(OP_GET_INT_PROP, &prop_id.to_le_bytes(), XU_SEL_64)?;
        if resp.status != 0 || resp.payload.len() < 4 {
            return Err(io::Error::other(format!(
                "get_int({prop_id}) status=0x{:04x} len={}",
                resp.status,
                resp.payload.len()
            )));
        }
        Ok(i32::from_le_bytes([
            resp.payload[0],
            resp.payload[1],
            resp.payload[2],
            resp.payload[3],
        ]))
    }

    pub fn set_int(&self, prop_id: u32, value: i32) -> io::Result<()> {
        let mut buf = [0u8; 8];
        buf[0..4].copy_from_slice(&prop_id.to_le_bytes());
        buf[4..8].copy_from_slice(&value.to_le_bytes());
        let resp = self.transact(OP_SET_INT_PROP, &buf, XU_SEL_64)?;
        if resp.status != 0 {
            return Err(io::Error::other(format!(
                "set_int({prop_id}, {value}) status=0x{:04x}",
                resp.status
            )));
        }
        Ok(())
    }

    pub fn get_struct(&self, prop_id: u32) -> io::Result<Vec<u8>> {
        let resp = self.transact(OP_GET_STRUCT_PROP, &prop_id.to_le_bytes(), XU_SEL_512)?;
        if resp.status != 0 {
            return Err(io::Error::other(format!(
                "get_struct({prop_id}) status=0x{:04x}",
                resp.status
            )));
        }
        Ok(resp.payload)
    }

    pub fn get_struct_ext(&self, prop_id: u32) -> io::Result<Vec<u8>> {
        let resp = self.transact(OP_GET_STRUCT_EXT, &prop_id.to_le_bytes(), XU_SEL_512)?;
        if resp.status != 0 {
            return Err(io::Error::other(format!(
                "get_struct_ext({prop_id}) status=0x{:04x}",
                resp.status
            )));
        }
        Ok(resp.payload)
    }

    pub fn set_struct_ext(&self, prop_id: u32, data: &[u8]) -> io::Result<()> {
        let mut buf = Vec::with_capacity(4 + data.len());
        buf.extend_from_slice(&prop_id.to_le_bytes());
        buf.extend_from_slice(data);
        let resp = self.transact(OP_SET_STRUCT_EXT, &buf, XU_SEL_64)?;
        if resp.status != 0 {
            return Err(io::Error::other(format!(
                "set_struct_ext({prop_id}) status=0x{:04x}",
                resp.status
            )));
        }
        Ok(())
    }

    /// Switch the CR-Scan Raptor firmware work mode (`LaserLines`, `ChipScaleSpeckle`, `SensorBinnedSpeckle`).
    pub fn set_work_mode(&self, mode: WorkMode) -> io::Result<()> {
        let _ = self.set_int(PROP_LASER_STREAM_SYNC, 0);
        let _ = self.set_int(2019, 0);
        self.set_struct_ext(PROP_WORK_MODE, &mode.payload_bytes())
    }

    /// Safely turn off all laser, LED, and button ring emitters.
    pub fn stop_emitters(&self) {
        let _ = self.set_int(PROP_LASER_STREAM_SYNC, 0);
        let _ = self.set_int(PROP_LASER_STROBE, 0);
        let _ = self.set_int(PROP_BLUE_LASER_MODE, 0);
        let _ = self.set_int(PROP_IR_LED_ENABLE, 0);
        let _ = self.set_int(PROP_LASER_ENABLE, 0);
        let _ = self.set_int(PROP_LASER_POWER, 0);
        let _ = self.set_int(PROP_EMITTER_ENABLE, 0);
        let _ = self.set_int(PROP_LED_LEVEL, 0);
        let _ = self.set_int(PROP_BUTTON_LED, 0);
    }

    /// Read a raw data property (`0x001d` -> `0x001e` chunks on Sel 3 -> `0x001f`).
    pub fn read_raw_data(&self, prop_id: u32) -> io::Result<Vec<u8>> {
        let init = self.transact(OP_INIT_RAW_READ, &prop_id.to_le_bytes(), XU_SEL_64)?;
        if init.status != 0 || init.payload.len() < 6 {
            return Err(io::Error::other(format!(
                "init_raw_read({prop_id}) status=0x{:04x}",
                init.status
            )));
        }
        let total_size = u32::from_le_bytes([
            init.payload[2],
            init.payload[3],
            init.payload[4],
            init.payload[5],
        ]) as usize;

        let mut out = Vec::with_capacity(total_size);
        let mut offset = 0usize;
        while offset < total_size {
            let chunk_len = (total_size - offset).min(960);
            let mut req = [0u8; 12];
            req[0..4].copy_from_slice(&prop_id.to_le_bytes());
            req[4..8].copy_from_slice(&(offset as u32).to_le_bytes());
            req[8..12].copy_from_slice(&(chunk_len as u32).to_le_bytes());
            let chunk = self.transact(OP_READ_RAW_CHUNK, &req, XU_SEL_1024)?;
            if chunk.status != 0 {
                let _ = self.transact(OP_FINISH_RAW_READ, &prop_id.to_le_bytes(), XU_SEL_64);
                return Err(io::Error::other(format!(
                    "read_raw_chunk({prop_id}, off={offset}) status=0x{:04x}",
                    chunk.status
                )));
            }
            let take = chunk_len.min(chunk.payload.len());
            out.extend_from_slice(&chunk.payload[..take]);
            offset += take;
            if take == 0 {
                break;
            }
        }
        let _ = self.transact(OP_FINISH_RAW_READ, &prop_id.to_le_bytes(), XU_SEL_64);
        Ok(out)
    }

    /// Read-only SPI flash read (`0x0019`) in 768-byte chunks on Selector 3.
    pub fn read_flash(&self, start_addr: u32, total_bytes: usize) -> io::Result<Vec<u8>> {
        let mut out = Vec::with_capacity(total_bytes);
        let mut off = 0usize;
        while off < total_bytes {
            let chunk_bytes = (total_bytes - off).min(768);
            let word_count = chunk_bytes.div_ceil(2) as u16;
            let mut req = [0u8; 6];
            req[0..4].copy_from_slice(&(start_addr + off as u32).to_le_bytes());
            req[4..6].copy_from_slice(&word_count.to_le_bytes());
            let resp = self.transact(OP_READ_FLASH, &req, XU_SEL_1024)?;
            if resp.status != 0 {
                return Err(io::Error::other(format!(
                    "read_flash(0x{:06x}) status=0x{:04x}",
                    start_addr + off as u32,
                    resp.status
                )));
            }
            let take = chunk_bytes.min(resp.payload.len());
            out.extend_from_slice(&resp.payload[..take]);
            off += take;
            if take == 0 {
                break;
            }
        }
        Ok(out)
    }
}
