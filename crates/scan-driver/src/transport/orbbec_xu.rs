//! Verified Orbbec vendor command protocol over UVC Extension Unit 4 (Selectors 1, 2, 3).
//!
//! Protocol verified via live `usbmon` capture of CR-Scan Raptor (`2bc5:06a8`, FW 1.5.7):
//! - Requests <= 56B payload go on Selector 2 (64B); > 56B go on Selector 1 (512B).
//! - Request header: `"GM"` (`0x47, 0x4D`), `size_words: u16`, `opcode: u16`, `req_id: u16`.
//! - Response header: `"RB"` (`0x52, 0x42`), `size_words: u16`, `opcode: u16`, `req_id: u16`, `status: u16`.
//! - Responses arrive on Selector 2 (64B), Selector 1 (512B), or Selector 3 (1024B).

use std::io;
use std::sync::Mutex;
use std::sync::atomic::{AtomicU16, Ordering};

static XU_TRANSACTION: Mutex<()> = Mutex::new(());
static NEXT_ID: AtomicU16 = AtomicU16::new(0);

use crate::transport::xu::XuHandle;

pub const ORBBEC_XU_UNIT: u8 = 4;
pub const XU_SEL_512: u8 = 1;
pub const XU_SEL_64: u8 = 2;
pub const XU_SEL_1024: u8 = 3;

pub const MAGIC_HOST_REQ: u16 = 0x4D47; // "GM" little-endian
pub const MAGIC_DEV_RESP: u16 = 0x4252; // "RB" little-endian

/// Transient XU response status: device is busy. Retried, matching the Orbbec SDK.
pub const RESP_STATUS_DEVICE_BUSY: u16 = 0x0003;
/// Delay between XU retry attempts (Orbbec SDK `Protocol.cpp`: 100 ms).
const XU_RETRY_DELAY_MS: u64 = 100;
/// Total XU transaction attempts before giving up (Orbbec SDK `HP_NOT_READY_RETRIES`: 2).
const XU_MAX_ATTEMPTS: u32 = 2;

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
/// FW 1.4.8 blue laser diode enable (used by CrealityScan when prop 239 is unsupported).
pub const PROP_LASER_ENABLE_V14: u32 = 152;
/// Flood LED enable. Live emitter probe (2026-12-08, FW 1.5.7): the only
/// app-controllable emitter that reaches the RGB camera (+4.9 mean brightness
/// over ambient, consistent across all work modes — the RGB sensor picks the
/// flood up through its IR response). **DO NOT WRITE once the sync config
/// (prop 5) is applied**: 157=0 after the base props permanently collapses
/// blue-laser output to ~10% (live L2/L6), 157=0 + prop 3=0 kills projection
/// outright (M1/M3), and a 157 pulse (1 → hold → 0) kills it harder (T2q).
/// The official CrealityScan app never enables it (usbmon trace 2026-12-06:
/// 26 writes, all `0`; it captures RGB keyframes under ambient light) — keep
/// it at its firmware default (0) for the whole session.
pub const PROP_IR_LED_ENABLE: u32 = 157;
/// 7-line blue laser pattern enable. Official app: 1 in Laser Lines work mode,
/// 0 in NIR work modes — work-mode driven, not tracking-mode driven.
pub const PROP_BLUE_LASER_MODE: u32 = 158;
/// Status ring LED color/pattern (`prop 164`, verified on live CR-Scan Raptor hardware):
/// - `0` = pulsating green (standby)
/// - `1` = static blue
/// - `2` = static light blue
/// - `3` = static green
/// - `4` = static yellow
/// - `5` = static orange
/// - `6` = flashing red
pub const PROP_LED_LEVEL: u32 = 164;
/// LED ring flash mode (`0` = static color from `prop 164`, `1` = fast flashing).
pub const PROP_BUTTON_LED: u32 = 183;

/// Verified hardware LED ring states for `PROP_LED_LEVEL` (`prop 164`).
#[repr(i32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RingLedState {
    PulsatingGreen = 0,
    StaticBlue = 1,
    StaticLightBlue = 2,
    StaticGreen = 3,
    StaticYellow = 4,
    StaticOrange = 5,
    FlashingRed = 6,
}
/// Auxiliary level control (`0..=4`). The official app writes `4` together with
/// `PROP_AUX_ENABLE` during its ~430 ms capture events (usbmon trace 2026-12-06),
/// but a live emitter probe (2026-12-08, FW 1.5.7) showed the pair produces NO
/// visible emission on either camera — semantics unresolved (likely laser /
/// projector current control). Keep at `0`; not used for illumination.
pub const PROP_AUX_LEVEL: u32 = 192;
/// Auxiliary enable (`0..=1`), paired with `PROP_AUX_LEVEL` in official capture
/// events. Inert for illumination on FW 1.5.7 (emitter probe 2026-12-08). Keep
/// at `0`. NOT a laser enable — the blue laser is prop 158.
pub const PROP_AUX_ENABLE: u32 = 239;
// Older firmware and diagnostic clients use the original names.
pub const PROP_LASER_ENABLE: u32 = PROP_AUX_ENABLE;
pub const PROP_WHITE_LED_LEVEL: u32 = PROP_AUX_LEVEL;
pub const PROP_LASER_POWER: u32 = PROP_AUX_LEVEL;
pub const PROP_LASER_STREAM_SYNC: u32 = PROP_ACCEL_SWITCH;

// IMU control properties (Orbbec MX6600 family, ICM-42668-P). Verified against the
// official CrealityScan wire trace (raptor_init.pcapng): the app always sequences
// `2020=0, 2019=0, [2026], 2022=8, 2024=2, 2020=1` — configure ODR/full-scale while
// the sensor is OFF, then enable. 2019 (gyro) is never enabled by the official app.
/// Accelerometer enable (`0`/`1`). Config ODR/full-scale while `0`, then set `1`.
pub const PROP_ACCEL_SWITCH: u32 = 2020;
/// Gyroscope enable (`0`/`1`). Official app keeps it `0` (accel-only tracking).
pub const PROP_GYRO_SWITCH: u32 = 2019;
/// Accelerometer output data rate. Official app: `8`.
pub const PROP_ACCEL_ODR: u32 = 2022;
/// Accelerometer full-scale range. Official app: `2` (±2 g).
pub const PROP_ACCEL_FULL_SCALE: u32 = 2024;
/// Combined emitter drive (`obscan_scan_config_combined_exposure_and_laser_current`
/// in `lib_orbbec_scan.dll`): scales blue-laser current AND NIR emitter intensity.
/// NOT a plain sensor-exposure value — see [`PROP_EMITTER_DRIVE_MIN`].
///
/// **Write ordering (live-verified 2026-12-08)**: write ONCE per session, strictly
/// BEFORE the final work-mode switch. Any write after the base/sync props are
/// applied re-latches the emitter subsystem and permanently dims the laser to
/// ~22% regardless of value or re-arm toggles (Q1-Q3, R1q/R2q, S2q); a sub-1600
/// value latches the emitters fully dead until the next real mode transition
/// (R3q/R6q — a later 2403 write does NOT recover it). Transitions heal the
/// residue (T1b, S3q). Mid-session writers must clamp to [`PROP_EMITTER_DRIVE_MIN`].
pub const PROP_LASER_EXPOSURE: u32 = 2026;
/// Minimum combined emitter drive for [`PROP_LASER_EXPOSURE`].
///
/// Live sweep on FW 1.5.7 (2026-12-08, dual-IR GREY captures): below ~1600 the
/// emitters stop projecting. At 1200 the blue laser is effectively dark (3 px >200
/// per 2 frames) and NIR speckle starves (674 px >100 vs 7315 at 4000); brightness
/// scales monotonically up to at least 4000 (laser 12858 px >200). 2000 is the
/// verified firing margin; the official app's default drive is 2403. Values below
/// this floor silently kill all illumination — every writer must clamp to it.
pub const PROP_EMITTER_DRIVE_MIN: u32 = 2000;
pub const PROP_VERSION_INFO: u32 = 1000;
pub const PROP_WORK_MODE: u32 = 1043;
pub const PROP_RAW_IMU_CFG: u32 = 4024;
pub const PROP_RAW_BASELINE: u32 = 4026;
pub const PROP_RAW_CALIB_TABLE: u32 = 4027;
/// Raw factory IMU calibration blob: `OBSingleIMUParams` records of 976 bytes each
/// (see `scan_cal::orbbec_flash::parse_imu_calib_blob`). Read-only on Raptor/Ferret.
pub const PROP_RAW_IMU_CALIB: u32 = 4036;
pub const PROP_RAW_MODE_PARAMS: u32 = 4034;
/// Raw data list of firmware-supported 52-byte work-mode entries (`checksum[16] + name[32] + flags[4]`).
pub const PROP_WORK_MODE_LIST: u32 = 4037;

/// Single firmware work-mode descriptor returned by `PROP_WORK_MODE_LIST` (`4037`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WorkModeEntry {
    pub checksum: [u8; 16],
    pub name: String,
    pub flags: u32,
    pub raw_52: [u8; 52],
}

impl WorkModeEntry {
    /// Build the 54-byte `SET_STRUCT_EXT` payload for `PROP_WORK_MODE` (`1043`).
    pub fn to_set_payload(&self) -> [u8; 54] {
        let mut out = [0u8; 54];
        out[2..54].copy_from_slice(&self.raw_52);
        out
    }
}

/// Parse packed 52-byte firmware work-mode entries from `PROP_WORK_MODE_LIST` (`4037`).
pub fn parse_work_mode_list(raw: &[u8]) -> Vec<WorkModeEntry> {
    let mut entries = Vec::new();
    for chunk in raw.as_chunks::<52>().0 {
        let raw_52 = *chunk;
        let mut checksum = [0u8; 16];
        checksum.copy_from_slice(&chunk[0..16]);
        let name_end = chunk[16..48].iter().position(|&b| b == 0).unwrap_or(32);
        let name = String::from_utf8_lossy(&chunk[16..16 + name_end])
            .trim()
            .to_string();
        if name.is_empty() {
            continue;
        }
        let flags = u32::from_le_bytes([chunk[48], chunk[49], chunk[50], chunk[51]]);
        entries.push(WorkModeEntry {
            checksum,
            name,
            flags,
            raw_52,
        });
    }
    entries
}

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

/// Outcome of a single XU transaction attempt, classified for retry.
enum TransactOutcome {
    Success(XuResponse),
    /// Transient failure (IO error, bad magic, stale id, device busy) — retry.
    Retryable(io::Error),
    /// Non-recoverable failure (wrong opcode, invalid input) — do not retry.
    Fatal(io::Error),
}

/// Classification of a response header against the expected opcode / request id.
enum ReplyCheck {
    Ok,
    /// Device echoed a different opcode — command type rejected. Fatal.
    WrongOpcode { expected: u16, received: u16 },
    /// Device echoed a different request id — stale or interleaved reply. Retryable.
    WrongId { expected: u16, received: u16 },
}

pub(crate) trait XuPort: Send + Sync {
    fn set_cur(&self, unit: u8, selector: u8, data: &[u8]) -> io::Result<()>;
    fn get_cur(&self, unit: u8, selector: u8, len: u16) -> io::Result<Vec<u8>>;
}

impl XuPort for XuHandle {
    fn set_cur(&self, unit: u8, selector: u8, data: &[u8]) -> io::Result<()> {
        XuHandle::set_cur(self, unit, selector, data)
    }
    fn get_cur(&self, unit: u8, selector: u8, len: u16) -> io::Result<Vec<u8>> {
        XuHandle::get_cur(self, unit, selector, len)
    }
}

pub struct OrbbecXuClient<'a> {
    xu: &'a dyn XuPort,
    unit_id: u8,
}

impl<'a> OrbbecXuClient<'a> {
    pub fn new(xu: &'a XuHandle) -> Self {
        Self::with_unit(xu, ORBBEC_XU_UNIT)
    }

    pub fn with_unit(xu: &'a XuHandle, unit_id: u8) -> Self {
        Self::from_port(xu, unit_id)
    }

    pub(crate) fn from_port(xu: &'a dyn XuPort, unit_id: u8) -> Self {
        Self { xu, unit_id }
    }

    /// Execute one request/response transaction on Unit 4.
    ///
    /// Retries transient failures (IO error, bad magic, stale request id, device busy)
    /// up to [`XU_MAX_ATTEMPTS`] times with a [`XU_RETRY_DELAY_MS`] ms delay, matching the
    /// Orbbec SDK's `Protocol::execute`. Wrong-opcode replies are fatal and not retried.
    pub fn transact(&self, opcode: u16, payload: &[u8], resp_sel: u8) -> io::Result<XuResponse> {
        let _transaction = XU_TRANSACTION
            .lock()
            .map_err(|_| io::Error::other("XU transaction lock poisoned"))?;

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

        let mut last_err: Option<io::Error> = None;
        for attempt in 0..XU_MAX_ATTEMPTS {
            match self.transact_once(opcode, payload, req_sel, req_cap, resp_sel, resp_cap) {
                TransactOutcome::Success(resp) => return Ok(resp),
                TransactOutcome::Retryable(e) => {
                    last_err = Some(e);
                    if attempt + 1 < XU_MAX_ATTEMPTS {
                        std::thread::sleep(std::time::Duration::from_millis(XU_RETRY_DELAY_MS));
                    }
                }
                TransactOutcome::Fatal(e) => return Err(e),
            }
        }
        Err(last_err.expect("retry loop must yield an error after exhausting attempts"))
    }

    /// Perform a single XU request/response attempt and classify the outcome for retry.
    fn transact_once(
        &self,
        opcode: u16,
        payload: &[u8],
        req_sel: u8,
        req_cap: usize,
        resp_sel: u8,
        resp_cap: u16,
    ) -> TransactOutcome {
        let req_id = NEXT_ID.fetch_add(1, Ordering::Relaxed);
        let size_words = payload.len().div_ceil(2) as u16;

        let mut tx = vec![0u8; req_cap];
        tx[0..2].copy_from_slice(&MAGIC_HOST_REQ.to_le_bytes());
        tx[2..4].copy_from_slice(&size_words.to_le_bytes());
        tx[4..6].copy_from_slice(&opcode.to_le_bytes());
        tx[6..8].copy_from_slice(&req_id.to_le_bytes());
        tx[8..8 + payload.len()].copy_from_slice(payload);

        // Control-transfer IO errors are transient (device not ready / bus hiccup) — retry.
        if let Err(e) = self.xu.set_cur(self.unit_id, req_sel, &tx) {
            return TransactOutcome::Retryable(e);
        }
        let rx = match self.xu.get_cur(self.unit_id, resp_sel, resp_cap) {
            Ok(rx) => rx,
            Err(e) => return TransactOutcome::Retryable(e),
        };

        let r_magic = u16::from_le_bytes([rx[0], rx[1]]);
        if r_magic != MAGIC_DEV_RESP {
            return TransactOutcome::Retryable(io::Error::new(
                io::ErrorKind::InvalidData,
                format!(
                    "unexpected XU response magic 0x{r_magic:04x} (expected 0x{MAGIC_DEV_RESP:04x})"
                ),
            ));
        }

        let r_size_words = u16::from_le_bytes([rx[2], rx[3]]);
        let r_opcode = u16::from_le_bytes([rx[4], rx[5]]);
        let r_req_id = u16::from_le_bytes([rx[6], rx[7]]);
        let r_status = u16::from_le_bytes([rx[8], rx[9]]);

        match check_reply_header(opcode, req_id, r_opcode, r_req_id) {
            ReplyCheck::Ok => {}
            ReplyCheck::WrongOpcode { expected, received } => {
                return TransactOutcome::Fatal(io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!(
                        "XU reply opcode mismatch: expected {expected:#06x}, received {received:#06x}"
                    ),
                ));
            }
            ReplyCheck::WrongId { expected, received } => {
                return TransactOutcome::Retryable(io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("XU reply id mismatch: expected {expected}, received {received}"),
                ));
            }
        }

        // Device busy: transient, retry.
        if r_status == RESP_STATUS_DEVICE_BUSY {
            return TransactOutcome::Retryable(io::Error::other(format!(
                "XU device busy (status=0x{r_status:04x}) opcode={opcode:#06x}"
            )));
        }

        let payload_bytes = ((r_size_words as usize) * 2).min(rx.len().saturating_sub(10));
        let r_payload = rx[10..10 + payload_bytes].to_vec();

        TransactOutcome::Success(XuResponse {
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

    /// Query the firmware's supported work-mode table (`PROP_WORK_MODE_LIST = 4037`).
    pub fn get_work_mode_list(&self) -> io::Result<Vec<WorkModeEntry>> {
        let raw = self.read_raw_data(PROP_WORK_MODE_LIST)?;
        Ok(parse_work_mode_list(&raw))
    }

    /// Parse a firmware version string like `"1.4.8"` into `(major, minor, patch)`.
    /// Tolerant of suffixes (`"1.5.9-beta"`) and garbage (returns `(0, 0, 0)`).
    pub fn parse_fw_version(s: &str) -> (u32, u32, u32) {
        let nums: Vec<u32> = s
            .trim()
            .split(|c: char| !c.is_ascii_digit())
            .filter_map(|p| p.parse::<u32>().ok())
            .collect();
        (
            nums.first().copied().unwrap_or(0),
            nums.get(1).copied().unwrap_or(0),
            nums.get(2).copied().unwrap_or(0),
        )
    }

    /// Switch work mode strictly by dynamic `PROP_WORK_MODE_LIST` (`4037`) name lookup —
    /// NO hardcoded fallback payload. Used on FW ≥ 1.5 where the 1.4.x-era fallback bytes
    /// are unverified: a missing/renamed mode fails loudly instead of silently writing
    /// stale mode data.
    pub fn set_work_mode_by_name_strict(&self, name: &str) -> io::Result<()> {
        let _ = self.set_int(PROP_LASER_STREAM_SYNC, 0);
        let _ = self.set_int(2019, 0);
        let entries = self.get_work_mode_list()?;
        let entry = entries
            .iter()
            .find(|e| e.name.eq_ignore_ascii_case(name.trim()))
            .ok_or_else(|| {
                io::Error::other(format!(
                    "work mode '{name}' not in FW mode list ({} entries) — refusing stale fallback payload",
                    entries.len()
                ))
            })?;
        self.set_struct_ext(PROP_WORK_MODE, &entry.to_set_payload())
    }

    pub fn current_work_mode_name(&self) -> io::Result<String> {
        let raw = self.get_struct_ext(PROP_WORK_MODE)?;
        if raw.len() <= 18 {
            return Err(io::Error::other("work-mode struct shorter than 18 bytes"));
        }
        let tail = &raw[18..];
        let end = tail.iter().position(|&b| b == 0).unwrap_or(tail.len());
        Ok(String::from_utf8_lossy(&tail[..end]).into_owned())
    }

    /// Switch firmware work mode by name via dynamic `PROP_WORK_MODE_LIST` (`4037`) lookup,
    /// falling back to the verified hardcoded payload for `fallback` if `4037` is unavailable.
    pub fn set_work_mode_by_name(&self, name: &str, fallback: WorkMode) -> io::Result<()> {
        match self.set_work_mode_by_name_strict(name) {
            Ok(()) => Ok(()),
            Err(_) => {
                let _ = self.set_int(PROP_LASER_STREAM_SYNC, 0);
                let _ = self.set_int(2019, 0);
                self.set_struct_ext(PROP_WORK_MODE, &fallback.payload_bytes())
            }
        }
    }

    /// Switch the CR-Scan Raptor firmware work mode (`LaserLines`, `ChipScaleSpeckle`, `SensorBinnedSpeckle`).
    pub fn set_work_mode(&self, mode: WorkMode) -> io::Result<()> {
        self.set_work_mode_by_name(mode.as_str(), mode)
    }

    /// Safely turn off all laser, LED, and button ring emitters.
    pub fn stop_emitters(&self) {
        let _ = self.try_stop_emitters();
    }

    /// Attempt every shutdown command even after a failure, returning the first error.
    pub fn try_stop_emitters(&self) -> io::Result<()> {
        let mut failure = None;
        for prop in [
            PROP_ACCEL_SWITCH,
            PROP_GYRO_SWITCH,
            PROP_LASER_STROBE,
            PROP_LASER_ENABLE_V14,
            PROP_BLUE_LASER_MODE,
            PROP_IR_LED_ENABLE,
            PROP_AUX_ENABLE,
            PROP_AUX_LEVEL,
            PROP_EMITTER_ENABLE,
            PROP_LED_LEVEL,
            PROP_BUTTON_LED,
        ] {
            if let Err(e) = emitter_result(prop, self.set_int(prop, 0)) {
                failure.get_or_insert(e);
            }
        }
        failure.map_or(Ok(()), Err)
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

fn check_reply_header(op: u16, id: u16, reply_op: u16, reply_id: u16) -> ReplyCheck {
    if op != reply_op {
        ReplyCheck::WrongOpcode {
            expected: op,
            received: reply_op,
        }
    } else if id != reply_id {
        ReplyCheck::WrongId {
            expected: id,
            received: reply_id,
        }
    } else {
        ReplyCheck::Ok
    }
}

// FW 1.4.8 rejects the optional legacy switch (239). The actual enable
// (152) and strobe (151) must acknowledge both activation and shutdown.
pub(crate) fn emitter_result(prop: u32, result: io::Result<()>) -> io::Result<()> {
    match result {
        Err(e) if prop == PROP_LASER_ENABLE && e.to_string().contains("status=0x0002") => Ok(()),
        other => other,
    }
}

#[cfg(test)]
mod transaction_tests {
    use super::*;
    #[test]
    fn only_legacy_laser_enable_can_be_unsupported() {
        let unsupported = || Err(io::Error::other("status=0x0002"));
        assert!(emitter_result(PROP_LASER_ENABLE, unsupported()).is_ok());
        assert!(emitter_result(PROP_LASER_ENABLE_V14, unsupported()).is_err());
        assert!(emitter_result(PROP_LASER_STROBE, unsupported()).is_err());
        assert!(emitter_result(PROP_LASER_ENABLE, Err(io::Error::other("timeout"))).is_err());
    }
    #[test]
    fn rejects_stale_and_wrong_opcode_replies() {
        assert!(matches!(check_reply_header(1, 2, 1, 2), ReplyCheck::Ok));
        // Stale request id -> retryable.
        assert!(matches!(check_reply_header(1, 2, 1, 1), ReplyCheck::WrongId { .. }));
        // Wrong opcode -> fatal.
        assert!(matches!(check_reply_header(1, 2, 2, 2), ReplyCheck::WrongOpcode { .. }));
    }

    #[test]
    fn classifies_device_busy_status_as_retryable_constant() {
        // The busy status constant must match the Orbbec SDK's HP_RESP_ERROR_DEVICE_BUSY.
        assert_eq!(RESP_STATUS_DEVICE_BUSY, 0x0003);
    }

    #[test]
    fn parses_prop_4037_work_mode_list_and_reconstructs_set_payload() {
        let laser = WorkMode::LaserLines.payload_bytes();
        let speckle = WorkMode::ChipScaleSpeckle.payload_bytes();
        // prop 4037 packs 52-byte records (payload[2..54]) plus optional 2-byte trailing pad.
        let mut raw = Vec::new();
        raw.extend_from_slice(&laser[2..54]);
        raw.extend_from_slice(&speckle[2..54]);
        raw.extend_from_slice(&[0u8, 0u8]);

        let entries = parse_work_mode_list(&raw);
        assert_eq!(entries.len(), 2);
        assert_eq!(entries[0].name, "Laser Lines Scan");
        assert_eq!(entries[0].flags, 0x2e);
        assert_eq!(entries[0].to_set_payload(), laser);
        assert_eq!(entries[1].name, "Chip Scale Speckle Scan");
        assert_eq!(entries[1].flags, 0x0a);
        assert_eq!(entries[1].to_set_payload(), speckle);
    }
}
