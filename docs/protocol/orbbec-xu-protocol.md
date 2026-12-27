# CR-Scan Raptor — Orbbec UVC Extension Unit Protocol (Verified via `usbmon`)

Verified against live CR-Scan Raptor (`2bc5:06a8`, FW `1.5.7`, HW `V1.0`) on Interface `0`, Unit `4` (`{a55751a1-f3c5-4a5e-8d5a-6854b8fa2716}`).

## 1. Packet Framing
All vendor commands use `UVCIOC_CTRL_QUERY` (`SET_CUR` = `0x01`, `GET_CUR` = `0x81`) on **Unit 4**:
- **Request Channel**:
  - **Selector 2 (64 B)** for payloads ≤ 56 bytes (most commands).
  - **Selector 1 (512 B)** for payloads > 56 bytes (e.g., `SET_WORK_MODE` 58 B, `SET_STRUCT` 60 B).
- **Response Channel**:
  - **Selector 2 (64 B)** for short integer/status replies (`0x0001`, `0x0002`, `0x001d`, `0x001f`).
  - **Selector 1 (512 B)** for struct replies (`0x0003`, `0x001b`, `0x001a`).
  - **Selector 3 (1024 B)** for bulk raw-data & flash reads (`0x001e`, `0x0012`, `0x0019`).

### Request Header (8 bytes, little-endian)
| Offset | Type | Field | Value |
| :--- | :--- | :--- | :--- |
| `0..2` | `[u8; 2]` | `magic` | `0x47 0x4D` (`"GM"`, `u16 = 0x4D47`) |
| `2..4` | `u16` | `size_words` | Payload length in 16-bit words (`ceil(bytes / 2)`) |
| `4..6` | `u16` | `opcode` | Command opcode (see table below) |
| `6..8` | `u16` | `req_id` | Incrementing transaction sequence ID |

### Response Header (10 bytes, little-endian)
| Offset | Type | Field | Value |
| :--- | :--- | :--- | :--- |
| `0..2` | `[u8; 2]` | `magic` | `0x52 0x42` (`"RB"`, `u16 = 0x4252`) |
| `2..4` | `u16` | `size_words` | Response payload length in 16-bit words |
| `4..6` | `u16` | `opcode` | Echoed request opcode |
| `6..8` | `u16` | `req_id` | Echoed request ID |
| `8..10` | `u16` | `status` | `0x0000` = OK |

## 2. Verified Opcodes

| Opcode | Name | Request Payload | Response Selector & Payload |
| :--- | :--- | :--- | :--- |
| `0x0001` | `GET_INT_PROP` | `prop_id: u32` | Sel 2: `value: i32` |
| `0x0002` | `SET_INT_PROP` | `prop_id: u32, value: i32` | Sel 2: status |
| `0x0003` | `GET_STRUCT_PROP` | `prop_id: u32` | Sel 1: struct bytes |
| `0x0004` | `SET_STRUCT_PROP` | `prop_id: u32, data: [u8]` | Sel 2: status |
| `0x0011` | `INIT_RAW_READ_ALT` | `prop_id: u32` | Sel 2: size/header |
| `0x0012` | `READ_RAW_CHUNK_ALT` | `prop_id: u32, offset: u32, len: u32` | Sel 3: chunk bytes |
| `0x0013` | `FINISH_RAW_READ_ALT` | `prop_id: u32` | Sel 2: status |
| `0x0019` | `READ_FLASH` | `addr: u32, word_count: u16` | Sel 3: `word_count * 2` flash bytes |
| `0x001a` | `GET_DATA_INFO` | `prop_id: u32` | Sel 1/2: metadata |
| `0x001b` | `GET_STRUCT_EXT` | `prop_id: u32` | Sel 1: struct bytes (e.g. active work mode) |
| `0x001c` | `SET_STRUCT_EXT` | `prop_id: u32, data: [u8]` (Sel 1) | Sel 2: status (e.g. switch work mode) |
| `0x001d` | `INIT_RAW_READ` | `prop_id: u32` | Sel 2: `u16 flags, u32 total_size` |
| `0x001e` | `READ_RAW_CHUNK` | `prop_id: u32, offset: u32, len: u32` | Sel 3: chunk bytes |
| `0x001f` | `FINISH_RAW_READ` | `prop_id: u32` | Sel 2: status |

## 3. Verified Property IDs & Flash Calibration Regions

### Device & Mode Properties
- `1000` (`0x03e8`, `GET_STRUCT_PROP`): Firmware / hardware / SDK version strings (`"1.5.7"`, `"V1.0"`, `"1.0.2"`).
- `1043` (`0x0413`, `0x001b`/`0x001c`): Active device work mode (58-byte struct: 2-byte prefix + 16-byte checksum/ID + null-terminated ASCII name):
  - `"Laser Lines Scan"` (7-line blue laser)
  - `"Chip Scale Spe..."` (NIR structured light)
  - `"Sensor Binned ..."` (binned NIR mode)
- `4037` (`0x0fc5`, `0x001b`/`0x001a`): Supported work mode list.

### Calibration Raw Data Properties (`0x001d` / `0x001e` / `0x001f`)
- `4027` (`0x0fbb`, 760 bytes): Camera intrinsics & extrinsics float table (`fx, fy, cx, cy, width, height, ...`). NOTE: the depth-profile `cx` is a raw/rectification-space parameter, NOT the back-projection principal point of the delivered (rectified) NIR frames — e.g. the 1280×800 profile stores cx=963.047, and cx+dispOffset would land outside the image (1621 > 1280). Back-project with the rectified frame centre W/2 instead (see `docs/hardware/nir-x-backprojection-fix-20261208.md`). The RGB profiles in the same table are centred (cx≈W/2).
- `4026` (`0x0fba`, 28 bytes): Depth scale / baseline / zero-plane parameters (`mode, baseline, z0, focalPix, unit, dispOffset, invalidDisp`). `dispOffset` is a disparity bias added to the observed disparity (Z = focal·baseline/(d_raw + dispOffset)), not a principal-point separation.
- `4024` (`0x0fb8`, 110 bytes): Device / IMU configuration block.
- `4034` (`0x0fc2`, 364 bytes) & `4035` (`0x0fc3`, 60–200 bytes): Mode-specific sensor parameters.
- `4036` (`0x0fc4`): Factory IMU calibration (`OBIMUCalibrateParams`): `OBSingleIMUParams` records of 976 bytes each (little-endian, 8-byte-aligned doubles): `name[12] @0`, `version:u16 @12`, `imuModel:u16 @14`, `body_to_gyroscope[9] @16`, `acc_to_gyro_factor[9] @88`, accel intrinsics @160 (noiseDensity, randomWalk, referenceTemp, bias[3] g, gravity[3] g, scaleMisalignment[9], tempSlope[9]), gyro intrinsics @376 (noiseDensity, randomWalk, referenceTemp, bias[3] deg/s, scaleMisalignment[9], tempSlope[9]), magnetometer intrinsics @568 (referenceTemp, tempSlope[9], misalignment[9], softIron[9], scale[3], hardIron[3]), `timeshift_cam_to_imu @840`, `imu_to_cam_extrinsics[16] @848` (row-major 4x4, IMU -> depth camera). Parsed by `scan_cal::orbbec_flash::parse_imu_calib_blob`; the official app does NOT read this property during init (verified in `captures/raptor_init.pcapng`) — our driver reads it non-fatally for factory IMU bias. An early probe noted a 980-byte payload; the parser strictly accepts multiples of 976, and the raw blob is retained in calibration records/recordings for offline layout reconciliation.

### SPI Flash Calibration Regions (`0x0019`, read-only)
Read in 768-byte (`0x0180` words) chunks:
- `0x0b0000..0x0b2000` (8 KB)
- `0x200000..0x202000` (8 KB)
- `0x204000..0x206000` (8 KB)
- `0x20a000..0x20c000` (8 KB)

### Observed Control Integer Properties (`0x0001` / `0x0002`)
- `3` (`0x0003`): `1` -> `0` (NIR structured-light / LDP emitter enable). Official app: `1` while an NIR scan is active, `0` in blue-laser mode and at stop.
- `151` (`0x0097`): `0..1` (Hardware frame sync / strobe enable). Official app: `1` in blue-laser mode.
- `157` (`0x009d`): `0..1` (**Flood LED enable**). Live emitter probe (2026-12-08): the only app-controllable emitter that reaches the RGB camera (+4.9 mean over ambient, all work modes). Official app never sets it `1` (26 writes, all `0`) — it captures RGB under ambient light. We pulse it only for dark-room RGB keyframes.
- `158` (`0x009e`): `0..1` (**7-line blue laser enable**). Official app: `1` in Laser Lines work mode, `0` in NIR modes — work-mode driven, not tracking-mode driven.
- `164` (`0x00a4`): Status ring LED (`0` = pulsating green, `1` = static blue, `2` = static light blue, `3` = static green, `4` = static yellow, `5` = static orange, `6` = flashing red)
- `183` (`0x00b7`): Start button ring LED enable (`0`/`1`). Official app flashes it ~2 Hz during scans.
- `192` (`0x00c0`): `0..4` (Aux level). Official app writes `4` with prop `239` during ~430 ms capture events, but a live emitter probe (2026-12-08, FW 1.5.7) shows the pair produces **no visible emission** on either camera — semantics unresolved (likely laser/projector current). Kept `0`; not used for illumination. (Older notes calling these "12 white texture LEDs" were wrong.)
- `239` (`0x00ef`): `0..1` (Aux enable, pairs with `192`). Inert for illumination on FW 1.5.7. **Not** a laser enable — the blue laser is prop `158`. (Older notes calling this "secondary white/color illumination" were wrong.)
- `2019` (`0x07e7`): **Gyroscope enable** (`0`/`1`). Official app keeps it `0` (accel-only tracking).
- `2020` (`0x07e8`): **Accelerometer enable** (`0`/`1`). Configured ODR/full-scale while `0`, then set `1`.
- `2022` (`0x07ea`): **Accelerometer ODR**. Official app: `8`.
- `2024` (`0x07ec`): **Accelerometer full-scale range**. Official app: `2` (±2 g).
- `2026` (`0x07ea+2`): **Combined emitter drive** (laser current + NIR intensity). Official app default `2403`; sub-1600 kills projection.

  **IMU wire sequence** (verified `raptor_init.pcapng`, repeats every session): `2020=0 → 2019=0 → [2026=2403] → 2022=8 → 2024=2 → 2020=1`. Configure the sensor while OFF, then enable. (Earlier notes labelling `2020` "stream sync" were wrong — it is the accel switch.)
