# Orbbec / Creality 3D Scanner Device Profiles & Work-Mode Protocol

Clean-room specification of USB identifiers, default scanning modes, depth envelopes, exposure limits, and dynamic XU work-mode discovery for the Orbbec / Creality UVC-XU scanner family (`VID 0x2bc5`).

Runtime profiles are stored in [`crates/scan-driver/profiles/orbbec_scanners.toml`](../../crates/scan-driver/profiles/orbbec_scanners.toml) and loaded by `scan_driver::profiles`.

> **Hardware verification status:** Only the **first-generation CR-Scan Raptor (`2bc5:06a8`)** has been live-tested and verified (`verified = true`). All other models are marked `verified = false` (read-only USB discovery & probing only) until verified on live hardware.

---

## 1. USB Vendor & Product IDs (`VID 0x2bc5`)

| PID | Model | Status in Open3DScan | Notes |
| :--- | :--- | :--- | :--- |
| `0x069c` | CR-Scan Ferret | Unverified (`verified = false`) | NIR structured light only, no HID IMU |
| `0x06a1` | CR-Scan Ferret Pro | Unverified (`verified = false`) | NIR structured light only |
| `0x06a8` | **CR-Scan Raptor (1st Gen)** | **Verified (`verified = true`)** | 7-line blue laser + NIR + RGB + 1 kHz HID IMU |
| `0x06da` | CR-Scan Otter | Unverified (`verified = false`) | Dual-range NIR structured light + RGB + IMU |
| `0x0c00` | CR-Scan Raptor X | Unverified (`verified = false`) | Blue laser (parallel + cross) + NIR + RGB + IMU |
| `0x0c01` | Scan Bridge | Not yet implemented | Wireless bridge accessory |
| `0x0c03` | CR-Scan Raptor Pro | Unverified (`verified = false`) | Blue laser (parallel + cross) + NIR + RGB + IMU |
| `0x0c04` | CR-Scan Otter Lite | Unverified (`verified = false`) | Dual-range NIR + RGB + IMU (`5000 µs` max exp) |
| `0x0c05` | Creality Sermoon X1 | Unverified (`verified = false`) | Blue laser (`Big Fov` / `Fast`) + NIR |
| `0x0c06` | Creality Sermoon S1 | Unverified (`verified = false`) | Blue laser (`Big FOV`) + NIR (`Fine` / `Fast` / `Large Range`) |
| `0x0c07` | Lite Bridge | Not yet implemented | Wireless bridge accessory |
| `0x0c08` | Creality Sermoon P1 | Unverified (`verified = false`) | Blue laser + NIR (USB/ADB/MTP/WiFi modes) |
| `0x0c09` | CR-Scan Otter Lite Basic | Unverified (`verified = false`) | Shares Otter Lite profile |
| `0x0c0b` | CR-Scan Raptor Pika | Unverified (`verified = false`) | Blue laser + NIR |
| `0x0c0d` | Creality Sermoon P1S / P1 Lite | Unverified (`verified = false`) | Shares Sermoon P1 family |
| `0x0c10` | Creality M1 Ultra | Unverified (`verified = false`) | Blue laser (`Big FOV` / `Fast B`) + NIR |
| `0x0c11` | CR-Scan Raptor Pro Max | Unverified (`verified = false`) | Blue laser (parallel + cross) + NIR + RGB + IMU |

---

## 2. Default Mode Parameters, Depth Ranges & Exposure Limits

| Family / Model | Work Modes | Default Depth Ranges (mm) | Exposure Limits (µs) | AE Ceilings (µs) |
| :--- | :--- | :--- | :--- | :--- |
| **CR-Scan Raptor (1st Gen)** | `Laser Lines Scan`, `Chip Scale Speckle Scan`, `Sensor Binned Speckle Scan` | Laser: `150–400`; NIR: `170–400`; Binned: `200–1200` | `100–12000` | Laser `1000–3000`, NIR `3000` |
| **Raptor Pro / X / Pro Max** | `Laser Lines Scan`, `Chip Scale Speckle Scan`, `Sensor Binned Speckle Scan` | 7-line: `160–400`; Cross: `200–550`; NIR: `170–400` / `200–1200` | `100–12000` | Laser `1000–3000`, NIR `3000` |
| **Raptor Pika** | `Laser Lines Scan`, `Speckle Scan` | Laser: `150–400`; NIR: `170–1000` | `100–12000` | Laser `1000–3000`, NIR `3000` |
| **CR-Scan Otter** | `Close_range_mode Default/Binocular`, `Long_range_mode Default/Binocular` | Close: `110–400`; Long: `180–1200` | `120–14000` | NIR `14000` |
| **CR-Scan Otter Lite / Basic** | `Close_range_mode Default/Binocular`, `Long_range_mode Default/Binocular` | Close: `120–400`; Long: `180–1200` | `120–5000` | NIR `5000` |
| **CR-Scan Ferret / Pro** | `Close_range_mode Default`, `Long_range_mode Default` | Close: `140–400`; Long: `200–720` | `100–12000` | NIR `3000` |
| **Sermoon S1 / X1 / P1 / P1S / M1 Ultra** | `Laser Lines Big Fov/FOV Scan`, `Laser Lines Fast [B] Scan`, `Speckle Fine/Fast/Middle/Large Range Scan` | Laser: `160/170–400` (Cross `200–550`); NIR: `160/170–400` / `200–1200` | `100–12000` | Laser `1000–3000`, NIR `3000` |

---

## 3. Dynamic Firmware Work-Mode Discovery (`PROP_WORK_MODE_LIST = 4037`)

Verified against live CR-Scan Raptor (`2bc5:06a8`, FW `1.5.7`) USB capture.

Reading `prop 4037` (`0x0fc5`) via `INIT_RAW_READ` (`0x001d`) -> `READ_RAW_CHUNK` (`0x001e`) -> `FINISH_RAW_READ` (`0x001f`) returns packed **52-byte records** (plus an optional 2-byte trailing pad):

| Offset | Size | Field | Description |
| :--- | :--- | :--- | :--- |
| `0..16` | 16 B | `checksum` | Firmware-specific 16-byte mode identifier/hash |
| `16..48` | 32 B | `name` | Null-terminated ASCII work-mode name |
| `48..52` | 4 B | `flags` | Little-endian `u32` mode flags (`0x2e` laser/calib, `0x0a`/`0x08` speckle) |

To switch modes via `SET_STRUCT_EXT` (`0x001c`, `prop 1043`), prepend `[0x00, 0x00]` to the matching 52-byte record to produce the exact 54-byte payload.

### Verified Raptor (1st Gen, FW 1.5.7) `prop 4037` Entries (7 modes, 366 bytes)
1. `Laser Lines Scan` (`flags = 0x2e`)
2. `Fast Laser Lines Scan` (`flags = 0x2e`)
3. `Chip Scale Speckle Scan` (`flags = 0x0a`)
4. `Sensor Crop Speckle Scan` (`flags = 0x0a`)
5. `Sensor Binned Speckle Scan` (`flags = 0x0a`)
6. `Binned Fast Speckle Scan` (`flags = 0x08`)
7. `Factory Calibration` (`flags = 0x2e`)

---

## 4. Additional Observed XU Calibration & Config Properties

- **`prop 4024` (`0x0fb8`, 110 bytes)**: Packed 5×22-byte stream resolution scaling table (`src_w: u16, src_h: u16, dst_w: u16, dst_h: u16, ...` — e.g. `1280x800 -> 480x300`, `1280x800 -> 1280x800`, `1280x800 -> 960x600`, `1280x800 -> 1920x1200`). Not IMU calibration.
- **`prop 1037` (`0x040d`, `GET_STRUCT_PROP`)**: Device clock on Raptor FW `1.5.9`, not temperature. The current XU reader returns 18 bytes. The first little-endian `u64` advances in microseconds: `4560641241`, `4562636188`, `4564640549` over host monotonic intervals of `1.994991` and `2.004405` seconds. Remaining bytes were zero; do not infer their meaning from these samples. An older FW `1.5.7` note attributed a 58-byte exposure/gain range (`200`, `12000`, `1000`, `15000`) to this ID; that attribution needs independent rechecking.
- **`prop 1003` (`0x03eb`, `GET_STRUCT_PROP`)**: Raptor FW `1.5.9` temperature data. The current reader returns 42 bytes: ten complete little-endian `f32` slots plus two trailing bytes. Slots 0–5 and 7 varied during idle; 6, 8 and 9 stayed zero. Physical sensor assignments are unverified. Do not equate the generic SDK field order with this firmware's board layout.
- **`prop 4036` (`0x0fc4`)**: Factory IMU calibration (`OBIMUCalibrateParams`, 976-byte `OBSingleIMUParams` records). Layout documented in `orbbec-xu-protocol.md`. The official app does not read it during init (usbmon-verified); our driver reads it non-fatally. An early probe noted 980 bytes — unverified; the raw blob is retained in recordings for offline reconciliation.
