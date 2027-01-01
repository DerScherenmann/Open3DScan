# CR-Scan Raptor — Device Calibration Binary Formats

### Gen 1 firmware 1.5.9 paired dump: profile selection

Two independent 8192-byte containers, not one eight-entry table. At entry +16 the observed work-mode prefix occupies up to 16 bytes; trailing bytes after LAS_L_SCAN are not reliably zero. IR and RGB sizes start at +32 and +36.

- 0x200000: LAS_L_SCAN full and 1520×1200, then CROSS_LAS_L_SCAN full and 1520×1200. Decoded geometry matches pairwise (0=2, 1=3). REA 7.2.0 static strings in lib_orbbec_scan.dll (hash in raptor-temperature.md), file window 67382600+2800, match this order and asymmetric crop (400 px from IR1 left, IR2 right). This does not prove runtime dispatch or cross-laser hardware.
- 0x202000: LAS_L_SCAN 1920×1200, 1520×1200, 1320×1040, 960×600. Do not select by index across blocks. No evidence here of automatic fallback.
- All seven sheets are identical across profiles **within** each block; only slots 0–3 of each ten-float record are populated. The two blocks differ.

Reproduce with `ODS_RAPTOR_PROFILE_PAIR=/path/to/paired.bin cargo test -p scan-cal --test raptor_profiles -- --ignored --nocapture`. Projects synthetic A sheet points to IR1 and intersects identical pixels using each calibration. At Z=300 mm, Y=0, B minus A depth ranges from +0.659 to +1.122 mm. Sensitivity only, not a stereo pipeline result or ground truth.

Decoded from live `raptor-cli dump-cal` captures (`2bc5:06a8`, FW `1.5.7`).

## 1. `prop_4027` (`0x0fbb`, 760 bytes) — Runtime Camera Param Table
Array of **5** packed 152-byte `ObCameraParam` records (one per resolution/mode pair):

| Offset | Size | Type | Field |
| :--- | :---: | :--- | :--- |
| `0x00` | 20 | `4×f32, 2×u16` | Depth/IR intrinsics: `fx, fy, cx, cy, width, height` |
| `0x14` | 20 | `4×f32, 2×u16` | RGB intrinsics: `fx, fy, cx, cy, width, height` |
| `0x28` | 32 | `8×f32` | Depth/IR distortion: `k1, k2, k3, k4, k5, k6, p1, p2` |
| `0x48` | 32 | `8×f32` | RGB distortion: `k1, k2, k3, k4, k5, k6, p1, p2` |
| `0x68` | 36 | `9×f32` | `R` (3×3 row-major rotation matrix, IR -> RGB) |
| `0x8c` | 12 | `3×f32` | `t` (3×1 translation vector in mm, IR -> RGB) |

## 2. `flash_0x200000` (`sDF` v0x11 / `aDF` v0x0e) — Line-Laser & Stereo Calibration
SPI flash container header (`0x00..0x30`):
- `0x00`: `version: u8` (`0x11`), `magic: [u8; 3]` (`"sDF"`)
- `0x04`: `crc32: u32`, `payload_len: u32` (`6780`), `flash_addr: u32` (`0x200000`)

Inner `aDF` array header (`0x30..0x3c`):
- `0x30`: `type: u8` (`0x0e`), `magic: [u8; 3]` (`"aDF"`)
- `0x34`: `entry_count: u32` (`4`), `entry_stride: u32` (`0x0690 = 1680` bytes)

Each 1680-byte entry (Entry `i` starts at `0x3c + i * 0x0690`, payload offsets relative to Entry 0 `0x00`):

| File Offset (Entry 0) | Size | Type | Field |
| :--- | :---: | :--- | :--- |
| `0x068` | 20 | `4×f32, 2×u16` | **IR1 (Left)** intrinsics (`fx, fy, cx, cy, w, h`) |
| `0x07c` | 32 | `8×f32` | **IR1** Brown-Conrady distortion (`k1..k6, p1, p2`) |
| `0x09c` | 20 | `4×f32, 2×u16` | **IR2 (Right)** intrinsics (`fx, fy, cx, cy, w, h`) |
| `0x0b0` | 32 | `8×f32` | **IR2** Brown-Conrady distortion (`k1..k6, p1, p2`) |
| `0x0d0` | 20 | `4×f32, 2×u16` | **RGB** intrinsics (`fx, fy, cx, cy, w, h`) |
| `0x0e4` | 32 | `8×f32` | **RGB** Brown-Conrady distortion (`k1..k6, p1, p2`) |
| `0x104` | 48 | `9×f32, 3×f32` | Stereo extrinsics **IR1 -> IR2** (`R`, `t` mm; `||t|| ≈ 131.27 mm`) |
| `0x134` | 48 | `9×f32, 3×f32` | Extrinsics **IR1 -> RGB** (`R`, `t` mm) |
| `0x164` | `7 × 40` | `7 × [f32; 10]` | **7 parallel blue laser sheets** (40-byte records; first 4 floats active: `[c0, c1, c2, c3]`) |
| `0x664` | 36 | `9×f32` | Essential matrix `E = [t]_x R` (`IR1 -> IR2`, row-major) |
| `0x688` | 36 | `9×f32` | Fundamental matrix `F = K_IR2^{-T} E K_IR1^{-1}` (row-major) |

### Verified Laser Sheet Equation & Raw Frame Mapping
- **Laser sheet surface (IR1 frame, mm)**: `x = c0 * y^2 + c1 * y + c2 * z + c3`.
  Including the quadratic `c0 * y^2` curvature term reduces stereo stripe residuals from `0.124 mm` to `0.050 mm` (median stereo reprojection `0.165 px` across visible sheets).
- **Camera assignment verified by `E` and `F`**: `0x068` is `IR1`, `0x09c` is `IR2`, and `0x104` is `IR1 -> IR2` (`max |E_blob - [t]_x R| < 1e-5`, `max |F_blob - K2^{-T} E K1^{-1}| < 1e-7`).
- **Raw laser V4L2 mapping**: Unrectified `1920x1200` `GREY` laser streams from V4L2 (`cam1` = Interface 0/1, `cam2` = Interface 2/3) are swapped and horizontally mirrored relative to `flash_0x200000`:
  `IR1 = flipX(cam2)` and `IR2 = flipX(cam1)` (`u_cal = (width - 1) - u_raw`).
  Rectified NIR streams (`prop_4026`/`prop_4027`) already match `(cam1, cam2)` directly without swap or mirror.
