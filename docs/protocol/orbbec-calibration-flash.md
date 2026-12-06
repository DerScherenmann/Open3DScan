# CR-Scan Raptor — Factory Calibration Binary Formats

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
| `0x164` | `7 × 40` | `7 × [f32; 10]` | **7 parallel blue laser planes** (40-byte records; first 4 floats active) |
