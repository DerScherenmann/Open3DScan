# Creality CR-Scan Raptor — Hardware & USB/V4L2 Specification

## 1. USB Identity
- **Vendor ID**: `0x2bc5` (Orbbec 3D Technology International, Inc.)
- **Product ID**: `0x06a8` (CR-Scan Raptor)
- **USB Speed**: SuperSpeed USB 3.0 (5 Gbps)
- **Manufacturer String**: `Creality`
- **Product String**: `CR-Scan Raptor`
- **Configurations**: 1 (`bNumInterfaces = 7`, `MaxPower = 896 mA`, external 12V/2A DC)

## 2. Interface & Endpoint Topology

| Interfaces | Class | Endpoint | V4L2 Nodes | Extension Unit (XU) | Role |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `0` (VC), `1` (VS) | UVC 1.10 Video | `0x81` Bulk IN | `/dev/video0`, `/dev/video1` | Unit `4`: `{a55751a1-f3c5-4a5e-8d5a-6854b8fa2716}` (17 controls) | Stereo IR Camera 1 (`GREY`, `MJPG`) + Primary Orbbec Control XU |
| `2` (VC), `3` (VS) | UVC 1.10 Video | `0x82` Bulk IN | `/dev/video2`, `/dev/video3` | Unit `8`: `{4242524f-0000-0000-0000-000000000001}` (`"ORBB"` #1, 3 controls) | Stereo IR Camera 2 (`GREY`, `MJPG`) |
| `4` (VC), `5` (VS) | UVC 1.10 Video | `0x83` Bulk IN | `/dev/video4`, `/dev/video5` | Unit `12`: `{4242524f-0000-0000-0000-000000000002}` (`"ORBB"` #2, 255 controls) | RGB Texture Camera (`YUYV`, `MJPG`) |
| `6` | HID 1.11 | `0x85` Interrupt IN (248 B, 1 ms) | `/dev/hidraw*` | — | IMU (accelerometer/gyroscope) & hardware buttons |

> Note: `{a55751a1-f3c5-4a5e-8d5a-6854b8fa2716}` is the standard Orbbec UVC Extension Unit GUID used by open-source `OrbbecSDK` / `OrbbecSDK_v2` for vendor property commands, laser/LED control, and calibration blob reads. `0x4242524f` spells `"ORBB"` in little-endian ASCII.

## 3. V4L2 Stream Formats

### Stereo IR Cameras (`/dev/video0`, `/dev/video2`)
- **Pixel Formats**: `GREY` (8-bit greyscale), `MJPG`
- **Key Modes**:
  - `960x600` up to **90 fps**
  - `1280x800` up to **60 fps**
  - `1520x1200` up to **60 fps**
  - `1600x1000` up to **60 fps**
  - `1920x1200` up to **50 fps**
  - `480x300` up to **60 fps**
- **Standard V4L2 Controls**:
  - `gain`: `1000..15000` (step `100`, default `1000`)
  - `exposure_time_absolute`: `100..3000` (step `1`, default `3000`)

### RGB Texture Camera (`/dev/video4`)
- **Pixel Formats**:
  - `YUYV` (4:2:2): `1280x800` up to **30 fps**, `640x400` up to **30 fps**
  - `MJPG`: `1280x800` up to **60 fps**, `640x400` up to **60 fps**
- **Standard V4L2 Controls**: `brightness`, `contrast`, `saturation`, `white_balance_automatic`, `gain`, `power_line_frequency`, `white_balance_temperature`, `sharpness`, `auto_exposure`, `exposure_time_absolute`.

## 4. Reference Software Architecture Observations (CrealityScan)
- Built on **Unity IL2CPP** (`GameAssembly.dll` + `UnityPlayer.dll`).
- Native backend plugins (`CrealityScan_Data/Plugins/x86_64/`) separate cleanly into:
  1. **Hardware Transport**: `OrbbecSDK-stock.dll` (Orbbec UVC XU + HID IMU protocol).
  2. **Calibration Parsers**: `calib_params_parser_ob_pro.dll`, `imu_calib_params_parser.dll`, `line_laser_param_preprocessing.dll`, `soc_linelaser_param_processing.dll`, `create_distortion_lut.dll`, `polarLine.dll`.
  3. **Depth & Scanning Engine**: `mx6600_depth_engine.dll`, `soc_depth_engine.dll`, `lib_orbbec_scan.dll`, `opencv_world455.dll`, `onnxruntime.dll`.
