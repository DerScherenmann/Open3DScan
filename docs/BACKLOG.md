# Backlog

## Blue Laser Color Scanning via Alternating Strobes

- **Current state**: Color mapping is disabled in Blue Laser modes (`BlueLaser7Line`, `BlueLaserCrossLines`) because enabling the white/IR fill LEDs (`PROP_WHITE_LED_LEVEL = 192`, `PROP_IR_LED_ENABLE = 158`) continuously floods the 450 nm-sensitive stereo cameras, washing out retro-marker contrast and blue laser stripe SNR (and breaking tracking). CrealityScan similarly disables texture/color mode during blue-laser scanning.
- **Idea to investigate**: Test hardware or firmware-synchronized **alternating strobes** — interleaving blue-laser/marker frames (white LEDs off) with short white-LED RGB color frames (laser off), or running RGB capture in ambient light on a separate low-priority channel that cannot starve IR1/IR2 stereo pairing.
- **Prerequisites**:
  - Verify whether Raptor firmware XU sync/strobe properties (`PROP_SYNC_CONFIG`, `PROP_LASER_STROBE`, `PROP_WHITE_LED_LEVEL`) support frame-alternated white-LED flashing without dropping stereo lock.
  - Decouple RGB frame delivery into a latest-frame slot separate from the IR1/IR2 stereo queue so 1280x800 YUYV bandwidth never introduces stereo pairing jitter.

---

## Hardware, Calibration & Multi-Scanner Features (Planned)

Features identified in vendor scanner capabilities that are not yet implemented in Open3DScan:

- **IMU factory calibration (`T_cam_imu`, `timeshift_cam_imu`, biases)**: Parse device-specific IMU-to-camera extrinsics and timestamp offset instead of using fixed axis defaults (requires live verification of the flash/XU IMU block per scanner model).
- **Laser current / power control**: Implement safe laser brightness / current scaling (`laser_power_supported = true`) and combined exposure + laser-current stepping once verified on hardware.
- **USB 2.0 & Wireless Bridge fallback stream profiles**: Add connection-speed-aware stream profiles (`USB2`, `Ethernet`/WiFi) and support for `Scan Bridge` (`2bc5:0c01`) and `Lite Bridge` (`2bc5:0c07`).
- **Temperature- & multi-distance calibration**: Support multi-distance stereo calibration tables, temperature-indexed calibration drift compensation, and precomputed undistortion LUTs.
- **Full calibration write-back**: Extend `scan-cli calibrate` from read-only verification to intrinsics/extrinsics + laser light-plane re-calibration and flash write-back (with mandatory backup & user confirmation).
- **Device extras**: Battery telemetry for wireless/battery models, button beep mute, double-click & Otter button mappings, and Sermoon P1 USB/ADB/MTP/WiFi mode switching.

---

## Scanning & Post-Processing Features (Planned)

- **Live scan rewind**: Frame/checkpoint rollback during live scanning to undo recent frames after a tracking slip (post-scan Undo and non-destructive `.raptor-raw` replay already exist).
- **Super-detail ROI scanning**: Higher-resolution voxel grid (`detail_voxel_size`) inside a user-selected region of interest.
- **Photogrammetry reference rods & global marker framework**: QR-coded scale bars for metrological scale lock over large objects, plus global marker-framework import/export and bundle optimization.
- **Multi-view texture blending & RGB keyframe replacement**: MVE-style multi-view texture projection with seamless blending and manual RGB keyframe replacement.
- **Auto-orientation & connected-component segmentation**: Automatic upright mesh orientation and multi-object connected-component splitting.
- **Per-mode default meshing presets**: Mode-specific default voxel size, smoothing, and hole-fill thresholds.
- **3D Gaussian Splatting (3DGS) export**: Export fused RGB+geometry captures as 3DGS splats.
