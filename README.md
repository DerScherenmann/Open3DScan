# CrealityRaptorReverse

Clean-room, open-source, Linux-first 3D scanning, editing, alignment, meshing, texturing, and metrology suite for the **Creality CR-Scan Raptor** (`VID 2bc5`, `PID 06a8` — 7-line blue laser + NIR structured light + 1280×800 RGB + 1 kHz HID IMU).

- **Vulkan-only GPU architecture (no CUDA)** — runs natively on AMD APUs (unified memory), Intel, and NVIDIA.
- **Rust core + desktop UI** (`eframe` + `egui` + `egui_dock` + `wgpu`) with an isolated **C++20 static library** (`raptor-geom-cpp`) strictly for offline mesh repair, smoothing, and CAD/metrology operations.
- **Beyond CrealityScan**: non-destructive `.raptor-raw` frame retention, diameter-agnostic marker tracking (3 mm, 6 mm, and using the **CBR1 calibration board** as a zero-drift marker plane), pulsed white-LED RGB keyframes, CAD primitive fitting, 3-2-1 datum alignment, deviation maps, and 2D DXF cross-section export.

---

## Prerequisites (Linux)

- Rust toolchain (`cargo`, `rustc` — Rust 2024 edition)
- C++20 compiler (`g++` or `clang++`) and `ar`
- Vulkan drivers (e.g. `mesa` / RADV on AMD, ANV on Intel, or NVIDIA Vulkan)

### 1. Install USB & HID udev Rules (Required Once)
Grants non-root access to `/dev/hidraw*` (IMU) and disables USB autosuspend for 60 fps stability:

```bash
sudo cp tools/udev/99-creality-raptor.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
```

---

## Running the Desktop UI (`raptor-app`)

```bash
# Launch UI with synthetic MockRaptorBackend (no scanner required)
cargo run --release -p raptor-app -- --mock

# Launch UI connected to a live CR-Scan Raptor over USB 3.0
cargo run --release -p raptor-app -- --live
```

> **Note:** If you only want fast debug iteration while inspecting UI changes, omit `--release`:
> `cargo run -p raptor-app -- --mock`

---

## Running the Headless CLI (`raptor-cli`)

```bash
# Auto-discover connected CR-Scan Raptor cameras & HID IMU
cargo run -p raptor-cli -- survey

# Query firmware/hardware version, work mode, and emitter status
cargo run -p raptor-cli -- info

# Dump factory calibration & 4x 8 KB SPI flash blocks (read-only)
cargo run -p raptor-cli -- dump-cal

# Parse dumped flash_0x200000.bin (intrinsics, stereo baseline, 7 blue laser planes)
cargo run -p raptor-cli -- parse-cal

# Switch scanner firmware work mode (laser | nir | binned)
cargo run -p raptor-cli -- mode laser

# Capture 1 blue-laser RLE frame, unpack, triangulate, and export PLY
cargo run -p raptor-cli -- scan-frame captures/first_scan.ply

# Record stereo + HID + active calibration for offline replay
cargo run -p raptor-cli -- record captures/session.raptor-raw --frames 60

# Reconstruct a completed stereo recording without scanner access
cargo run -p raptor-cli -- process captures/session.raptor-raw captures/session.ply

# Run offline end-to-end TSDF -> Surface Nets -> C++20 hole-fill/smooth -> PLY/STL/OBJ/DXF
cargo run -p raptor-cli -- demo-pipeline captures/demo_out

# Safe emitter control
cargo run -p raptor-cli -- laser off
```

---

## Workspace Architecture

| Crate | Responsibility |
| :--- | :--- |
| `crates/raptor-api` | Shared zero-dep UI ↔ GPU ↔ Backend types, domain commands, `RaptorBackend` trait |
| `crates/raptor-usb` | Sysfs discovery, Linux UVC XU (`UVCIOC_CTRL_QUERY`), Orbbec RLE decoder, V4L2 50/60 fps capture, pulsed RGB keyframes, HID IMU |
| `crates/raptor-cal` | Factory flash (`sDF`/`aDF`) & `prop_4027` parsers, Brown-Conrady undistortion, 7-line laser & stereo triangulation, CBR1 QR board parser & blob detector, 3D-to-RGB colorization |
| `crates/raptor-gpu` | Vulkan / `wgpu` 3D viewport renderer & GPU compute shaders |
| `crates/raptor-slam` | SE(3) math, IMU orientation fusion, marker/Kabsch alignment, 6-DoF Point-to-Plane ICP, sparse voxel-hash TSDF + Surface Nets, point-cloud editing, metrology |
| `crates/raptor-geom-cpp` | Isolated C++20 offline geometry static library (Taubin smoothing, smooth normals, boundary-loop hole filling) |
| `crates/raptor-io` | `.raptor-raw` recording container + binary PLY, binary STL, Wavefront OBJ, and 2D DXF cross-section writers |
| `crates/raptor-cli` | Headless hardware & batch processing CLI |
| `crates/raptor-app` | Desktop GUI (`eframe` + `egui` + `egui_dock` + `wgpu`) |

---

## Clean-Room Documentation

- [Hardware & USB/V4L2 Topology](docs/hardware/raptor-usb-v4l2.md)
- [CBR1 Calibration Board QR Spec](docs/hardware/calibration-board-cbr1.md)
- [UVC Extension Unit Channels](docs/protocol/uvc-xu-channels.md)
- [Orbbec XU Command Protocol](docs/protocol/orbbec-xu-protocol.md)
- [Orbbec Factory Calibration Flash Layout](docs/protocol/orbbec-calibration-flash.md)
- [Orbbec 16-bit Byte-Swapped RLE Frame Format](docs/protocol/orbbec-rle-frame.md)
- [UI ↔ GPU ↔ Backend Bindings](docs/architecture/ui-bindings.md)

---

## Development & Verification

```bash
cargo check --workspace
cargo test --workspace
cargo clippy --workspace --all-targets
```

## License

Dual-licensed under **MIT** or **Apache-2.0**.

See [live reconstruction and validation](docs/architecture/live-reconstruction.md) for the
implemented pipeline, conservative correspondence gates, recording controls and current limits.
The [raw metadata specification](docs/protocol/raptor-raw-recording.md) documents calibration,
clock domains and completion records. Laser-power control remains disabled pending verification.
