# Open3DScan

Clean-room, open-source, Linux-first 3D scanning, editing, alignment, meshing, texturing, and metrology suite — live-verified on the **Creality CR-Scan Raptor** (`VID 2bc5`, `PID 06a8` — 7-line blue laser + NIR structured light + 1280×800 RGB + 1 kHz HID IMU) and structured around a multi-scanner driver architecture for the Orbbec / Creality UVC-XU family (Raptor Pro, Raptor X, Otter, Ferret templates included).

> **Note:** Yes, this project is vibe-coded — and I don't really care, because there are no other open-source projects for these scanners. If it helps you scan on Linux without proprietary Windows-only software, enjoy it; PRs, bug reports, and hardware traces are always welcome.

- **Vulkan-only GPU architecture (no CUDA)** — runs natively on AMD APUs (unified memory), Intel, and NVIDIA via `wgpu`.
- **Rust core + desktop UI** (`eframe` + `egui` + `wgpu`) with an isolated **C++20 static library** (`scan-geom`) strictly for offline mesh repair, smoothing, and CAD/metrology operations.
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

## Running the Desktop UI (`scan-app`)

```bash
# Launch UI with synthetic MockScannerBackend (no scanner required; default if --live is omitted)
cargo run --release -p scan-app -- --mock

# Launch UI connected to a live CR-Scan Raptor over USB 3.0
cargo run --release -p scan-app -- --live
```

> **Tip:** For faster debug iteration while inspecting UI changes, omit `--release`:
> `cargo run -p scan-app -- --mock`

---

## Running the Headless CLI (`scan-cli`)

```bash
# Auto-discover connected scanners, cameras & HID IMU
cargo run -p scan-cli -- survey

# Query firmware/hardware version, work mode, and emitter status
cargo run -p scan-cli -- info

# Dump factory calibration & 4x 8 KB SPI flash blocks (read-only)
cargo run -p scan-cli -- dump-cal

# Parse dumped flash_0x200000.bin (intrinsics, stereo baseline, 7 blue laser planes)
cargo run -p scan-cli -- parse-cal

# Switch scanner firmware work mode (laser | nir | binned)
cargo run -p scan-cli -- mode laser

# Live interactive scan -> point cloud -> post-scan mesh menu
cargo run -p scan-cli -- scan

# Interactive mesh & export of an existing point cloud
cargo run -p scan-cli -- mesh captures/scan.ply

# Live CBR1 38-dot & laser flatness verification (read-only)
cargo run -p scan-cli -- calibrate

# Capture 1 blue-laser RLE frame, unpack, triangulate, and export PLY
cargo run -p scan-cli -- scan-frame captures/first_scan.ply

# Record stereo + HID + active calibration for offline replay
cargo run -p scan-cli -- record captures/session.raptor-raw --frames 60

# Reconstruct a completed stereo recording without scanner access
cargo run -p scan-cli -- process captures/session.raptor-raw captures/session.ply

# Run offline end-to-end TSDF -> Surface Nets -> C++20 hole-fill/smooth -> PLY/STL/OBJ/DXF
cargo run -p scan-cli -- demo-pipeline captures/demo_out

# Safe emitter control
cargo run -p scan-cli -- laser off
```

---

## Workspace Architecture

| Crate | Responsibility |
| :--- | :--- |
| `crates/scan-api` | Shared zero-dep UI ↔ Compute ↔ Backend types, capabilities, domain commands, `ScannerBackend` trait |
| `crates/scan-cal` | Factory flash (`sDF`/`aDF`) & `prop_4027` parsers, Brown-Conrady undistortion, 7-line laser & stereo triangulation, CBR1 QR board parser & blob detector, 3D-to-RGB colorization |
| `crates/scan-driver` | Multi-scanner `ScannerDriver`/`ScannerSession` traits, `ScannerRegistry`, sysfs discovery, Linux UVC XU (`UVCIOC_CTRL_QUERY`), Orbbec RLE decoder, V4L2 50/60 fps capture, pulsed RGB keyframes, HID IMU |
| `crates/scan-compute` | Modular Vulkan/CPU compute stages (`DepthPipeline`, `ComputeProfile`, split WGSL shaders) & 3D viewport renderer |
| `crates/scan-slam` | SE(3) math, IMU orientation fusion, marker/Kabsch alignment, 6-DoF Point-to-Plane ICP, sparse voxel-hash TSDF + Surface Nets, point-cloud editing, metrology |
| `crates/scan-geom` | Isolated C++20 offline geometry static library (Taubin smoothing, smooth normals, boundary-loop hole filling) |
| `crates/scan-io` | `.raptor-raw` recording container (`RAPTRAW1` + `ScannerMeta`) + binary PLY, binary STL, Wavefront OBJ, and 2D DXF cross-section writers |
| `crates/scan-backend` | `LiveScannerBackend`, `WorkerBackend`, `MockScannerBackend`, async surface worker & scene operations |
| `crates/scan-cli` | Headless hardware & batch processing CLI |
| `crates/scan-app` | Desktop GUI (`eframe` + `egui` + `wgpu`) |

---

## Clean-Room Documentation

- [Hardware & USB/V4L2 Topology](docs/hardware/raptor-usb-v4l2.md)
- [CBR1 Calibration Board QR Spec](docs/hardware/calibration-board-cbr1.md)
- [UVC Extension Unit Channels](docs/protocol/uvc-xu-channels.md)
- [Orbbec XU Command Protocol](docs/protocol/orbbec-xu-protocol.md)
- [Orbbec Factory Calibration Flash Layout](docs/protocol/orbbec-calibration-flash.md)
- [Orbbec 16-bit Byte-Swapped RLE Frame Format](docs/protocol/orbbec-rle-frame.md)
- [Raw Recording Metadata Specification](docs/protocol/raptor-raw-recording.md)
- [UI ↔ GPU ↔ Backend Bindings](docs/architecture/ui-bindings.md)
- [Live Reconstruction & Validation](docs/architecture/live-reconstruction.md)

> Laser-power control remains disabled pending hardware verification.

---

## Development & Verification

```bash
cargo check --workspace
cargo test --workspace
cargo clippy --workspace --all-targets
```

## License

Dual-licensed under **MIT** or **Apache-2.0**.
