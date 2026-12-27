# Open3DScan

Clean-room, open-source, Linux-first 3D scanning, editing, alignment, meshing, texturing, and metrology suite designed to support **all 3D scanners** through a pluggable driver architecture (`ScannerDriver` + declarative device profiles in [`crates/scan-driver/profiles/orbbec_scanners.toml`](crates/scan-driver/profiles/orbbec_scanners.toml)).

> **Hardware Support Status:** Open3DScan is built as a general multi-scanner suite, **but only the first-generation Creality CR-Scan Raptor (`VID 2bc5`, `PID 06a8`) has been tested and live-verified on hardware**. All other Orbbec / Creality scanner profiles (Raptor Pro, Raptor X, Raptor Pro Max, Raptor Pika, Otter, Otter Lite, Ferret / Ferret Pro, Sermoon S1 / X1 / P1 / P1S, M1 Ultra) are included with their default USB PIDs, modes, depth ranges, and exposure limits, but remain **untested (`verified = false`)** — they allow read-only USB discovery/probing and block active emitter/mode writes until verified on real hardware.

> **Note:** Yes, this project is vibe-coded — and I don't really care, because there are no other open-source projects for these scanners. If it helps you scan on Linux without proprietary Windows-only software, enjoy it; PRs, bug reports, and hardware traces for other scanners are always welcome.

- **Vulkan-only GPU architecture (no CUDA)** — runs natively on AMD APUs (unified memory), Intel, and NVIDIA via `wgpu`.
- **Rust core + desktop UI** (`eframe` + `egui` + `wgpu`) with an isolated **C++20 static library** (`scan-geom`) strictly for offline mesh repair, smoothing, and CAD/metrology operations.
- **Beyond CrealityScan**: non-destructive `.raptor-raw` frame retention, diameter-agnostic marker tracking (3 mm, 6 mm, and using the **CBR1 calibration board** as a zero-drift marker plane), pulsed white-LED RGB keyframes, CAD primitive fitting, 3-2-1 datum alignment, deviation maps, and 2D DXF cross-section export.

---

## Prerequisites (Linux)

- Rust toolchain (`cargo`, `rustc` — Rust 2024 edition)
- C++20 compiler (`g++` or `clang++`) and `ar`
- Vulkan drivers (e.g. `mesa` / RADV on AMD, ANV on Intel, or NVIDIA Vulkan)

### Scanner setup (no terminal required)

Run the native desktop release as your normal user. Connect a first-generation CR-Scan Raptor and open **Preferences → Hardware** or **Scanners → Set up scanner**. The wizard checks USB, video, HIDRAW and the USB device's actual power state. If prompted, install the bundled helper package, approve the device-specific rule through Polkit, then reconnect the scanner. On Bazzite, restart after staging the helper RPM. This does not change global USB power management. Never launch the app with sudo.

[Setup guide and packaging](docs/hardware/scanner-setup.md) · [HTML roadmap](docs/roadmap.html)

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
- [Orbbec Device Profiles & Work-Mode Discovery](docs/protocol/orbbec-device-profiles.md)
- [Orbbec Factory Calibration Flash Layout](docs/protocol/orbbec-calibration-flash.md)
- [Orbbec 16-bit Byte-Swapped RLE Frame Format](docs/protocol/orbbec-rle-frame.md)
- [Raw Recording Metadata Specification](docs/protocol/raptor-raw-recording.md)
- [UI ↔ GPU ↔ Backend Bindings](docs/architecture/ui-bindings.md)
- [Live Reconstruction & Validation](docs/architecture/live-reconstruction.md)

---

## Missing Features & Untested Areas

- **Calibration (untested):** The CBR1 calibration routine (`scan-cli calibrate`) has **not** been tested on hardware yet and currently performs read-only verification only — writing updated calibration data back to scanner SPI flash is not implemented.
- **Firmware updates (not implemented):** Updating scanner firmware is not supported and not tested; use the official vendor software if a firmware update is required.
- **Laser-power control:** Disabled pending hardware verification.
- **Other scanners (untested):** Only the **first-generation CR-Scan Raptor (`2bc5:06a8`)** is tested on real hardware. All other profiles in [`crates/scan-driver/profiles/orbbec_scanners.toml`](crates/scan-driver/profiles/orbbec_scanners.toml) (Raptor Pro, Raptor X, Raptor Pro Max, Raptor Pika, Otter, Otter Lite, Ferret / Ferret Pro, Sermoon S1 / X1 / P1 / P1S, M1 Ultra) are gated with `verified = false` (read-only USB discovery/probing only) until verified with live hardware traces. Non-Orbbec scanner families can be added by implementing `ScannerDriver`.

---

## Development & Verification

```bash
cargo check --workspace
cargo test --workspace
cargo clippy --workspace --all-targets
```

## License

Dual-licensed under [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), at your option.
