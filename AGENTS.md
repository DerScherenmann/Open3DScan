# AGENTS.md — CrealityRaptorReverse

## 1. Mission
Build a clean-room, open-source, Linux-first 3D scanning, editing, alignment, meshing, texturing, and metrology suite for the **Creality CR-Scan Raptor** (7-line blue laser + NIR structured light + 1920x1200 RGB + IMU). Target full feature parity with CrealityScan plus pro workflows (non-destructive raw frame retention, Scan-to-CAD deviation maps, primitive fitting, 3-2-1 datum alignment, cross-section DXF export).

## 2. Locked Technical Architecture
- **OS & GPU Target**: Linux-first, **Vulkan Compute only (no CUDA)**. Designed to run fast on AMD APUs (unified memory / zero-copy `HOST_VISIBLE | DEVICE_LOCAL`), Intel, NVIDIA, and MoltenVK.
- **Rust Core & Frontend**:
  - Owns the entire real-time 60 fps path: USB/UVC driver (`nusb` + `v4l`), frame/IMU synchronization (`crossbeam-channel`), Vulkan compute & 3D viewport (`wgpu` / `ash`), tracking/SLAM (`nalgebra`/`glam`/`faer`), project I/O, and desktop UI (`eframe` + `egui` + `egui_dock`).
  - Real-time scanning must **never** cross FFI or serialize through IPC.
- **C++20 Geometry Bridge (`crates/raptor-geom-cpp`)**:
  - Isolated static library built via CMake and exposed to Rust through `cxx`.
  - Used **strictly** for offline batch operations: Screened Poisson meshing (`PoissonRecon`), curvature-continuous hole filling & repair (`CGAL`/`libigl`), UV/texture blending (`xatlas`/`mvs-texturing`), and CAD/metrology (`OpenCASCADE`).
  - Pass flat `&[f32]` / `&[u32]` vertex, normal, and index slices across FFI.

## 3. Workspace Layout & Crate Boundaries
Keep dependencies unidirectional:

| Crate | Responsibility | Allowed Internal Deps |
| :--- | :--- | :--- |
| `scan-api` | Shared zero-dep UI ↔ Compute ↔ Backend types, capabilities, `ScannerBackend` trait | None |
| `scan-cal` | Factory calibration parser, intrinsics, stereo extrinsics, laser planes | None |
| `scan-driver` | Multi-scanner `ScannerDriver`/`ScannerSession` traits, `ScannerRegistry`, V4L2/XU/HID transports, Creality/Orbbec drivers | `scan-api`, `scan-cal` |
| `scan-compute` | Modular Vulkan/CPU compute stages (`DepthPipeline`, `ComputeProfile`, split WGSL shaders) & 3D viewport | `scan-api`, `scan-cal` |
| `scan-slam` | Marker ellipse detection, PnP, IMU fusion, pose graph, sparse TSDF, multi-scan alignment | `scan-cal` |
| `scan-geom` | C++20 FFI bridge for offline meshing, repair, texturing, CAD | None |
| `scan-io` | Chunked project storage, `.raptor-raw` recordings (`RAPTRAW1` + `ScannerMeta`), PLY/STL/OBJ/3MF/GLB/E57 | None |
| `scan-backend` | `LiveScannerBackend`, `WorkerBackend`, `MockScannerBackend`, async surface worker & scene ops | `scan-api`, `scan-cal`, `scan-driver`, `scan-compute`, `scan-slam`, `scan-geom`, `scan-io` |
| `scan-cli` | Headless CLI (`survey`, `dump-cal`, `record`, `process`, `scan`) | `scan-api`, `scan-cal`, `scan-driver`, `scan-compute`, `scan-slam`, `scan-geom`, `scan-io` |
| `scan-app` | Desktop GUI (`eframe` + `egui` + `wgpu`) | `scan-api`, `scan-backend`, `scan-compute` |

### UI changes
- Before changing `scan-app`, read [the UI framework map](docs/architecture/ui-architecture.md), [design guidelines](docs/architecture/ui-design-guidelines.md) and the linked contracts for the affected components. Use [the test matrix](docs/architecture/ui-testing.md) for acceptance.
- **Only the Scan workspace may control scene acquisition.** No scan transport, live scanner status or physical Start shortcuts in Studio, Export or Calibration. Do not switch out of an armed, paused or recording session. Test with `--mock`, never a connected device by default.

## 4. Reverse-Engineering & Clean-Room Rules
- **Local Reference Inputs (Never Commit)**:
  - Installed Unity reference app (Wine prefix): `/home/derscherenmann/.local/share/crealityscan-linux/data/prefix/drive_c/Program Files/CrealityScan/`
  - Windows installers: `docs/original/` (gitignored).
- **Clean-Room Documentation**:
  - Document hardware descriptors (`lsusb -v`, `v4l2-ctl`) in `docs/hardware/`.
  - Document USB control/bulk commands, frame headers, IMU payloads, and calibration formats as original markdown specifications in `docs/protocol/`.
  - Document pipeline and shader designs in `docs/architecture/`.
  - **Never** copy decompiled proprietary source code, proprietary DLLs, shaders, or installers into the repository.

## 5. Hardware & USB Safety Rules
- **Read-Only First**: Always start with non-invasive discovery (`lsusb -v`, `v4l2-ctl`, `usbmon` passive capture) before sending custom USB control transfers.
- **No Firmware Writes**: Never issue firmware update, EEPROM write, or DFU commands to the scanner without explicit user confirmation.
- **Offline Determinism**: Record raw synchronized streams (`.raptor-raw`) early so laser extraction, triangulation, tracking, and meshing can be tested deterministically without the scanner plugged in.
- **Linux USB Stability**: Maintain udev rules in `tools/udev/` disabling USB autosuspend for the Raptor VID/PID.

## 6. Build, Test & Git Hygiene
- **Verification Commands**:
  ```bash
  cargo check --workspace
  cargo test --workspace
  cargo clippy --workspace --all-targets
  ```
- **Git Hygiene**:
  - Never commit `docs/original/`, `*.exe`, `*.dll`, `*.pcapng`, `*.raptor-raw`, or large exported meshes.
  - Never run `git commit` or `git push` autonomously; wait for explicit user instruction.
- **Phased Roadmap**:
  - **Phase 0**: Hardware recon (`lsusb`, V4L2, Unity `Managed/` & `Plugins/` survey, `usbmon` traces).
  - **Phase 1**: `raptor-usb` + `raptor-cal` + `raptor-cli` (init, mode/LED/laser control, calibration dump, `.raptor-raw` recorder).
  - **Phase 2**: GPU blue-laser sub-pixel extraction + stereo triangulation + NIR depth decoding.
  - **Phase 3**: Live marker + ICP + IMU tracking, sparse TSDF fusion, `raptor-app` `wgpu`/`egui` viewport.
  - **Phase 4**: Point cloud editing, multi-scan alignment, `raptor-geom-cpp` meshing, hole filling, texturing, export.
  - **Phase 5**: Metrology & reverse-engineering tools (STEP import, primitive fitting, 3-2-1 alignment, cross-section DXF, deviation heatmaps).
