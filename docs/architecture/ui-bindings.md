# UI ↔ GPU ↔ Backend Bindings Specification

## Ownership & Isolation
The UI agent owns `crates/raptor-app` (frontend panels, docking, toolbars, themes, shortcuts) and the 3D viewport renderer in `crates/raptor-gpu` (WGSL shaders, orbit/pan/zoom camera, point-cloud & mesh rendering).

Do **not** modify `crates/raptor-usb`, `crates/raptor-cal`, `crates/raptor-io`, `crates/raptor-cli`, `crates/raptor-slam`, or `crates/raptor-geom-cpp`. All UI ↔ GPU ↔ Backend communication flows strictly through the zero-dep `crates/raptor-api` crate.

## Shared Contract (`crates/raptor-api`)
- **`types.rs`**: `DeviceStatus`, `CameraPreviewFrame`, `SceneNode`, `PointCloudBuffer`, `MeshBuffer`, `ShadingMode`, `SelectionTool`, `MeshParams`, `HoleFillParams`, `DecimateParams`, `AppStateSnapshot`.
- **`commands.rs`**: Domain-grouped `UiCommand` envelope:
  - `UiCommand::Capture(CaptureCmd)` — hardware refresh, mode/tracking, laser/LED/exposure, scan lifecycle, raw recording, board calibration.
  - `UiCommand::Scene(SceneCmd)` — node selection/visibility/rename/delete, shading, selection tool, undo/redo.
  - `UiCommand::Edit(EditCmd)` — point deletion, auto floor cut, outlier & isolated component removal, multi-scan alignment.
  - `UiCommand::Mesh(MeshCmd)` — Poisson meshing, hole filling, smoothing, decimation, UV texturing.
  - `UiCommand::Metrology(MetrologyCmd)` — STEP import, primitive fitting, 3-2-1 datum alignment, deviation heatmap, cross-section slicing.
  - `UiCommand::Project(ProjectCmd)` — new/open/save project, PLY/STL/OBJ/3MF/GLB/E57/DXF export.
- **`backend.rs`**: `RaptorBackend` trait (`tick`, `snapshot`, `send`, `poll_events`, `camera_preview`, `point_cloud_buffer`, `mesh_buffer`).
- **Two Implementations in `crates/raptor-app/src/bindings/`**:
  - `MockRaptorBackend`: Offline synthetic Raptor (animated 7-line laser preview, 4,800-pt synthetic 3D scan with normals/colors/deviations, cube mesh generator).
  - `LiveRaptorBackend`: Wired to `raptor-usb` (`2bc5:06a8` discovery, FW readback, laser/LED/exposure XU controls).

## Recommended Modular Frontend Layout (`crates/raptor-app/src/`)
Organize panels as one file per workflow tab implementing a shared `WorkflowPanel` trait so new features (CloudCompare / Artec / EXModel tools) drop in as single files:
- `panels/scan.rs`
- `panels/edit.rs`
- `panels/align.rs`
- `panels/mesh.rs`
- `panels/texture.rs`
- `panels/metrology.rs`
- `panels/export.rs`
- `panels/scene_tree.rs` & `panels/camera_pip.rs`
- `panels/status_console.rs`
- `viewport.rs` (bridges `raptor-gpu` `wgpu` renderer into `egui`)
