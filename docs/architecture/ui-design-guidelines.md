# UI Design Guidelines — CrealityRaptorReverse

This document defines the visual language, layout hierarchy, interaction conventions, and rendering rules for the `raptor-app` desktop GUI and `raptor-gpu` 3D viewport.

## 1. Visual Identity & Color System

The interface uses a low-glare **Dark CAD / Scanning Studio** palette optimized for long scanning sessions and high contrast against blue laser lines, 3D point clouds, and metrology heatmaps.

| Role | Token (`theme.rs`) | RGB | Hex | Usage |
| :--- | :--- | :--- | :--- | :--- |
| Viewport Backdrop | — | `12, 15, 20` | `#0C0F14` | 3D viewport clear color & empty preview canvas |
| Panel Fill | `PANEL_BG` | `19, 23, 30` | `#13171E` | Dock panes, sidebars, top pipeline bar |
| Surface / Card | `SURFACE_BG` | `27, 33, 43` | `#1B212B` | Non-interactive widgets, grouped surfaces |
| Interactive Idle | — | `33, 41, 54` | `#212936` | Buttons, sliders, inputs at rest |
| Interactive Hover | — | `44, 56, 74` | `#2C384A` | Hovered controls (1 px cyan border) |
| Primary Accent | `ACCENT_CYAN` | `47, 184, 255` | `#2FB8FF` | Section headers, active tabs, selection outlines |
| Status Optimal / Locked | `STATUS_GREEN` | `52, 211, 109` | `#34D36D` | Connected scanner, Tracking Locked, 150–400 mm range |
| Status Warning / Degraded | `STATUS_YELLOW` | `245, 196, 56` | `#F5C438` | Tracking Degraded, warnings, active recording indicator |
| Status Error / Danger | `STATUS_RED` | `239, 68, 68` | `#EF4444` | Tracking Lost, Too Near (<150 mm), destructive delete actions |
| Status Too Far | `STATUS_BLUE` | `66, 153, 255` | `#4299FF` | Working distance >400 mm zone |

### Typography & Spacing
- **Proportional UI text**: default `egui` sans-serif for labels, buttons, and headers.
- **Monospace readouts**: always use monospace for numeric telemetry (FPS, point/triangle counts, bounding-box dimensions, working distance, IMU temperature, console logs) to prevent horizontal jitter during live 60 fps updates.
- **Spacing**: `item_spacing = (7.0, 6.0)`, `button_padding = (9.0, 4.0)`, `corner_radius = 4 px` for controls and `6 px` for banners/toasts.
- **Section hierarchy**: group inspector controls with `ui.separator()` and bold `ACCENT_CYAN` section titles.

## 2. Workspace Layout & Workflow Pipeline

### Top Workflow Bar
The top bar mirrors the end-to-end 3D scanning pipeline left to right:

`1. Scan → 2. Edit Cloud → 3. Align → 4. Mesh → 5. Texture → 6. Metrology → 7. Export`

**Stage Gating Rules**:
- **Scan**: always enabled.
- **Edit Cloud / Align / Mesh**: enabled only when at least one non-empty `PointCloud` exists in the scene.
- **Texture**: enabled only when at least one non-empty `Mesh` exists in the scene.
- **Metrology / Export**: enabled when the scene contains at least one node.
- Mesh-only export formats (`STL`, `OBJ`, `GLB`) must remain disabled unless the active node is a `Mesh`.

### Default `egui_dock` Layout
- **Left Dock (22% width)**:
  - Top (34% height): **Scene Tree** (visibility checkbox, type badge `[PC]`/`[MSH]`/`[CAD]`/`[PRM]`/`[2D]`, inline rename, focus camera `⌖`, delete `×`, active node stats).
  - Bottom (66% height): **Contextual Inspector** driven by the active workflow stage.
- **Center Dock**: **3D Viewport (Vulkan)** with top shading/camera mini-toolbar and overlaid Tracking Health Banner.
- **Right Dock (24% width)**: **Live Camera PiP (`IR1 / IR2 / RGB`)** + **Working Distance HUD Bar**.
- **Bottom Dock (20% height under viewport)**: **Console / Log & Job Progress Bar**.

## 3. Real-Time Scanning HUD Standards

### Tracking Health Banner
Rendered at top-center of the 3D viewport whenever `TrackingHealth != Idle`:
- **Locked**: solid translucent green banner (`TRACKING LOCKED`).
- **Degraded**: amber banner (`TRACKING DEGRADED — slow down or improve marker visibility`).
- **Lost**: high-contrast flashing red banner (`TRACKING LOST — aim back at scanned area or markers to relocalize`). Never abort a scan on tracking loss; keep the banner visible until automatic relocalization completes.

### Working Distance HUD Bar
Spans `100..500 mm` with CrealityScan-compatible color zones and a 16-bin live histogram:
- **`< 150 mm` (Red)**: `TOO NEAR (<150 mm)` — 12.5% left band.
- **`150..=400 mm` (Green)**: `OPTIMAL (150–400 mm)` — 62.5% center band.
- **`> 400 mm` (Blue)**: `TOO FAR (>400 mm)` — 25% right band.
- Draw a crisp white vertical median needle at `DeviceStatus.working_distance_mm`.

### Non-Blocking Notifications
- Surface `BackendEvent::{ToastInfo, ToastWarning, ToastError}` as stacked bottom-right toast cards with colored 1.5 px borders.
- Auto-expire after `4.5 s` and cap visible stack to 5 items. Never block live scanning with modal dialogs.

## 4. 3D Viewport & Vulkan/wgpu Rules

- **Backend lock**: `wgpu::Backends::VULKAN` only (no CUDA, DX12, Metal, or GLES).
- **Swapchain compatibility**: set `multisampling: 0` and `depth_buffer: 0` on `eframe::NativeOptions` so `egui`'s swapchain pass stays `sample_count = 1`.
- **Offscreen 3D pass**: render the 3D scene into a dedicated `sample_count = 1` offscreen `Rgba8UnormSrgb` color texture + `Depth32Float` depth buffer, and composite via `egui_wgpu::Renderer::register_native_texture`.
- **No GPU re-upload churn**: track `PointCloudBuffer.revision` and `MeshBuffer.revision` and upload vertex/instance buffers only when revisions change.
- **Portable wireframe**: render wireframes via a `LineList` edge index buffer rather than `POLYGON_MODE_LINE` so every Vulkan driver is supported.
- **Camera & selection controls**:
  - Primary drag: Orbit when `SelectionTool::None`; otherwise draw interactive `Box`, `Lasso`, or `Brush` overlay.
  - Middle or secondary drag: Pan.
  - Scroll wheel: Smooth zoom.
- **Deviation Heatmap scale**: Blue (negative) → Cyan → Green (`0 mm`) → Yellow → Red (positive).

## 5. Architecture & Decoupling Rules

- **Strict API boundary**: UI panels interact exclusively through `raptor_api::{AppStateSnapshot, UiCommand, BackendEvent, RaptorBackend}`. Never call `raptor-usb`, `raptor-slam`, `raptor-geom-cpp`, or `raptor-io` directly from UI panels.
- **One file per workflow panel**: keep each workflow stage in its own module under `crates/raptor-app/src/panels/` so new tools can be added without bloating `app.rs`.
- **Offline parity**: every UI control must be testable without hardware using `raptor-app --mock`.

## 6. Verification Checklist

Before finalizing any UI or viewport change:
1. `cargo check --workspace` passes with 0 errors and 0 warnings.
2. `cargo test --workspace` passes all unit tests.
3. `cargo clippy --workspace --all-targets -- -D warnings` passes cleanly.
4. `./target/debug/raptor-app --mock --smoke-frames 5` exits with code 0 and emits no `wgpu` validation errors or layout panics.
