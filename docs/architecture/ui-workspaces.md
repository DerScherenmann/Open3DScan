# Workspace boundaries

### Turntable and scan-local markers

Capture the empty rotating plate in Local mode and save its marker map. Load that file as a reusable setup. Keep the workpiece fixed relative to the rotating plate during one acquisition. Do not include markers on a stationary table in the setup. The setup selector is for **new** acquisitions, not for modifying an existing scan.

- **Turntable as Z = 0** optionally fits all loaded template centers by orthogonal least squares. The centroid defines the origin (not the spindle center), the marked side defines +Z, and the projected template X defines the heading. The RMS is the spread of measured marker heights, not scanner accuracy. The whole setup moves rigidly; no points are flattened or dropped. A peak deviation above 1 mm, collinear centers or ambiguous facing prevents activation. Switching off restores the original template; loading a new template resets the option. Local scans, Continue and existing clouds are unaffected.
- **Local** starts independently. Legacy scans keep their existing alignment behavior.
- **Reference** uses the known setup without learning additional landmarks.
- **Hybrid** starts from the same setup and can learn additional tracking markers on the workpiece. Start with enough known markers in view to locate the scanner. Show the stickers and plate together before moving to a view that hides the plate. This is separate from geometry-assisted tracking.

After turning the workpiece over, start a **new scan**. Continue only when the workpiece has not moved relative to the setup. Plate markers cannot establish how the part was flipped. In both scans mark only unchanged stickers attached to the part as Object for marker alignment. New hybrid landmarks are tracking-only by default: a reflection is not evidence of an object marker. If there are insufficient common object markers, use geometry or manual correspondences instead. Suppressing a reference for one scan must not rewrite the saved plate.

Full projects and project checkpoints retain marker roles. A standalone `.o3dt` crash journal stores footprints, not their roles: recovered landmarks are treated as tracking references, not object correspondences. Prefer a full project checkpoint when available.

### Scan marker review

Pick a marker on the active cloud in Scan or select its row in the marker list (also available in Diagnostics). Selection does not change tracking. Stop before confirming deletion: a paused scanner still tracks. Keep four or more references. Undo/Redo edits the scan, not the physical scene. Save the full project for continuation. `MARKEX01` branch records bind exclusions to a node and timeline calibration; the original frames remain unchanged. Deletion does not retroactively correct poses or repair an already fused surface.

Export hides 3D tracking glyphs without changing the other workspaces. Cloud PLY and DXF omit detached 3/6 mm disc samples only when marker metadata and a separate continuous backing layer support removal. Ambiguous or flush surfaces and already meshed geometry are preserved. Project, RAW and explicit marker-map saves are not geometry exports.

**Scanning happens in Scan. Nowhere else.** Never add global Start, Pause, Resume, Stop, recording timer, connection pill, tracking or working-distance controls. A workspace shortcut only navigates; it never arms a device.

| Workspace | Navigation and responsibility | Exclusions |
| --- | --- | --- |
| Scan | One continuous list: capture profile, scanner, mode, exposure, fusion, global marker map and profiles. Only diagnostics has a separate tab. Keep transport fixed above the list. Live preview and physical start belong here. | No generic Apply button for a live hardware update. Never start automatically on a section change. |
| Studio | Cloud, Align, Mesh, Texture, Measure. Inspect the active geometry and edit retained data. | No live device HUD, scanner camera attachment, scene-tree resume shortcut or hardware Start. |
| Export | Objects and Projects. Export an eligible target, manage a project or transfer portable archives. | No capture. Selecting a category must not open a file dialog or overwrite data. |
| Calibration | Dedicated wizard with board, poses, solution and result. Require verified scanner identity, ready state and no active laser at entry. | No ordinary scan controls. Do not enable physical Start on return to a non-Scan workspace. |

## Cloud → Fusion model

Keep the `Edit` workflow and `edit` shortcut keys stable. Choose an unlocked scan as the tool source in a full project, clear point selections, configure the grid and compute a preview. Compare against the source in the same camera view. **Apply as new point cloud** creates a visible cloud. **Create model** (`FusionModel`) additionally checks the staged preview revision, extracts a surface mesh, then publishes the hidden fusion cloud and the active visible mesh as one undo step. A surface mesh is not a validated solid. Both actions hide the previous scan without deleting it. Select the same source again in the inspector to create another variant without changing its visibility. Save a full project to retain this workflow; compact copies omit reconstruction data.

Replay follows parent links from the active cursor, using full world observations, rays and available colors. The optional density control limits contributions to one per voxel per frame. This differs from Balance density, which limits repeated visits across frames. Robust weighting uses Huber residuals (half a voxel), not calibrated standard uncertainties. Pose optimization requires 2–64 overlapping Laser+ frames with poses and unambiguous 3D geometry. The first frame remains fixed. No timeline is inferred from a historical field. Oriented, source-less clouds have a separately labelled single-surface preview only.

`FusionPreview` stages the field and the point cloud. `FusionCancel` drops them; the shared stop flag can interrupt a running replay. `FusionApply` requires the same project epoch, bound cloud, revision, branch cursor and settings. The variant owns its surface support, not a cursor. The `FUSION01` record inside `RAPTBR01` binds the owner and field origin, extraction parameters and observation metadata. Output thinning preserves full support for subsequent Mesh → Generate. The full retained field and explicitly surviving support, not display density, determine the mesh.

## Mesh → Generate: connectivity

Recompute older, fragmented fusions from the edited scan, not from the broken mesh. A stored fusion is immutable and already carries its original crop. The nearest original sample decides whether a replay vertex survives, including the veto from a deleted sample. The search grid and radius use the coarser of the two pitches. For a single oriented cloud without a history, tangent support follows nearby similarly oriented samples up to four cells apart. This does not change the SDF band, laser observations or live integration.

**Main surface only** is optional. It selects a component connected through indexed edges, not just vertices. It requires at least 80% of the extracted faces, not 80% of measured area. Other components are excluded from this output, never stitched across gaps or deleted from the source. Check the console for counts. Keep it off for multiple parts. The separate solid operation always checks the full input. Hole perimeter limits inferred patches on existing rims; it is not the distance between points.

## Viewport quality

The 3D viewport draws each oriented cloud point as a two-sided circular disc in its transformed tangent plane. Seen edge-on it can disappear; do not tilt it toward the viewer to hide gaps. Only missing or invalid normals use a camera-facing disc. The **Pt** control scales the display radius, not the measured spacing, fusion resolution or exported geometry.

**Qualität / Quality** is a view setting shared by Scan, all Studio categories and Export. Keep it across navigation. Enable it when a displayed point cloud has relative quality values, regardless of which object is active. Split alignment uses the two displayed inputs rather than scene visibility. Light blue indicates low support, orange high support, not accuracy in millimeters. Missing or invalid values use Solid, not a midpoint. Selections retain their highlight and the timeline preview retains its own colors. This view does not change geometry or export colors.

## Transition policy

- Startup opens **Meine Scans / My scans**. Start the native worker with discovery and idle buttons suspended before the first tick. **New scan** enters Scan through the usual queue guard, without arming. Opening a project waits for a new project epoch, then fits the active part in Studio (Export for a document without editable geometry). Failed opens leave the dashboard available. Capture takes priority over the start screen.
- The dashboard lists up to 24 `.raptor-proj` files by modification time, not acquisition time. It combines confirmed document paths in `recent-projects.json` with non-recursive discovery in the working directory, home, Documents/Dokumente, Open3DScan-Scandaten and Open3DScan-Captures. A background reader samples up to 65,536 positions from one cloud or mesh per file, preferring visible clouds over derived meshes. These in-memory thumbnails are not measurements. Missing geometry or unsupported preview data does not prevent normal Open. No raw streams, archive extraction, project writes or device calls are involved in browsing.
- **Open** in the header, the configured Open shortcut (Ctrl+O by default), and Export → Project → Open reuse **My scans** as the project switcher. Return with Escape, Back to project or the current card without reloading. In the dashboard, Open project still offers direct file selection. Confirm replacement of an existing document explicitly: the snapshot has no authoritative unsaved-changes flag. Cancel a pending file dialog or confirmation before leaving the dashboard. Never dispatch an old selection after the project epoch changes. Portable archive import and Save remain separate.
- Changing a Studio tab does not rearm the device. Changing workspaces clears transient previews and invalid picks without applying edits.
- While scanning, paused/armed or recording raw data, block navigation away from Scan. A snapshot reporting active capture takes precedence over stale workspace state. Finish recording explicitly before leaving; do not silently stop or abandon it.
- On crossing the Scan boundary, queue `SetIdleButtonsSuspended` before accepting the change. Reject the transition on enqueue failure. This also suppresses the backend’s idle HID polling; do not rely on a hidden button for safety.
- Discovery is passive. Only an explicit scanner query reads versions and calibration. In Ready, the optional Start listener is scoped to the selected scanner without a time limit. Show a cancel action until the first Start press or cancellation. Opening settings or leaving Scan cancels the listener; returning must not grant fresh permission.
- The automatic fusion limit uses available memory minus the selected percentage reserve. A manual limit is an additional cap. When switching to manual for the first time, seed the control from that budget rather than silently changing the stored preference during layout.
- Hardware preferences describe device configuration. They are not a second capture surface. The wizard suspends idle Start while it owns the device. Its progress indicator cannot skip validation steps.
- A valid object is not required for opening a project. Require a suitable active object for object export. Distinguish an empty scene, a missing selection and an unsupported format.
