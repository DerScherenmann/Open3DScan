# Open3DScan UI design guidelines

Use this document when adding a tool, reviewing a layout change or testing the native `scan-app` UI. **Choose the object, choose a workspace, then choose an operation.** The header tells the user what a click will affect. The inspector explains how it will run. The viewport shows the result.

The rules below apply to all workspaces in [the application shell](../../crates/scan-app/src/app.rs). See the [framework map](ui-architecture.md) and [workspace boundaries](ui-workspaces.md). **Only Scan may start, resume or control a scan.** Measurements are **logical egui points**, not physical pixels. Sizes describe the reference implementation at default settings; preserve the relationships when UI scale, language or density changes.

## 1. Header: three levels of scope

![Open3DScan Studio in German: global controls above the Studio anchor, category tabs, search, grouped actions and favorites](images/studio-header.png)

*Edit with a mock point cloud. The bright symbol at the top identifies the app. The larger symbol and Studio arrow below it switch workspaces. They are not two buttons for the same action.*

| Level | Scope and contents | What must stay stable |
| --- | --- | --- |
| 1 · Application | Settings, Open3DScan identity, open/save and global controls. | Changing category must not change the active object or move the global controls. |
| 2 · Workspace | One workspace anchor spans both lower rows. To its right, one selected category on the left; global tool search on the far right. | Category changes replace workflow groups, not search or the anchor. |
| 3 · Operation | Core tools first, then secondary groups. Pinned commands appear in their own workflow group. Only utilities without a group use the right-hand favorites area. | Pinning may resize the regions, but hovering must not. Never wrap the action strip into a second row. |

### Geometry and overflow

| Element | Reference geometry | Implementation rule |
| --- | --- | --- |
| Global bar | 36 high | The Studio bar does not repeat the seven-step pipeline. List objects in the left scene tree only, not as tabs in the global bar. Keep explicit tool source pickers independent. |
| Mode anchor | 104 × 112 | One hit area, logo above the active workspace name. Menu: Scan, Studio, Export and the guarded calibration wizard. Separate the entire anchor with a full-height rule. |
| Category and action rows | 32 + 80, ratio 1:2.5 | The horizontal divider starts to the right of the anchor. Search reserves 162 × 24, 12 from the right edge. Do not pack tabs against search to fill empty space. |
| Group | `max(tile count, 1) × 104 + 14` wide | No equal-width columns. Inset the vertical group separators by 7 at both ends. Keep the footer accessible even for an empty favorites list. |
| Tile | 104 × 59, top inset 2 | Center the 21 × 21 icon 15 below the tile top. Begin the centered label at +29. Reserve the same two-line area for one- and two-line labels; never center a short label by moving its icon. |
| Footer | Bottom 19, with 1 bottom inset | Center the group name and chevron together. The approximate 4:1 split is for the tile band versus footer, not a second row of commands. |
| Variant | 22 × 27 at tile upper right | The arrow opens only the alternatives. The main tile runs only its own action. No duplicate top-level tiles for variants. |

Use a subtle horizontal line for nested scope, a crisp line for major boundaries and inset lines between peer groups. **Do not add a card, gradient or shadow per tile.** Allocate geometry before painting state. Hover, active, focus, disabled reasons and stars must never change padding, icon size or text bounds.

The minimum application viewport is 960 × 620. Below 1130 available points, collapse secondary global labels. Below 460 points of *tab-region* width, use icon-only tabs with full localized hover names. These thresholds refer to different rectangles. The workflow strip and favorites scroll independently; favorites take at most 43% of the action strip. Keep the anchor, search and footer targets reachable even when every tool is pinned.

## 2. Category and command placement

Entering a category and running a tool are separate decisions. Category availability is scene-wide. A command also checks the active target, visibility, data quality, selection, history and busy state as applicable. Never silently substitute the first usable object.

| Category | Scene prerequisite | Ordered workflow groups | Examples of secondary access |
| --- | --- | --- | --- |
| Cloud | Non-empty point cloud | Model → Selection → Cleanup | Fusion model and Clone original act on the selected cloud. Rectangle ▾ offers Lasso, Brush and Connected body. Click the frontmost point to expand through the active cloud by Euclidean neighbor distance (Max. gap, mm), including hidden back surfaces. Shift subtracts. Invert then confirm deletion to keep just the selection. Selection footer includes invert, clear and deletion. Cleanup footer includes islands and quality. |
| Ausrichten / Align | Non-empty cloud or mesh | Reference → Registration | Coordinates, base and transform precede multi-scan, register and merge. |
| Netz / Mesh | Non-empty cloud or mesh | Build → Repair → Surface | Build footer exposes Reconstruct. Surface footer exposes Features. Whole-mesh smoothing is a Mesh tool. |
| Textur / Texture | Mesh with triangles | Mapping → Shading | Baking is an operation. The textured-view arrow offers vertex colors, Matcap and solid shading without rebaking. |
| Messen / Measure | Any scene node | Measure → Analysis → Results | Plane ▾ offers sphere, cylinder fit and cone. Analysis footer includes heatmap, datum and CAD import. |

Scan and Export are reachable without an object. Exporting an object still requires a valid selection; project import must work in an empty scene. Capture or a blocking dialog can impose additional restrictions. A cloud counts when it has vertices; a mesh counts when it has triangles. Mesh-only outputs still require a suitable mesh. With `experimental-t14`, opening Reconstruct for a raw recording is distinct from applying ordinary reconstruction to a cloud.

**Where does a new command go?** A common independent step gets a tile. A different way of performing the same step gets an arrow entry. An infrequent independent command belongs in its group footer. The footer lists the group’s main commands, variants and extras. Search and the Favorites footer both offer the catalog within the current access rules. Scan sections never appear outside Scan. A pin is a shortcut, never another implementation.

## 3. Catalog, favorites and search

[The catalog](../../crates/scan-app/src/app/ribbon/catalog.rs) owns `Tool`, stable keys, icon, DE/EN labels, hints, groups and variants. `ALL` is the complete list. Store ordered keys only; do not copy items into a second model. A translated label, group position or array index is not a storage key.

| Interaction | Required result | Forbidden side effect |
| --- | --- | --- |
| Search | Match either language by label, ignoring case. Opening a fresh global search clears the old filter. Show an explicit empty result. | Hiding tools simply because they belong to another category. |
| Enabled row body | Close the menu and dispatch once through the same route as the tile. Switch to the owning category when necessary. | Applying geometry merely because search selected a parameterized operation. |
| Unavailable row | Explain the missing prerequisite. Keep pin management separate. | Rebinding the command to a different object. |
| Row-end **⋯** | Consume this click, keep the parent open and open the row submenu. | Triggering the primary action, changing selection or closing the catalog. |
| Upper submenu | Show the item name and **Zu Favoriten hinzufügen / Add to favorites** or **Aus Favoriten entfernen / Remove from favorites**. Optional shortcut metadata belongs here. | A second confirmation for a reversible pin change. |
| Lower submenu | After a divider: **Favoriten bearbeiten / Edit favorites** and **Auf Standard zurücksetzen / Reset to defaults**. | Resetting user presets, object history or application settings. |

Pinning a footer command or variant promotes it to a tile in its group, after its standard tiles. Never duplicate a primary tile, remove the catalog entry or repeat a grouped tool in the right-hand strip. Show a star in each pinned row. Update the star, toggle wording and visible strip immediately. Unpinning removes only a reference. Re-pinning appends the same ID. Batch editing supports adding, removing and reordering. The global default order is `Fit`, `Grid`, `Undo`. **Empty is valid:** removing the last pin and restarting must not reload the defaults. Reset is explicit.

### Mesh → Build mesh

Show edge rounding (relative strength, not a CAD radius), small-hole filling (maximum **perimeter** in mm, initially 6 mm) and an opt-in solid check. Keep voxel and legacy profile controls collapsed. A filled patch is an estimate, never a measurement. Batch filling skips exterior, ambiguous and intersecting patches. A fully measured through-bore has no open rim and is not a hole to fill.

Solid requires one connected oriented shell without boundary, pinched vertices, degenerate faces or self-intersections and with positive volume. Reject unrepairable inputs before publishing a result. Studio stores the verified triangulation; Export → Objects → STEP revalidates the current geometry and writes a B-rep with shared edges and planar triangle faces in mm. It does not infer a feature tree or analytic fillets. Prefer smaller meshes for CAD transfer. Reconstruct uses a fixed 6 mm cap when its solid option is enabled.

## 4. Inspector and operation lifecycle

**Einstellungen → Darstellung → Werkzeugdarstellung** / **Settings → Appearance → Tool inspector** selects the host. A tool has one parameter model and one dispatch path, regardless of how it was opened.

| Surface | Reference size | Responsibility |
| --- | --- | --- |
| Left sidebar | 316 wide, range 268–420 | Keep the scene tree above the inspector in Studio and Export. In Scan, pin transport and the initially collapsed scene tree above the scrolling timeline and parameters. Long trees scroll independently. Keep scene actions disabled during capture. Use icons and labels alongside mint start, amber pause, coral stop and blue continuation. In docked mode place only the active inspector underneath, not a stack of all tools. With no operation, prompt for a tool. |
| CAD object rows | 18 pt glyph | Use scene order without type folders. Keep the eye, colored vector glyph, left-aligned name and count. Right-click the name for clone, rebuild and object actions; double-click a parametric mesh to edit. Never require reselecting a different source. |
| Dashboard | Project actions | Keep New project available beside Open and Back even with a document open. Confirm before discarding the current project; Escape cancels. |
| Floating inspector | Default 334 × 410, minimum 255 × 160 | One movable, non-modal `studio.operation` window. Keep its identity across title, tool and language changes. Leave viewport picking usable. Do not also render docked controls. |
| Center | Remaining space | Vulkan viewport, camera controls, selection overlays and operation previews. |
| Optional right panel | 296 wide, range 250–400 | Camera and distance HUD in Scan; [feature tree](images/studio-trees.png) outside Scan. Match the left card, title, total count, group spacing, visibility controls and colored feature glyphs. Place the deviation legend below measured and detected features. Keep widths and scrolling independent. |
| Bottom | Status 26; console 150, range 90–340 | Keep transient status separate from scrollable diagnostics and job details. |

### Shared tool fields (docked and floating)

Use the same reading order everywhere: active source and units, decisive input, current step, optional details. `ui_kit::fields::step` combines the existing Neutral Dark card and uppercase muted heading. Use `fields::number` with a suffix inside a wrapping row, `segment` for short choices, and a labelled dropdown for references. Never abbreviate the selected reference to its direction alone. Use one cyan `primary_button` per step, neutral alternatives, then `fields::advanced` (closed by default). Keep validation adjacent to the input. Preserve the fixed host footer; no new dialog or color palette.

Fusion: grid → preview → create a visible mesh plus a hidden full-source cloud in one undo step, or adopt only the cloud. Fitting: surface points → direction → evaluate. The right tree controls overlays independently of the source; signed colors use a labelled millimetre scale, not a pass/fail judgement.

### Offline cloud sources

Generate, Smooth Fusion and Fusion use an explicit **Quelle / Source** picker. The tree selection is not the input contract. A new mesh may become active without invalidating the cloud behind it. Never silently substitute the first available cloud. Reject a changed project, missing source, locked node, partial selection or different revision before dispatch and again in the backend. Source identity is not a preset. Picking a source alone must not select or unhide a scene node.

Manual picking and split alignment still need visible geometry. In Merge, **All visible** never adds a hidden parent. Individual hidden inputs are labelled and opt-in. The command carries the project and every reviewed revision; reject conflicting poses of a shared measurement rather than double-weighting it. A compact copy does not recover lost provenance. A cursor-zero oriented import is a derived surface, not a scan, even if a legacy FUSION01 record labelled its field original.

### Click contract

**Exception: live controls.** Scannen / Scan shows all parameter cards expanded in a single vertical list. Ribbon tiles, search and pins jump to a card once, never filter the list or lock scrolling. Keep the global marker map in that list, not behind a disclosure in Diagnostics. Diagnostics alone has a separate tab. Put the capture profile first. Share its choices with Performance preferences but save a direct Scan selection immediately, only while idle. Keep Laser+ timeline data in Diagnostics.

![Scan in mock mode: profile selection, marker map and separate diagnostics shown side by side](images/scan-parameters.png)

Live settings: Changes may take effect immediately; never imply that Cancel can undo transmitted settings. Selecting a section alone must not start capture.

1. **Direct actions** change view, shading or selection immediately. Examples: fit, grid, reset camera, rectangle, lasso, brush, clear and invert. Undo and redo are explicit history commands, not inspector confirmations.
2. **Parameterized operations** open the inspector. Capture `(project_epoch, active_node)` and a baseline. Restore that tool’s parameter draft, not another tool’s shared panel fields. Show presets only for reusable settings. Scroll the body independently so the confirmation controls remain reachable.
3. **Specialized workflows** own their explicit steps and use **Schließen / Close** rather than a second generic Apply. These include point/marker selection, multi-scan, registration, merge, precision, variants, features, deviation, cylinder picking and reports. Opening a workflow is not consent to execute its last step.

| Event | Model and inspector behavior |
| --- | --- |
| Parameter edit | Update draft and optional temporary preview. No implicit geometry commit. |
| Anwenden / Apply | Revalidate and dispatch once. On accepted dispatch, stay open and advance the baseline. This is not a claim that the backend job has finished. |
| OK | Same validation and dispatch as Apply. Close only when accepted. |
| Abbrechen / Cancel or window × | Revert uncommitted parameters to the baseline. Clear previews and picking state. Do not undo an earlier Apply. |
| Tool, stage, object or project switch | End the old interaction without applying it. Retain reusable settings by tool, not picks, source IDs or overlays. Do not move an in-flight click onto a new target. |
| Invalid target or parameters | Show a localized reason near the operation. Do not dispatch. Keep correctable input available. |

An object change clears old marker selections. On exit, release temporary grid, split alignment, transform, hole, feature and precision overlays and point-picking modes. Include the history cursor in gesture identity where undo/redo can invalidate a pending click. Do not let a modal’s Enter, Delete or Escape also trigger a scene shortcut.

**Point filters:** Outliers, islands and quality open with a temporary preview unless a manual selection already exists. **Treffer auswählen / Select matches** transfers matches into the selection without editing geometry. **Treffer löschen / Delete matches** runs the filter once. **Cancel** clears the temporary mask. Opening the viewport delete confirmation must preserve the selection until **Auswahl löschen / Delete selection**. Never enqueue a selection clear before a destructive command in the same frame.

**Example:** Open Smooth, change the strength, press Apply, change it again, press Cancel. The first edit remains in scene history. Reopening must not execute a second edit. Changing the object between mouse-down and mouse-up must never smooth the new object.

## 5. User presets and persistence

![Inspector examples: docked controls, preset list, naming and deletion dialogs, and floating English controls](images/studio-presets.png)

*Separate captures of the same operation, not simultaneous inspectors. The saved name “Fein” is user content and must not be translated.*

A **favorite** answers “which command do I want close at hand?” A **preset** answers “with which settings?” A **draft** is temporary input. Saving a preset never pins the tool or runs it; removing a pin never deletes presets.

| State | Visible control | Transition |
| --- | --- | --- |
| No named preset | First row **Neue Vorlage / New preset**, blue **+** | This row is a sentinel, not a stored item. Selecting it leaves current values in place. Pressing + opens a naming dialog with the current settings. |
| Creating | **Neue Vorlage erstellen / Create new preset** | Trim whitespace. Require 1–80 characters, no control characters and a unique name within the tool, ignoring case. Reject duplicates without overwriting. Cancel creates nothing. |
| Named preset selected | Name and red **−**, with a localized delete tooltip | Validate the entire payload before updating controls. Selection loads values only. Keep the button in the same slot as +. |
| Values edited | Back to **New preset** and **+** | Detach from the saved name when reusable values differ. Preserve the original preset; saving again requires a distinct name. |
| Deleting | **„Fein“ wirklich löschen? / Really delete ‘Fein’?** | Cancel leaves the named preset selected. Confirm removes only that entry and keeps the loaded values as an unnamed draft. Never delete on the first click. |

Use the user config directory resolved by [preferences.rs](../../crates/scan-app/src/preferences.rs): `$XDG_CONFIG_HOME/creality-raptor-reverse/` or `$HOME/.config/creality-raptor-reverse/` with an absolute base path. The historical directory name is intentional; changing the wordmark is not a storage migration.

- `preferences.conf`: `floating_tools=false` defaults to **Links angedockt / Docked on the left**. `true` selects **Schwebendes Werkzeugfenster / Floating tool window**. Apply the saved setting, not an unconfirmed settings draft.
- `favorites.conf`: ordered global and workspace references. Preserve legacy one-key-per-line files. A missing file uses defaults. Do not overwrite an unreadable file or one with unknown or duplicate IDs; report failed saves.
- `tool-presets-v1.json`: tool key → user name → validated settings object. Keep scene IDs, selection, files, temporary preview state and report bindings out of reusable parameters. Lock the stable sidecar, reread the current file, modify only the requested entry and atomically replace it. A stale writer must not resurrect deletions. Never replace corrupt data with an empty library.

## 6. Visual language, branding and localization

Use [theme tokens](../../crates/scan-app/src/theme.rs) rather than copying RGB values into panels. Colors indicate meaning, not group membership.

| Role | Tokens | Use |
| --- | --- | --- |
| Depth | `CANVAS_BG`, `WELL_BG`, `PANEL_BG`, `CARD_BG`, `SURFACE_BG` | Dark viewport and recessed wells, then panels and controls. Avoid adding nested cards for layout. |
| Structure | `BORDER_SUBTLE`, `BORDER_CRISP` | Nested divider versus full scope boundary. Use one-point strokes inside the allocated bounds. |
| Interaction | `SURFACE_HOVER`, `ACCENT_ACTIVE_BG`, `ACCENT_CYAN`, `ACCENT_SOLID` | Hover is temporary; the active tool or mode must still be identifiable after the pointer leaves. |
| Text | `TEXT_PRIMARY`, `TEXT_SECONDARY`, `TEXT_MUTED`, `TEXT_DISABLED` | Distinguish labels, supporting text and unavailable actions. Keep reasons readable. |
| Status | `STATUS_GREEN`, `STATUS_YELLOW`, `STATUS_RED`, `STATUS_BLUE` | Locked/optimal, warning, danger, too far. Pair color with text or a recognizable symbol. Red minus means deletion, never unpin. |

Default style: 7 × 6 item spacing, 9 × 4.5 button padding, 24 interaction height, control radius 5 and window radius 8. Use proportional text for UI labels and monospace for rapidly changing telemetry. Ribbon labels normally use 11.5 points, with a 10-point fallback for long labels. Prefer concise translations to smaller type. Group footer text uses 11 points.

### Brand assets

- Use [app-icon-light.png](../../assets/branding/app-icon-light.png) on the dark surface. Keep the original icon family and `favicon.ico` intact. Preserve transparency, outline and aspect ratio. Do not tint the PNG like a procedural tool glyph.
- Load the brand texture once via [icons.rs](../../crates/scan-app/src/icons.rs). Reuse it at 26 × 26 next to **Open3DScan** and 42 × 42 in the anchor. Do not decode a PNG per frame. Keep the wordmark separate from the image.
- Native window and Linux launcher share the 256 × 256 icon. Match `Open3DScan` across app ID, `StartupWMClass`, desktop filename stem and icon name. Check [the installer](../../tools/install-desktop.py) and [package manifest generation](../../tools/package_capture_rc.sh) together. The installed launcher starts live mode; do not use it as a mock test.

### Copy and hover

Provide German and English labels, hints, disabled reasons, menu actions, confirmations and errors together. Tooltips describe the effect or the missing prerequisite, not just the label. For example: **Rechteck / Rectangle** → **Rechteck über Punkte ziehen / Drag a rectangle over points**. Keep file names, object names, user presets, units and persistent keys unchanged across languages.

Use a response-bound tooltip, not an unconditional popup. In egui 0.38, follow `Tooltip::for_enabled` in [ribbon.rs](../../crates/scan-app/src/app/ribbon.rs); unavailable tiles still need a hover response. Keep tooltips outside the label/footer hit areas. No tooltip should appear at rest, intercept a neighboring action or change the scroll offset.

## 7. Scan HUD and 3D viewport

**Scan only:** scanner link, tracking, live distance, recording time, live laser lines and camera attachment are not global controls. Outside Scan, keep the geometry view, measurements and feature tree. Previously recorded geometry remains usable.

- **Tracking:** no idle banner. Display locked in green, degraded in amber and lost in flashing red with recovery guidance for the current tracking mode. Keep feedback at the top of the viewport, not inside the ribbon. Do not abort capture solely because tracking is lost.
- **Working distance:** use `ScannerCapabilities::working_distance_mm` for both the histogram and readout. Below minimum is red, the inclusive optimal interval green, above maximum blue. For a 150–400 mm profile, both 150 and 400 are optimal. Show the median needle and units. Do not hard-code that device profile or fixed band widths.
- **Notifications:** non-blocking stacked toasts at bottom right; keep at most five, expiring after 4.5 seconds. Use the console for persistent diagnostics. Do not interrupt a scan with a routine modal.
- **Input:** respect configured navigation bindings. Distinguish orbit/pan/zoom from box, lasso, brush and operation-specific picking. A click consumed by a popup, inspector or HUD control must not also select in the scene. Clear temporary overlays without clearing committed geometry.
- **Brush:** preview the stroke locally. On release, submit at most one selection edit covering the whole path, including the gaps between pointer samples. A click paints one disc. Hold Shift when starting a stroke to subtract. Discard the stroke if the target or project changes.
- **Measurement:** use blue → cyan → green (zero) → yellow → red for signed deviation. State the actual reference and units. Do not describe the current Y=0 heatmap as a general CAD comparison.

- **Backend lock**: `wgpu::Backends::VULKAN` only (no CUDA, DX12, Metal, or GLES).
- **Swapchain compatibility**: set `multisampling: 0` and `depth_buffer: 0` on `eframe::NativeOptions` so `egui`'s swapchain pass stays `sample_count = 1`.
- **Offscreen 3D pass**: render the 3D scene into a dedicated `sample_count = 1` offscreen `Rgba8UnormSrgb` color texture + `Depth32Float` depth buffer, and composite via `egui_wgpu::Renderer::register_native_texture`.
- **No GPU re-upload churn**: track `PointCloudBuffer.revision` and `MeshBuffer.revision` and upload vertex/instance buffers only when revisions change.
- **Portable wireframe**: render wireframes via a `LineList` edge index buffer rather than `POLYGON_MODE_LINE` so every Vulkan driver is supported.

## 8. Adding a tool

1. In `crates/scan-app/src/app/ribbon/catalog.rs`, add one stable `Tool` key, owner, interaction kind, procedural icon, label pair and hint pair. Decide between primary, variant and footer placement. If multiple groups expose it, define and test the destination for global search and pins. Do not rename a persisted key for a copy change.
2. In [actions.rs](../../crates/scan-app/src/app/ribbon/actions.rs), implement availability and the click route once. Check prerequisites again before dispatch. Direct actions must not accidentally acquire a second confirmation path.
3. For an operation, connect [inspector.rs](../../crates/scan-app/src/app/ribbon/inspector.rs) to the owning `panels/` module. Define reusable `parameters`, atomic `restore`, `operation_ui`, `apply_operation` and `cancel_operation` as applicable. Implement both hosts with the same controls. Avoid adding another stage-sized form in `app.rs`.
4. Keep commands and snapshots behind `scan_api` (`AppStateSnapshot`, `UiCommand`, `BackendEvent`, `ScannerBackend`). Never call USB, SLAM, file processing or geometry engines directly from a widget. Rendering belongs to [the viewport renderer](../../crates/scan-compute/src/renderer.rs).
5. Exercise the tile, footer, search and pinned routes against the same snapshot. Verify the exact target and command count. Add regression cases for the new tool’s invalid input, stale target, preview cleanup and preset round-trip.

## 9. Review and acceptance

Run from the repository root. Start the mock app only when no other instance holds the user lock, or use an isolated test session. Never substitute a live hardware session for a layout check.

```sh
cargo check --workspace
cargo test --workspace
cargo clippy --workspace --all-targets
cargo run -p scan-app -- --mock --smoke-frames 5
```

Report failures and existing warnings separately. A passing binary-only lint does not replace the all-target run. A five-frame smoke test checks startup, not the interactions below. For manual checks use `cargo run -p scan-app -- --mock` with disposable configuration.

| Review pass | Procedure and expected result |
| --- | --- |
| Layout | Exercise 960 × 620, both sides of the 1130 breakpoint and 1440 × 900. Repeat with DE and EN, increased UI scale, long object names and many pins. Check two-line labels, arrow hit areas, footer clearance and independent scrolling. |
| Hover | Capture the same rectangle at rest, after tooltip delay and after leaving. Compare header pixels outside the hovered control and intentional popup. After settling, the header must match the baseline. Include a taller crop for clipping and exclude live telemetry from pixel comparisons. |
| Five categories | Use a cloud, then generate a mesh with **Build mesh → OK** for Texture. Verify the selected tab in every screenshot. Hover the anchor, category, short and long tiles, variant arrow, footer, favorite and disabled item. No neighboring control moves. |
| Catalog | Open search, click ⋯, pin, unpin, re-pin and reorder. No primary command fires. Restart with an empty list, then reset. Search the opposite language and click an enabled row: one dispatch and a closed menu. |
| Inspector | Move the floating window, change tools, switch host and change object during a held click. Check that controls are not duplicated and previews do not survive their target. Test Apply → edit → Cancel, OK and failed validation. |
| Presets | Create, reject blank and duplicate names, reload, edit to detach, cancel deletion, confirm deletion and restart. Same name in two tools must remain independent. Test corrupt storage and two stale library instances. |
| Branding | Check title, anchor and native icon at normal and increased scale. Validate the generated desktop file with `desktop-file-validate` in a temporary `XDG_DATA_HOME`. Check paths containing spaces without launching live mode. |

Regression entry points: [app_variant_tests.rs](../../crates/scan-app/src/app_variant_tests.rs) for header, catalog and host behavior; [edit_actions_tests.rs](../../crates/scan-app/src/edit_actions_tests.rs) for held-click safety; [favorites.rs](../../crates/scan-app/src/app/ribbon/favorites.rs) and [presets.rs](../../crates/scan-app/src/app/ribbon/presets.rs) for storage. Attach before/hover/after evidence for layout changes. Record the build, window size, scale, language, active tool, data source and the actual paths exercised; label untested cases explicitly.