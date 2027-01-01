# Workspace test matrix

Use offline Cargo commands from the repository root when dependencies are cached. Run `cargo check --workspace`, `cargo test --workspace`, `cargo clippy --workspace --all-targets` and the feature-specific application tests `cargo test -p scan-app --features experimental-t14`. Report excluded lints and ignored tests separately. Do not mix filtered child-process summaries into the workspace total.

## Turntable acceptance

- Load a plate while a stopped local cloud is selected. Compare that cloud before and after load, failed load, mode switch and clear. No point, marker, exclusion or continuation eligibility may change.
- Compare Reference and Hybrid with repeated observations of extra stickers, then partial occlusion. Verify fixed plate coordinates and a clean start for a second scan. Do not count stationary background reflections as object correspondences.
- Flip a part between scans. Construct a fixture where plate correspondences outnumber object correspondences and imply the wrong transform. Only explicitly eligible object markers should align the two hybrid scans. Check insufficient overlap, manual role changes, Undo/Redo, deletion, project round-trip, seek and Continue with another setup loaded.

## Scan marker review and export

- Use two clouds with overlapping marker indices, one with a nonidentity transform. In Scan, click a marker, check that its row becomes visible and selected, then select a second row and check the corresponding 3D highlight. Repeat in Diagnostics and in both languages. Orbiting must not pick. Check hidden nodes and the timeline preview separately.
- Cancel a multi-marker deletion, then confirm it. Confirm that marker count changes but point positions do not. Switch project or active scan between selection and confirmation; no stale command may edit the new target. Refuse edits while scanning. Check Undo/Redo, save/reopen and continuation with fewer than four valid references.
- Export a fixture with and without tracking metadata. Inspect the files with an independent reader, not the application viewport. Check for additional vertices, discs, objects and sidecars. Keep the dedicated marker-map save and native project round trip distinct from geometry export. Test a real measured sticker and a nearby unrelated surface separately from display-only glyphs.
- For a live comparison use the same object, record the physical marker count and identify reflections by position. Keep the acquisition filter constant at fixed 0.1, 0.2 and 0.5 mm. Record time to a confirmed pose, rejected buffers, stereo discards and skipped fusions separately. A high point count does not establish accuracy.

## Required negative tests

- With an isolated mock configuration verify Standard starts without RAW. In Scan settings enable RAW, check the estimated duration, toggle Diagnostics, cancel and verify no change. Apply RAW, restart, verify the indicator, then disable RAW. Verify the controls are locked during recording and pause. Jump to the marker map, scroll freely, and confirm the transport stays fixed.
- Try leaving Scan by menu, category, shortcut, global result and pinned operation in both scanning and paused states. Repeat for raw recording. Stop must remain accessible. On an idle transition check the worker receives exactly one physical Start suspension and one release upon return. Reject a failed queue request.
- Use a mock Ready scanner to test listener opt-in, cancellation, waiting beyond 60 seconds, switching devices and leaving Scan. Discovery and opening settings must not implicitly arm the scanner or start a listener.
- With the offline interpreter configured (see [solid runtime](../fusion-und-koerper.md)), run `cargo test -p scan-geom --test solid offline_copy -- --ignored`. Both the closed fixture and its open counterpart must pass the native Studio volume check after reconstruction.
- In **each** Studio category and Export check for leaked scanner identity, transport, tracking banner, laser display and live camera controls. Open the catalog, search both languages and check pin management. Clicking a stale Scan ID must not navigate, arm or send a command.
- Enter calibration without a valid device and verify it is unavailable. Test wizard progress from synthetic state. Never run physical calibration as part of a layout test.
- Close or switch an inspector while a native dialog is pending. A result from a replaced document must never export a reused node ID. Canceling a file dialog writes nothing.
- Read a legacy favorites file, preserve order and empty lists, switch workspace, reorder, reset, restart. Confirm deleting a preset in one tool never changes another.

## Visual review

Use `scan-app --mock` in an isolated user configuration. Use the actual stage and active tab as assertions. Compare screenshots at rest, on hover and after leaving, excluding live counters. Cover Scan, all five Studio categories and Export. For Texture create a mesh first. Confirm the inspector remains usable at the minimum size and with increased scale. Check the [full review checklist](ui-design-guidelines.md) and record what was not tested. No mock result proves physical scanner behavior.
