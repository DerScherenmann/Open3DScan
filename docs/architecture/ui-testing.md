# Workspace test matrix

Use offline Cargo commands from the repository root when dependencies are cached. Run `cargo check --workspace`, `cargo test --workspace`, `cargo clippy --workspace --all-targets` and the feature-specific application tests `cargo test -p scan-app --features experimental-t14`. Report excluded lints and ignored tests separately. Do not mix filtered child-process summaries into the workspace total.

## Required negative tests

- With an isolated mock configuration switch Classic → High-End → Laser+. Check the saved profile, return from Diagnostics, check the selection again and verify it is locked during recording and pause. Jump to the marker map, scroll freely, and confirm the transport stays fixed.
- Try leaving Scan by menu, category, shortcut, global result and pinned operation in both scanning and paused states. Repeat for raw recording. Stop must remain accessible. On an idle transition check the worker receives exactly one physical Start suspension and one release upon return. Reject a failed queue request.
- Use a mock Ready scanner to test listener opt-in, cancellation, waiting beyond 60 seconds, switching devices and leaving Scan. Discovery and opening settings must not implicitly arm the scanner or start a listener.
- With the offline interpreter configured (see [solid runtime](../fusion-und-koerper.md)), run `cargo test -p scan-geom --test solid offline_copy -- --ignored`. Both the closed fixture and its open counterpart must pass the native Studio volume check after reconstruction.
- In **each** Studio category and Export check for leaked scanner identity, transport, tracking banner, laser display and live camera controls. Open the catalog, search both languages and check pin management. Clicking a stale Scan ID must not navigate, arm or send a command.
- Enter calibration without a valid device and verify it is unavailable. Test wizard progress from synthetic state. Never run physical calibration as part of a layout test.
- Close or switch an inspector while a native dialog is pending. A result from a replaced document must never export a reused node ID. Canceling a file dialog writes nothing.
- Read a legacy favorites file, preserve order and empty lists, switch workspace, reorder, reset, restart. Confirm deleting a preset in one tool never changes another.

## Visual review

Use `scan-app --mock` in an isolated user configuration. Use the actual stage and active tab as assertions. Compare screenshots at rest, on hover and after leaving, excluding live counters. Cover Scan, all five Studio categories and Export. For Texture create a mesh first. Confirm the inspector remains usable at the minimum size and with increased scale. Check the [full review checklist](ui-design-guidelines.md) and record what was not tested. No mock result proves physical scanner behavior.
