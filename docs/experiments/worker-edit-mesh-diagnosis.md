# Offline edit/mesh blocking diagnosis

## Read-only real-project replay

Input: `/home/jensh/Dokumente/3D Druck/Gridfinity/messchieber.raptor-proj`.
No project save, live application, scanner discovery or acquisition is used by the diagnostic worker factory.

The project contains six nodes. Its saved active node is **2 / LiveScan_2**, a visible, unlocked point cloud with **41,104 positions and normals**. Node 1 is a hidden point cloud with 38,897 points; nodes 3–6 are hidden meshes. Reconstruction payloads are empty on every node: GoalMesh must take the point-derived fallback, not retained scan-time TSDF.

Release replay through the actual WorkerBackend command/snapshot queue:

- Open completed in **7.840006 ms**.
- Selecting one point, deleting it and undoing restored 41,104 points; Open plus these operations completed in **9.594429 ms**.
- Balanced GoalMesh, Surface Nets / triangles, on the full restored active cloud completed in **478.093720308 s** and produced mesh 7 with **40,417 vertices / 76,578 triangles**.
- A snapshot queued immediately after GoalMesh was absent at 100 ms and arrived only with the final result. The backend recorded maximum `command_run=478093.48 ms`. No error was reported; repair/fill/simplification safety rejections were reported after completion.

This reproduces **command/snapshot starvation during a long offline operation**, not a permanent deadlock. WorkerBackend calls `backend.send()` synchronously on the same thread that serves snapshots and subsequent edits. At baseline no busy/progress snapshot was published while that call ran. These baseline aggregate timings do not identify the expensive geometry stage or prove that the user's earlier GUI session actually issued GoalMesh.

The saved initial selection is valid for point editing. After successful GoalMesh the active node becomes Mesh; EditPanel intentionally accepts only an explicitly active PointCloud. MeshPanel's old fallback could then choose the first cloud (including hidden node 1), which need not be the cloud just meshed. The fix below requires explicit source selection rather than guessing provenance.

## Verified responsiveness and speed fix

After the separate exact nearest-first BVH and first-excess budget rejection optimization in `scan-geom/src/safety.rs`, the same full-resolution release replay completed in **10.292795898 s**, producing the same **40,417 vertices / 76,578 triangles**. Opt-in `SCAN_MESH_TIMING=1` instrumentation measured extraction **0.084 s**, safety+repair **10.187 s**, normals+deviation **0.020 s**. An earlier optimized replay completed in 10.276703973 s. These are observed times, not guarantees on other scans or goal settings.

The worker now overlays pending/running status locally as soon as enqueue succeeds, independent of geometry snapshots. The UI shows elapsed time and an indeterminate spinner, never an invented percentage. Completion or failure is logged explicitly. Operation sequence IDs prevent older snapshots from clearing busy state; the gate opens only after the operation's resulting snapshot is applied. Worker disconnection clears busy with an explicit error.

Conflicting edits, geometry, undo, project and metrology commands are rejected with a visible error instead of silently queuing work against stale scene state. Mesh/Edit inspectors disable their controls while busy. Viewport camera movement remains local and unaffected; scene selection/visibility/shading requests are accepted but their backend effect still waits for the current operation. No cancellation is advertised. This is intentionally not a broad asynchronous geometry-worker rewrite.

Mesh and Edit inspectors now offer explicit point-cloud dropdowns. Mesh selection and missing selection no longer silently target the first cloud. Edit explains why Mesh selection is not editable and offers an explicit show-cloud action for a chosen hidden cloud.

RED/GREEN coverage includes immediate pending state (initially failed), operation error/success lifecycle, stale snapshot protection, conflicting edit rejection, accepted scene navigation, enqueue failure, worker disconnection (initially failed), and unknown Mesh source selection (initially failed). The full real-project replay asserts running status and rejected editing during meshing, then clears busy after consuming the result.

## Independent stale-snapshot regression fixed

The worker's revision caches survived project replacement. `Open A → snapshot → New → Open B → snapshot`, with reused IDs and revision 1, omitted B's cloud and mesh buffers. The backend's existing `loaded_rev = max(current revisions) + 1` is insufficient after New clears the store. A tight worker regression failed with `replacement cloud omitted because revision 1 was cached across New/Open` before the fix and passed afterward.

Fix: clear the worker cloud/mesh revision caches only after successful New/Open. A constructor factory seam and test-only offline backend allow deterministic queue tests without touching hardware. This defect is not established as the cause of the fresh-open GUI complaint.

## Reproduction

Use the verified host Cargo environment (CXX/LIBRARY_PATH/TMPDIR as required by the local Distrobox setup):

```sh
cargo test -p scan-backend worker::tests::new_then_open_resends_reused_cloud_and_mesh_ids -- --nocapture
SCAN_DIAGNOSTIC_PROJECT='/home/jensh/Dokumente/3D Druck/Gridfinity/messchieber.raptor-proj' \
  cargo test -p scan-backend worker::tests::real_project_opens_with_editable_selection_and_edits_in_memory -- --ignored --nocapture
# Expensive full-resolution meshing, explicitly opt in:
SCAN_DIAGNOSTIC_PROJECT='/home/jensh/Dokumente/3D Druck/Gridfinity/messchieber.raptor-proj' \
SCAN_DIAGNOSTIC_GOAL_MESH=1 SCAN_MESH_TIMING=1 \
  cargo test --release -p scan-backend worker::tests::real_project_opens_with_editable_selection_and_edits_in_memory -- --ignored --nocapture
cargo run -p scan-io --example inspect_project -- /path/to/project.raptor-proj
```

Final verification: workspace check, workspace tests and all-target workspace Clippy passed (existing warnings remain). Backend suite: **51 passed, 0 failed, 4 ignored**, 7.51 s; source-selection regression passed. The full release real-project probe passed in 10.31 s. Explicit Vulkan compute tests: **2 passed**; explicit synthetic Vulkan backend reconstruction test: **1 passed**. Both recording replay tests were explicitly invoked with `--nocapture`, but skipped their bodies because recordings/calibration were absent; they are not recording validation. `cargo build --release -p scan-app` succeeded, producing `target/release/scan-app`. No GUI application or scanner was started; no user project was saved. Earlier baseline Clippy E0433 in the concurrently edited geometry test counter was resolved by the geometry owner.
