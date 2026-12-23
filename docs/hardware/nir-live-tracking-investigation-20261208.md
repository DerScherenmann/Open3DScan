# NIR live tracking-loss investigation — 2026-12-08

Static + offline-replay investigation of "NIR scan loses tracking on start (with and
without markers)". Scanner not connected during this pass; all findings below come
from code tracing, retained captures (`captures/ir-baseline-20261206`,
`captures/calib-nir-20261206`), and cross-commit rebuilds. No hardware claim is made
where marked UNVERIFIED.

## Ruled out (with evidence)

| Stage | Verdict | Evidence |
| --- | --- | --- |
| NIR ZNCC shader rewrite (fb42186) | NOT the cause | HEAD `nir.wgsl` dropped into ef3a47e tree: Vulkan 14/15/12 pts, CPU 14 pts, max diff 0.00004 mm — identical to the Dec 6 agreement. The rewrite is a 3–5× speedup with matching output. |
| Live depth path (Vulkan `reconstruct_nir_with_normals`, stride 4, zncc 0.72, z 170–400) | Produces points | `scan-app --example nir_live_path_diag`: Vulkan 264–279 pts/pair (normals present) vs CPU 291–309; median z ≈ 270 mm on both. The 2D speckle CC filter trims ~10%. |
| Stereo synchronizer | NOT the cause | Capture IR1↔IR2 |Δt| p50 = 0.04 ms, max 0.88 ms — far inside the 5 ms tolerance (live and default alike). Hardware sync works. |
| Clock domains | Consistent | Frame stamps = V4L2 CLOCK_MONOTONIC (uptime-scale values in captures); `capture_after_us`/settle gates use `clock_gettime(CLOCK_MONOTONIC)`. Comparable. |
| Marker detection/triangulation/seeding logic | Works on Dec 6 frames | `nir_marker_scan_seeds_and_holds_tracking` passes (CPU reference pipeline). NIR marker detection falls back to CPU on both pipelines (markers.rs), so Vulkan cannot diverge here. |
| Work-mode switch code | Matches Dec 6 verified path | `set_work_mode_by_name("Chip Scale Speckle Scan", ChipScaleSpeckle)` — TOML name equals `WorkMode::as_str()`; hardcoded 54-byte fallback payload unchanged. Dec 6 live preview streamed 1280×800 GREY @ 30 fps, proving the switch worked then. UNVERIFIED on current firmware state. |
| Initial seeding vs IMU | No dependency | `reloc_gravity_prior()` returns None until `gravity_locked`; first-time seeding runs identically with or without IMU (replay never runs IMU and seeds fine). |
| Fusion (TSDF) | CPU-only in live worker | `fusion_thread_main` uses `scan_slam::TsdfVolume`; the `IntegrateJob.tsdf` Vulkan integrator is dead code. Replay reaches `Locked` through `poll_fusion_updates`, so no tsdf_error on the replayed path. |

## Side-findings — FIXED 2026-12-08 (same session)

1. **Sparse-cloud postprocess regression — fixed.** `match_depth` now runs the same
   organized 2D postprocess as the live `match_depth_with_normals` path; the
   unstructured "2 neighbours within 15 mm" 3D filter (14 raw matches → 6 points,
   below the 12-point registration floor) is deleted. The CC filter's fixed 5-cell
   floor was itself sparse-fatal (stride-20 baseline capture → 0 points), so it is
   now density-gated: components ≥5 only when ≥5% of grid cells match, else every
   cell is kept (TSDF noise pruning owns sparse-frame spikes). Regression tests:
   `sparse_grid_keeps_every_match_for_registration_floor` (scan-compute) and the
   existing dense speckle-blob test.
2. **CPU reference ignored configurable match gates — fixed.** `unique_patch_match`
   hardcoded zncc 0.8 / separation 0.08 / variance 200 / reverse-err 1 px while the
   shader reads `NirStereoConfig`. `stereo_speckle_to_points` now takes
   `SpeckleMatchGates` (defaults = historical values); `CpuNirMatcher` passes the
   live cfg. Result: Vulkan and CPU agree exactly on the live parameter set
   (666/666, 656/656, 659/659 points, medians within smoothing noise).
3. **Marker-locked registration survived empty clouds — fixed.**
   `register_with_prior_and_normals` rejected `points.len() < 12` even with a valid
   marker pose, so a collapsed depth cloud drove health Lost despite locked markers
   (and an empty cloud would have hit `step_by(0)`). Empty cloud + marker pose now
   passes the pose through with nothing to fuse; the 12-point floor still applies
   without a marker pose. Test: `marker_pose_passes_through_empty_cloud_without_failing`.
4. `black_test.raptor-raw` (Dec 7) is a **laser**-mode capture (config byte 0, laser
   flash calib blob), 1920×1200 GREY — inconsistent with the current MJPG-for-laser
   code, i.e. recorded with interim working-tree code. It is not NIR evidence.

## Remaining live-only hypotheses (need the device)

In order of suspicion:

1. **Live frame content under live emitter/exposure state.** Everything offline that
   consumes Dec 6 frames works; therefore suspect what the sensor actually delivers
   after `set_emitters_active(true)` in NIR mode (`PROP_BLUE_LASER_MODE=1` with
   marker tracking, `PROP_IR_LED_ENABLE=0`), or AE-driven exposure/gain state at
   Start. The Dec 6 recording that replays successfully was taken with
   IR_LED=0/BLUE=0 and no backend AE.
2. **Mode switch silently wrong on current firmware.** If the firmware does not enter
   Chip Scale Speckle, frames arrive at laser cadence/resolution; the driver's format
   negotiation should catch a resolution mismatch, but a same-resolution wrong mode
   would not be caught.
3. **Registration on genuinely sparse live scenes.** Geometry mode needs ≥12 finite
   points and a constraining local reference; marker mode must seed ≥3 stereo markers
   within 10 frames (~330 ms at 30 fps) or health goes Lost. A dark/featureless field
   of view fails both.

## Diagnostic tooling added this pass

- `LiveScannerBackend::last_reg_points` — points the latest pair handed to
  registration (post z-filter), recorded before the registration gate so gated frames
  still report.
- Hardware probe (`hardware_tests::probe`, run via the ignored tests
  `nir_marker_live_probe` / `laser_marker_live_probe`) now prints, once per second
  after Start: health, IR1 marker count vs IR2 blob count (asymmetry check), marker
  map/pose, `reg_pts`, registration failures, exposure/gain/working distance,
  `cap_open_ms` (capture gate age), `ae_settle_ms` / `ctrl_settle_ms` (frame-drop
  windows), synchronizer discards, packet drops, decoder rejections. First-frame
  diagnostics additionally print negotiated frame size, marker config, calibration,
  and intended emitter states.
- `scan-app --example nir_live_path_diag -- <recording> <calib-dir>` — runs the exact
  live depth call (Vulkan vs CPU) with the driver's NIR overrides on a retained
  capture.

## Next step when the scanner is available

1. `cargo test -p scan-backend nir_marker_live_probe -- --ignored --nocapture`
   (marker board in view, then repeat with `SetTrackingMode(Geometry)` semantics by
   editing the probe or using `laser_marker_live_probe` patterns).
2. Read the per-second telemetry: frame size 1280×800 proves the mode switch;
   `ir1_markers`/`ir2_blobs` locate detection asymmetry; `reg_pts` separates depth
   from registration; settle/capture lags expose AE hunting; `sync_drop`/`pkt_drop`
   expose capture backpressure. **Since 2026-12-08 the banner/telemetry also show
   the specific failure reason** (`TrackingIssue` — see
   `reverse/analysis/07-creality-tracking-model.md`), so a Lost on start now names
   its cause class (insufficient points / textureless / markerless / ambiguous plane /
   moving too fast) instead of being generic.
3. If frames are wrong (size/content), re-run `raptor-cli mode nir` + `info` and
   capture `raptor-cli record --mode nir` for a same-session replay comparison.

## Capture staleness caveat

All retained captures (`captures/ir-baseline-20261206`, `captures/calib-nir-20261206`,
`black_test.raptor-raw`) predate the current tree (recorded Dec 6/7, before fb42186
and the 2026-12-08 fixes). They remain valid evidence for **frame content** (sync,
marker detectability, depth agreement) but say nothing about current firmware or
emitter state. Any live-behavior claim must be re-verified with a fresh recording
once the scanner is connected; replay-test numbers derived from them are
regression baselines, not firmware ground truth.
