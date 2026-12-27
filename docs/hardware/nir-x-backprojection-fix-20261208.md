# NIR X-axis back-projection fix (2026-12-08)

## Symptom
NIR reconstructions were shifted ~65 mm in X relative to the blue-laser reference
("mirrored/flipped on X, y correct"). Laser scans were accepted as known-good ground
truth for the same scene.

## Evidence chain
1. Fresh same-scene recordings seconds apart (`record --mode laser` / `--mode nir`,
   60 frames each; `captures/cmp-*.raptor-raw`). Camera-frame reconstruction via
   `scan-app` example `orient_diag` (no fusion, no tracking).
2. NIR centroid x = −65.2 mm, 100% of points x < 0; laser centroid x = +3.6 mm.
   z/y agreed (same depth plane, z ≈ 338 mm).
3. Y–Z nearest-neighbour matching (x ignored): 263/301 NIR points matched laser
   points within 10 mm → same scene, correct correspondence. Matched Δx =
   −67.25 ± 0.70 mm (SE), z centroids identical (no scanner yaw between recordings).
4. Predicted X offset from a principal-point error: (640 − 963.047)·338.34/1681.27
   = −65.1 mm — matches the observed −65.2 mm.
5. Geometric impossibility check: the runtime table cx (963.047, 1280×800 profile)
   plus the prop_4026 disparity offset (658) places the right camera's principal
   point at 1621 — outside the 1280-px image. A real principal point cannot live
   outside its frame. dispOffset is therefore a *disparity bias*, not a
   principal-point separation.
6. A horizontal mirror of the IR frames was ruled out: mirroring both images
   sign-flips the disparity (u1−u2 → −(u1−u2)), which would corrupt Z at every
   depth except one. Observed Z matched the laser across the full scene → frame
   orientation is correct; the error is purely in back-projection cx.

## Root cause
`scan_cal::orbbec_flash::nir_stereo_calibration` used the prop_4027 runtime
table cx (963.047 for the 1280×800 NIR profile) as the back-projection principal
point. That value is a raw/rectification-space parameter, not the principal point
of the delivered rectified NIR frames. The correct back-projection principal
point is the rectified frame centre W/2 (the RGB intrinsics in the same table
are centred: cx 637.7 ≈ 640; cy 404.1 ≈ H/2 already held for Y).

Secondary mode check (960×600 binned profile, table cx 684.060): the same W/2
rule (cx 480) brings the binned cloud from centroid x = −91 mm (100% negative)
to −3.9 mm, straddling zero.

## Fix
`crates/scan-cal/src/orbbec_flash.rs::nir_stereo_calibration`: override
`left.cx = width / 2` after table validation; `right.cx = left.cx + dispOffset`
preserves the matcher offset (rectified_stereo_parameters p[4] = 658 unchanged),
so the search window and disparity formula — and therefore Z/Y — are untouched.
Single source of truth: both the Vulkan shader and the CPU reference consume
`rectified_stereo_parameters`, so Vulkan == CPU exactness is preserved.

## Verification
- Offline replay of the pre-fix recording with the fixed cal builder: NIR
  centroid x −65.18 → −0.17 mm (laser +3.64); matched Δx = +0.73 ± 0.45 mm.
- Fresh live trio (laser/nir/binned recorded back-to-back,
  `captures/fix-*.raptor-raw`): NIR matched 260/267 points, Δx = −3.3 ± 0.4 mm,
  Δy = +1.0 ± 0.1 mm; binned matched 125/211, Δx = +2.6 ± 0.5 mm.
- Regression test `nir_roundtrip_recovers_x_y_z_signs_with_centered_backprojection`
  (scan-cal): synthetic off-center table cx + stereo round-trip asserting X/Y/Z
  recovery; fails with the old table-cx behaviour, passes with the fix.
- `cargo check/test/clippy --workspace` green.

## Residuals (separate, smaller)
- Both NIR modes show a common −4.8 mm z offset vs the laser at z ≈ 338 mm
  (~1.4% depth scale). Pre-existing, orthogonal to the cx fix; present even in
  the back-to-back clean pair. Resolving it needs a ground-truth distance
  (candidate causes: prop_4026 baseline/focal scale, dispOffset semantics, or a
  bias in the laser geometric reference itself).
- NIR X residual ±3 mm vs laser (was ±65 mm). The comparison scene spans only
  ~3 mm in X, so shift-vs-mirror discrimination at the mm level is not possible
  with it; Z correctness independently excludes any disparity sign flip.

## Tools added
- `scan-app` example `orient_diag`: camera-frame reconstruction + centroid/
  percentile/PLY dump from a `.raptor-raw` recording (NIR vs laser comparison).
- `scan-app` example `cal_table`: dumps prop_4026/4027 blobs from a recording.
