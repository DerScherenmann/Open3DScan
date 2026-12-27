# Research proposal: high-precision reconstruction for the CR-Scan Raptor

**Status:** draft, experimental, not implemented. Fork-local research only.

## Objective and scope

Improve the geometric accuracy, repeatability and feature retention of the first-generation
Creality CR-Scan Raptor, rather than making scans merely look smoother. Use the existing
calibrated measurements and quality information to improve reconstruction, with a reproducible
error budget. No new scanner support, hardware/protocol changes, proprietary code, or upstream
changes are in scope. This is a separate development branch for independent experimentation.
Keep the existing workflow and an unmodified baseline available.

## Initial code audit

Baseline inspected: development branch `feat/save-dialog-and-tree-context-menu`, commit
`5c56ad5f180788000b4107dedf35b03344d84995`. Recheck at implementation time.

### Quality-attribute trace (Stage 0, item 1)

Audited on this branch (commit range `39f6c25..`):

1. **Stripe/triangulation → fusion handoff** (`scan-backend/src/fusion_worker.rs`,
   `IntegrateJob`): only `points`, `normals`, `colors` reach the TSDF. Per-observation
   fit residuals, saturation flags and correspondence quality are **lost** here; the
   fusion stage cannot distinguish a precise observation from a weak one.
2. **Voxel state** (`scan-slam/src/tsdf.rs`, `Voxel`): `weight` (count-like, saturates
   at 128), `residual_ema` (normalized |Δtsdf|, EMA α=0.2), `obs_frames` (distinct
   frames), `synthetic` flag, rgb, `last_seen`. These are support/consistency
   indicators, not calibrated uncertainty.
3. **Extraction quality** (`extract_cell_vertex`):
   `quality = coverage × (0.30 + 0.70 × accuracy)` with `coverage = clamp((avg_weight−1)/11)`
   (assumes unit count weights, saturates at 12) and `accuracy = 1 − residual_mm/0.5`
   (hard-coded 0.5 mm reference). Heuristic, unversioned semantics; non-uniform
   weighting changes `weight` semantics (confidence sum, not count) — see
   `integrate_points_world_weighted` docs.
4. **In-app consumers**: `TsdfMesh.quality` → `MeshQualityBuffer` → viewport shading +
   cleanup filter (`min_quality` 0.20) + edit ops. Consistent 0..1 heuristic.
5. **Export** (`scan-io/src/mesh_export.rs`): PLY writes x/y/z, nx/ny/nz, rgb only —
   **quality is dropped at export**; STL has no attribute channel anyway.

**Conclusion:** no calibrated measurement uncertainty exists anywhere in the chain; the
only handoff gap that can be closed without new formats is (1) + (2) via the weighted
integration API. Export of quality attributes needs `mesh_export.rs` extension (PLY
`scalar quality` property).

### Resolution domain (central)

As of this branch, all voxel resolutions are normalized through
`scan_api::resolution::normalize_voxel_mm` (fixed `0.02–2.00 mm`, experimental below
`0.10 mm`); the historical silent `clamp(1.0, 12.0)` in `ops/mesh.rs` was removed and
mesh names/logs/metadata now report the effective resolution. Adaptive-resolution
bounds (`0.20–0.50 mm` default, five presets) are defined, persisted in scan profiles
and validated, but adaptive fusion itself remains unimplemented (Stage 3 below).

- `crates/scan-slam/src/tsdf.rs` already contains a sparse TSDF, a fixed voxel size,
  accumulated weight, distinct frame observations, residual EMA, synthetic marker-hole flags,
  stale-noise pruning, and filtered Surface Nets extraction. The extracted mesh's vertex quality
  combines observation count and residual consistency. These are useful support/consistency
  indicators, **not calibrated measurement uncertainty**. The inspected
  `integrate_points`, `integrate_points_world` and `integrate_colored_samples` paths add
  unit weight for each accepted contribution.
- `crates/scan-backend/src/fusion_worker.rs` directly integrates world-space oriented points
  on a dedicated sparse CPU fusion thread, avoiding expanded GPU-to-CPU sample readback.
  It performs pruning, dirty-chunk surface extraction and quality publication.
  Preserve these optimizations and the asynchronous live architecture.
- `crates/scan-compute/src/compute/tsdf.rs` and `crates/scan-compute/src/compute/shaders/tsdf.wgsl`:
  inspect the CPU/Vulkan sampling contracts and parity before changing them.
- `scan-cal`, `scan-compute`, `scan-slam`, `scan-io`, `scan-backend`:
  audit the full calibration, stripe/point reconstruction, tracking, observation recording,
  fusion, and export chain. Reuse existing functionality instead of duplicating it.

Existing laser-plane association, subpixel localization, stereo calibration, tracking guards,
quality overlays and noise rejection provide foundations; do not assume that a missing handoff
of uncertainty implies those stages are unimplemented.

## Target pipeline

```text
Raw synchronized observations + active calibration + acquisition metadata
 -> validated subpixel observations and triangulation
 -> oriented metric points + measurement covariance/confidence
 -> robust pose estimation + pose quality/observability
 -> robust, uncertainty-weighted metric SDF integration
 -> local support / uncertainty / residual statistics
 -> adaptive spatial reconstruction and feature-preserving extraction
 -> measured vs inferred geometry, uncertainty and provenance

Raw observation replay + corrected global poses
 -> rebuild final high-quality result (without destructive intermediate smoothing)
```

The proposed interfaces must respect the crate dependencies in `AGENTS.md`. The real-time
path remains Rust/Vulkan (no CUDA, C++ FFI or IPC). Offline geometry bridges are only
appropriate within their existing intended boundaries.

## Stage 0 — Establish a baseline and error budget (P0)

- [ ] Trace every existing point/voxel quality attribute from the raw signal through export:
  units, range, semantics, consumers and information lost at each stage.
- [ ] Distinguish signal confidence, random precision, systematic calibration error, registration
  uncertainty, sampling density, local geometric feature size and measured surface support.
  A visually smooth or internally consistent surface can still be dimensionally wrong.
- [ ] Define deterministic offline replay using existing recording/project formats. Preserve original
  images/calibration and pose/frame association; keep private/large recordings outside Git.
- [ ] Build synthetic plane, sphere, cylinder, stepped edge, hole and thin-wall fixtures with
  known ground truth, configurable sampling density, noise, outliers, viewing geometry and pose errors.
- [ ] Record baseline error, coverage, valid/rejected observations, runtime and peak memory.
  Preserve all relevant settings and seeds. Use the same input data in comparisons.
- [ ] Design physical validation with calibrated gauge blocks and independently measured
  reference artifacts, including small internal and external radii where available.
  Separate calibration and validation objects and datasets. Record range, angle, exposure,
  temperature, surface conditions and repeated runs. Do not equate synthetic results with
  hardware accuracy.

## Stage 1 — Propagate uncertainty and implement robust fusion (P0)

### Research status — 2026-12-22

The offline `experimental-t14` diagnostic has deterministic synthetic coverage for
mixed-quality fusion, missing-σ rejection, raw-reference binding, bounded
σ-selected resolution, and column-major archived poses. A bootstrap defect found
by the single-precise-plane regression was corrected: the first valid observation
of an unallocated voxel is not robustly compared to the synthetic initial SDF=0;
robust Huber/Tukey weighting begins only once a local SDF estimate exists.

This is **not** hardware validation and does not change the stable live
uniform-weight capture path. The two frozen reference sidecars available for this
research contain no known per-point σ (and no normals), so they are deliberately
rejected as T14 inputs rather than assigned invented uncertainty. Their raw
container replay/integrity result must not be described as scanner reconstruction.

### Metric measurement model

- [ ] Preserve the existing laser measurement/quality attributes end-to-end.
- [ ] Apply the active calibrated intrinsics, distortion, stereo extrinsics and laser-plane geometry
  during triangulation; retain the calibration ID/profile used for each observation.
- [ ] Estimate subpixel localization variance from the fitted stripe profile and its residual,
  exposure/saturation, signal/noise, correspondence residual, ray/plane geometry and working distance.
  Validate the model empirically; neither brightness nor a heuristic quality score alone is an
  absolute standard uncertainty.
- [ ] Propagate image/laser uncertainty through triangulation using a Jacobian or validated
  approximation. Store a covariance in mm² or an explicit normal-direction variance in mm²
  where justified. For a point p with covariance C and local unit normal n, its contribution
  to local normal-direction variance is nᵀ C n. Consider orientation uncertainty separately.
- [ ] Propagate pose uncertainty and registration observability; poorly constrained or
  inconsistent frames must be rejected or quarantined. Shared calibration bias, correlated
  poses and other systematic effects must not shrink as though all measurements were independent.
  Until calibrated, report relative confidence, not physical uncertainty.

### Robust SDF estimate

The following is a proposed estimator, not an assertion about a proprietary algorithm:

```text
s_i           = signed distance observation in mm
sigma_i²      = projected measurement/pose random variance in mm²
r_i           = s_i - current local surface estimate (mm)
scale_i²      = sigma_i² + local-estimate variance + robust scale floor
w_i           = bounded(robust_weight(r_i / sqrt(scale_i²))
                       / (sigma_i² + variance_floor))
D_new         = (W_old * D_old + w_i * s_i) / (W_old + w_i)
W_new         = W_old + w_i
```

Implement an equivalent normalized representation only with explicit conversion between
normalized SDF and metric units. Weight normalization, accumulation caps and decay policy
must be documented and numerically stable; a saturated confidence sum is not a sample count.

- [ ] Add validity, uncertainty/confidence and observation identity to the integration contract.
- [ ] Implement bounded inverse-variance and robust residual weighting, comparing Huber
  and Tukey or equivalent robust estimators with the current uniform-weight baseline.
  Handle initialization and conflicting surface hypotheses explicitly; do not lock in a
  wrong first observation or classify a genuinely different surface as noise.
- [ ] Track weighted first/second moments, residual spread, distinct frame count, effective
  support and viewpoint diversity separately. Count same-frame correlated samples carefully;
  if necessary aggregate one independent contribution per surface region per frame.
- [ ] Distinguish low-support noise from valid narrow edges. Reject false correspondences
  without indiscriminately removing low-density features or blending distinct sides of thin walls.
- [ ] Keep synthetic marker-hole/repair data distinct from true observations through extraction.
  A generated patch must not increase evidence or reduce uncertainty.
- [ ] Evaluate tangent-plane splat bias near curved surfaces/edges. Compare the existing
  splatting with nearest **compatible** oriented surface observations or visibility-aware
  projective/ray-based integration, as appropriate for sparse laser stripes.
  Do not assume missing laser pixels represent observed free space. Reject normal flips,
  opposite surfaces, unsupported extrapolation and nonfinite/invalid samples.
- [ ] Compare zero-noise analytic surfaces at different grid phases and resolutions to expose
  reconstruction bias independent of sensor noise.
- [ ] Add deterministic CPU reference tests, and CPU/Vulkan parity tests when GPU sample
  generation changes. Retain the uniform-weight baseline and version the quality semantics.

## Stage 2 — Pose optimization and final re-fusion (P1)

- [ ] Retain original observations, timestamps, quality, calibration and frame/pose association
  non-destructively; use existing replay/project I/O wherever possible.
- [ ] Evaluate uncertainty-aware point-to-plane ICP, robust registration and pose information/
  observability checks; prevent weakly constrained smooth planar or symmetric regions from
  introducing drift. Preserve current tracking rejection and relocalization behavior.
- [ ] Evaluate global pose graph optimization using validated marker, overlap/loop-closure,
  and other proven constraints; false closures must be rejected. Quantify pose errors separately
  from sensor errors.
- [ ] Rebuild the final TSDF using original observations and corrected poses; never repeatedly
  smooth or average already displaced geometry as a substitute for re-integration.
- [ ] Compare live preview against a deterministic offline high-quality mode with all useful
  observations and corrected positions. Preserve responsiveness, cancellation and reproducibility.

## Stage 3 — Adaptive TSDF and feature-aware surface reconstruction (P1/P2)

- [ ] Start with a sparse multiresolution block hierarchy; evaluate octree vs level-aware
  spatial hashing and compatible Rust/Vulkan execution.
- [ ] Select bounded resolution based on required geometric detail (e.g. curvature/edges),
  effective optical/sampling resolution, uncertainty and independent measurement support.
  Refine well-supported details; coarsen sufficiently planar regions only where geometry
  tolerances are preserved. Poorly measured details remain explicitly uncertain/under-sampled;
  a smaller voxel does not manufacture accuracy and a larger voxel is not a noise repair.
- [ ] Define truncation/support radii consistently in physical units across levels. Use
  hysteresis, memory budgets and deterministic split/merge/re-integration; prevent cracks,
  duplicate surfaces and loss of thin features at transitions.
- [ ] Compare the existing Surface Nets with feature-aware Dual Contouring and/or
  local robust weighted surface fits. Compare no smoothing, optional Taubin, and
  feature-preserving methods; ensure vertex motion is supported by original measurements.
  No unconstrained post-mesh smoothing in the metrology output. Retain measured and inferred
  geometry/provenance independently; hole filling is opt-in and not measured geometry.
- [ ] Design a non-destructive final processing mode, with quality/uncertainty visualization,
  saved settings and export provenance, separately from visual/print-ready mesh repair.

## Verification and acceptance

- [ ] Synthetic tests: no-noise cases, known bias, random noise/outliers, variable sampling
  and angle, sharp edges, small radii, thin surfaces, pose errors and multiresolution transitions.
- [ ] Metrics by stage: signed bias, robust spread/RMSE, p95 absolute surface error,
  radius/diameter/flatness/length deviations, repeatability, edge displacement, completeness,
  false geometry, runtime and peak memory.
- [ ] Compare each stage and the complete pipeline against the same baseline with identical
  inputs. Report accuracy and coverage together, not a reduced error achieved by
  deleting difficult regions. Record uncertainty and limitations, including correlated errors.
- [ ] Validate real Raptor scans against independent reference dimensions; use separate
  data for parameter tuning. Accuracy targets and performance budgets are set after baseline
  measurements; no unsupported dimensional accuracy promises.
- [ ] Keep the current mode available; ensure regressions are justified by measured
  accuracy/coverage trade-offs, preserve live performance and existing workflow.
- [ ] Run `cargo check --workspace`, `cargo test --workspace`,
  `cargo clippy --workspace --all-targets`; document reproducible benchmark setup and results.

## References and provenance

The following public methods and independent research are starting points, not instructions
to copy or reproduce proprietary source. The reported Shining3D evidence (weights, local filters,
voxel hashing, multiresolution TSDF/octree, curvature parameters and global registration)
does **not** establish exact formulas, thresholds or runtime selection. The published Einstar
fusion example reports a synthetic curved-surface bias and correction; real-scan consistency
is not ground-truth accuracy. All3DScan's inspected TSDF uses equal contribution weights and
an optional Taubin pass; that is a comparison baseline, not a proposed accuracy guarantee.

- [Curless & Levoy, A Volumetric Method for Building Complex Models from Range Images (1996)](https://graphics.stanford.edu/papers/volrange/) — weighted signed-distance fusion.
- [Vespa et al., Adaptive-Resolution Octree-Based Volumetric SLAM (2019)](https://www.doc.ic.ac.uk/~sleutene/publications/Vespa_3DV19.pdf) — sensor-resolution-dependent integration.
- [Resolution Where It Counts: Variance-Adaptive Voxel Grids (2025)](https://arxiv.org/abs/2511.21459) — GPU-oriented adaptive reconstruction research.
- [Einstar reconstruction evidence survey](https://github.com/DreamMakers2/Einstar_Linux_Analysis/blob/main/docs/reconstruction/vendor_pipeline_analysis.md) — reported algorithmic evidence with limitations.
- [Einstar fusion and meshing evaluation](https://github.com/DreamMakers2/Einstar_Linux_Analysis/blob/main/docs/reconstruction/fusion_and_meshing.md) — analytic surface bias, measured-band trimming and validation limitations.
- [libeinstar independent fusion implementation](https://github.com/hardparking/libeinstar/blob/main/tools/einstar_fusion.py) — keyframe tracking, pose-graph correction and re-fusion.
- [All3DScan TSDF implementation](https://github.com/BR1ZB3AR/All3DScan/blob/main/src/geometry/TsdfVolume.cpp) — uniform-weight baseline and optional smoothing.

Follow `AGENTS.md`: original clean-room Rust/Vulkan implementation, only public mathematical
principles and documented interfaces, no proprietary binaries, decompiled source/shaders,
firmware or private calibration records. Verify third-party provenance and licensing before
any reuse. No code has been adopted from the referenced projects in this proposal.
