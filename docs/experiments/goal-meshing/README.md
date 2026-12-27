# Goal-directed meshing: empirical artifact stress test

## Outcome

Artifacts were reproduced, not inferred from the radar mapping. The old adaptive smoothing generated **50,222,424 mm displacement and 76,039,784 mm edges** on a 16 × 16 mm noisy plane. A separate retained-TSDF GoalMesh regression capped an exterior plane with **16.970562 mm fan edges**. QEM produced nearly collapsed sliver triangles even at the balanced preset.

The smoothing amplification is fixed. GoalMesh now validates whole repair, inferred-fill and simplification candidates, retries less aggressive settings from unchanged stage input, and restores the entire input when attempts are exhausted. The radar retains requested priorities; the result panel and logs disclose requested/effective algorithm settings and rejection reasons. No scan project was saved or modified.

## Recorded runs

These are final, completed runs; exploratory timed-out/debug runs are **not** included in these counts.

| Dataset | Parameter runs | Published results | Explicit failures | Rejected stage candidates |
|---|---:|---:|---:|---:|
| Original smoothing, direct repair fixture | 100 | n/a | 30 exceed 2 mm displacement | n/a |
| Fixed smoothing, same fixtures/parameters | 100 | n/a | 0 exceed 2 mm displacement | n/a |
| Synthetic retained-TSDF GoalMesh | 252 | 193 | 59 sparse one-frame extractions | 610 |
| Five real clouds, labelled stride samples | 15 | 13 | 2 no-face extractions | 131 |
| Real `pinsel quad`, **all 40,168 points** | 1 | 1 | 0 | 10 |

Every published result was checked for finite coordinates, valid indices and zero degenerate triangles. The full-size run took **199,319 ms**, including fallback reconstruction and all candidate checks. This is offline processing, not a real-time performance claim.

### Fixtures and coverage

- Synthetic volumes: deterministic noisy plane; piecewise curved surface with a sharp slope transition; central hole plus missing observation stripe; sparse one-frame observations. Five integration frames except the sparse case. The tests serialize each original volume before and after **every** GoalMesh operation and require byte equality.
- Per synthetic fixture: four presets, eleven joint aggression levels, both extremes of each of eight individual axes; both Surface Nets and Dual Contouring; one extra quad-output run. This is a bounded grid, **not all possible eight-dimensional settings**.
- Instability isolation fixture: a triangulated noisy plane with explicitly assigned low quality (`0.01`), varying residual and one view. This tests the real repair implementation but does not claim that a real scan produced those exact quality values.
- Real files are legacy point-cloud projects with **no retained TSDF payload**. Their runs use the documented point fallback, not invented scan-time history. Samples use original-order strides, not a geometry-equivalent voxel reduction:
  - `messchiebeerf`: 249,976 original points, stride 42;
  - `pinsel quad`: 40,168 original points, stride 7;
  - `schraubendreher` clouds: 12,189 / 12,087 / 23,609 original points, strides 3 / 3 / 4.
- The full-size `pinsel quad` run has stride 1. The large `messchiebeerf` cloud was **not** swept at full resolution. No raw recording was decoded and no scanner was accessed.

## Failure onset and causes

1. **Taubin quality amplification.** The old quality multiplier reached 2.354 for quality 0.01/residual 0.95 and scaled both smoothing steps above the stable base pair. Repeated pairs amplified rather than suppressed noise. In the sampled grid, displacement first exceeded 2 mm at λ=0.45, 3 base iterations, residual=0.95; edges first exceeded 10 mm at λ=0.45, 6 base iterations, residual=0.95. At λ=0.62, 12 base iterations (+2 artifact iterations), displacement reached 50,222,424 mm. These are grid observations, not a universal continuous threshold. Capping the quality-scaled regional strength at 1 removes the amplification; the worst displacement over the fixed 100-run grid is **0.70215625 mm**, worst-run edge **1.6711636 mm**.
2. **Exterior boundary mistaken for a hole.** The existing centroid-fan filler uses boundary perimeter only; the exterior rim of an open patch is also a closed boundary. A 140 mm budget therefore created large overlapping cap triangles. The real GoalMesh-order regression went RED at 16.970562 mm edge length. Candidate validation now rejects overlapping/oversized inferred fans and retries smaller perimeter budgets. Legitimate bounded unsupported holes remain permissible and explicitly inferred.
3. **Unchecked QEM output.** A balanced synthetic-plane candidate at keep ratio 0.724 produced aspect **8,388,600** and a **10.425578 mm** edge; its input aspect was 2.17. The legacy C++ simplifier uses cached contraction candidates without geometric output validation; its internals have not been replaced by a certified topology-preserving simplifier. GoalMesh now rejects output slivers, orientation reversals and unsupported surface changes and backs off the requested reduction. Long, well-supported planar triangles are **not** rejected just for having long edges: a dedicated regression accepts a supported 16 × 16 mm patch reduced to two triangles, but rejects bridging an actual gap.
4. **Real aggressive repair is unsafe even without numerical explosion.** The extreme sampled `messchiebeerf` candidate generated **78 degenerate triangles**; reduced iterations still caused flipped faces. Candidates were rejected rather than silently deleting the problematic faces. This is why stabilizing λ alone is insufficient.

## Automatic compromise policy

- Validate extraction before repair; refuse invalid, degenerate or empty face sets. Do **not** fabricate extra observation frames to satisfy sparse/high-accuracy requests. The 59 synthetic sparse failures and two sampled real no-face failures are reported failures, not successes.
- Geometry checks use exact closest-point queries against a triangle BVH and **15 barycentric samples per triangle in both directions**, plus orientation checks. Repair/simplification displacement is anchored to immutable extraction, extended only with explicitly accepted inferred patches. Budget: `voxel_mm * (0.25 + 1.75 * (1 - dimensional_accuracy))`.
- Reject new extreme slivers above `max(50, 4 * prior_max_aspect)`. Degeneracy uses a relative area threshold. Inferred fans must not coincide with observed surface and must stay within four times the **mean input edge scale**. This scale is not a scanner-independent absolute length limit, nor a per-hole local sampling-density estimate.
- Repair: at most five attempts, halving iterations/pull/snap settings, with an identity candidate last. Fill: at most four attempts, halving perimeter. Simplification: at most four attempts, moving keep ratio halfway toward 1; restore unchanged stage input if all fail. Quad QEM remains unsupported, so effective keep ratio is 1 for quads.
- Requested radar priorities are never rewritten to pretend they were achieved. Effective recipe and all candidate decisions are retained in `MeshQualityReport`, logs and the panel's “Wunsch → tatsächlich angewendet” section.
- Signed per-vertex deviations remain available to the heatmap. Aggregate deviation mean/RMS/P95/max now use **finite absolute distances**; unknown retained-volume samples are counted separately. Topology changes no longer reuse extraction colors based solely on a coincidentally matching vertex count.

### Concrete full-size compromise

For `pinsel quad`, balanced/SN/triangles requested flat/round smoothing **5/4**, sharpening **2**, hole perimeter **58.045414 mm**, QEM keep ratio **0.724**. The first repair exceeded the **0.3875 mm** surface budget (0.2909/0.4487 mm forward/reverse); subsequent candidates flipped faces. Effective smoothing/sharpening became **0/0 / 0**, spike pull **0**, hole perimeter **14.5113535 mm**, keep ratio **1.0**. All four simplification candidates were rejected.

Published result: **37,227 vertices, 71,592 triangles**, maximum edge **1.5707297 mm**, zero invalid/degenerate triangles. Point-reference RMS **0.23231721 mm**, maximum **1.033689 mm**. These point distances are **not metrology ground truth**, and the existing extraction can itself contain thin triangles (final maximum aspect 326.6889). “Accepted” means these heuristic checks passed, not that every pre-existing defect was repaired.

## Persistent data and reproduction

- `smoothing-before.csv`, `smoothing-after.csv`: λ, iterations, residual, maximum displacement/edge for the direct repair sweep.
- `synthetic.csv`, `real-sampled.csv`, `real-full.csv`: one row per stage attempt plus final/error rows; fixture, exact eight goal axes, method/topology, input count, elapsed time, tested stage parameter, vertices/faces, edge/aspect, invalid/degenerate counts, final deviation statistics, acceptance and reason. `extraction` rows are before metrics. `final` reasons include requested/effective recipe dumps. On stage rows the `final_*` columns describe the eventual published result, **not** that intermediate candidate's deviation.
- Stage `parameter`: extraction minimum weight; repair flat iterations; fill perimeter in mm; simplification keep ratio. Goal-axis order: edge, smoothness, burr suppression, detail, dimensional accuracy, roundness, closing, simplification.
- `summary.json` is programmatically aggregated and verifies complete run counts. It also records matching before/after SHA-256 for all three untouched input projects.
- `verification.json` and `logs/` contain actual regression, sweep and workspace verification results.

Use a working host Cargo/C++ toolchain (this installation uses the existing `scan-cxx` wrapper and `scan-link` runtime-library directory in profile scratch):

```sh
export TMPDIR=/home/jensh/Distrobox/Hermes/.hermes/profiles/gpt/cache/scratch
export LIBRARY_PATH=$TMPDIR/scan-link
export CXX=$TMPDIR/scan-cxx
SCAN_STRESS_CSV=$TMPDIR/goal-synthetic-final.csv cargo test --release -p scan-backend empirical_synthetic_goal_sweep -- --ignored --nocapture
SCAN_STRESS_CSV=$TMPDIR/goal-real-final.csv cargo test --release -p scan-backend empirical_real_project_sweep -- --ignored --nocapture
SCAN_STRESS_CSV=$TMPDIR/goal-real-full-final.csv SCAN_STRESS_FULL=1 SCAN_STRESS_PROJECT='pinsel quad.raptor-proj' cargo test --release -p scan-backend empirical_real_project_sweep -- --ignored --nocapture
SCAN_STRESS_CSV=$TMPDIR/goal-smoothing-after.csv cargo test -p scan-geom smoothing_failure_onset_sweep -- --ignored --nocapture
python3 tools/goal_stress_report.py --scratch "$TMPDIR" --output docs/experiments/goal-meshing --root .
```

The before-sweep CSV is historical evidence from before the cap fix; rerunning the current code cannot regenerate the buggy baseline. The report script intentionally checks the recorded input hashes/counts; changed input files require a new experiment, not silently relabelled results. Floating-point ties/QEM ordering and timings can vary across toolchains/machines; the harness seeds are fixed, but no cross-platform bitwise reproducibility of derived meshes is claimed.

## Verification and limits

- Workspace: **219 passed, 0 failed, 7 ignored**. Missing local replay recording/calibration caused an explicit skip; replay/hardware quality is not certified.
- Explicit Vulkan tests: **2 compute + 1 live synthetic fusion passed**, without scanner access.
- Workspace check, all-target Clippy and release `scan-app` build: **exit 0**. Existing workspace warnings remain; newly added safety/sweep modules have no warnings. `git diff --check`: exit 0. Four artifact regressions were observed RED, then GREEN.
- The result panel changes compile, but were **not interactively GUI-tested**. No scanner session was started or restarted. No commit/push.
- Triangle sampling is finite: it is **not a proof of Hausdorff bounds, manifoldness or absence of all self-intersections**. Thin defects between samples can evade checks. Conservative orientation and inferred-fill limits can reject useful changes. Simplifier/filler primitives outside GoalMesh retain their existing behavior. Guards protect this goal-directed workflow, not every standalone mesh command.
- All-original retained history was exercised with deterministic synthetic volumes and existing transform/cut/merge/persistence regressions; real legacy files only validate the point-fallback path. No new real retained-TSDF capture was available.
- A debug sweep exceeded its 600 s tool wait and was stopped; completed final release sweeps are recorded instead. Full-size validation is expensive (~199 s here), so this is not yet a broad full-resolution benchmark.
