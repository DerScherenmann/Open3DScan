# Deterministic coplanar triangle pairing

## Scope and cause

This is a separate geometry-utility correction after the backend worker/lifecycle
checkpoint `9b25012b8b55570d5c006902e487d153aff87f9b`. It is not a worker fix,
new matching optimizer, smoothing operation or calibration correction.

`scan-geom::goal_repair::tris_to_quads_coplanar` collects shared edges in a fresh
randomized `HashMap`. Previously it sorted candidates only by dihedral angle.
Equal-flatness candidates therefore retained random map iteration order; the
unchanged greedy used-triangle check could choose different pairs and counts.
The old grid test sometimes produced 11 quads against its existing minimum 12.
Those historical failures remain valid evidence, even though a full rerun passed.

Candidates now have an explicit total order: ascending dihedral angle using
`f32::total_cmp`, then ascending canonical undirected edge `(min_vertex_id,
max_vertex_id)`. The angle gate and lowest-curvature-first greedy policy are
unchanged. This promises repeatability for the **same ordered input**, not
invariance to vertex/triangle renumbering or maximum-cardinality matching. All
existing count thresholds and support assertions remain in place.

## Independently reproduced local winding defect

A separate test after the tie-order repair reproduced reversed output winding:
input `[0,1,2], [0,2,3]` became `[0,2,1], [0,3,2]` under the actual production
quad split. The old unconditional `[b,x,a,y]` output assumed that the sorted
shared edge `(a,b)` was directed `a -> b` in the first triangle. That is not true
for arbitrary vertex IDs, including the ordinary square fixture.

The local supplementary repair checks that directed edge in the first triangle
and emits `[b,x,a,y]` or `[a,x,b,y]` accordingly. The shared input edge remains
the quad's 0-2 diagonal. For consistently wound neighbours, splitting the quad
into `(q0,q1,q2)` and `(q0,q2,q3)` recovers exactly the original two **oriented**
triangles. This is the split used by `recompute_normals_mixed`, geometry safety
and renderer upload. No vertex moves or diagonal replacement are introduced;
area and surface support are preserved, including accepted noncoplanar pairs.
The routine expects valid indices, nondegenerate, consistently wound input; this
change is not a general repair for malformed or inconsistently wound meshes.

## Call trace, versioning and historical preservation

Repository-wide reference inspection finds this utility's definition, its public
re-export in `scan-geom/src/lib.rs`, and unit-test calls only. In this checkout
neither `goal_repair` nor backend GoalMesh calls it. Backend GoalMesh extracts
tri/quad topology via TSDF source extraction and calls `mesh_safety::run`, whose
repair stage invokes `scan_geom::goal_repair`, not this pairer. Thus this fix does
**not** change the current production retained reconstruction path and does not
justify changing `goal-mesh-retained/1`, `goal-mesh/1`, archive detail versions or
project schemas. Future integration of this corrected utility into that path
would require an explicit algorithm identity change at that time.

Only this exported utility's pairing/winding semantics change; its next source
checkpoint identifies the corrected implementation. Previously frozen results,
measurement binaries, old commits and metadata are not rewritten or relabelled.
Legacy detail1 and project1-4 handling, archive codecs, frozen-source guards and
backend/consumer lifecycle logic are unchanged and exercised by the full suites.
No claim is made that this unused utility explains real screenshot diamond
patterns, improves physical accuracy, or implements native A/B/local adaptation.

## Executed offline evidence

Full logs and the executable verification recipe are retained in the session
scratch directory `$TMPDIR/quad-fix-evidence/`; no private scan data is required.
The original parent baseline-failure logs remain untouched in private control.

| Probe | Actual result | Evidence filename(s) |
| --- | --- | --- |
| New same-input topology test before production edits | Exit101 at trial1: 14 versus 13 quads and different faces | `01-identity-red.log` |
| Total tie order only, identity and original grid tests | Exit0 | `02-tie-green.log` |
| Separate oriented-support test before winding repair | Exit101: both original square triangles reversed | `03-winding-red.log` |
| Local winding repair, coplanar tests | Exit0 | `04-winding-green.log` |
| Initial supplementary curvature fixture attempt | Exit101: fixture's purported flat neighbour had reversed winding (180 degrees), correctly not eligible | `05-geom-green.log` (historical filename; this log is a **failure**) |
| Corrected fixture orientation, no further production change | Exit0, 23 passed, 1 pre-existing ignored sweep | `06-geom-green.log` |
| Final focused scan-geom suite | Exit0, 23 passed, 1 pre-existing ignored sweep | `07-geom-final.log` |
| Original unchanged-threshold grid test, fresh processes | 100 runs, all Exit0 | `08-original-repeat-1.log` through `08-original-repeat-100.log` |
| New identity/support regression, fresh processes | 10 runs, all Exit0; each run makes 256 calls per positive/negative-coordinate grid | `09-identity-repeat-1.log` through `09-identity-repeat-10.log` |
| `cargo test --offline --workspace` | Exit0 | `10-workspace-test.log` |
| `cargo check --offline --workspace` | Exit0 | `11-workspace-check.log` |
| `cargo clippy --offline --workspace --all-targets` | Exit0, existing workspace warnings remain | `12-workspace-clippy.log` |
| Backend tests with `--features experimental-t14` | Exit0, 110 passed, 4 pre-existing ignored probes | `13-backend-t14.log` |
| Both Python dense regression modules | Exit0, 3 tests passed | `14-python-dense.log` |
| `git diff --check` | Exit0 | `15-diff-check.log` |

`verify.sh` records the actual host environment, commands and bounded loops;
`statuses.tsv` records each final verification invocation's individual exit code.
Ignored hardware/Vulkan/real-project/replay/sweep probes were not enabled. Existing
formatting debt was not used as a gate and unrelated code was not reformatted.

The identity regression compares ordered triangle/quad arrays and counts over
fresh production calls, without a seeded map. Every output is checked for valid
indices, distinct quad vertices, positive triangle area, unchanged positions and
exact equality of the oriented input triangle multiset after the production quad
split. Additional tests cover both winding directions and non-tied angled
competition: curvature must outrank edge IDs, and the original angle gate must
still reject/accept the bent pair. These bounded successful repetitions address
the reproduced nondeterminism, not a proof about all possible geometry inputs.

Independent parent review/reruns and any subsequent separate commit are still
required; no commit is made by this source-writing pass.
