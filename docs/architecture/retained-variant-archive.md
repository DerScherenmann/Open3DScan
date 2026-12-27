# Retained-TSDF variant archive

> Unreleased project-v5 draft. The backend now covers frozen extraction, complete
> typed settings/report codecs, transactional persistence and archive lifecycle,
> including explicit generation-bound report selection. Comparison UI, camera
> integration and local adaptive reconstruction remain separate future work.

## Provenance and ownership

Project format v5 adds optional detail records to the existing scalar iteration
history. Literal v1–v4 layouts remain readable: absent detail means unknown or
unarchived, never reconstructed settings from current defaults. The earlier
incomplete **unreleased** detail-v1/parameter-v1/report-v1 draft is not accepted as
complete detail; new records use detail version **2**.

GoalMesh with fully identified retained fields archives the exact `SCNSRC01` bytes
before extraction and decodes that frozen payload for extraction **and deviation**.
It includes volume quality, source-to-scene pose, cut/support, owners and flags.
The variant records the source cloud revision when available; missing revisions
remain unknown. Point fallback and sets containing any imported or undocumented
field remain unarchived, even when combined with original measurements.
`Arc<[u8]>` shares large frozen payloads across in-memory history/Undo clones;
those payloads never enter UI snapshots.

Large GoalMesh snapshots are streamed through lossless zlib (`SCNZLIB1`, u64
little-endian expanded length, then a single zlib stream containing `SCNSRC01`).
The input digest covers the exact stored bytes including that envelope. The
decoder bounds the expanded snapshot at 16 GiB. Uncompressed iteration sources
retain the 512 MiB limit; compressed sources are limited to 2^32−1 bytes. This
requires a reader with `SCNZLIB1` support. Recipe and report limits are unchanged.

The result mesh owns its record, so source removal does not lose a surviving
result's saved archive. Raw, Derived, frame-pose and calibration bindings remain
unknown unless existing capture records bind them; neither current device state
nor project-wide dependencies establish historical ownership. Capture trailers
and portable dependency ownership are unchanged.

`SceneStore::require_editable_result` protects the same historical result class
across in-place fill/smooth/decimation, baked transforms, AnalyzeDeviation and
both metrology mutation routes (ComputeDeviationMap and DatumAlign321). Guards
run before buffer, transform, report, shading or event changes. Ordinary editable
meshes retain their existing algorithms. Rename, visibility and appearance/UV
changes do not change the frozen geometry identity.

## Smoothing provenance (SCNSRC01)

After the eight-byte magic and u32 field count, each binding starts with its
u64 origin and one provenance byte. The same binding format is used inside
original-cloud records (without the magic). Existing tags remain byte-compatible:
`0` means nonoriginal with unknown history (including import reconstruction and
old filtered copies), `1` means original. Names and geometry never upgrade tag 0.

Tag `2` means one measured-field smoothing pass, version 1. Before the unchanged
pose, support/owners and volume data it inserts, in order (little-endian):

- u64 source cloud ID, u64 source revision at filtering, u64 parent field origin;
- 32-byte SHA-256 of the entire frozen input set before filtering (including any
  compression envelope), not a hash of the displayed points;
- six f32 values: `flat`, `round`, `edge`, `detail`, `anchor` (each 0–1) and
  `limit_mm` (0.001–1). Nonfinite and out-of-range values are rejected.

Each derived component gets a fresh origin; its historical IDs do not require
live nodes. The input digest identifies the parent snapshot but does not embed
it. Merges and cuts retain individual histories. Unknown tags fail closed;
older readers reject tag 2 rather than treating it as an original scan.

`goal-mesh-retained/1`, `goal-mesh-smoothed/1` and
`goal-mesh-retained-smoothed/1` identify all-original, all-smoothed and combined
known fields respectively. Only the first may set `used_retained_volume` (direct
scan-time reference). Save and open check these claims against the frozen fields.
The archive input digest covers the filtered fields **and** histories; the
parameter digest still covers mesh settings. Deviation is measured against the
archived input, not a reconstruction of its parents.

## Typed detail codec scope

`scan-io/src/variant_codec.rs` owns the primitive DTOs and their bounded codecs;
`scan-backend/src/ops/variant_codec.rs` explicitly converts API and geometry types.
`scan-io` does not depend on `scan-api`, which remains dependency-free. The reader
and writer use the **same typed field traversal**, not separate scalar offsets.
All integers and float bits are little-endian. Method values are Surface Nets=0,
Dual Contouring=1; topology is triangles=0, quads=1. Booleans and option presence
bytes accept only 0/1. Strings are UTF-8 with a u32 byte length capped at 4096;
vectors have a u32 element count capped at 128 (repair retries additionally at 5).
Each detail parameter/report payload is capped at 1 MiB and must be exhausted
exactly. Unsupported versions, truncated fields and trailing bytes are errors.

GoalMesh builds an unpublished result/report/detail candidate, then invokes the
same complete detail validator used by persistence before allocating an ID or
publishing buffers, history, summaries, selection, report or events. The candidate
result digest is fallible and propagated as a recoverable error, not a panic.
For example a 4097-byte frozen source name rejects the retained GoalMesh without
leaving a permanently unsaveable archive; renaming the still-editable source and
retrying works. Names are never truncated or rewritten. These archive codec
limits are not imposed on unarchived RenameNode/Save operations.

- **`RAPTVARPAR2`**: all eight requested goals, actual voxel/method/topology,
  complete requested/effective `MeshRecipe`, complete requested `RepairParams`,
  optional actually applied `RepairParams`, every actually attempted repair
  parameter set, actual safety budget in mm, and deviation-policy code 0.
  This includes artifact extra iterations, flat/cluster tolerances, artifact view
  diversity and snap range—not just recipe-overridden values. Retry settings are
  captured in the real safety loop, not reconstructed later. A full rollback has
  `applied_repair=None` and identity effective repair operations, not a fictional
  final applied attempt.
- **`RAPTVARRPT2`**: every `MeshQualityReport` field, including requested goals,
  optional complete requested/effective recipes, source name, every safety
  attempt, observed/unknown counts, topology/method/retained flag, region/count
  metrics and final deviation/decimation metrics. Every `MeshSafetyAttempt`
  field is retained: stage, attempt index, acceptance, reason, geometry counts,
  edge/aspect diagnostics, invalid/degenerate counts and actual stage parameter.
  Rejected nonfinite edge/aspect diagnostics carry an explicit invalid tag and
  their exact IEEE bits; they are not changed to invented zero measurements.
  Accepted metrics and final report/recipe floats must be finite and in their
  semantic ranges.
- Both payloads end with SHA-256 of their magic plus typed body. Input and
  parameter bytes are additionally checked against their declared detail
  digests. Cross-validation binds report goals/recipes/method/topology/voxel to
  settings and checks repair attempt counts, indices, parameters, acceptance,
  optional applied repair and effective operation values.

**Deviation policy 0 is explicitly approximate legacy sampling**: the existing
world sampler fills missing corners, and source deviation sampling does not
apply local crop support. Counts describe that existing sampler, not strict
physical observation. This slice does not change it or claim observed-only
trilinear evidence. Unknown samples remain NaN; unavailable physical provenance
is not manufactured.

## Geometry binding and transactional load

`scan-io/src/variant_result.rs` streams SHA-256 over canonical typed
`RAPTVARRES2` geometry: u64 lengths of positions/normals/triangles/quads,
normalized deviation presence and optional u64 length, then f32 position/normal
components, u32 face indices and f32 deviations. Empty quad options normalize to
zero length; empty deviation options normalize to absence. All NaN deviations
canonicalize to one unknown bit pattern, without becoming zero observations.
Position/normal floats must be finite; index bounds and attribute lengths are
checked; infinite deviations are rejected. This identity covers geometry and
deviation, **not appearance, UVs or scene display properties**.

Archived result coordinates are already frozen **scene coordinates**. Their node
transform must therefore be identity. The shared Save/Open binding check rejects
a modified archived transform before writing a destination or replacing the
scene; transforms are not silently baked, reset or added to the geometry digest.
Editable source transforms/crops and ordinary geometry defaults are unchanged.

The backend shares one archived-result binding check between Save and Open: it
compares this digest against `result_sha256` on actual current/loaded geometry,
checks report geometry counts and validates frozen source snapshots. Save does
this before creating staging or touching the destination; portable export uses
the same Save path, so an inconsistent current result cannot publish either
format or clobber an existing destination. Result ownership must name that actual
mesh node.

`RaptorProject::validate_node_ids` rejects duplicate IDs in the one namespace
shared by all node kinds, on both format read and write and in backend Save
preflight. Open therefore rejects duplicate shadow nodes before creating any
reconstruction/iteration maps or replacing the scene, rather than allowing a
later HashMap insert to overwrite validated data. Failed load leaves existing
buffers, scene, node/iteration counters, history and event output intact.
SHA-256 uses the existing library for functional content identity, not a claim
of signed authorship or adversarial authentication.

## Executed offline regressions

Run with the caller-supplied `TMPDIR` and synthetic `XDG_DATA_HOME`:

```bash
cargo test -p scan-io -p scan-backend
cargo test --workspace
cargo check --workspace
cargo clippy --workspace --all-targets
python tools/test_dense_raw_summary.py
python tools/test_dense_raw_spatial_plot.py
cargo test -p scan-backend --features experimental-t14
```

Coverage includes:

- Parent-supplied `archive_parameters_reject_missing_integer_tail`: observed
  failing on the original prefix-only validator; retained after codec refactor
  as missing required integer count with all floats and a recomputed valid
  checksum (not merely rejection of obsolete magic).
- Invalid interleaved floats/enums, booleans/options, bounded strings/counts,
  truncations, unsupported magic/version, trailing bytes, checksum corruption,
  explicit invalid rejected diagnostics and fabricated applied repair rejection.
- Complete DTO roundtrip and real GoalMesh API report → encoded DTO → decoded
  API report equality. Real safety settings/retry status are persisted.
- `t11_portable_export_bundles_project_raw_and_derived`: real retained GoalMesh,
  portable Save/Open, exact actual report and requested/effective settings,
  unchanged synthetic dependency bytes, genuine finite result-mesh mismatch
  rejection and unchanged pre-existing scene on failed Open.
- Literal independent v1/v2/v3/v4 layouts, including a v4 history row whose
  details remain absent after conversion and re-save.
- Canonical unknown deviation/empty options; existing original-snapshot and
  frozen-input independence regressions remain active.
- `archive_integrity_metrology_deviation_rejects_historical_mutation`: actual
  retained GoalMesh → rejected ComputeDeviationMap → successful Save/Open;
  ordinary editable mesh deviation still succeeds.
- `archive_integrity_metrology_datum_rejects_historical_transform`: rejected
  archived DatumAlign321 leaves snapshot/events unchanged; editable source works.
- `archive_integrity_failed_save_and_export_preserve_existing_destinations`:
  mutate actual GoalMesh geometry to simulate a missed guard; both persistence
  commands reject its digest mismatch and preserve existing destination bytes.
- `archive_integrity_duplicate_node_ids_never_shadow_loaded_data`: persist a
  real retained archive, append different geometry without iterations, then
  change only its serialized ID to shadow the archived result. Archived and
  unarchived cases cover every node kind and preserve existing state/counters,
  iteration ownership and buffers on rejected Open.
- `archive_integrity_unrepresentable_goal_is_rejected_before_publication`:
  real hardware-disabled RenameNode accepts 4097 bytes; retained GoalMesh rejects
  before all publication/counter changes. A normal-name retry produces a real
  retained archive that Save/Open accepts. Each reported blocking behavior was
  observed failing before its correction, then passing afterward.

The focused suites, full workspace test/check/Clippy and both Python regressions
completed successfully in this slice. Workspace pre-existing warnings remain;
this is offline verification, not hardware/USB, GUI, firmware or physical scanner
validation. No commit/push is part of this slice.

## Explicit remaining scope

At the codec checkpoint, report-selection/comparison UI and surviving-archive
frontend access without a cloud were future slices; the native UI section below
records their subsequent implementation. Strict observed-only deviation and locally
adaptive resolution remain pending. No mesh-to-mesh distance, Raw reconstruction,
IMU redesign or local/adaptive voxel zones are introduced by these archive/UI slices.

## Backend lifecycle and selected-detail contract

- GoalMesh validates the complete candidate and checked node/iteration capacity
  before publication. Successful creation pushes exactly one Undo entry covering
  geometry, complete result-owned archive, report ownership, summaries, selected
  detail, active node and changed shading. Failed creation leaves these and the
  high-water counters/history/events untouched. Undo clones retain shared frozen
  `Arc<[u8]>` payloads and shared volume handles, not deep-copied TSDF volumes.
  Redo restores the same geometry and frozen recipe/report bytes; branching clears
  Redo without recycling node or iteration IDs. Unarchived GoalMesh also uses
  checked capacity and creation Undo; its legacy scalar ownership stays unchanged.
- Source deletion preserves surviving result archives/reports. Result deletion
  removes exactly its records/summaries and clears a displayed report only when
  `mesh_report_node` names that result, irrespective of `active_node`. Undo/Redo
  restore/remove the ownership and small metadata with the actual result.
  Editable AnalyzeDeviation still computes deviation geometry, but updates an
  existing goal report only if that report belongs to its target; it never creates
  fictional goal settings or overwrites another archived result's selected report.
- New clears summaries, selected detail/report associations and history. Open
  builds summaries and checked API reports from all validated rich records before
  scene replacement, retaining all-record iteration/node high-water marks.
  Impossible next-node capacity and exhausted publication revisions reject before
  scene/counter/event changes. Legacy records without detail stay unarchived.
  An archived saved active result restores its actual stored report/detail;
  a source active on Open does not implicitly select a first/last mesh report.
- `SceneCmd::SelectArchivedVariant(ArchivedVariantSelection)` is the explicit
  view-only backend route. Its key contains `project_epoch`, `result_node` and
  `iteration_id`. A checked monotonic backend-local epoch advances on every
  successful New/Open, even when IDs, revisions and project path are reused.
  Stale generation or mismatched result/iteration rejects before mutation.
  Selection decodes only existing bounded settings/report DTOs, never frozen
  sources, and does not compute geometry, touch camera state or push Undo.
  Live/mock handlers share the implementation. Worker classifies it as lightweight
  navigation (including queueing while a project operation is busy); generation
  validation occurs when the queued intent actually executes. Existing sequence-
  tagged busy/publication semantics remain in place.
- `AppStateSnapshot` publishes all-variant summaries plus only the selected
  `ArchivedVariantDetail` beside its actual `MeshQualityReport`. Zero-dependency
  API DTOs expose every saved requested/effective recipe, all repair defaults,
  optional applied repair, actual retry settings, safety budget and explicit
  approximate deviation policy. Provenance includes result/source/iteration IDs,
  optional source revision, literal calibration/raw bindings, algorithm/version,
  input/parameter/result identities and `created_monotonic_us` (stored i64
  monotonic microseconds, **not a calendar timestamp**). Unknown stays unknown;
  current device strings/defaults are never historical evidence. API report and
  attempt counts use checked u64-to-usize conversion. No second archive codec or
  TSDF bytes enter snapshots.
  Rich records retain literal optional provenance across Open/reselection. A
  backend-only loaded-project origin resolves relative raw bindings for SaveAs
  and export without rewriting historical metadata in memory or rebasing the
  same binding onto a subsequent SaveAs destination. Legacy path handling stays
  compatible; saved/exported references still use the established path traversal.

The focused `lifecycle_` regressions exercise actual synthetic retained GoalMesh,
creation/branch Undo/Redo, owner-aware deletion, source transform/crop → B while A
and original volume bytes remain unchanged, source deletion → Save/Open surviving
results, unsorted loaded history, exhaustion, all existing mesh mutation guards
and editable counterparts, exact selected typed metadata and transform rejection.
The hardware-disabled WorkerBackend factory exercises Open A → snapshot → New →
Open B at the same path with reused IDs/revisions but different frozen inputs and
geometry, stale queued selection, lightweight selection and publication.

Worker history-publication regressions additionally use the real retained-source
fixture, persist/open its source, then execute GoalMesh through
`WorkerBackend::spawn(LiveScannerBackend::offline)`. The snapshot barrier drains
any pending response before requesting and consuming the next publication; these
are consumer-buffer checks, not just direct SceneStore history assertions:

- `history_publication_creation_undo_consumed_redo_restores_mesh`: consume created
  mesh → Undo → consume removal → Redo → consume exact restored mesh, scene,
  report ownership/report, summaries and selected detail.
- `history_publication_result_delete_consumed_undo_restores_mesh`: delete result
  → consume removal → Undo → consume the same restored geometry and metadata.
- `history_publication_source_delete_consumed_undo_restores_cloud_and_retained_state`:
  delete source → consume removal → Undo → consume the exact original cloud Arc;
  surviving result metadata stays unchanged, and Save before/after produces
  byte-identical project data including retained TSDF and result-owned archive.
- `history_publication_open_kind_replacement_removes_stale_sibling_buffers`:
  Open with reused IDs replacing cloud → CAD mesh and mesh → cloud removes both
  old sibling buffers; deleting/Undo-restoring the CAD node republishes its mesh.

The three history routes were observed failing at runtime because restored mesh
or cloud buffers were absent at the consumer; the kind-replacement regression
separately exposed stale consumer buffers. Sender revision caches now prune only
actually absent geometry. Each snapshot carries small full cloud/mesh presence
sets, and the consumer uses those same sets to remove stale buffers regardless
of scene-node kind (CAD references and fitted primitives also own mesh buffers).
Restoration republishes the unchanged revision and exact Arc; positions, normals,
triangle/quad faces and deviation bits are preserved. The next unchanged snapshot
has no cloud or mesh payload. New/Open cache invalidation, generation-bound
selection and sequence-tagged pending/busy behavior remain covered and unchanged.
All worker tests, offline workspace check/Clippy, experimental-t14 and both Python
dense regressions passed after this correction. The parent's first full workspace
test run nevertheless failed in the **unchanged** `scan-geom` test
`coplanar_tri_pairs_merge_into_quads`: 11 quads instead of the required minimum 12.
A bounded 100-run probe reproduced two failures; a complete workspace recheck
passed, but does not erase this separate baseline geometry/reproducibility defect.
That final-release blocker describes the historical worker checkpoint, not a
successful-rerun disposition. The subsequent separate
[coplanar-pairing correction](quad-pairing-determinism.md) records new runtime REDs,
a total edge tie order, a separately reproduced/local winding repair, 100 passing
fresh-process original-test repetitions, repeated same-input support/identity
checks and full offline verification. Original baseline logs/results remain
unchanged; parent review of that independent geometry slice is still required.
The ignored real-project/hardware probes were not enabled; UI, strict sampling,
local adaptation and hardware validation remain outside this correction.

The retained portable regression now relocates and opens the actual ARCHIVE via
`ProjectCmd::OpenProject`, checking exact reports, bindings, selected metadata and
known dependency bytes/resolved relocated paths after source-node deletion, not
just an extracted entry. Explicit synthetic optional provenance is also checked
through Open/reselection and repeated SaveAs; it is not inferred capture evidence.

The nested-source regression now explicitly undoes GoalMesh first (preserving the
preceding crop), then undoes the crop. Its old single-Undo assumption was exposed
by the new required creation Undo; no source-support assertion was removed.

## Native archived-result A/B view (offline UI slice)

This slice starts from the independently reviewed clean lifecycle/quad baseline
`a6c935ea9ffa83ad316438b74652bff7d8a36b47`. The quad utility correction is not a
physical explanation for scan diamonds and did not change GoalMesh's reconstruction
version. No geometry, archive encoding, sampler or acquisition algorithm changes
are part of this UI slice.

- The Messen inspector has a saved-variants card with initially empty
  local A/B pickers. Candidates require a current-project summary and an existing
  result mesh; there is no first-mesh or inferred-source choice. Picker changes
  alone send no command. Self-comparison is marked and activation disabled.
  Explicit A/B buttons use the single main viewport, never tree isolation,
  `fit_node`, stage changes, split-align, reset or zoom.
- `SceneCmd::ShowArchivedVariant(ArchivedVariantShow)` is a small atomic view
  extension. It reuses the established result/iteration/epoch validators and
  bounded report/detail conversions for the selected result and optional peer
  **before** mutation. It selects the actual archived report, shows its result and
  hides only its supplied peer, preserving unrelated visibility. Both Live/Mock
  share the implementation; Worker treats it as a light command, not fusion.
  An invalid peer, self-comparison or stale selected/peer epoch changes neither
  selection/report nor visibility. No unversioned visibility commands follow a
  rejected selection. A real offline Worker test queues an old show while Open is
  locally busy, replacing the project at the same path with reused IDs/iterations
  but different synthetic frozen input, and checks the new state is untouched.
- Every actual app snapshot synchronizes local slots/pending, even when MeshPanel
  is hidden. Successful New/Open generations clear both slots and pending without
  requiring an empty intermediate frame; missing results clear their slots and
  Undo does not silently reselect them. Source-only deletion retains surviving
  result access. Mesh stage accepts a remaining mesh without a cloud; GoalMesh
  still requires the explicitly active source cloud. Ordinary repair/decimation
  needs an explicitly selected editable mesh. Reanalysis has a separate initially
  empty explicit cloud-reference picker, cleared on epoch/source removal, rather
  than targeting the first mesh or guessing its source.
- Show is single-flight. A caller-generated, non-reused request identity is echoed
  only after successful atomic application in transient `archived_variant_show`.
  Confirmation also requires the matching epoch, selected result/iteration, actual
  report owner and selected detail. Thus an old A publication cannot acknowledge
  a later A. Old reports keep their own explicit result/iteration label while a
  different request is pending. Enqueue errors, backend error/disconnect events,
  deletion, epoch changes and a 15-second no-confirmation timeout release pending;
  timeout is not a cancellation or a claim that the worker applied the view.
  Worker emits one disconnect error even when only a lightweight view was pending.
- Activation is conservatively disabled during Scanning, attached scanner camera
  views or busy processing. Already loaded reports remain readable; manual camera
  navigation remains available. Backend selection changes active_node and **does
  not control scanner-follow**. Camera neutrality is tested for the supported
  non-scanning/non-attached UI path, not promised universally by the backend API.
- The read-only historical card displays the selected small typed detail/settings
  and complete actual report as native monospaced named-field readouts, including
  all requested/effective recipes, repair defaults/retries/applied-or-absent state,
  budget, identities, provenance, safety attempts, counts, regions and deviation
  fields. Non-finite candidate diagnostics are explicitly invalid. Zero observed
  samples mean unavailable, not a green zero metric. Literal Raw/calibration strings
  are not newly verified physical bindings; missing Derived/framepose/calibration
  evidence stays unknown, and monotonic microseconds are not calendar time.
  Approximate legacy missing-corner filling and crop-ignored deviation policy is
  explicit. Different input SHA warns against controlled-input comparison; equal
  SHA does not establish common evaluated coverage or physical accuracy. No shared
  coverage calculation, mesh-to-mesh metric or RMS winner is invented.
  Archived in-place actions are disabled with honest explicit-source/new-variant
  guidance, not a nonexistent copy action. Historical selection does not replace
  the mutable draft radar/resolution/recipe preview or execute reconstruction,
  repair, analysis or history mutations.

Verification uses actual `Context::run_ui`/`PanelCtx` command-sink frames, actual
application frames through the installed eframe kittest constructors, and real
rendererless `ViewportWidget` frames. Synthetic A→B→A frames verify matching report
ownership/details and bitwise preservation of nontrivial target, orientation,
distance, field-of-view, near and far; a real viewport wheel event verifies manual
camera use during busy state. Native frames additionally cover picker locality,
pending/rapid/late replies, hidden-panel generation changes/deletion/Undo, gates,
enqueue/disconnect, report text honesty and editable versus archived actions.
Real offline Worker tests verify exact stored reports/details, unchanged geometry
Arcs/source and unrelated visibility, rejection atomicity and reused-ID epochs.
Existing actual relocated portable import/report/detail and history-publication
regressions remain enabled.

Workspace test/check/Clippy (offline), scan-backend experimental-t14, the focused
native/frontend and Worker suites, both dense Python regression modules and
`git diff --check` have been executed for this slice. Pre-existing workspace
warnings and ignored external-recording/hardware probes are not claimed as new
validation. All fixtures here are synthetic: no real Original view, desktop GUI
session, scanner/USB/emitter/firmware, calibration binding, strict sampler, locally
adaptive fusion, physical-cause proof or final-release certification was performed.
Parent rerun/review and any separately authorized local checkpoint remain pending.
