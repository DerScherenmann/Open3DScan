# Retained TSDF reconstruction sources

See the [non-destructive multi-scan and mesh history proposal](non-destructive-mesh-history.md)
for the distinction between retained sources and a persistent, editable merge graph.

## Coordinate and ownership invariants

- A scan-time TSDF remains in its original fusion coordinates. Alignment bakes the visible cloud into scene coordinates and composes a separate rigid `volume_poses` transform; it never reintegrates or moves the original voxels.
- Extraction support is inverse-transformed into each source's original coordinates. Extracted vertices/normals are transformed back into the cloud's scene frame. Deviation queries use the inverse reference pose. A missing TSDF observation is unknown (`NaN`), not a perfect zero deviation.
- A merged cloud retains a flattened source list: original volume, source node provenance, pose, local support points, and displayed point owners. A displayed voxel-averaged point owns all original support that contributed to its merge cell. Deleting it deletes that support, at the displayed merge-cell granularity; earlier deletions are not resurrected by later merges. Empty support excludes an entire source.
- Nested aliases of the same original history at the same pose are combined by support union rather than counted as independent observations. Deleting original or intermediate scene nodes does not remove another merged node's source ownership.

## One merged extraction surface

A single source is extracted directly in its original grid, without numerical resampling. Multiple sources are sampled into **one temporary sparse extraction grid**, at the smallest retained source voxel size. The input is the original signed distance field and its observation metadata, not extracted point cloud positions or previously generated meshes. Source-local edit masks are respected during interpolation. Triangles/quads are extracted once from this common field; noncoincident overlapping source sheets are not concatenated.

Interpolation requires all corners with nonzero interpolation coefficients to be present and unmasked. Signed distances are converted to millimetres before confidence-weighted combination. This can conservatively shrink sparsely observed boundaries; it does not fabricate observations across gaps. The resulting mesh compacts unused vertices and all associated attributes.

The temporary grid is **derived data**, not equivalent to the original observations:

- Weight and observation-frame count are the maximum contributing source values, not the sum of independent frame clocks.
- Residual includes interpolated source residual plus inter-source signed-distance disagreement.
- View diversity comes from the strongest contributing source; source-local directional masks are not unioned across differently oriented scans. Only their diversity is interpreted on this temporary grid.
- Integration clocks and per-voxel `last_seen` are zero in the derived grid. They are not comparable across separate scans.
- Numerical interpolation and extraction may alter dimensions/detail. Retaining sources does not imply quality or geometric equivalence after resampling. Opposing/inconsistent observations still require correct alignment and inspection.

Imported clouds have no scan-time TSDF history. Their explicitly labelled point-derived reconstruction can coexist with retained sources, but the report does not claim complete retained scan-time history for a mixed result.

## Persistence and history

Project version 3 stores the original TSDF snapshots, all observation/quality fields and frame clocks, source poses/provenance, local support and displayed owners, cloud quality and quad topology. Versions 1 and 2 remain readable without inventing missing scan history. Reconstruction payloads are validated before replacing the current scene.

Undo/redo captures source ownership, support and poses with the visible buffers. New/Open clear old volume/provenance state. Node deletion removes only that node's references and is undoable.

## Deterministic regression coverage

`cargo test -p scan-backend` covers repeated rigid transforms followed by cutting and GoalMesh, nonzero transformed deviation queries, overlapping translated/rotated grids, a single interior manifold quad surface, byte-identical originals, nested merge aliases, fresh-store roundtrip followed by cutting, deletion, and undo/redo. TSDF and project persistence have separate byte-exact and legacy-format tests. These are offline tests, not scanner hardware or interactive GUI certification.
