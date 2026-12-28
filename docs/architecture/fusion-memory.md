# Studio 0.11: memory during offline fusion and continuation

A small visible cloud is not necessarily a small scan. Editing preserves the original volume, timeline and undo history. These changes do not discard originals, change the project format or raise the fusion budget.

## Replay after a cut

For a timeline with fewer surviving source owners than original vertices, `FusionPreview` indexes the retained support in source coordinates. Each pose-corrected observation is tested **before** integration. The search includes the owner tolerance, truncation band, dual cell, neighbours used for normals/pruning and extra space for filtering small components. This is intentionally a coarse rejection test: points near a cut may still contribute. The exact nearest-owner veto still runs after extraction. Output raster decimation is not a cut. Pose optimisation still uses the original observations; empty steps advance the frame clock. Imported surfaces, unedited journals and ordinary timeline seeking do not use this optimisation.

Preview and history evidence (weight, observation count, residual and view diversity) describes the retained surface after exact owner filtering, before display raster decimation. Observations in the safety margin are not a separate reporting population.

Compare the TSDF block bytes and sorted positions, normals, quality and colours against a full replay with the same final mask:

```sh
cargo test --release --locked -p scan-backend --lib fusion_cut_reduces -- --nocapture
```

This measures the additional field, not total process RSS. Savings depend on spatial separation; a scattered selection can touch most blocks. The original surface, support grid, point clouds, mesh extraction and history still require memory.

## Continuation and release

Fixed TSDF revisions share unchanged blocks. A write detaches a block from its other owners; a fully revisited surface may still need a full second volume. The existing safety checks remain in force. After heavy offline work, the worker can ask the Linux GNU allocator to return unused pages. This is best effort, not a guarantee of any specific RSS reduction. It cannot free live data or evict undo entries.
