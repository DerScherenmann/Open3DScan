# TSDF metric-normalization contract

Every `TsdfVolume` has exactly one metric truncation distance, held in
`trunc_dist_mm`. Normalized voxel `sdf` values are always `signed_mm /
trunc_dist_mm`; sampling, robust residuals, marker-hole synthesis, quality,
snapshot metadata, and source resampling use that same field.

`TsdfVolume::new` begins with the legacy default of two voxels. The first
nonempty valid world-space integration may replace it with its requested
`voxel_size_mm * truncation_voxels` value. Once a volume contains data, a
world-space request with another value is rejected before the frame clock or
voxels change. Local integration and Vulkan sample integration have no
per-call scale and therefore use the already configured volume scale.

The requested truncation controls both normalization and world-fusion support
radius. It is not silently clamped or relabelled. Inputs must use a finite
truncation of at least 0.5 voxels; invalid point, normal, negative/non-finite
uncertainty, and weighting-policy inputs are rejected before mutation. A zero
uncertainty is accepted as an exact synthetic observation and bounded by the
existing sigma floor in the estimator.

Snapshots retain their stored scale and remain structurally backward-readable.
Snapshots produced before this contract can contain mixed per-call normalized
fields; their bytes are preserved and the reader does not invent a calibration
history for them. Such legacy data must be treated as metric-ambiguous rather
than silently corrected.
