# Weighted TSDF saturation preserves the measured mean

World-space fusion caps stored confidence at 128 and retains the existing legacy
prior-weight cap of 127. That storage policy must not cap the denominator used to
average the prior and the incoming observation.

The averaging denominator is `w_sum = min(previous_weight, 127) + observation_weight`.
Both signed distance and RGB use this same uncapped sum; only the persisted new
weight is `min(w_sum, 128)`. Thus the blend coefficients sum to one even when an
individual inverse-variance weight exceeds 128. The unit-weight path retains its
existing arithmetic and saturation policy.

## Deterministic regression

`cargo test -p scan-slam high_confidence_world_observation_preserves_distance_and_color_at_weight_cap`

A single point at z=0.2 mm, +Z unit normal, 1 mm voxels, truncation 2.5 voxels,
sigma=0.01 mm and reference sigma=0.2 mm must produce +0.3 mm at voxel centre
[0.5, 0.5, 0.5] and preserve RGB [20, 80, 120]. Before correction it produced
+0.93750006 mm: the numerator included the full observation weight while the
denominator had already been clipped to 128. Clipping the resulting SDF to the
truncation band did not correct that biased mean.

This regression uses explicitly synthetic uncertainty. It does not establish
physical scanner uncertainty or attribute any observed scan pattern to saturation.
Uniform observations with no uncertainty and robust factors at most one do not
trigger this denominator overflow; the existing frozen uniform comparison remains
a separate baseline. Existing snapshots are not modified or retrospectively fixed.
