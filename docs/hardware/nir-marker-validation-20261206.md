# NIR marker validation — 2026-12-06

## Setup and evidence

CR-Scan Raptor, three marker towers, user-reported initial distance approximately 30 cm.
The user confirmed the dots are reflective scanner stickers. The photograph includes
more markers than either IR camera sees: tower ends are clipped and side faces have
different visibility between cameras. The objective is most visible markers and
stable identities, not recognition of hidden markers.

Local, gitignored evidence:

- `captures/ir-baseline-20261206/`: eight-second stationary capture, 235 frames per camera.
- `captures/ir-motion-20261206/`: 35-second up-and-back capture with user movement,
  1045 IR1 / 1044 IR2 frames; emitters stopped after capture.
- `captures/calib-nir-20261206/`: read-only calibration dump while NIR mode was selected.
- Each capture contains `stereo.raptor-raw`, detection CSVs and replay diagnostics.
- Baseline `marker-validation.png`: yellow disk candidates; green projections of saved
  stereo markers. A 2D candidate is not a validated 3D marker.

## Findings and changes

The old high-threshold bright-blob detector split a reflective disk into several
projected speckles. Baseline samples reported approximately 47–57 IR1 candidates
but only 2–4 IR2 candidates. The NIR detector uses a 5x5 morphological opening to
remove isolated speckles and retain continuous disks. It accepts elliptical views
and rejects clipped centers. The opening is intentionally conservative for small,
distant or strongly foreshortened disks; the measured working setup is not proof
of detection across the full advertised operating range.

Stereo validation checks epipolar agreement, compatible 3/6 mm diameters, and
unambiguous one-to-one pairing. Unsupported candidates, including the observed
unpaired bright background spot, do not become saved markers. These checks do not
prove universal rejection of every LED or screen reflection.

NIR streams are rectified. Applying the unrectified laser flash calibration or
simply scaling its intrinsics produced incorrect geometry. Read runtime properties
4026 and 4027 **after** switching work mode. Select the profile by resolution and
focal length, because 4027 has two different 1280x800 profiles. The measured NIR
parameters were:

- focal length: 1681.2699 px;
- baseline: 131.26158 mm; unit: 1;
- disparity offset: 658 px;
- left principal point: (963.0466, 404.0999).

The rectified model uses identity relative rotation, translation (-baseline,0,0),
and right principal point cx = left cx + disparity offset. Thus depth is
`fx * baseline / (u_left - u_right + disparity_offset)`. These are mode-specific
values read from hardware, not constants baked into the implementation.

The map already had an 8 mm exclusion radius. It nevertheless admitted ghosts
because weak or non-unique correspondence sets could authorize new markers.
The fix keeps that radius, requires unique correspondences and majority consensus,
revalidates global hypotheses against the full frame, and keeps known coordinates
fixed. Initial seeding requires five steady observations. Subsequent admission
requires five consecutive observations within 1 mm, at least 75% matched support,
and pose RMS at most 0.75 mm. Tracking can continue under less stringent residuals
without admitting new markers. Insufficient consensus leaves the map unchanged.

## Replay results

Both recordings were processed with the same detector, calibrated stereo model and
5 ms timestamp pairing limit. Four initial pairs are intentionally withheld while
confirming the reference constellation.

| Recording | Paired frames | Tracked pairs | Final map |
| --- | ---: | ---: | ---: |
| Stationary | 235 | 231 | 20 |
| Up and back | 1044 | 902 | 27 |

Before the map admission fix, the motion recording grew from 24 to **246** saved
markers. With the fix it ends at **27**, and the final stationary portion matches
24 known markers without continuing map growth. This does not independently prove
that all 27 are correct physical identities. Motion included intervals with few or
no visible candidates; these must be rejected rather than filled with invented
positions. Initial/final scanner positions were not externally measured.

Stationary fit residuals are approximately 0.03 mm; the returned motion pose has
approximately 1.2 mm residual. These quantify internal consistency, not metrological
accuracy. Do not present them as calibrated scanner accuracy.

## Reproduction

```sh
# New bounded NIR capture; run from repository root with hardware access.
cargo run --release -p raptor-app --example ir_markers -- captures/new-nir-test 8

# Replay this session's historical captures with their separate NIR calibration.
cargo run --release -p raptor-app --example replay_ir_markers -- \
  captures/ir-motion-20261206/stereo.raptor-raw \
  captures/ir-motion-20261206/replay.csv captures/calib-nir-20261206
```

The replay writes candidate CSV, frame metrics, and a saved marker map. New diagnostic
captures retain runtime calibration beside raw frames. Production capture/synchronization,
Vulkan processing, point-cloud matching and recording were being updated concurrently
in the separate communication/point-cloud task; this marker report does not certify
its full end-to-end live reconstruction or 60 fps performance.

Validation: workspace check/test/clippy completed successfully. Clippy reported
warnings in the concurrently changing compute/worker/triangulation files; no warnings
remain in the marker diagnostic examples. The default workspace suite skips the
hardware-dependent Vulkan test. Regression tests cover speckle splitting, missing
image data, ambiguous stereo pairs, physical size gates, runtime profile selection,
non-finite calibration, stable map positions, transient outliers and duplicate
observations. Nothing was committed or pushed.

## Public specifications consulted

- [Creality 6 mm reflective markers](https://store.creality.com/products/6mm-scanner-reflective-markers-for-raptor-otter).
- [Creality Raptor series software manual, mirrored PDF](https://www.richvalsky.cz/user/related_files/software_manual_for_creality_raptor_series___creality_wiki.pdf):
  reflective circular markers, 3 mm and 6 mm **inner** diameters. Outer black ring
  diameter is not the reflective disk diameter. The official wiki endpoint did not
  expose its full text to the search reader, so this specification used the mirror.
- [Public OrbbecSDK v2 InternalTypes.hpp](https://github.com/orbbec/OrbbecSDK_v2/blob/main/src/shared/InternalTypes.hpp):
  `OBDepthCalibrationParam` field order and the meaning of `dispOffset` and `focalPix`.
  The MIT-licensed public definitions were consulted; no proprietary implementation
  or vendor binaries were copied into the repository.
