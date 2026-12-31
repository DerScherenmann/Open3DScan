# Raptor Gen 1: host temperature experiment

Scope: USB 2bc5:06a8, firmware 1.5.9, seven blue lines, 1920 × 1200. `ODS_RAPTOR_THERMAL=SNAPSHOT` selects a single sample before arming in the live backend; `ODS_RAPTOR_THERMAL=CONTINUOUS` also updates while stereo pairs are flowing. Unset by default. Use device geometry, not a local CBR1 correction. No flash writes or changes to image samples.

## Observations and interpretation

Read 8192 bytes at each of 0x0B0000 (U) and 0x204000 (B). Both observed sDF headers have logical address 0x0B0000, length 2952. The aDF section at offset 48 describes three 964-byte records. The two little-endian float32 values at offsets 1000 and 1004 repeat at each stride. Observed U = (24.0, 24.2), B = (27.5, 28.1) °C. These labels describe roles in the calculation, not proof of immutable factory data. Structural checks are not a CRC check.

Read extended structured property **1056** (0x420), not 1003. Observed payload size 44 bytes with zero version prefix (two bytes); take L and R as little-endian float32 at offsets 2 and 6. The 1–80 °C guard is local policy, not a rated operating range.

The host model inferred from the local CrealityScan library (SHA-256 `02175ce3dbc4dec1c1fa1b266862c2bd61dc6ff5803df207806e967320df7832`) uses B for focal lengths and U for stereo translation. For each eye subtract 0.03 px/K times its current temperature minus its B reference from both focal lengths. Add sign(Tx) × 0.002 mm/K × (mean(L,R) − mean(U)) to Tx. Start from the unchanged device geometry each time. Do not adjust the magnitude of the baseline directly.

**Resume limitation:** re-arming reads a fresh sample. A change to effective geometry prevents continuing an existing timeline because the exact calibration is part of its binding. Start a separate scan in that case; do not bypass the binding check. Only SNAPSHOT freezes the geometry when pausing without re-arming.

## Continuous mode and replay

One request at a time, at most once per second on the existing USB control thread. The live backend consumes replies without waiting, before marker detection and triangulation. A change exceeding 0.2 K in either channel since the last applied sample triggers an update (0.00001 K allowance for f32 rounding). Poll interval and channel decision are local policy, not verified vendor timing. Invalid reads preserve the last valid geometry, with warning and recovery logs.

The initial CURRENT (1056) payload precedes ACTCAL01. Additional CalibBlob records with sequence 0xfffffffd carry 44 bytes of property 1056 followed by ACTCAL01. Their timestamp is the first affected IR1 timestamp, **not** the USB read time. The event may follow its images in the file. `scan-cli process` pre-indexes thermal files, and experimental LaserReplay checks the applicable calibration digest for each derived frame. Do not process these files with older single-calibration readers.
Preserve both reference blocks and the initial sample alongside the active calibration. Replay must not apply the correction twice. Compare identical raw observations with and without correction against independently measured geometry over a warm-up cycle before claiming improved accuracy.
