# Blue Laser fps regression — root cause & fix — 2026-12-08

## Symptom

Blue Laser scan mode ran at **2–10 fps** instead of the 50 fps target ("huge
framerate regression"). NIR mode was unaffected (~30 fps).

## Root cause

Laser mode negotiated **hardware MJPG** for both IR sensors
(`crates/scan-driver/src/drivers/orbbec_family.rs`). Measured stream behavior
(`captures/laser-fps-test.raptor-raw`, 150 frames, `laser_stream_diag` example):

| Stream | MJPG (broken) | GREY (fixed) |
| --- | --- | --- |
| IR1 rate | 50 fps (20.00 ms) | 50 fps (20.00 ms) |
| IR2 rate | **25 fps (40.01 ms)** | 50 fps (20.00 ms) |
| IR1↔IR2 \|Δt\| p50 | **5.59 ms** | **0.03 ms** |
| Frames pairable ≤5 ms tolerance | **0 / 151** | **147 / 147** |

The device delivers IR2 at half rate with a ~5.6 ms phase offset under MJPG, so
essentially **no stereo pair ever forms** within the 5 ms synchronizer tolerance.
Live measurement confirmed: 18 pairs / 5 s, `stereo discarded=1111`, fps 2–10.

The MJPG choice was based on a false premise in the code comment: "dual-IR
bandwidth stays ~2 MB/s instead of 230 MB/s GREY (which tears)". In reality IR1
RLE alone is ~1.6 MB/frame (~80 MB/s), and GREY dual-IR (230 MB/s) streams fine
on USB3 — proven by `captures/black_test.raptor-raw` (2026-12-07, interim
working-tree code, never committed): 50/50 fps, \|Δt\| 0.03 ms, 53/53 pairs.
The Dec 6 "V4L2 corrupted frame" laser aborts happened **under MJPG**, and were
separately fixed by corrupt-frame requeue handling.

## Fix

`orbbec_family.rs`: laser mode now negotiates `FOURCC_GREY` on both IR sensors
(one-line change + evidence comment). MJPG decode path remains for old
recordings; replay dispatch (`scan-cli/src/recording.rs`) handles both formats.

## Verification (2026-12-08, connected Raptor, firmware 1.5.7)

- `captures/laser-grey-test.raptor-raw` (150 frames): IR1/IR2 both 50 fps,
  \|Δt\| p50 = 0.03 ms, max gap 20.12 ms, **147/147 pairable**.
- `measure_live laser 25`: **fps 41.8–50.0** (was 2–10), 197–240 pairs / 5 s
  (was 18), pair 9.4 ms avg (was 14.1 — no MJPG decode), depth 2.3 ms (was 6.0),
  dropped=0, rejected=0, stereo discarded 32 over 25 s (was 1111).
- `measure_live nir 12`: 29.9–31.2 fps — no regression (NIR was already GREY).
- Workspace tests + clippy clean; `scan-driver` 20/20.

## Diagnosis pitfall worth remembering

`target/release/` still contains pre-rename binaries (`raptor-cli`, `raptor-app`,
Dec 6). The current binaries are `scan-cli` / `scan-app`. Running the stale
`raptor-cli` silently tests old code (this nearly misattributed the fix).

## Diagnostic tooling added

`scan-app --example laser_stream_diag -- <recording.raptor-raw>`: per-stream
frame counts, inter-frame interval percentiles, dims/fourcc, and IR1→IR2
nearest-neighbor \|Δt\| distribution vs the 5 ms pairing tolerance — stream
ground truth without calibration or GPU.
