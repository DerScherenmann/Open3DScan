# Performance measurement — 2026-12-06

Release build, connected Raptor 2bc5:06a8, firmware 1.5.7, USB 5000 Mbps.
No existing scanner application was found. USB descriptors were read before capture.

## Live attempts

`cargo run --release -p raptor-app --example measure_live -- laser 60`

The headless example uses the desktop WorkerBackend and polls snapshots approximately
60 times per second. It arms normally; physical Start controls reconstruction. It
stops automatically, including on an error. It does not render a viewport or save
raw frames. Console output can be redirected to a file.

Laser capture failed at approximately 1.2 seconds with `/dev/video0: V4L2 reported
a corrupted frame`. Reported capture totals: 0 dropped packets and 6 rejected/ambiguous
frames. No processed pairs or fused points were reported. The five-second summary
contained one 48.36 ms tick (including failure handling) and 1132.75 ms arm-command
execution; these are startup/failure timings, not steady-state scan performance.

The subsequent `measure_live nir 60` attempt failed at approximately 3.95 seconds
with `Arm scanner failed: Camera startup timed out before first frame`. No valid
live throughput or command responsiveness under reconstruction load was measured.
Both attempts completed their normal backend shutdown paths.

Inspection found that V4L2 `stream_loop` returns a fatal error when `buf.flags & 0x40`
is set, before a later branch intended to skip driver-marked corrupt frames. This
explains the immediate laser abort policy, but does not establish why the driver
reported corruption. No capture policy change was made during this measurement.

## Saved-recording GPU measurement

`replay_pointcloud captures/ir-baseline-20261206/stereo.raptor-raw captures/calib-nir-20261206`

| Pair | Accepted points | Vulkan depth reconstruction |
| --- | ---: | ---: |
| 0 | 14 | 17.319 ms |
| 1 | 15 | 11.991 ms |
| 2 | 12 | 12.787 ms |

First-pair CPU reference: 37.035 ms; maximum paired coordinate difference
0.0000406141 mm. This is numerical agreement, not dimensional accuracy.
Only three recorded pairs were measured. These timings include the GPU call's
transfer/wait, but exclude capture, tracking, fusion, surface extraction and viewport
rendering. They do not establish end-to-end 60 fps.

Temporary detailed logs: `/tmp/raptor-live-performance.log`,
`/tmp/raptor-live-nir-performance.log`, `/tmp/raptor-replay-performance.log`.

## Follow-up: transient corrupt-frame handling fixed

The V4L2 stream now discards and requeues driver-marked corrupt/empty frames rather
than terminating capture. Oversized payloads and invalid mapping indices remain
fatal; a stream without usable frames still times out after three seconds.

Eight-second release-build retries after this change:

- NIR: startup succeeded; approximately 29.9–30.9 paired fps in armed preview.
  First five-second window: pair avg/max 17.32/21.89 ms, depth 12.42/15.54 ms;
  queue age 5.07/126.29 ms including startup. Application queue drops 0,
  decoder/classifier rejections 0, stereo discards 2. Subsequent window:
  pair 18.73/23.84 ms, queue age 4.97/23.77 ms. Stop command wait 15.29 ms,
  execution 15.82 ms. No physical Start was received: tracking/fusion unmeasured.
- Laser: startup no longer aborted, but paired fps remained 0. First window had
  505 decoder/classifier rejections, 0 application queue drops, no stereo pairs.
  The combined rejection counter does not distinguish decoding from classification;
  laser reconstruction remains blocked and its underlying rejection cause is not
  established by this retry.

Driver-marked corrupt frames skipped in V4L2 are not included in the application
queue-drop or decoder/classifier rejection counters. Both retries shut down normally.
Workspace check/test/clippy and the new frame-validation regression passed.
Logs: `/tmp/raptor-nir-retry.log`, `/tmp/raptor-laser-retry.log`.
