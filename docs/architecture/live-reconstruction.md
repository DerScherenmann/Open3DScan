# Live capture and reconstruction

Implementation and offline verification, 2026-12-06. This describes the current code,
not a claim of metrology accuracy or sustained 60 fps.

## Ownership and data flow

`raptor-usb` owns UVC XU requests, V4L2 capture, HID reports and stereo pairing.
`raptor-cal` owns calibrated laser association, rectified stereo matching and RGB projection.
`raptor-gpu` runs Vulkan stripe extraction, NIR matching and signed-distance sampling.
`raptor-slam` owns marker/ICP poses, normal estimation, sparse voxel ownership and surface extraction.
`raptor-io` writes original transport payloads on a separate disk thread.
The desktop live backend runs on a Rust worker; the UI receives updated geometry and previews.
There is no C++ FFI or process IPC in this path.

Sparse indexing, laser plane association, ICP, normals and surface extraction currently run
on the CPU. Vulkan kernels use upload/readback buffers. This is not yet a persistent,
fully GPU-resident or zero-copy reconstruction pipeline.

## Communication and timing

- XU transactions are serialized within this process. Reply opcode and request ID must match.
- Startup checks negotiated formats and waits for a frame from every requested camera.
- Worker failures, rejected frames and reconstruction-queue overflow are observable.
- Button reports have their own queue, so camera/IMU backpressure cannot discard Start/Pause.
- All IMU samples in each HID batch are retained. The firmware sample clock is **not** assumed
  equivalent to the host camera clock. IMU supplies gravity/orientation telemetry; it does not
  manufacture translational motion or supply a timestamp-interpolated camera pose.
- Stereo queues retain up to eight frames per side. A pair requires equal dimensions and
  host V4L2 timestamps within 5 ms. Each image is used at most once. Unpaired frames are discarded.
  This is software pairing, not proof that the firmware exposures are simultaneous.
- Laser/marker strobe classification requires a brightness contrast between consecutive frames.
  Unknown classification is rejected; sequence parity is not substituted for evidence.
- Pausing stops accumulation. Resuming rejects camera frames captured before the resume time.
- Shutdown attempts every emitter-off command even if one fails. Failure is reported rather
  than claiming the hardware is off.

Property 192 is treated as white-LED brightness, never as laser power. The GUI laser-power
control is disabled until an actual power property is established. Properties 158 and 239 retain
the existing observed activation sequence; their individual optical roles remain incompletely
verified. No firmware/EEPROM writes are introduced.

## Geometry and tracking

Laser reconstruction projects every ray/plane candidate into the paired IR2 image. It accepts
only a unique close stripe match and rejects reuse of a right-camera observation. This supports
missing interior stripes without assigning them to a guessed contiguous set of planes.
The older single-camera triangulation helper remains a diagnostic/reference routine; live
scanning and `scan-frame` use stereo association.

NIR uses the active mode's rectified calibration, read **after** switching mode. The matcher
searches in pixel disparity, uses 5x5 ZNCC, requires score >= 0.8 and separation >= 0.08 from
competing matches outside two pixels, then checks reverse consistency within one pixel.
A subpixel parabola refines the accepted match. Ambiguous or low-texture patches are rejected.

Marker poses require stereo-measured markers. No constant-depth marker fallback is used.
The marker map requires initial steady observations (currently five frames); hold still briefly
when starting. A laser frame may use a preceding marker pose for at most 40 ms.

Retro-marker coarse segmentation runs on the CPU in the live pipeline: a 2x2 max-pool,
global-threshold, laser-stripe-suppressed, tiled connected-component pass feeds shared
full-resolution window validation, so segmentation and validation are one implementation.
A parity-tested Vulkan detector (`VulkanMarkerDetector` in `scan-compute`) performs the
coarse pass on the GPU and reuses the same validation; it is intentionally **not** the
default because the synchronous dispatch round-trip measured ~2.1 ms at 1920x1200 versus
~1.3 ms for the CPU pass. It becomes worthwhile only when dispatch is pipelined or the
frame is already GPU-resident.

Markerless registration uses the existing point-to-plane ICP, bounded sampling, normal-rank,
overlap, Euclidean residual and motion gates. Failure preserves the last accepted reference
and freezes fusion. Flat surfaces alone cannot constrain all translations and are rejected
without markers. Texture mode uses geometry registration, not a feature-based visual SLAM system.

Accepted geometry contributes estimated surface normals to a sparse TSDF. Vulkan computes
signed-distance samples; host code merges them with saturated weights and extracts a
zero-crossing surface for display every five accepted frame indices. Volume size is bounded.
Raw measurements are retained only when recording is enabled; fused geometry alone does not
preserve all observations.

Texture mode also captures 1280x800 YUYV RGB. Colors are projected from a frame no more than
20 ms away, using scaled RGB intrinsics; missing/stale color uses neutral gray. This is not
occlusion-aware texture blending, exposure synchronization, or a color-accuracy guarantee.

## Recording and replay

GUI: arm the scanner, then enable raw recording. Files are created exclusively, never overwritten.

CLI:

```sh
cargo run -p raptor-cli -- record captures/new-session.raptor-raw --frames 60 --mode laser
cargo run -p raptor-cli -- record captures/new-nir.raptor-raw --frames 60 --mode nir --color
cargo run -p raptor-cli -- process captures/new-session.raptor-raw captures/new-session.ply
```

Recording retains original IR1/IR2 bytes, original HID reports (including button reports),
optional RGB, active calibration blobs and mode/tracking configuration. Disk writes use a
bounded queue. Overflow or disk failure is latched and prevents a successful completion marker.

`process` is an offline CPU reference path using the same pairing, correspondence and registration
rules. It validates metadata, refuses incomplete recordings and creates a new PLY only when a
registered fused surface exists. It reconstructs the recorded interval rather than replaying the
operator's start/pause decisions. Old IR1-only files cannot reproduce stereo/IMU registration.
Surface extraction uses sorted voxel/cell keys for deterministic output ordering.

## Evidence and limits

- Unit regressions cover stale XU replies, stereo pairing, classification ambiguity, capture drops,
  recording failure/overflow/truncation, missing laser stripes, NIR disparity offset/ambiguity,
  translation registration, planar degeneracy, and sparse fusion.
- Vulkan kernels were executed on a real GPU with synthetic inputs. Stripe positions, NIR
  coordinates and TSDF samples matched their CPU references within test tolerances.
- A read-only diagnostic on three saved NIR baseline pairs produced 14, 15 and 12 accepted points.
  The first pair's CPU/GPU maximum coordinate difference was about 0.000041 mm, with GPU
  reconstruction about 12–16 ms for these samples. This is numerical agreement, not accuracy.
- A temporary 30-pair subset with the corresponding runtime calibration embedded replayed to
  24 accepted frames and 725 fused surface vertices; six frames were rejected.
- No new live scanner acquisition, illumination identification experiment, dimensional target
  measurement, full-session throughput benchmark or RGB registration validation was performed
  for this implementation. Conservative correspondence rejection may yield sparse scans.

## Live performance diagnostics

The desktop live backend emits `Performance …s; ms avg/max (n): …` in the existing
console about every five seconds of worker activity. No switch or external profiler
is required. Each summary contains window-local wall-time averages, maxima and sample
counts; absent stages did not run. Idle UI snapshots alone do not produce a summary.
Aggregation uses fixed memory, with no per-frame log or stored sample history.

- `queue_age`: host enqueue to backend packet processing, including time spent behind
  earlier packets waiting for processing. Capture/decode before enqueue and
  stereo pairing wait are excluded. Camera, RGB, IMU and button packets are combined;
  timestamps use `Instant`, not device clocks. Existing CLI consumers retain `try_recv`;
  the desktop uses `try_recv_timed` to retain the host enqueue timestamp.
- `pair`: complete processing of a paired stereo frame, including marker detection,
  previews, reconstruction and rejected-frame paths. `depth` is successful stereo
  extraction/triangulation or NIR reconstruction, including GPU upload/readback waits.
- `registration`: normals and pose registration, including rejected fits.
  `tsdf_gpu`: TSDF sample generation including transfer/wait; `fusion`: host voxel updates.
- `surface_copy`: actual volume snapshot copies (busy worker skips are not samples).
  `surface_mesh`: background extraction of accepted results plus synchronous final
  extraction on pause/stop. Discarded obsolete jobs are not counted.
  `surface_publish`: applying a mesh to the scene and computing its bounds.
- `tick`: complete backend tick while a capture session exists. `snapshot_copy`:
  copying backend state, changed geometry and previews for the UI, before channel send.
- `command_wait`: desktop command enqueue to start of handling; `command_run`:
  synchronous handling, including failures. Their sum is backend completion latency,
  not UI display latency. Physical button handling is included in `tick`, not these
  command statistics.

Capture `dropped` and `rejected` are session totals, including the final health read
on stop. Stereo `discarded` counts unmatched frames since the latest pairing reset
(e.g. resume). Arming a new scan resets the timing window and capture totals.

Stage durations overlap (`tick` includes `pair`, which includes depth and fusion);
do not sum every column. These are CPU wall times, not Vulkan timestamp-query kernel
times or capture-to-display latency. Use a release build, compare matching scan modes
and similar voxel counts, and watch queue age and maximum tick/command time alongside
FPS. Summaries are produced when the worker regains control, so a long stall can make
a window longer than five seconds. The console retains its existing bounded history.


### Capture scheduling

Each desktop backend tick processes at most one stereo pair or 64 other/unpaired
packets. Between packets it yields when four milliseconds have elapsed. Packets
are dequeued on demand, so yielding leaves unread data in the bounded capture queue
and preserves its order and original enqueue timestamps. Existing queue overflow
reporting remains unchanged. After yielding, the worker checks the command channel
without its idle two-millisecond wait, then continues capture. An empty capture queue
restores that idle wait.

This limits backlog-induced command delay, not the duration of a single frame,
GPU wait, snapshot publication or command. Those operations are not preempted;
pause/stop still publish the complete accepted surface. Queue age, maximum tick time
and command wait diagnostics show whether individual operations remain too slow.
