# Capture integrity / deterministic record replay contract

`scan_io::capture_integrity::inspect_capture(raw, derived)` is read-only and has no
scanner, calibration, GPU or SLAM crate dependency. It returns an inspectable
`CaptureIntegrityReport`; `to_text()` is for UI/CLI, `to_json()` is JSON schema 1,
and `write_json(path)` creates and syncs a **new** sidecar (never overwrites raw or
an existing report). Opening raw fails with `io::Error`; damaged content is
returned as report errors so UI can display the actual failure.

## Success, completeness and scope

- `complete`: a clean RecordingEnd was parsed. It does **not** establish completeness
  of the sensor streams or validity of their content.
- `raw_checksums_verified`: all persisted v2 record CRCs, including headers and
  payloads, were verified to EOF by RawReader. Legacy v1 remains readable, but
  explicitly reports checksum/bitflip verification **NOT AVAILABLE** and is not green.
- `raw_record_replay_passed`: two independent streaming RawReaders read the actual
  persisted records; every record header field and payload byte compares equal.
  This is deterministic **record/parser replay**, not scanner reconstruction.
- `derived.replay_passed`: every real persisted derived record passes its CRC and
  is encoded with DerivedWriter, decoded with DerivedReader, and re-encoded for
  bitwise serialization equality (including NaN payload bits). No replacement/dummy
  frame is substituted. The derived raw
  reference is independently compared against actual raw basename, size and CRC.
- Scanner depth/tracking/reconstruction replay is **NOT RUN** by this IO inspector;
  backend verification must be separate. These checks do not certify measurement
  accuracy, factory blob interpretation or host/device clock calibration.
- `passed()` requires no errors **and no warnings**, clean end, parser replay and
  all expected streams. Missing derived data, unknown sigma and legacy CRC absence
  therefore cannot produce an unconditional green report.

## Expected streams and evidence

Default requirements are Raptor **IR1, IR2, RGB and HID/IMU**, each displayed even
when missing. Optional ScannerMeta lines `expected_streams=IR1,IR2,RGB,HID` declare
an explicit alternative acquisition set. Tokens are literal; empty/unknown tokens
are errors and do not silently relax the default set. Every stream still appears
with its `expected` and `available` values. HID packet presence without any decoded
IMU samples fails the expected IMU requirement.

Per camera/HID: records, first/last timestamp, duration, observed frequency,
nonmonotonic values, gaps above 100 ms, maximum gap, sequence loss/reordering,
invalid transport layouts and unsupported FOURCC counts. Frequencies require at
least two strictly monotonic observations; otherwise they are unavailable, never
invented. Kind 13 adds separate host receipt and V4L2 transport/kernel timings.
Device **exposure** time remains explicitly unavailable; kernel timestamps are not
silently relabeled as scanner-device timestamps.

IMU batches follow the documented driver layout: 8-byte report prefix, report ID
1, stride >=24, nonzero u8 count; timestamp is the u64 at sample offset 16.
The declared stride/count must fit the actual report length; there is no arbitrary
eight-sample cap (ten 24-byte samples fit a 248-byte report). Declared
samples must all fit, otherwise the report is invalid (no partial success).
Two-sample reports count as two samples, not one packet. Device timing is separate
from host HID packet arrival timing; device gaps above 15 ms are reported. This
is not an exposure/IMU synchronization calibration.

GREY, Y16, RGB3/BGR3 and packed YUYV/UYVY validate dimensions and byte lengths;
YUYV/UYVY require even width. JPEG checks framing markers only, explicitly
not a full JPEG decode. Raptor's MJPG descriptor may carry byte-swapped Orbbec RLE
on IR1: non-JPEG MJPG payloads are **unsupported/unvalidated** here, not declared
malformed JPEG; actual RLE decoding is a separate driver replay responsibility.
Unknown formats warn rather than rewrite the payload.
Malformed original frames remain immutable evidence even when a rejection exists.

## Calibration and context coverage

Opaque factory CalibBlob IDs 4026, 4027 and laser `0x200000` (legacy 0) are
counted as **presence only**. NIR requires 4026+4027; laser mode requires its
factory blob. Presence is never advertised as complete/valid active calibration.

The actual effective calibration after overrides is a separate CalibBlob with
sequence **0xfffffffe**, payload magic **ACTCAL01**, as emitted by backend
`capture_session::active_calibration_payload`. Numeric fields are little-endian:

1. Three cameras: u32 width/height + f64 fx/fy/cx/cy.
2. Three eight-f64 Brown distortion models.
3. Stereo and RGB transforms: nine row-major rotation f64 + three translation f64.
4. u32 laser count + each u8 plane index and five f64 coefficients.
5. Six IMU bias f64 + IMU transform (12 f64).
6. u8 swap-cameras + u8 flip-x, no trailing bytes.

Inspector checks finite values, positive dimensions/focals, orthonormal proper
rotations, unique nondegenerate laser planes, booleans and exact payload coverage.
The snapshot proves persisted effective values, not factory/custom provenance;
ACTCAL01 source is explicitly labeled unspecified unless separately supplied.
A snapshot may precede CaptureConfig; laser-plane support is checked when mode
becomes known. Sensor records before valid config/active calibration are counted
and fail. Mode changes invalidate coverage until a new snapshot appears.

For synthetic and external producers, the same reserved ID may carry UTF-8
`OPEN3DSCAN_ACTIVE_CALIBRATION_V1` followed by unique `key=value` lines: source;
`{ir1,ir2,rgb}_intrinsics` (width height fx fy cx cy); corresponding `_distortion`
(eight floats); `ir1_to_ir2`, `ir1_to_rgb`, `imu_to_ir1` (12 floats each);
`imu_accel_bias`, `imu_gyro_bias` (three floats each); `frame_mapping` (two booleans
0/1); and `laser_plane_<index>` (a b c d cy2). Text is bounded to 64 KiB.

Config, settings changes, lifecycle, explicit frame gaps, rejection reasons and
fatal queue/error events are decoded and counted. Observed losses and explicit
reported losses remain separate; they are not double-added. First 64 context
changes are retained alongside total counters. Factory blob validity itself
requires a higher-layer calibration parser and is not claimed here.

## Derived availability and memory

Derived report separates frame/point/normal counts, measured positive finite
sigma, unknown sigma, tracked/lost poses and invalid values. Empty, zero,
negative or nonfinite sigma means **unknown**, never exact zero uncertainty.
Missing/empty derived attributes and tracking loss are explicit warnings. A
zero-confidence tracking record has no available pose; its deliberate NaNs are
preserved and counted, not corruption and not a reason to stop replaying later
records. Nonfinite poses with positive tracking confidence remain invalid.
Config uses the shared `CaptureConfig::decode` contract for both legacy three-byte
and `RC-CAPTURE-1` extended payloads, including explicit expected-stream masks.
Only an actual ScanMode value change invalidates active calibration; a repeated
initial settings snapshot does not. Context details are capped at 4096 bytes per
configuration event; the immutable raw record retains all original context.

Inspection retains at most two bounded raw payloads (RawReader's 32 MiB limit),
one bounded derived frame and its single-record roundtrip buffers (DerivedReader's
64 MiB limit), fixed timing/stream counters, a 64 KiB raw fingerprint buffer,
and capped 64-entry error/warning/context detail arrays. No frame history or
whole-recording buffer grows with file size. Reports are suitable for multi-GB
files; the offline regression fixtures are deliberately small and synthetic,
not hardware captures or empirical multi-GB memory benchmarks.

## Offline regression command

`cargo test -p scan-io --test capture_integrity`

Coverage includes missing RGB/IMU, batched HID clocks, malformed HID lengths,
legacy checksum absence, corruption/truncation/bitflips, nonmonotonic timestamps,
sequence gaps, rejected frames/fatal events, incomplete calibration and late
coverage, ACTCAL01 payload validation, zero/empty sigma, actual derived replay,
raw reference mismatch, sidecar non-overwrite and bounded detail storage. A fully
synthetic complete fixture passes record/derived replay without claiming scanner
reconstruction. No T14 behavior or tests are changed by this module.
