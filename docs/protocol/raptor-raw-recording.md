# Raw recording metadata and completion

The 8-byte magic remains `RAPTRAW1`. The 16-byte file header contains the magic,
`u32 version`, and `u32 feature_flags`. New writers emit **version 2, flags 1**.
The 28-byte record header remains unchanged; version 2 appends a 4-byte LE
CRC-32/ISO-HDLC trailer after **every** payload, including the empty end marker.
CRC covers the complete 28-byte record header followed by its exact payload
(reflected polynomial `0xedb88320`, initial/final XOR `0xffffffff`; check vector
`123456789` -> `0xcbf43926`). This is accidental-corruption detection, not authentication.

`RawReader` accepts historical **version 1, flags 0** without CRC trailers and
new **version 2, flags 1** with mandatory trailers. Other version/flag combinations
are rejected, never silently downgraded. The version bump ensures historical
readers reject new files rather than mistaking a CRC for another record.
`RawReader::checksummed()` (alias `integrity_protected()`) distinguishes the two;
a successful legacy replay is **not** evidence of bit-flip integrity. The reader
rejects CRC mismatches, truncated trailers/headers/payloads, and payloads above
32 MiB. All fields are little-endian. Existing files are never rewritten.

| Kind | Payload | Header interpretation |
| --- | --- | --- |
| 1 / 2 | Original IR1 / IR2 transport bytes | Dimensions, FOURCC, V4L2 sequence, original V4L2 kernel timestamp (clock/source flags in kind 13; NOT a known device exposure timestamp) |
| 3 | Original RGB YUYV bytes | Same camera metadata |
| 4 | Original HID report, including buttons | FOURCC `HID1`; host receipt timestamp; device sample timestamps remain inside payload |
| 5 | Original calibration blob | Sequence `0x200000` (legacy `0`) = laser flash; `4026` = active depth parameters; `4027` = active runtime table |
| 6 | Three bytes: schema version `1`, mode, require-markers | Mode `0` laser, `1` full NIR, `2` binned NIR; require-markers `0`/`1` |
| 7 | Empty | Clean recording completion, emitted only after all preceding records were written without queue/disk errors |
| 8 | Scanner identity metadata | Existing ScannerMeta payload |
| 13 | Camera timing: V4L2 schema 1 (28 bytes) or schema 3 with UVCH (32 bytes), direct USB schema 2 (32 bytes) | Same sequence as the image; header timestamp is host CLOCK_MONOTONIC receipt time |

Metadata precedes image data. NIR recordings must include active 4026 and 4027 blobs obtained
after the mode switch, not laser calibration alone. New replay requires kind 6 and a clean kind 7;
records after kind 7 are an error. Historical readers that only understand kinds 1–5 will reject
new metadata records. Original historical recordings are not modified or silently upgraded.

A host HID receipt timestamp permits inspection of clock relationships. It is not a calibrated
conversion of the firmware IMU clock into exposure time. Original reports preserve evidence for
later clock calibration and deterministic parser tests.

## Context & Synchronization Records (Kinds 9–12)

Older readers (pre-Kind-9) reject unknown kinds with `InvalidData` — documented
behavior; v1 recordings without these kinds remain fully valid.

- **Kind 9 `SettingsChanged`** — an acquisition setting changed mid-recording.
  Payload (7 bytes, LE): `u16 field_id` (1=ExposureUs, 2=Gain, 3=AutoExposure,
  4=LaserEnabled, 5=LaserPower, 6=LedLevel, 7=WhiteLedLevel, 8=ScanMode,
  9=TrackingMode, 10=FusionRamMb, 11=PruneNoiseVoxels, other=device-specific),
  `u8 value_tag` (0=u32, 1=f32-bits, 2=bool), `u32 value_bits`.
  The record header timestamp carries the change time.

- **Kind 10 `SessionEvent`** — pause/resume/stop lifecycle. Payload (3 bytes):
  `u8 phase` (0=Pause, 1=Resume, 2=Stop), `u16 reason` (0=UserRequest,
  1=VolumeFull, 2=TrackingLost, 3=QueueOverflow, 4=Error, other=specific).

- **Kind 11 `FrameGap`** — sequence-number discontinuity in one stream.
  Payload (11 bytes): `u8 stream_kind`, `u32 last_seq`, `u32 next_seq`,
  `u16 reason` (0=SeqDiscontinuity, 1=RecordingPause, other=specific).
  Frames lost = `next_seq − last_seq − 1`.

- **Kind 12 `FrameRejected`** — a frame observed but rejected for preview/processing.
  Its original raw bytes are retained when safely available. Payload
  (7 bytes): `u8 stream_kind`, `u32 sequence`, `u16 reason` (0=DecodeError,
  1=PartialFrame, 2=Oversized, other=specific).

## Camera timing companion (Kind 13)

Schema 1 payload (28 bytes): `u8 schema=1`, `u8 camera_stream` (1/2/3),
`u8 clock_flags=1`, `u8 reserved=0`, `u32 sequence`, `i64 host_receipt_us`,
`i64 transport_timestamp_us`, `u32 transport_flags` (original V4L2 buffer flags).
Clock flags bit 0 means the original kernel/transport timestamp is available;
bit 1 (device exposure timestamp available) is **clear**. Other flag combinations
are rejected by this schema. Device exposure timing is unavailable, not zero,
not an inferred host time. The transport flags retain V4L2 timestamp type/source
bits (`TIMESTAMP_*`/`TSTAMP_SRC_*`) and the `ERROR` bit.

Host receipt time is sampled immediately after successful `DQBUF`, before copying
or decoding. The image retains its historical kernel timestamp for replay
compatibility. Original+timing submissions hold the driver sink lock as one batch,
so detaching the sink cannot split them. Queue overflow during the batch still
fails the recording and prevents a clean seal. HID already has host receipt time
in its record header and original device sample times in the payload.

Experimental direct IR only: schema 2 (32 bytes) starts `[2, stream, 0, 0]`
for streams 1/2. Sequence counts assembled frames per eye from zero, including
decoder rejects. Both i64 slots and the image timestamp carry monotonic host EOF
receipt in microseconds; transport flags must be zero. Bytes 28–31 hold raw
wrapping UVC PTS (u32 LE), not exposure or host time. Archive each assembled
original with timing and optional kind 12 rejection before pairing. Only match
equal PTS in the same epoch. Live pair availability uses the later receipt;
never overwrite the individual receipts in RAW. Sequence alone cannot detect
USB losses before assembly; check framing, handoff drops and PTS gaps separately.

V4L2 IR with a genuine, unambiguous UVCH stamp uses schema 3 (32 bytes):
`[3, stream, 1, 0]` for streams 1/2, then the same fields as schema 1,
then wrapping `u32` LE PTS at bytes 28–31. Preserve kernel time, host receipt
and flags. PTS zero is valid. Missing metadata stays schema 1, even between
two schema-3 records. Never substitute host time for PTS or select direct
USB pairing from this field. Older readers need updating to parse schema 3.
`laser_geometry=v4l2-centroid-10` in the capture configuration selects
10-bit centroid replay and stateful IR2 decoding. Untagged historical files
retain their old reconstruction mode. See orbbec-rle-frame.md §26.

Every safely bounded V4L2 buffer, including empty and `V4L2_BUF_FLAG_ERROR` buffers,
is now offered to the raw sink before rejection. Payloads extending outside an
mmap are fatal and never dereferenced or silently truncated. A received payload
is delivered even if the following QBUF fails. Short IR1 RLE fragments are no
longer silently omitted from rejection telemetry. Decoded-preview queue overflow
does not remove an original already submitted to the independent raw sink.

### IR1 interval estimate (live driver, not a RAW field)

`v4l2_us` is `timeval.tv_sec * 1_000_000 + tv_usec`; `receipt_us` is
host `CLOCK_MONOTONIC` after dequeue. Decode diagnostics include both and the
original flags. Compare deltas within a clock, not the two absolute readings
without checking clock type/source. Neither establishes device exposure time.

The IR1 worker uses the `VIDIOC_S_PARM` reply (`timeperframe = n/d` **seconds
per frame**), falling back to `1/requested_fps` if either component is zero.
For successive decoded IR1 images it estimates missed intervals as
`max(0, round(delta_v4l2_us * d / (1_000_000 * n)) - 1)`. A nonpositive or
backwards timestamp clears the baseline. This is not a measured exposure count:
negotiated and delivered rates may differ. Rejected buffers never advance the
baseline; a trailing [short-buffer burst](orbbec-rle-frame.md) without a next
valid image cannot yield a gap estimate. The negotiated fraction is not in
kind 13. A failed RAW queue is a separate recording fault.

## Async writer and initial-context requirements

`RawRecorder` uses a bounded queue (32 records by default). `try_send` overflow or
disk-write failure is latched, visible via `RawRecordSink::failure()`, and fatal
to successful completion. `RawRecordSink::fail(reason)` lets the backend invalidate
completion after transport/control failure. Producers cannot submit kind 7;
only successful finalization emits it. All externally cloned sinks must be
dropped/detached before `finish()` (otherwise it waits for their channel closure).
Existing output paths are never overwritten. Direct `RawWriter` writes are also
terminal after I/O failure; even a directly supplied end record seals the writer.
Buffered preceding data is flushed before an end record is attempted. This is
not a power-loss durability guarantee: generic `Write::flush` is not `fsync`, and
a final device/filesystem flush failure can leave an ambiguous partial artifact.
Only a successful finalization plus full integrity inspection is acceptable.

Before attaching a live sink, the backend must queue scanner identity, capture
config, initial effective/requested settings with their provenance, and original
mode-appropriate calibration. Laser needs its laser-flash calibration; NIR needs
active mode-specific 4026 + 4027 blobs. Required RGB and HID must be enabled in the
session configuration, not merely marked expected in a report. Asynchronous USB
setting requests are not device acknowledgements: requested values must not be
reported as measured effective values without readback. Runtime setting failures
must be surfaced, and transport failures must invalidate completion. Camera
decode still runs on acquisition callbacks; slow decoding/kernel loss is possible
and must remain visible through per-stream sequence gaps and hardware rate tests.

## Sealing & Incompleteness

`RecordingEnd` (Kind 7) **seals** the container: writers reject any further
records and readers reject trailing data after the marker. A recording without
Kind 7 is reported as *incomplete* (`scan_io::raw_recording::summarize`) — never
silently repaired. Missing information is recorded as an explicit gap/reject
event, never invented.

## T2 Verification Result (2026-12-21)

Verified in code and pinned by tests (`crates/scan-backend/src/ops/t2_sensor_stream_tests.rs`):

- **IR1/IR2 (Kind 1/2)** and **RGB (Kind 3)**: the capture workers call the
  record sink with the *unmodified transport bytes* (`frame.data.clone()`)
  **before** any decode/rejection path — later-rejected frames (short MJPG
  fragments, size mismatches) remain fully preserved in the recording.
- **IMU/HID (Kind 4)**: the raw packet bytes are recorded **before**
  `ImuSample::decode_batch` runs. The 24-byte sample layout (sample index,
  i16[3] accel @ 8192 LSB/g, i16[3] gyro @ 16.4 LSB/(°/s), i16 die temperature,
  u64 device timestamp µs) therefore survives loss-free, including any fields
  the decoder does not yet consume.
- **Record headers** carry stream kind, per-stream sequence number, and
  timestamp for every record; `GapTracker` emits `FrameGap` on discontinuities.
