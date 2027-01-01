# CR-Scan Raptor — Orbbec RLE Frame Format (`1920×1200` Laser Mode)

When `Laser Lines Scan` streams `1920×1200` over the UVC `MJPG` descriptor (`frm_idx=5`, `max_frame=4,608,000`), IR1 carries a custom **16-bit byte-swapped RLE** stream. Do not apply this layout to laser IR2 (JPEG) or to `GREY`. The [GREY comparison](../hardware/laser-fps-grey-fix-20261208.md) was measured on firmware 1.5.7; it does not establish the correct format for every firmware.

Format indices are interface-specific. For the direct FW 1.5.9 profile, `raptor_bulk/negotiation.rs` checks `fmt_idx=4` on interface 1 (IR1, 0x81) and `fmt_idx=3` on interface 3 (IR2, 0x82). See [camera roles](../architecture/raptor-camera-roles-0.12.md).

## 1. Stream Decoding (`OB_FORMAT_RLE`)
1. **16-bit Byte Swap**: Swap every adjacent byte pair `(raw[2k], raw[2k+1]) -> (raw[2k+1], raw[2k])`.
2. **Run-Length Decode** until `0x00` terminator or end of buffer:
   - Control byte `b` with `(b & 0x80) != 0`: repeat the following byte `b & 0x7F` times.
   - Control byte `b` with `(b & 0x80) == 0` and `b > 0`: copy the following `b` literal bytes verbatim.
   - `b == 0x00`: end of RLE payload (followed by zero padding to UVC packet boundary).

## 2. Unpacked Row Layout (`3360 × 1200` = `4,032,000` bytes)
Each of the `1200` rows is `3360` bytes wide:
- `0..1920` (1920 B): **8-bit greyscale IR image** (upper 8 bits of 10-bit sensor pixel).
- `1920..2880` (960 B): Unknown/reserved. Zero across all 2,584 exact-length IR1 images of the §19 three-slip recording, including active laser. No demonstrated laser mask.
- `2880..3360` (480 B): **Lower 2 bits per pixel** (`1920 × 2 bits = 480 bytes`). For a zero-based column x the two-bit value is `(row[2880 + x/4] >> (6 - 2*(x%4))) & 3`, integer division. Add to `4*row[x]`. MSB-first ordering supported by local curvature and saturation checks on seven decoded images. Ten encoded bits are not ten effective noise-free bits.

## 3. Impossible payloads vs. damaged tokens

Each nonempty token consumes at least two bytes and expands to at most 127.
Even allowing runs across row boundaries, `2 × ceil(4,032,000 / 127) = 63,498`
wire bytes are necessary, not sufficient. Below this bound the driver rejects
before allocating grayscale output. At or above it the complete token and exact
expanded-length checks still apply. The limit is computed from stride and height
only after selecting the RLE codec; it is not a JPEG or GREY test.

The [0.12 archive analysis](../architecture/workflow-matrix-0.12.md) reports ten
final IR1 buffers of 12,156–36,646 bytes in 2.09 ms. None can independently
encode this RLE image, even at maximal compression. This does not identify a
USB, firmware or host cause. Preserve each bounded original and its
[timing companion](raptor-raw-recording.md) before rejection; never concatenate,
pad, or treat buffer count as lost exposures.

## 4. Parallelstück transport A/B (1.5.9, develop/0.12)

Offline audit of four starts, IR1 only. Apply `rle_tokens::walk` with 4,032,000
expected bytes. Independently search each original payload, before byte swap,
for equal 256-byte windows 12,276 or 24,552 bytes apart (first match, smaller
lag first, start every 64 bytes). Require ≥128 adjacent byte transitions and
exclude windows with power-of-two periods 1…128. These lags come from the
observed 12 KiB minus 12 byte framing, not an assumed USB packet size.

| RLE expansion | no match | lag 12,276 | lag 24,552 |
|---|---:|---:|---:|
| exact | 3075 | 0 | 0 |
| failed | 23 | 19 | 29 |

Ten failures are too short even for maximum compression. All 61 larger
failures have an IR2 neighbour within 5 ms by V4L2 time (nearest only, not a
one-to-one pairing proof). Thus the [1.5.7 phase problem](../hardware/laser-fps-grey-fix-20261208.md)
does not explain these RLE failures. Repetition is evidence of a payload anomaly,
not proof of which layer duplicated bytes. Live diagnosis only runs on failed
full-size candidates (`repeat256=start+lag`); never change acceptance on a match.

Controlled trial only: launch a separate session with `ODS_RAPTOR_IR_TEST=GREY`
for the B arm; unset for A. Only the Raptor 1.5.9 1920×1200 laser pair changes
transport; no change to emitter, marker or sync policy. Both cameras must
negotiate GREY with packed rows, otherwise stop. Never switch during a scan.
Use identical scene, lighting, cable, port and motion. Record A/B/A for 30 s
each, verify actual FOURCCs in RAW, counts per camera and elapsed time, rejected
buffers, pair rate and skew, clean archive seal, laser stripe and marker yield.
Do not treat absence of RLE errors on GREY as success by itself: check for tears,
missing stereo frames, queue saturation and planar residuals through V2.
GREY needs 230.4 MB/s for stereo alone at 50 Hz. On 1.5.9 (2026-12-29)
all 198 rejected buffers in the 4499-pair trial carried V4L2 ERROR and RAW
reason 1, **not** decoder reason 0. Of 4273 active pairs 99 were incomplete.
Median host receipt minus kernel timestamp: 17031 µs rejected vs 17029 µs
accepted. These clocks do not measure exposure. See workflow-matrix-0.12.md.

Optional separate arm `ODS_RAPTOR_IR_TEST=GREY30` requests 30 Hz via S_PARM
on the same 50 Hz Raptor 1.5.9 laser profile (138.24 MB/s nominal). Keep the
same scene and emitter policy. Abort startup on invalid or rounded-back rate
(0.1% tolerance); §9 confirms measured cadence on one 1.5.9 unit. Verify in
RAW independently: negotiated rate alone does not prove sensor timing. Compare
incomplete pairs per active pair, valid pairs per second, and stripe yield.
Do not enable by default: a lower rate can reduce tracking robustness and may
not change peak bandwidth. Do not mix with mid-session rate changes.

## 5. IR1 repeat boundaries, 29 December 2026

Run `cargo run --release --offline --locked -p scan-io --example inspect_ir1 -- FILE.raptor-raw`.
The offline probe scans all matching IR1 payloads, not just failures. Extend the
section 4 seeds bytewise in both directions. Count every disjoint match per
lag; offsets below are **span starts**, not unique images. Exact means expanded
length only. No exact frame in these three captures had a token crossing a row.

| Capture (kernel start µs in file name) | Exact | Failed | Failed with repeat | Starts mod 12276 at 5108 / 6132 | Single-copy removal restored exact rows / tested |
|---|---:|---:|---:|---:|---:|
| 93587317160 | 788 | 9 | 9 | 6 / 1 | 0 / 3 |
| 93702623994 | 1584 | 17 | 12 | 11 / 4 | 0 / 2 |
| 105776868998 | 1569 | 122 | 104 | 98 / 57 | 0 / 40 |

No repeats detected among 3941 exact images. 5108 and 6132 correspond to
5 or 6 times 1024 minus 12. This suggests block alignment, **not** identification
of a failing component. When a match covers a full lag, try removing one
identical copy in scratch memory only. None of the 45 eligible frames regained
both exact length and intact row boundaries. Do not splice, pad or publish them.
Next isolate the physical path with another USB controller at unchanged 50 Hz,
same cable, settings, subject and motion, then repeat on the original controller.
Check actual controller via sysfs, not just a different socket number. Keep
format trials separate. Compare invalid frames per stream and per active second,
repeat offsets, valid pairs/s and longest gap in the measurement timeline.

### Offline damaged-row control (2026-12-31)

`cargo run --release --locked --offline -p scan-io --example inspect_ir1 -- FILE.raptor-raw --fragments NEW_DIRECTORY`
exports diagnostic prefix/suffix fragments only for rejected IR1 expansions.
The output is binary PGM (maxval 1023, big-endian samples), not an input for
fusion. Use a private destination. No zero filling or absolute Y assignment.
The independent row parser searches for seven 127-byte zero runs, checks
1920 upper bytes, 960 reserved zeros and 480 packed low bytes, and requires
zero padding at the suffix. Both repeated copies and the interval between
them are suspect. Omit the row adjacent to each break: a cut through packed
low bits passed structural checks but changed a pixel in a deletion control.
Multiple splices and whole-row losses can be structurally invisible.

| Blue7 V4L2 recording | IR1 exact / rejected | rejected with repeat | extracted candidate rows / nominal rejected rows |
|---|---:|---:|---:|
| Desktop | 3369 / 44 | 34 | 49411 / 52800 |
| Controlled | 3381 / 20 | 15 | 23125 / 24000 |

`SCAN_IR1_FRAGMENT_RAW=FILE.raptor-raw cargo test --release --offline --locked -p scan-io --example inspect_ir1 compare_to_intact_pixels -- --ignored --nocapture`
checks 24 intact frames and 24 sampled at sequence multiples of 97 per recording.
Delete 12276 bytes, overwrite the next 12276 bytes, or overwrite 1024 bytes
at lag 24552 in separate memory copies. Across both recordings 340964 emitted
rows matched the corresponding original 10-bit samples exactly. This does not
establish that the real corruptions use a single splice or validate geometry.
Keep the full-frame rejection in live capture and retain the original bytes.

### Stationary Blue7 validation (2026-12-31, V4L2)

Supervised run, 3000 µs setting, gain 1000, 65.06 s active. Including pre-roll:
3402 IR1 (3395 exact, seven rejected, six with repeated spans), 3401 IR2
(no carry). All 65 one-second samples Locked. Transport joined and operator
confirmed optical shutdown. RAW sealed; integrity incomplete (IR1 and no RGB).

Offline only: sequences 471, 800, 1733, 1743, 1744, 2593, 2663 yielded
8134/8400 candidate rows. Assign prefix from y=0, suffix ending at y=1199.
For each row compare all 1920 10-bit samples by summed absolute difference
against both intact frames at sequence ±2, testing every in-bounds vertical
shift from −48 to +48. All 8134 unique minima at zero shift. Controls compare
−4 against −2 and +4 against +2. Median per-row mean absolute difference
1.348 vs 1.350 control in sensor codes. Restricting the diagnostic score to
candidate samples ≥160 gives 4195 unique zero minima, 3927 ties, 12 better
nonzero shifts. Not a laser classifier. Full-row agreement on a fixed scene
is not a guarantee of absolute Y under motion or of accurate triangulation.
No fragment entered tracking or fusion.

### Experimental scan path after the stationary control

Start `ODS_RAPTOR_RLE_RECOVERY=1 scan-app --live` to opt in for that process.
Unset the variable for strict operation. Only the normal Raptor FW 1.5.9
Blue7 V4L2 MJPG 1920×1200/50 scan session enables this, not calibration or
direct USB. A strict decode always runs first. Never recover flagged buffers.
`edges-v1` requires both anchored ends, more than 600 retained rows and
the observed 12276n+4 container layout. The gap is a half-open sensor-row
range keyed by sequence and kernel timestamp. The preview shows it black;
do not meter from partial frames, use cut marker centroids or triangulate
peaks in the gap. A paired partial frame logs the row count and range.
The original payload remains damaged and unchanged. RAW context records
`ir1_recovery=edges-v1` alongside `laser_geometry=v4l2-centroid-10` for
CLI replay; old archives do not opt in via the environment. The ignored
`stationary_ir1_partial_replay` test compares against the inspector's PGM
fragments. This is not a transport fix or a moving-object accuracy claim.

### Are the extra bits a fixed trailer?

In the stationary run all 3402 IR1 payloads, including all seven rejects,
had length 4 modulo 12276. Strip trailing zero bytes in wire order and
compare the last 16 remaining bytes: 3402 distinct values. The rejects
ended with 1160–11926 zero bytes. This counts zeros, not semantic pad bits.

Independent IR2 DHT walk after unstuffing, counting all bits from DC through
last AC or EOB. The extra blocks precede the final all-ones fill and EOI:

| Transport / sequence | Extra block bits | DC differences | Fill bits | Zero bytes after EOI |
|---|---:|---:|---:|---:|
| Direct 1321 | 20 | -301 | 3 | 6701 |
| Direct 1464 | 40 | 3 | 2 | 1592 |
| Direct 2538 | 11 | 0 | 6 | 1291 |
| V4L2 1146 | 37 | -290 | 0 | 3136 |
| V4L2 1425 | 20, 9 | -1, 2 | 2 | 2010 |

All six bit strings differ. The two 20-bit strings are 11111100110100101010
and 01001110010010011010. No fixed trailer or intentional calibration shift
is demonstrated. See §§8 and 19 for the scope of the USB and JPEG evidence.

## 6. Second controller and Windows SDK evidence (2026-12-29)

At 5 Gbit/s on `03:00.0` instead of `2a:00.3`, capture 108075188327 had
904 exact frames without row crossings or detected repeats, 52 failures,
42 with repeats. Starts modulo 12276 at 5108 / 6132: 38 / 17 spans.
The deletion control restored 0/12. All 52 failures still had length
4 modulo 12276 and 16 trailing zeros, as did 121/122 failures on the other
controller. Length and padding cannot establish integrity. First 15.596117 s
from each Resume: 62/779 and 45/777 rejected IR1 records. Not randomized;
not evidence for a controller fix. IR2 decodability is not stereo alignment.

REA 7.2.0, CrealityScan 4.3.3, static PE imports and diagnostic strings.
SHA-256 prefixes: lib_orbbec_scan 02175ce3dbc4, OrbbecSDK-stock 698733663208,
local replacement OrbbecSDK e3c9741db1d1. Offsets below are decimal file
positions in the stock SDK; adjacency is not call-graph evidence.

* Scan library imports Orbbec pipeline FrameSet retrieval and Pioneer IR
  light-type getter/setter. Windows SDK imports MFCreateDeviceSource and
  MFCreateSourceReaderFromMediaSource. WmfUvcDevice stream and sample
  callbacks (6811240, 6811680) support a Windows Media Foundation path.
  Libusb bulk support (6801816) coexists; no Raptor-specific routing proof.
* Pioneer IR callback type (8834864); MidRleNeonDecompressor (6995496)
  next to PioneerDevice IR creation (6995520), processor at 7065200.
  BlockRleDecompressor (7007520) instead sits by SermoonP1Device IR creation
  (7007544). Do not attribute its error message to Raptor by name alone.
* VideoSensor raw callback and size/JPEG rejection diagnostics (7031424–7031856),
  generic FrameUnpacker RLE length checks (7062712–7062992) and IR output
  size diagnostic (7064976) are distinct evidence. No demonstrated duplicate
  removal, exposure timestamp recovery or malformed-frame acceptance policy
  for Raptor. Y8 requested through the Linux bridge is not wire-format evidence.

Passive descriptor check: IR1 0x81 and IR2 0x82 are Bulk IN, 1024-byte
max packets, SS bMaxBurst=15 (up to 16 packets, not a fixed 12 KiB burst).
Test the 12-byte UVC header hypothesis on actual complete data, not length
congruence. Capture only the scanner's two video IN completions, full payloads,
check captured vs actual lengths, transport status and missing events. The
existing tools/decode_usbmon.py excludes bulk. Reassemble payload boundaries
across URBs, preserve header lengths, FID/EOF and ERR; match the same RAW
frames by ordered content and time. Only compare byte ranges when both
captures are complete. Repeats at the host USB completion boundary precede
V4L2; this cannot separate device from host-controller faults. Absence in
matched USB data but presence in RAW warrants tracing UVC through DQBUF and
userspace copies. No such simultaneous trace was available in this test.

### 6.1 Local App+Cfg 1.5.9 and stock Windows SDK control

Read-only analysis of a 327680-byte update image (SHA-256 prefix
428c98e52af9b4a5), identical loose and zipped. Not a readback of device flash.
ARM Thumb application at file +0x10000, reset code 0x114. Application addresses
below exclude that file offset. Manual data-flow reconstruction and isolated
emulation, not a full processor or sensor model.

* The packet arithmetic at 0x17370 divides the supplied length by 12276,
  computes remainder plus 12, then that value modulo 6144. Emulation with
  1792300 and 1853680 produced (146,16,16) and (151,16,16); with 4032000
  it produced (328,5484,5484). These are test inputs, not runtime arguments.
  The depth-stream setup has a 14 bits/pixel branch at 0x25d0. Common setup
  uses 12288 and the calculated lengths; a distinct type-4 branch at 0x26fa
  overrides both tail fields to 16. Do not equate this type with the active
  laser mode without a runtime trace. No per-image advance announcement proven.
* File offsets 0x462fd and 0x465d1: MJPEG frame descriptors on 0x81 and 0x82,
  1920x1200, max buffer 4608000, 200000 x 100 ns supported. This is not a
  compressed frame length. Separate laser and factory calibration mode names
  and GPM dy diagnostics do not establish intentional JPEG displacement.
* Stock DLL hash as above, RVAs. Pioneer depth creation 0x2844c0 references
  FrameUnpacker; IR creation 0x285830 references MidRleNeonDecompressor.
  Not proof of dispatch per physical eye. FrameUnpacker calls 0x351120 at
  0x350751 (pair byte swap, width x height x 28 / 16), then 0x351310.
  Overrun check 0x3513b5, final equality 0x351431. False result follows a
  null-output path at 0x350f05. No partial-row rescue in that branch.
* Emulate just the x64 counting loop 0x3513a0 to 0x351402 or first overflow
  at 0x351617 on pair-swapped complete RAW payloads, with copy/fill calls
  stubbed (no pixel comparison). GUI 44 rejects: 37 short, 7 over. Stationary
  ranges inclusive 466–476, 797–803, 1731–1746, 2591–2595, 2661–2665:
  37 exact, 3 short, 4 over. Crash capture 342 exact, 343 over (4032045).
  GUI 3190: logical offset 270319 contains 0x80. Strict local walk stops at
  458349; SDK loop consumes the empty run, reaches 3926782, still short.
  These are branch-level controls, not an end-to-end Windows scan. No verified
  IR2 carry handling in the vendor application or common firmware fault yet.

### 6.2 Firmware cross-check: negotiation, buffering and calibration

Ghidra 12.2, same application address convention as §6.1. Cross-check
indirect branches against the Thumb instructions and jump tables.

* Frame index 5 in tables 0x2c8c0 and 0x2c920 reaches 0x14dda and
  0x153c6. Both store 0x5000 and 0x0046 at UVC offsets 18 and 20:
  dwMaxVideoFrameSize = 4608000. This agrees with both descriptors.
  It is a negotiation limit, not a prediction of each compressed size.
* Depth setup 0x2538 has 14/10/8/16-bit size calculations for selectors
  1/2/3/4. The full-block count modulo three selects among addresses
  0x20000000, 0x20004000 and 0x20002000 at 0x26be–0x26f4. This is not
  evidence of three whole image buffers or of an overwrite. The other
  setup at 0x8820 uses a different register block. Configuring registers
  does not locate the actual compression stage.
* With a 12-byte header, repeat offsets 5108 and 6132 would become 5120
  and 6144, i.e. five and six 1024-byte packets. The latter is also the
  half-block size in §6.1. This suggests a boundary to probe, not a rule
  for deleting or inserting data. Verify on simultaneous USB and RAW.
* The dy save calculation at 0x2e8c tests configuration fields at +0x0c
  and +0x98. The transition logic at 0x31d8 includes restoration of three
  reference values and a separate coefficient-based apply path (0x3134).
  No verified link from that state to Blue7, JPEG displacement, RLE repeats
  or a second application of the same correction in the host. Do not infer
  pixel shifts from byte offsets or adjust calibration on this basis.

### 6.3 IR1 #1588: frame timing vs firmware status checks

See [simultaneous USB and V4L2 measurement](../hardware/raptor-v4l2-camera-matrix-0.12.md),
pcap SHA-256 prefix 2d394328e684ad74. Camera only, not a laser scan.
Times below are host usbmon completions, relative to each first completion,
not wire or sensor timestamps. Number completions starting at zero.

| V4L2 | PTS | Full blocks | Completion 26 (µs) | Completion 36 in controls (µs) | EOF (µs) |
|---|---:|---:|---:|---:|---:|
| 1587 | 448692760 | 88 | 4846 | 6735 | 16973 |
| 1588 | 448712765 | 78 | 6732 | — | 16971 |
| 1589 | 448732770 | 88 | 4818 | 6685 | 16951 |

Before the empty queue, indices 0–25 differ by at most 11 and 27 µs
from the respective neighbors. Compare indices 26–68 of #1588 with the
neighbors shifted by 7 through 13 transfers. Both minimize median absolute
timing error at +10 (14 and 86 µs). Among the last 3252 IR1 frames the
largest other internal gap was 258 µs vs 2081 µs here. The data are consistent
with an ongoing producer and a missed interval, not a simple pause followed
by delayed delivery of all data. The neighbors are not copies of this image.

Ghidra 12.2, Thumb cross-check and isolated emulation, same image as §6.1:

* Routine 0x2218 probes eight words from 0x20000000 at 3072-byte intervals
  using a positive bit mask 0x8e0c. In otherwise zeroed memory, placing the
  recorded EOF header of each of the three images in each position returned
  true in all 24 cases. Full-block headers 0c8c and 0c8d returned false;
  a synthetic ERR+EOF control 0ccf still returned true. This is a pattern
  check, not an integrity test. 0x3450 can set a deferred reset flag on a
  failed check under additional conditions. No confirmed live caller of
  0x3450 in this mode. Do not equate the eight offsets with eight USB buffers.
* IRQ handler 0x8454 (vector offset 0xa8) tests bit 7 at 0x500110ac and
  calls 0x3b8c. The latter tests bit 0 at 0x50000080 under separate depth
  and IR state guards. With constant emulated status 1 and either guard
  alone, the corresponding diagnostic was reached, control at 0x50000000
  went 0→1→5→4→0, and byte 0x40460 became 1. Status 0 or 2 with both
  guards active did neither. Logging stubbed; no peripheral side effects
  modeled. A separate deferred reset path calls 0x29d0. Neither a FIFO
  overflow meaning for bit 0 nor its value at #1588 is established.
* No demonstrated per-block ARM copy loop, overflow counter, automatic
  resubmission or specific overwrite. Host submissions are not controlled
  by this firmware. A simultaneous controller/driver scheduling trace is
  needed to distinguish delayed completions from delayed resubmission.

## 7. Decoded-stream liveness (develop/0.12)

During active Raptor seven-line scanning only, check each IR camera's last
successfully decoded host receipt (CLOCK_MONOTONIC), not DQBUF activity,
marker yield, pair count or the cumulative rejection counter. Allow 750 ms
from the later of last success and capture cutoff. If a camera has never
decoded successfully, use the capture cutoff alone. At most one outage-triggered
stereo restart per arm, using the existing cancellable session path. Preserve
the map and volume, invalidate the old pose, and require both timestamps at or
after the new cutoff. RAW records the interruption as Pause/Error and the
restart as Resume/Error. A failed restart ends capture with an incomplete report.
Monitoring continues after that single restart. A second sustained decode
outage switches to armed preview, retaining the session, map and recording;
RAW records Pause/Error. Discard pending pairs and invalidate pre-gap poses.
Both camera timestamps must reach the new cutoff before explicit Start can
resume. A fresh pair never automatically resumes capture. Failure to switch
to preview invokes normal Stop including emitter shutdown checks.

CRC-checked timing companions excluding rejection reasons 0 and 1:
maximum adjacent usable receipt gaps IR1/IR2 for 105776868998 were
80,022/23,412 µs; for 108075188327, 81,643/23,042 µs. Neither recording
exercises a sustained outage. This is a recovery policy, not a repair for
the repeated payload spans in §6 or proof of recovery on hardware.

## 8. Simultaneous IR1 USB / RAW experiment (112287985830)

Raptor, seven lines, 50 Hz, 3000 µs, gain 1000. Passive usbmon on bus 2,
device 2, bulk IN 0x81 completions only (DLT 220): 177935 captured, zero
kernel capture drops. All saved lengths matched actual lengths. Normal
transfers were 12288 bytes including 12 UVC header bytes, with a final
16-byte transfer including 4 payload bytes. Do not generalize to other modes.

The strict whole-file comparison correctly fails: startup begins mid-data,
there is a double EOF and shutdown includes cancelled URBs. For reproduction
use zero-based half-open pcap record windows [143,175058) and [175210,177888),
excluding the entire anomalous frame. Compare with tools/ir_usb_compare.py frames, raw_index
and compare, RAW sequences 9–1144 and 1146–1160 respectively. Exclude first
and last RAW receipts (8, 1161) from clock matching due to latency outliers.
1151 unique ordered digest/time matches. Independently compare actual bytes
after stripping headers: 16 of 17 decode rejects match normal UVC framing,
including all 13 with repeated spans at lag 12276 or 24552 bytes. For #1145
RAW equals exactly the 1841400 bytes through the first EOF (record 175207).
Then a full payload and a short EOF have the same FID and PTS. Do not join
these as a valid image. No status error on those transfers.

Active window: 17/1000 IR1 decode failures, consecutive #1044–1049,
140034 µs maximum valid kernel-time gap; Locked at all 20 one-second
checks. Initial archive inspection counted 18 invalid IR1 payloads. Frame
#328 expands exactly, with 12275 logical zero bytes remaining in the full
block plus four zero bytes in the separate EOF. Counting EOF against the
block limit caused a false alarm. CRC-verified replay with the corrected
padding check reports 17 invalid IR1 payloads and zero invalid IR2 payloads.
No live decoder acceptance rules changed.
The repeated data already exists at host USB completion, before V4L2
assembly and application copies. This does not isolate firmware vs host
controller or establish the cause of sustained tracking outages.

## 9. Dual-camera comparison and host request starvation (1.5.9)

Same release backend and stationary scanner, 3000 µs, gain 1000, six 20 s
active windows. Count by kernel timestamp from Resume to probe end, excluding
preview. Pair proxy: non-rejected IR1 with non-rejected IR2 within 5 ms;
not an exposure clock or proof of usable geometry. Gap is between adjacent
such IR1 timestamps. All probes reported Locked at 20 one-second checks,
no packet queue drops, sealed RAW and acknowledged emitter shutdown.

| Capture suffix | Mode | IR1 rejected/total | IR2 rejected/total | Pair proxy | Max gap µs |
|---|---|---:|---:|---:|---:|
| 113055406139 | RLE 50 | 3/1000 | 0/999 | 996 | 40011 |
| 113096627285 | GREY 50 | 18/1000 | 20/1000 | 980 | 80020 |
| 113161753919 | GREY 30 | 2/600 | 2/600 | 598 | 66679 |
| 113312612126 | RLE 50 + full IR1 usbmon | 35/1000 | 0/1000 | 965 | 120027 |
| 113428725103 | RLE 50 + short trace, process excluding IRQ core and sibling | 10/1000 | 0/1000 | 990 | 80022 |
| 113522268922 | RLE 50, process nice +10 | 5/1000 | 0/1000 | 995 | 40046 |

GREY negotiated 1/50 and 1/30 on both streams; measured 49.987 and
29.996 Hz. Every active GREY IR1 rejection coincided with a rejected IR2
within 49 µs. All 43 rejected GREY buffers including preview were short by
an integer multiple of 61380 bytes (5 × 12276), reason 1, not RLE errors.
Lowering the rate, pinning and nice did not eliminate errors. Different
trace overhead and run-to-run variance preclude ranking them as remedies.

Exploratory host evidence: track distinct URB IDs on IR1 bulk EP 0x81,
add on submit, remove on completion. Five concurrent requests observed.
Full trace: 352162 events, 3 capture drops. Exclude #256 (no digest match)
and #255/#257 around the ID discontinuity. In the remaining digest-matched
archive frames, queue depth reached zero between completions inside 33/33
decode rejects versus 15/1117 decodable frames. For #253 after five
completions without replenishment, 2349 µs elapsed until next submit.
Short trace lost 238 events; do not infer queue timing from it. These are
correlations, not proof of cause or a production rejection threshold.
In the earlier drop-free completion-only trace (§8), max intra-frame gap
was 233–2500 µs for 15 rejects vs 220 µs or less for 1121 decodable frames
(#9–1144). Next compare lossless submit/completion timing with reduced
resubmission latency. V4L2 userspace buffer count is not USB request depth.
Do not silently switch formats, synthesize missing blocks or relax decoding.

### Idle control: Proton 10 running, no Open3DScan session

With `winedevice.exe` holding both the Raptor HID and usbfs nodes, two
header-only tcpdump windows (20 s and 25 s) each contained only three
GET_DESCRIPTOR requests and their completions (18, 9, 2039 bytes). In the
25 s window all six events clustered at capture startup. A separate 20 s
read of usbmon binary headers without libpcap initialization counted **zero**
Raptor events and zero monitor drops. This is consistent with descriptor
reads by the capture tool; usbmon does not identify the submitting process.
An open handle alone is not evidence of ongoing traffic or IR1 interference.
Idle observations cannot exclude interference during streaming or establish
exclusive access for a kernel driver handover.

## 10. Experimental asynchronous IR1 pump (Linux, not live by default)

`scan-driver` feature `experimental-ir1-bulk` provides `raptor_bulk::queue::run`
for an already negotiated, exclusive bulk IN endpoint 0x81. No device claim,
kernel detach, stream negotiation or emitter control is performed by the pump.
It preallocates one spare plus 5/16/32/64 requests of 12288 bytes, replaces
each completed request before assembly and requests cancellation on exit.
After 750 ms without a USB completion (including startup), the next expired
10 ms poll reports a transport timeout. This is separate from the decoded-frame
watchdog: malformed traffic can still keep the USB endpoint busy. Stop and
error paths discard late completions and drain the outstanding requests with
one shared 1 s budget. Unconfirmed cancellation is an error, not permission
to restart the stream or hand the device back as idle.
`queue::handoff::channel` reserves eight image slots beyond the assembler.
The pump swaps the wire buffer at EOF and never waits on the consumer.
Keep UVC PTS separate from monotonic host EOF processing time; neither is
an established exposure timestamp. Decode on the receiving thread, not in
the pump. Overload counts undelivered items including faults in `dropped()`;
any nonzero count must mark a future recording incomplete. Consumer exit
causes BrokenPipe on delivery, even if downstream still holds every slot.

With both §8 inputs, run `cargo test --release --locked --offline -p scan-driver --features experimental-ir1-bulk --lib paced_handoff -- --ignored`.
Pacing the replay at 20 ms per event (not replaying original bus timing)
gave zero handoff drops, 1153 byte-identical RAW matches and the same 16
RLE rejects. The anomalous double EOF remains a framing error. This checks
buffer ownership and fidelity, not live controller scheduling.

With `IR1_PCAP` pointing to the private drop-free §8 capture, run
`cargo test --release --locked --offline -p scan-driver --features experimental-ir1-bulk --lib replay_through_all_queue_depths -- --ignored`.
All four depths reproduced 1162 framed images and two framing faults (startup
and early EOF) before stream cancellation. Replay exercises request recycling,
not controller latency. It cannot rank depths or verify a live fix. Require
exclusive device access, matched UVC negotiation and verified driver restoration
before replacing the live V4L2 path.

## 11. IR1 negotiation guard (experimental, isolated camera test)

Passive SuperSpeed descriptors on 2bc5:06a8: VC0 UVC 1.10, VS1 alt 0,
bulk IN 0x81 / 1024. Index 3 is Y8, **4** is MJPEG; frame 5 under
MJPEG is 1920×1200, max 4608000 bytes, interval 200000 × 100 ns supported.
The normal V4L2 path requests a FourCC, not a numeric descriptor index.

`negotiation::prepare` requires external exclusive access and FW 1.5.9.
It uses a normal claim only (will fail with uvcvideo bound). Tested class
interface protocol: GET_CUR / SET_CUR / GET_CUR on VS_PROBE (0x0100),
34 bytes, index 1. Commit the returned bytes to VS_COMMIT (0x0200) only
if format, frame, interval, frame bound and 12288-byte payload match.
The probe reply passed these checks on FW 1.5.9, including 12288 bytes.
No automatic detach, retry or emitter control in `prepare`.
Test with `IR1_DESCRIPTORS` set to the Raptor sysfs descriptors file and
`cargo test --locked --offline -p scan-driver --features experimental-ir1-bulk --lib negotiation -- --include-ignored`.
This reads cached descriptors and simulates control replies only.

## 12. Hardware comparison, IR1 only (not a stereo acceptance test)

With Rocket League closed the standard seven-line V4L2 session still reported
seven decoder errors by the 20 s checkpoint (session counters, including startup).
Tracking was still locked; this reproduces corruption, not a sustained outage.

Separate harness, emitters off, exclusive access checked before each run:
temporarily claim VC0, then unbound VS1 as above. The first 3 s run yielded
145 frames but subsequent attempts timed out. Linux STREAMOFF showed setup
`02 01 00 00 81 00 00 00` (CLEAR_FEATURE ENDPOINT_HALT). The experimental
queue now does this after cancellation and complete drain, never with reads
pending. Later starts succeeded; intervening kernel USB resets mean the
change alone is not proven sufficient. No device reset requested by the harness.

| Seconds | Pending reads | Assembled | RLE rejected | Framing events | Max receipt gap µs |
|---:|---:|---:|---:|---:|---:|
|20|5|994|2|0|20074|
|20|32|992|0|85|20104|
|20|32|992|0|80|20284|
|20|5|993|2|0|20094|
|60|32|2992|0|93|21148|

No handoff drops. Framing events count payloads, not necessarily distinct
images. Only the 60 s run logged every post-first-image fault: all 93 events
preceded delivery. Do not mask them or infer zero lost frames. VC0/VS1 and
video1 returned after each run. After a separate kernel stream test a USB
reset coincided with emitter enable reading 1; shutdown and readback were
repeated. Do not rely on cached off state across reset. Before live use require
independent shutdown access during VC claim, synchronized IR2, repeated
start/stop and a matched active-load comparison. V4L2 remains the default.

## 13. VC0 shutdown path and concurrent cameras (emitters already off)

`experimental-ir1-bulk` exposes `OffControl::claim_exclusive` only for an
externally reserved, verified 1.5.9 device. Unlike `prepare`, this explicitly
detaches VC0. Retain the handle until VS1 has drained. Reuse the serialized
Orbbec client on unit 4, selector 2, class/interface SET_CUR then GET_CUR,
wValue 0x0200, wIndex 0x0400, exactly 64 bytes. No enable API. Shutdown
attempts the normal off sequence and reads 3/152/151, even on write failure.
Reject nonzero or unreadable states. Verify rebind and read back again via
V4L2 after releasing the handle. Recheck after any subsequent USB reset.

Bench harness: IR1 depth 32, 4 s, shutdown during streaming: 193 frames,
0 decoder rejects, 83 framing events. Repeat with concurrent IR2 via V4L2
MJPG 1920×1200 at 1/50 s for 20 s: IR1 993 assembled, 0 decoder rejects,
87 framing events, 0 handoff drops; IR2 997 buffers, 0 rejects. Both runs
acknowledged shutdown and passed readback during and after the test. This
does not verify an on→off transition, clock pairing or 3D reconstruction.

## 14. Mixed transport timing (emitters off, 50 Hz)

Do not pass IR1 USB EOF receipt and IR2 V4L2 kernel timestamps directly to
the 5 ms synchronizer. In one 10 s run, all 493 nearest host receipts had
the same sequence offset. IR2 receipt minus IR1 receipt had median +67 µs,
but IR2 kernel time minus IR1 receipt had median −10676 µs. This is a risk
for a mixed transport, **not** evidence of an offset between two V4L2 nodes.

`raptor_bulk::stereo::Pairs` uses exact little-endian UVC PTS (bytes 2..6)
per stream epoch, wrapping u32 order, four frames per eye, receipt skew
guard 40 ms. Never use a constant time shift. Replay of short EOF metadata
from 0x81 and 0x82 gave 495 and 494 exact matches in separate 10 s runs
(maximum USB completion skew 103 and 253 µs). Both captures had usbmon
drops (5 and 29); this checks matching, not completeness. EOF counts are
not decoded frame counts. IR2 initially repeated a timestamp from before
the new sequence. In the first run all 83 IR1 framing errors occurred before
the first delivered image. Reject startup fragments, never splice sessions.
Live integration requires verified IR2 PTS associated with each decoded
frame, not an external usbmon feed; active laser timing remains unverified.

## 15. Direct stereo receiver (bench only, emitters off)

VC2/VS3 uses MJPEG format **3**, frame 5, endpoint 0x82, not VC0/VS1
format 4. Both accepted 34-byte negotiation at 50 Hz with 12288-byte
payloads. `stereo::receive::run` uses 32 reads per endpoint, independent
decoders (IR1 RLE, IR2 JPEG), original payload and PTS retained through
delivery. One pairing epoch per invocation; stop both on pump error or
750 ms without a decoded pair. Startup faults are counted separately.

Two 15 s runs without usbmon: 744 decoded pairs each, no decoder rejects,
post-start framing faults, handoff drops or PTS gaps >30 ms. Maximum host
receipt skew 122/239 µs, startup events left/right 4/3 and 0/2. Acquisition
and rebind in an external exclusive harness, not the application. Returning
VC2 first swapped video1 and video3 in an earlier test. Release both VS claims,
then VC0 before VC2; rediscover by USB interface regardless of release order.
Readback on the rediscovered VC0 confirmed 3/152/151 off. This test does not
exercise active laser, RAW persistence or live reconstruction.

## 16. Direct stereo with active laser (external bounded bench harness)

Same FW 1.5.9, Laser Lines Scan, drive readback 3000, fan 2, both cameras
50 Hz, 32 reads each. After 15 pairs a separate control thread activated
projection, checked 3/152/151/158, then issued shutdown on timeout or exit.
No change to the application's default transport. Counts below cover the
whole stream including pre/post-roll except the active-flag column.

| Target on (s) | Active-flag pairs | All pairs | Startup L/R | Subsequent framing L/R | Decode rejects | PTS gaps >30 ms | Max receipt skew µs |
|---:|---:|---:|---:|---:|---:|---:|---:|
|8|399|540|88/5|54/0|0|1|242|
|8|399|544|0/2|0/0|0|0|153|
|20|999|1144|0/2|0/0|0|0|128|

The first gap was not localized. New receiver counters distinguish payload
bursts and retain the first/last affected frame index. No handoff drops.
The flag is not an exposure boundary: in the last run 1001 frames had >1000
left pixels above 120, versus 999 flag pairs; the last second had no pixels
above 120. Do not equate control acknowledgement with optical transition.
All runs restored both camera functions and verified off via V4L2. No RAW,
tracking, fusion or UI workload; not a controlled comparison with section 12.

## 17. Opt-in OrbbecSession integration (Linux, FW 1.5.9)

Build with `cargo build --offline --locked -p scan-app -p scan-driver --features scan-driver/experimental-ir1-bulk`.
Only set `ODS_RAPTOR_IR_TEST=BULK` for an exclusive test with both IR functions
free. Requires Raptor 7-line 1920×1200 at 50 Hz, VC0 unit 4, automatic cooling.
Mode setup precedes detachment. Claim VC2 then VC0, release in reverse order.
Use the direct VC0 XU for illumination, drive, IMU setup and shutdown readback;
UVC PU gain is SET_CUR selector 4, two bytes LE, wIndex 0x0300 and 0x0702.
Wait for one exact PTS pair, not two independent first frames. The bounded
preview queue admits both images or neither. RAW observes originals before it.

Registry/session test with HID enabled and RGB off: scanning 3 s, paused 1 s,
scanning 3 s yielded 156/52/151 pairs (including startup backlog), 1204 IMU
samples, one unmatched input, no decoder rejects or downstream sync discards.
Two bright pairs were consumed during pause; queued data is not an optical
transition measurement. Gain 1000 and drive 3000 were reissued, not swept.
After stop, V4L2 readback 3/152/151 = 0, 62 = 2. Not a GUI/fusion stress test.
Do not promote to default until sustained full-load runs and restart/rebind
have been checked. The direct receiver timeout currently stops the session.

## 18. Full backend with direct stereo and RAW (FW 1.5.9)

Two separate release WorkerBackend processes on the same stationary setup,
BlueLaser7Line, Classic, RAW enabled. Wait for stereo and recording in Paused,
ToggleScan, then StopScan after the indicated interval. Counts include startup;
the RAW and derived timelines are not one-to-one.

| Scan | Unique matching PTS pairs | RAW records | Derived tracked / lost | Derived points | Ready after stop |
| --- | ---: | ---: | ---: | ---: | ---: |
| 20 s | 1003 | 6063 | 989 / 7 | 452362 | 126 ms |
| 60 s | 3003 | 18121 | 2988 / 7 | 1390013 | 125 ms |

Independent CRC check over every header and payload, clean end, identical ordered
schema-2 PTS lists for both eyes; no declared drops, rejects or fatal events.
IR receipt rate ~49.986 Hz. Both stops restored V4L2 with 3/152/151=0 and 62=2.
The whole-capture verdict remains incomplete: RGB suppressed by laser policy;
IMU sample gaps 2 and 1 respectively. Do not equate transport success with
continuous tracking or metrology accuracy. Separate GUI smoke only, no moving
part, same-process rearm or forced timeout in these runs. Keep opt-in:
`ODS_RAPTOR_IR_TEST=BULK target/release/scan-app --live` after a release build
with the feature in section 17. Without the variable the V4L2 path remains active.

## 19. IR2 entropy crossing JPEG boundaries (FW 1.5.9, offline experiment)

Do not confuse USB transactions, the 12,288-byte UVC payloads (12 header
bytes, 12,276 image bytes; separate 12+4 EOF), and variable-length JPEG
blocks. The RAW image contains the concatenated image bytes, not a bus trace.
Check FID, PTS and EOF in the receiver; pair the eyes by the recorded PTS,
not equal sequence numbers. No conclusion about USB retries from RAW alone.

Three direct recordings shared a 328-byte header through SOS: baseline 8-bit
grayscale, 1x1 sampling, 1920x1200, no restart interval. Parse DHT, remove
FF00 stuffing and distinguish fill FF before EOI from entropy. Walk **past**
the expected 240x150 blocks up to the actual end of entropy. For each block
consume the DC category and its amplitude, then AC run/size symbols including
ZRL and EOB; reject invalid runs, truncated symbols and non-one pad bits.
Record exact bit positions. Ordinary decoders can stop after 36,000 blocks.

| IR2 frames | 36,000 blocks | 36,001 blocks (IR2 sequences) |
| ---: | ---: | :--- |
| 2,010 | 2,010 | none |
| 8,509 | 8,508 | 7385 |
| 2,590 | 2,587 | 1321, 1464, 2538 |

In the last run the excess increases by one block at each event. The next
images require +8, +16, then +24 px when decoded independently. The first
excess block has DC difference -301, consistent with a new image predictor,
not a continuation of the dark lower-right corner. No short block counts.

Offline reconstruction hypothesis, starting at a verified aligned boundary:
keep a FIFO of **encoded blocks**, not pixels or bytes. With `k` blocks left
from the previous scan, prepend those bits to the first `36000-k` blocks of
the current entropy scan; save the remaining complete blocks for next time.
Restart the DC predictor at the reconstructed image start. Re-pad with ones,
stuff FF bytes again and restore the header and EOI. Do not copy padding,
rotate within one image, or include UVC padding. In 1,155 of 1,270 joins the
prefix was not byte-aligned. Leave the final orphan tail unassigned. Never
overwrite the wire archive. This is not a general rule for arbitrary JPEGs.

All 1,270 reassembled IR2 images (#1322–2591) parsed as exactly 36,000
blocks and decoded through the driver. IR1 sequence was IR2+1 for all 2,590
matched PTS in this run only. Five corresponding IR1 RLE images failed;
do not repair these by changing IR2. With the recorded active calibration,
CPU reference stripe extraction and unmasked labeled triangulation at
135–520 mm, all 1,265 remaining pairs gave 297–1,480 points (median 1,233)
on at least four planes with five or more points each, **no coordinate
shift**. This includes preview and pause, not a tracking or fusion count.
An independent 1,127-image suffix also repartitioned and parsed exactly.

This supports block carry across container boundaries, not a proven encoder
or USB failure mechanism. A production path needs bounded state per stream,
verified initial alignment, invalidation on gaps, resets or format changes,
and independent geometry checks. Do not assume a missing frame can be
reconstructed, nor propagate stale state across a new stream.

## 20. Direct receiver regression and IR1 precision control

The opt-in bulk receiver runs `raptor_bulk::ir2::Decoder` on every complete
IR2 before PTS pairing. A bad IR1 must not skip the right decoder. The original
payload and timing are still submitted to the recorder. Only the observed
baseline layout is supported. Reset the prefix on transport fault, handoff loss,
bad entropy, changed header or PTS interval outside 15,000–25,000 ticks (wrapping
32-bit subtraction). Accept zero or one extra block per image, never accumulate
a whole row. Reset discards history, not proof of realignment; independent
geometric checking remains enabled. No implicit change to V4L2 or generic JPEG.

For the private 2,590-pair fixture set `SCAN_IR2_RAW` to the unmodified RAW.
Run `cargo test --release --locked --offline -p scan-driver -p scan-backend
--features scan-driver/experimental-ir1-bulk --lib three_slips -- --ignored
--nocapture --test-threads=1`. The decoder check also accepts an optional
`SCAN_IR2_REFERENCE_DIR` of independent `jr<sequence>.jpg` reconstructions.
Offline playback with one shared map, the recorded calibration, session phases,
0.30 mm grid and Classic noise yielded 531/542, 315/315 and 125/127 active
pairs integrated. This replays the frames, not button hardware or live scheduling.

Separate exploratory control on a stationary recording: CPU reference,
240 sampled pairs, same stripe spans and background thresholds, add
`(low2 - 1.5)/4` to each IR1 centroid weight (including singleton shoulders).
For unsaturated peaks >=45 DN, group within each sampled row by sorted column
gaps <=1 px, one hit per frame and >=210 frames. Median temporal sample SD
over 559 groups: 0.031838 px (8 bit), 0.031252 (10 bit), 0.032084 (reversed
packing control). The 10-bit variant reduced SD in 524 groups. This measures
repeatability, not absolute accuracy. Both tested active calibrations set
`swap_cameras` and `flip_x`: the laser-plane ray uses the JPEG stream while
the RLE stream confirms the match. 112,860 accepted row/plane/XYZ observations
were common to the 8/10-bit runs (XYZ rounded to 8 decimals in mm). No live
threshold, geometry or measurement-acceptance change based on this control.

## 21. IR1 request reserve experiment (direct stereo, FW 1.5.9)

Baseline capture 127759300977, 50 Hz, joint-v1. Count full payloads as
`(raw_length - 4) / 12276` plus one short EOF. All 1116 CRC-checked IR1
records required 173–211 requests (median 199). Independent byte-swapped
token walk, counting a row crossing when a token straddles a 3360-byte row:

| IR1 sequence | Transfers | Expanded bytes | Crossings | Repeat lag (bytes) |
|---:|---:|---:|---:|---:|
|452|208|4031793|75|24552|
|461|197|3831653|467|24552|
|899|199|4031382|558|24552|
|903|195|3934420|626|12276|

All eight adjacent controls yielded 4032000 bytes, no crossings, no
256-byte repeats at either lag. Even #452, with the same transfer count
as both neighbors, is damaged. Equal PTS and size do not prove integrity.

Experiment: change only the direct receiver's IR1 submission reserve from
32 to 384, enough for a maximum-sized frame including EOF if starting with
a full queue. IR2 stays at 32. Additional requested payload memory 4.125 MiB;
no extra decoded frames queued. The 750 ms silence and shared one-second
cancel deadline remain unchanged. No RLE repair, acceptance or rate change.
The recorded §8 trace peaked at 27 successful IR1 completions in 2 ms and
60 in 5 ms (sliding windows). That V4L2 trace does not show whether the
direct 32-request receiver exhausted its queue. A frame needing more than
32 transfers is not itself evidence of starvation: reads are replenished.

The receiver logs per-eye depth on start and maximum within-frame IR1
userspace completion intervals separately for accepted and rejected frames
on exit. These include scheduling time, exclude inter-frame blanking and
are neither kernel queue occupancy nor camera exposure. Compare several
otherwise identical live runs, including rebind/stop and active integration
gaps. Offline replay verifies byte preservation and rejection, not prevention.

## 22. Safety incident: Stop did not extinguish the laser (direct stereo, FW 1.5.9)

**Do not use the affected live build. Keep the scanner disconnected.** The
operator observed continuing emission and physically disconnected the unit.
An application stop, missing video nodes, a successful RAW close or even a
zero register readback is not an independent optical safety observation.

The failed stop reported `Emitter shutdown not confirmed: transfer was cancelled`.
The backend tick reached 104866 ms. Kernel UVC probe requests timed out during
reattachment. This explains the stall; it does not prove which transfer or
firmware state caused continuing emission. The deeper IR1 queue was active;
there is no controlled evidence that queue depth caused the failure.

The old shared stop flag started XU shutdown and cancelled bulk reads in
parallel. The new direct-session sequence is:

1. Reject further activation and stop accepting new recording payloads. Keep
   pumping reads during normal shutdown. The control thread, receiver and
   both pump exit paths share one serialized off result per session.
2. Request off and check properties 3, 152 and 151. On any failure attempt
   one additional off-only pass (151, 152, 3) and check again. Keep the
   first failure latched, even if the second pass appears successful.
3. Only after the off attempt resolves, cancel and drain USB reads. Never
   perform the normal stream-sync reset on an unconfirmed shutdown.
4. Release control handles on a separate thread. The healthy path waits up
   to 250 ms for that thread, not for the entire stop. Block new sessions
   while rebinding. A failed off locks out new Orbbec sessions in this process;
   discovery losing a device must not clear the alarm. This is not a hardware
   interlock and does not persist across process restarts.

Offline checks exercise cancellation ordering on Stop and USB error, concurrent
failure propagation, emergency writes, missing UVC nodes and a blocked rebind.
They cannot confirm physical extinction. Do not resume ordinary live use
without controlled optical validation with an independent means of cutting
power. Never look into the emitter to verify shutdown.

## 23. Direct startup: stale emitter enable after mode setup (FW 1.5.9)

Repeated attempts reached the exclusive VC0 check with property 3 reading 1.
This reports a switch state, not measured optical output. There was no paired
pre-mode readback proving that the mode switch caused it.

For explicit direct-session startup only, after validating identity, mode and
cooling, use the existing XU control path under the emitter lock to write zero
to 151, 152 and 3, then require zero readbacks from 3, 152 and 151. Repeat
after mode setup before relinquishing V4L2. Attempt every off write and read;
a failed transfer or nonzero result blocks startup. The independent VC0 check
after exclusive claim remains mandatory. This does not change dashboard
startup, the normal stop sequence, or the physical validation requirement in §22.
Offline tests model a stale enable, stuck switches and failed writes/reads.

## 24. Direct pre-roll, short EOF and stop diagnostics

A run with 110 pre-archive pairs filled the 12-pair preview queue before
session setup returned. Replaying that queue pattern reproduces 196 rejected
eye frames, not evidence of USB packet loss. Keep decoding for readiness and
IR2 continuity. Admit live pairs only from the monotonic session-ready cutoff
(pair time = later host receipt). Count earlier pairs separately. RAW observation
precedes this gate. Report live queue overflow, USB faults, handoff drops and
unmatched frames separately; these are not additive loss estimates.

IR2 frame 476 ended at byte count 110486 of 122764. Zero fill after JPEG EOI
excludes the four-byte short EOF: 0..12275 fill bytes plus four zero bytes.
Reject nonzero fill or another whole block. This checks framing, not entropy.

The observed 2.93 s stop interval is not a laser-on measurement. Time off
verification, worker joins and cleanup separately. Only the post-confirmation
stream sync reset and kernel rebind share a bounded foreground wait; a new
session remains blocked until cleanup completes.

## 25. Direct HID lifetime experiment (0.12 Build 1)

Two 50 Hz runs on FW 1.5.9: off readback completed in 10.59 / 10.51 ms,
stereo joined by 26.86 / 27.83 ms, but joining the HID worker took another
4.017 / 3.393 s. Opening HID during the second stream took 4.272 s. These
measurements localize the wait, not the kernel cause or optical extinction.

Test opening read-only HID after cooling and the post-mode off check but
before UVC detachment. Drain setup-only reports with zero timeout before
recording; report their count and fail startup on a persistent backlog.
Join all readers as before. Retire only the inactive HID descriptor for
close after UVC release under the existing rebind guard. Compare HID open,
reader join, rebind, and final close separately. No change to synchronous
emitter verification or fan policy. A slow open/read can still block; the
250 ms foreground budget applies only to release. Check Stop during setup,
first IMU timestamps, button edges and immediate restart before promotion.
Hardware validation remains pending under §22.

## 26. Normal V4L2 seven-line path (Raptor FW 1.5.9)

Scope: 1920×1200 MJPG, 50 Hz, IR1 RLE and IR2 baseline JPEG. No direct USB
feature or experimental geometry selector required. Keep gray8 for display,
detection and masks. Transport the MSB-first lower two bits with the same
IR1 packet; take once by sequence and kernel timestamp. Refine IR1 stripe
centroids before mapping camera roles and triangulating. Fusion consumes
registered measurements, not packed pixels. This is not the direct-only
ProfileV3 estimator; it does not change the calibration target or the voxel size.

Decode IR2 in dequeue order even when IR1 fails or integration pauses. The
observed V4L2 stream has **up to two** extra complete JPEG blocks per
container, not just one (§19). Keep direct USB at its existing one-block
limit. Reject larger surpluses and accumulation of a whole row. Reset on
transport or entropy errors, changed headers, non-adjacent sequence numbers,
or kernel deltas outside 15–25 ms. If both consecutive PTS are available,
also require a wrapping delta of 15,000–25,000 ticks. Clock domains never
mix. A reset is not proof of alignment. Retain the live geometric guard.
A standalone calibration pose must decode independently of any prior carry.

UVCH: resolve index 1 on the same sysfs interface as index 0. Open and map
shared buffers read/write (read-only mmap returned EINVAL on the test host),
inspect only dequeued bytes, never change camera controls through the companion.
Associate by exact kernel sequence, nonblocking. Validate header flags, PTS,
optional SCR and agreement between records. Kernel-time stereo pairing remains
in force; unequal genuine PTS veto a pair. No invented timestamps. A short
unilluminated V4L2 probe without enabling scanner sync returned device PTS
for only 2/147 left and 1/146 right buffers, no paired PTS. This is neither
proof of continuous PTS nor a measurement of synchronized laser-mode timing.

### Offline regression, original V4L2 recording

Set `SCAN_V4L2_RAW` to the private single/double-surplus capture; run:

```sh
cargo test --locked --offline -p scan-cli --bin scan-cli v4l2_replays_single_and_double_surplus -- --ignored --nocapture
```

The test explicitly selects the new path for this untagged recording. IR1:
1,659 unchanged gray8 planes with packed low bits; 21 invalid RLE buffers
remain rejected. IR2: 1,681 decoded; 36,001 blocks at sequence 1146 and
36,002 at 1425. Cumulative carry 1 then 3; 553 images changed. Independent
JPEG decoding versus carry, then carry plus 10-bit centroids, with the same
embedded calibration, CPU reference extraction, no masks, 135–520 mm:

| IR2 sequence | Kernel-time pairs | Independent | Carry | Carry + 10-bit IR1 |
|---|---:|---:|---:|---:|
| 1147–1425 | 273 | 5,011 | 375,461 | 375,516 |
| after 1425 | 273 | 15,725 | 384,031 | 384,082 |

Counts are labeled triangulated samples across pairs, not unique surface
points, accepted tracking frames, fused voxels or proof of dimensional
accuracy. Live laser synchronization, sustained throughput, and external
reference geometry remain separate acceptance checks. No change to §22.
