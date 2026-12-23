# CR-Scan Raptor Emitter / LED Policy (FW 1.5.7)

Original clean-room specification, re-derived 2026-12-08 from:

1. **Fresh decompilation** of the official app's `Plugins/x86_64/lib_orbbec_scan.dll`
   (Ghidra 12.2 headless; trace scripts and raw output live in gitignored `reverse/`).
2. **Live wire verification** on the physical device (XU property writes + dual-IR
   GREY frame captures, 2026-12-08; ~70 A/B/C/D…/S…/T… probe scripts, evidence IDs
   below refer to those runs).

This document supersedes earlier trace-note conclusions (including the
`docs/hardware/crealityscan-led-policy-20261208.md` working notes) where they
conflict; the live numbers below are the ground truth.

## 1. Verified XU property table

All properties are Unit-4 (`ORBBEC_XU_UNIT = 4`) integer properties unless noted.

| Prop | Name (repo constant)         | Role (verified)                                                                                                       |
|-----:|------------------------------|-----------------------------------------------------------------------------------------------------------------------|
| 3    | `PROP_EMITTER_ENABLE`        | NIR emitter (IR LED) enable. `1` projects the speckle pattern in NIR modes.                                            |
| 5    | `PROP_SYNC_CONFIG`           | Sensor sync config (`0x4743_5000`). Applying it puts the emitters into synced/gated drive mode — see §4.               |
| 81/85| —                            | Session init table values `0`.                                                                                         |
| 151  | `PROP_LASER_STROBE`          | Blue-laser strobe/frame sync. Must be `1` with 158 for projection.                                                     |
| 157  | `PROP_IR_LED_ENABLE` (flood) | White flood light reaching the RGB camera. **Never write after the sync config** (§4.1). Firmware default `0`.         |
| 158  | `PROP_BLUE_LASER_MODE`       | 7-line blue laser pattern enable. `1` = armed.                                                                         |
| 160/161| —                          | Session init table values `25`/`20` (sync timing).                                                                    |
| 164  | `PROP_LED_LEVEL`             | Status ring LED colour/state. Driven from emitter state.                                                               |
| 183  | `PROP_BUTTON_LED`            | Button/ring flash. Kept `0` (static ring).                                                                             |
| 192  | `PROP_AUX_LEVEL`             | White aux level. No emission visible to IR sensors; kept `0` in scan modes.                                            |
| 239  | `PROP_AUX_ENABLE`            | White aux enable. Same as 192; kept `0` in scan modes.                                                                 |
| 1043 | `PROP_WORK_MODE`             | Current/next firmware work mode (54-byte struct, name at offset 18).                                                   |
| 2019 | `PROP_GYRO_SWITCH`           | **Gyroscope enable** (`0`/`1`). Official app keeps it `0` (accel-only tracking).                                       |
| 2020 | `PROP_ACCEL_SWITCH`          | **Accelerometer enable** (`0`/`1`). `1` while scanning, `0` when paused/stopped. Configure ODR/full-scale (2022/2024) while `0`. (Earlier notes called this "laser stream sync" — wrong.) |
| 2022 | `PROP_ACCEL_ODR`             | **Accelerometer ODR**. Official app: `8`.                                                                              |
| 2024 | `PROP_ACCEL_FULL_SCALE`      | **Accelerometer full-scale range**. Official app: `2` (±2 g).                                                          |
| 2026 | `PROP_LASER_EXPOSURE`        | **Combined emitter drive** — see §2 and §4.2.                                                                          |
| 4037 | `PROP_WORK_MODE_LIST`        | Firmware work-mode name list (52-byte entries).                                                                       |

## 2. Prop 2026 is a combined emitter drive, NOT sensor exposure

The official SDK exposes `obscan_scan_config_combined_exposure_and_laser_current(int)`
in `lib_orbbec_scan.dll`; prop 2026 is its firmware counterpart. It scales **both**
the blue-laser current **and** the NIR emitter intensity. Sensor exposure in laser
mode is not set through this prop (the mean frame background is flat across the
whole drive range; only projected-emitter pixels scale).

Live sweep (2026-12-08, FW 1.5.7, 1920x1200 GREY, 2 frames per point):

| 2026 | Laser mode px >200 | NIR mode px >100 |
|-----:|-------------------:|-----------------:|
|  200 | 0                  | —                |
|  400 | 0                  | 81               |
|  800 | 0                  | —                |
| 1200 | 3                  | 674              |
| 1600 | 51                 | —                |
| 2000 | 218                | —                |
| 2403 | 2615               | 2423             |
| 2800 | 9568               | —                |
| 3200 | 11252              | —                |
| 4000 | 12858              | 7315             |

**Emission floor**: below ~1600 the emitters do not project.
`PROP_EMITTER_DRIVE_MIN = 2000` is the verified firing margin; every explicit
writer clamps to it. The official-app default drive is `2403`.

**Write ordering (the critical rule)** — live-verified 2026-12-08:

- Written **before the final work-mode switch**: latches cleanly, full output
  (P4/S1q/S3q: 10578–10609 px >200 with the full session config).
- Written **after the base/sync props are applied**: re-latches the emitter
  subsystem and **permanently dims the laser to ~22%**, regardless of value,
  settle time (up to 3 s), or 158 re-arm toggles (M0/G2: 3096–3144; P3/P7/M5:
  2425–2443; Q1–Q3: 2427–2452; R1q/R2q: 2432/2470).
- A same-mode write does **not** substitute for a real transition: 2026 +
  same-mode switch still ends at ~22% (S2q: 2465).
- A **sub-1600 value latches the emitters fully dead** until the next real mode
  transition (R3q: 3 px at 1200; R6q: a later 2403 + toggle does NOT recover —
  52 px). Transitions heal the residue (T1b/S3q).

Consequences enforced in code:

- `start_session` writes prop 2026 **once**, before the final work-mode switch
  (after any recovery hop), clamped to `PROP_EMITTER_DRIVE_MIN`.
- Auto-exposure **never writes** prop 2026 in laser mode (backend gate in
  `live.rs`); the driver ctrl thread only forwards explicit user writes there.
- TUI brightness keys / hardware buttons remain the only mid-session writers
  and clamp to the floor (worst case: ~22% dim, never dead).

## 3. Per-mode illumination policy

### Blue-laser modes (`LaserLines` work mode, 1920x1200 @ 50 fps)

Session init order (all steps verified bright together — S1q: 10603 px >200):

1. Write prop 2026 = `max(cfg.exposure_us, 2000)` (default 2403).
2. Guarantee a real work-mode transition (hop via another mode when already at
   the target — §5), then switch to `LaserLines`, settle 360 ms.
3. Base props: 85 = 0, 81 = 0, 5 = `0x4743_5000`, 160 = 25, 161 = 20.
4. Emitter table: 158 = 1, 2020 = 1, 3 = 0, 151 = 1, 183 = 0, 164 = ring.
   **Prop 157 is deliberately absent** (§4.1).
5. Open cameras, stream.

### NIR modes (`ChipScaleSpeckle` / `SensorBinnedSpeckle`, 1280x800 @ 30 fps)

- 3 = 1 while scanning (live: 7298 px >100 at drive 2403 vs 1818 with 3 = 0).
- 158 = 0, 151 = 0 (laser off); 157 never written.
- 2026 ≥ 2000, written pre-switch like laser mode (the drive scales NIR
  speckle brightness — §2 sweep).
- Sensor exposure is the V4L2 control `exposure_time_absolute` on IR1
  (100..=3000 µs); auto-exposure writes V4L2 only, never prop 2026, mid-session.
- The speckle pattern itself is generated by the firmware work mode (the
  official app only sets the Pioneer IR frame light type to auto at stream
  start, §6).

### Colour mapping (RGB)

- Blue laser stays as above for depth; the RGB camera streams when
  `enable_rgb` / Texture tracking is on (`stream_rgb` in the session).
- RGB keyframes are captured under **ambient light** (`transport::texture::
  capture_rgb_keyframe`). A white flood pulse is not possible: any prop 157
  write after the sync config permanently damages laser output (§4.1), and a
  157 pulse simulation ends with the laser dead (T2q: 277 px). The official
  app also captures under ambient light. Dark rooms yield dark keyframes —
  accepted firmware limitation.
- 192/239 (aux) remain 0: no IR-visible emission; not part of the RGB path.

## 4. Write-safety rules (live-verified 2026-12-08)

The firmware's emitter subsystem is sensitive to *when* and *what* you write
after the sync config (prop 5) is applied. Rules, each with reproducing probes:

### 4.1 Prop 157 (flood) — never write post-sync-config

- 157 = 0 after base props: laser output permanently collapses to ~10%
  (L2: 1086; L6 at 2 s: 1081 — not transient).
- 157 = 0 **together with** 3 = 0 after base props: projection dies outright
  (M1: 266; M3 repeat: 271). Either prop alone is harmless (H2/H3: ~10.6k–11.3k;
  E2–E5).
- A 157 pulse (1 → 430 ms hold → 0) on the fully configured laser: dead
  (T2q: 277).
- 157 writes *without* the sync config applied are comparatively harmless
  (E3: 5759; H0/G6 with the full zero-set: ~14.1k) — but session init always
  applies the sync config, so the rule stands.
- Mode transitions heal 157 residue (T1b: 10668 after a poisoned state), which
  makes the teardown `try_stop_emitters` 157 = 0 write safe for the next
  session.

### 4.2 Prop 2026 (emitter drive) — write once, pre-switch

See §2. Summary: pre-switch write = clean latch; post-config write = permanent
~22% dim; sub-1600 = dead until transition.

### 4.3 Everything else in the table is safe post-config

158/151 (arm), 2020 = 1 (Q5: 10582), 3 = 0, 183 = 0, 164 = ring (L7/M7/P1:
~10.6k), and the base props themselves (G1/L1: ~11.3k) — verified together in
the final config.

## 5. Mode-switch semantics; a REAL transition re-arms and heals

A firmware work-mode switch resets the laser emitter props: after `mode laser`
or `mode nir`, readback shows 158 = 0, 151 = 0, 2020 = 0 (prop 3 persists;
prop 2026 persists). Emitters must be armed **after** the mode switch settles.

**Emitter subsystem re-initialisation requires a real mode change.** Live A/B
(2026-12-08): after a session teardown (or any stale same-mode state), writing
158 = 1 reads back armed but the laser never projects; a real transition
(e.g. NIR → laser) re-initialises the subsystem, and once healthy, same-mode
158/151 writes project again (T-D: 15961; T-E same-mode: 15961). Transitions
also heal the residue of harmful writes (§4.1, §2: T1b, S3q, R6q contrast).

`start_session` therefore guarantees a real transition: it reads the current
mode name (prop 1043, offset 18) and, when the device already reports the target
mode (or the read fails), hops via a different work mode first so the final
switch is always a real transition. Cost: one extra ~360 ms settle only when
re-scanning in the mode the device is already in.

The mode switch is asynchronous; the prop-1043 name flips ~0.33 s after the
switch command. The 360 ms settle is sufficient; no polling is required.

## 6. Official-app sequencing (decompiled)

`device::AbstractDeviceHandle::configScanMode` in `lib_orbbec_scan.dll`:

1. Write SDK bool properties 38, 39, 77 = 1 and 139 = 1 (SDK-level flags; the
   SDK/firmware translate them — no direct Raptor XU equivalents observed).
2. Stop both depth sensors.
3. Look up the requested mode name in the firmware work-mode list and call
   `switchDepthWorkMode(name)` (prop 1043 via the 4037 list — the same mechanism
   this repo's `set_work_mode_by_name` uses), then read back the current mode.

`device::RaptorSerialDeviceHandle::startStream`:

1. Set Pioneer IR frame light type of IR sensors 6 and 7 to `0xffff` (auto).
2. No further XU emitter writes — the firmware owns pattern generation.

The official app's combined-exposure/laser-current setting goes through the SDK
config path (before streaming), consistent with our pre-switch write rule (§2).

## 7. Regression history (2026-12-08)

Scanning died in every mode (tracking instantly lost, laser never projected)
because of three stacked firmware-interaction bugs:

1. **Sub-threshold emitter drive**: session configs wrote prop 2026 = 1200
   (CLI record path, TUI presets) and AE could pull it to 1000. At 1200 the
   blue laser projects ~3 px/frame and NIR speckle starves — both tracking
   modes lose input immediately. Fixed by the drive floor (§2), corrected
   defaults (2403), and removing AE's laser-mode writes entirely.
2. **Prop 157 in the emitter table**: the steady-state table wrote 157 = 0 on
   every mode entry / emitter state change. After the sync config that write
   permanently collapses laser output (~10% alone, dead together with 3 = 0 —
   §4.1). This is what made *every* session dark (~52 px) regardless of drive
   value. Fixed by removing 157 from the table and dropping the dark-room
   flood pulse (§3 colour mapping).
3. **Prop 2026 written post-switch**: the init sequence wrote 2026 inside the
   post-switch base block, re-latching the emitter subsystem to ~22% even
   without bug 2 (§4.2). Fixed by the pre-switch write.

The stale same-mode state (bug-adjacent) is handled by the guaranteed-transition
hop (§5). The depth/reconstruction math was never at fault (offline replay of
recordings stayed sane throughout).

## 8. Probe methodology notes

- Brightness metric: pixels > 200 per 1920x1200 GREY frame (2 frames per
  capture, `v4l2-ctl` free-running). Bright ≈ 10k–21k; the healthy-session
  target is > 2000. Laser-off baseline (K4) ≈ 160 px (hot pixels).
- Several early "0 px" results were **capture failures** (0-byte files from
  `v4l2-ctl`), not laser death — every conclusion above was re-verified with
  file-size validation (`stats` rejects short captures). Probe scripts live in
  `/tmp/opencode/*.sh` (ephemeral); the evidence IDs (E/F/G/H/I/L/M/P/Q/R/S/T)
  refer to runs on 2026-12-08.
- NIR captures must use 1280x800 (wrong resolution stalls the stream); laser
  captures use 1920x1200.