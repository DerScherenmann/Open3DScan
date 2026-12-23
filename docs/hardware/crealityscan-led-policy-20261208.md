# CrealityScan LED policy per scan type — reverse-engineered & ported (2026-12-08)

## Task
Determine which LEDs/emitters the official CrealityScan app turns on/off for each
scan type, and transfer the policy to `scan-driver`.

## Evidence sources
1. **Official-app wire trace**: `captures/raptor_init.pcapng` (Phase-0 usbmon
   capture, 2026-12-06, ~18 min of CrealityScan usage, FW 1.5.7). Decoded with
   `tools/decode_usbmon.py`-style streaming extraction: 1060 XU `SET_*` requests
   on Unit 4, every property write with timestamp.
2. **Live emitter probe** (2026-12-08, `scan-app` example `led_emitter_probe`):
   brightness of IR1 (GREY mean) and RGB (YUYV→RGB8 mean) frames with each
   emitter prop toggled, in all three work modes.

## Official app policy (from the wire trace)

### Steady state per work mode
| Work mode | prop 3 (NIR emitter) | prop 151 (frame sync) | prop 157 (flood) | prop 158 (blue laser) | prop 192/239 |
|---|---|---|---|---|---|
| Chip Scale Speckle (NIR) | **1** while scanning, 0 at stop | 0 | 0 | 0 | 0 |
| Sensor Binned Speckle | **1** while scanning, 0 at stop | 0 | 0 | 0 | 0 |
| Laser Lines (blue laser) | **0** | **1** | 0 | **1** | 0 |

Notes:
- The NIR speckle projector itself is driven by the firmware work mode, never by
  app props — props 157/192/239 stay 0 in every NIR session.
- Blue-laser mode turns the NIR emitter (prop 3) OFF — we previously left it ON.
- Prop 158 follows the **work mode**, not the tracking mode (we previously gated
  it on `TrackingMode::Marker`).
- Work-mode payloads (`prop 1043`, 52-byte entries) in our `WorkMode::payload_bytes`
  match the official trace byte-for-byte (checksums `38e1…`, `551c…`, `9b5f…`).

### Capture events (~430 ms synchronized snapshots)
Six events at 874–1112 s write `192=4` + `239=1` together with either the NIR
emitter (`3=1`) or the blue laser (`158=1` + `2026=2403` laser exposure), hold
~430 ms, then switch everything back off. These are on-demand single-frame
captures (verification/reference frames), **not** illumination pulses — see probe
below.

### Ring / button LEDs
- Idle: prop 164 = 0 (pulsating green), prop 183 = 0.
- During scans: prop 183 flashed ~2 Hz (app-driven 0/1 writes) and prop 164
  cycled through status colours (3 green / 4 yellow / 5 orange / 6 red / 2 light
  blue / 1 blue) — tracking/distance feedback.
- We deliberately keep our static ring (183 = 0, state-coloured 164); the
  official flash/status cycling is cosmetic UX tied to tracking state.

## Live emitter probe (decisive for illumination semantics)
RGB/IR1 frame brightness deltas over ambient, all three work modes:

| prop | IR1 delta | RGB delta |
|---|---|---|
| 157 = 1 (flood) | ±5 (pattern-dominated) | **+4.9 consistently** |
| 192 = 4 + 239 = 1 | −0.03 … +3.0 (noise) | **+0.05 … +0.09 (nothing)** |

Conclusions:
- **Prop 157 is the only app-controllable emitter that reaches the RGB camera**
  (the RGB sensor responds to the flood through its IR response).
- **Props 192/239 produce no visible emission on FW 1.5.7** despite being
  accepted (readback confirms 4/1). The official app's "white texture LED"
  interpretation (and our Phase-0 guess) is wrong for this device; the pair is
  likely laser/projector current control written during capture events.
- The official app captures RGB keyframes under **ambient light** (never enables
  157). Dark-room RGB therefore needs our own flood pulse.

## Changes transferred to our software
1. `orbbec_family.rs::emitter_led_props` — single source of truth for the
   steady-state table (init + `set_emitter_state`):
   - `3 = active && !laser` (was: `active` — NIR emitter stayed on in laser mode)
   - `158 = laser` work-mode driven (was: `TrackingMode::Marker` driven)
   - `151 = laser`, `2020 = active`, `157 = 0`, `183 = 0`, `164` = state colour
   - props 192/239 removed from the table (inert; official keeps them 0)
2. `set_laser_enabled` — writes prop 158 only (was: 239 + 158; 239 is not a
   laser control).
3. `texture.rs::capture_pulsed_rgb_keyframe` — kept the prop-157 flood pulse
   (the original design was empirically correct), improved to a 430 ms hold
   (official capture-event width) + 3 frames for RGB auto-exposure settling.
   Blue laser state untouched (official captures RGB with the laser on).
4. `v4l2.rs::capture_frames` — now releases mmap buffers (`REQBUFS count=0`)
   after streaming: previously a second capture on the same fd failed with
   `EBUSY` on `S_FMT` (buffers still allocated). Found via the live LED test.
5. Constant renames to evidence-honest names: `PROP_WHITE_LED_LEVEL` →
   `PROP_AUX_LEVEL` (192), `PROP_WHITE_ILLUM_ENABLE` → `PROP_AUX_ENABLE` (239),
   with docs recording the probe results. `PROP_LASER_POWER` alias dropped
   (unused).

## Verification
- Unit test `emitter_led_props_match_official_policy` (scan-driver): asserts the
  table per mode and that 192/239 are never written in steady state.
- Live probe `led_emitter_probe`: the table above (reproducible).
- Live `led_pulse_test`: production keyframe path = 3.2× ambient brightness in
  a dark room (flood pulse works end-to-end through
  `capture_pulsed_rgb_keyframe`).
- `cargo check/test/clippy --workspace --all-targets`: green (21 test suites).

## Tools added
- `scan-app` example `led_emitter_probe`: per-work-mode emitter brightness
  matrix (IR1 + RGB) for prop 157 vs 192/239.
- `scan-app` example `led_pulse_test`: ambient vs production keyframe path.
- `/tmp/opencode/xu_trace.py` (streaming XU decoder for large usbmon captures;
  candidate for `tools/` if further captures are needed).
