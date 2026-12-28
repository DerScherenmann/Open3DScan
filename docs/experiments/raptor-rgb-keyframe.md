# Draft PR: measure whether the Raptor can take a color keyframe between laser scans

**Status:** feasibility experiment, not a feature flag. Target: first-generation CR-Scan Raptor, FW 1.5.9, USB 3. No change to production RGB policy. The first useful result would be one correctly positioned ambient-light color image while the scanner and object are stationary. Do not promise continuous color or a particular switching rate.

## Timing and hardware evidence

| Quantity | Evidence | What it does not tell us |
| --- | --- | --- |
| Laser stereo: 1920×1200 at 50 Hz | 20 ms nominal pair interval, `crates/scan-driver/profiles/orbbec_scanners.toml` | Not the laser pulse width or available dark time. |
| RGB request: 1280×800 YUYV at 30 Hz | 33.3 ms nominal interval; 2,048,000 bytes per frame, `OrbbecSession` RGB worker | Not the actual exposure time, phase, or startup latency. |
| Stop request to backend Ready | Six local marker runs: 70, 70, 81, 81, 111, 131 ms sorted; median 81 ms. Controls 152, 151, 158 and 2020 read zero after release. | Includes session teardown and polling. Neither optical off latency nor an off/on cycle. |
| Work-mode settle delay | Driver waits 360 ms after changing work mode (18 nominal stereo intervals). | Configured delay, not a measured LED switching time. Avoid a full mode switch per frame. |

`crates/scan-driver/src/drivers/orbbec_family.rs`: `rgb_capture_policy` rejects continuous RGB during LaserLines. Previous A/B/A testing saw missing stripes or corrupted IR **even without relying on white illumination**. The mechanism is unknown. A separate host queue alone cannot fix a device-side conflict. Starting RGB for just one frame could cause the same fault.

`crates/scan-driver/src/transport/orbbec_xu.rs`: 152 is laser enable, 151 strobe, 158 blue marker mode, 157 IR LED enable, 192 white texture LEDs, 2020 stream sync. `set_laser_enabled(false)` restores the configured marker mode, so it does not guarantee a dark frame. Pause returns to illuminated aiming preview. Neither is a substitute for verified disarm. The marker switch is binary; no verified intensity or frame-trigger control. No optical switching latency has been measured.

## Proposed experiment (separate PR)

1. **Baseline A.** Use an opt-in, time-bounded diagnostic, no competing app, supervised safe target, fixed scanner, textured nonreflective color chart and visible markers. Record a laser-only reference with fixed exposure/gain. Log firmware, negotiated formats and timestamps, stripe counts, marker pose, valid stereo pairs, queue drops, rejected payloads, unpaired frames and skipped fusion. Keep raw failures; counts overlap.
2. **Isolated RGB B.** Freeze fusion and retain the last quality-checked pose. Stop and confirm emitter shutdown. With IR streaming stopped and ambient light only, try opening the RGB node on its own. Record STREAMON to first complete, correctly exposed frame, any warm-up frames, timestamp flags and STREAMOFF duration. Reject errored buffers, stale data and incorrect lengths. Save one original frame plus timing, calibration identity and capture phase. Do not label it synchronized stereo or fill a missing continuous RGB stream in the integrity report.
3. **Recovery A.** Close RGB before restoring the original laser configuration. Require fresh stereo, normal stripe counts and a verified pose consistent with the pre-stop view before resuming fusion. Check RGB intrinsics at the negotiated resolution, IR-to-RGB extrinsics, occlusion and chart reprojection. Reject the keyframe on motion or uncertain pose; do not extend the live RGB age gate to force a match. If recovery requires a reconnect, terminate the experiment.
4. **Only if the isolated sequence works:** measure blue illumination and laser transitions independently with a synchronized optical sensor observing the diffuse target. Record request, acknowledgement, optical edge, first clean exposure and first stable stereo pair separately for each direction. Report median, p95 and worst case across repeated trials. Host receipt timestamps are not exposure timestamps. Do not use rapid host-side property toggles as a substitute for firmware frame synchronization.

## Decision and acceptance

- Compare repeated A/B/A cycles against equal-duration A/A controls. Separate intentional downtime from lost pairs during active scanning. Report usable RGB yield, pose/reprojection error, gap to resumed tracking, queue pressure and invalid frames by camera. A single clean run is not evidence of reliability.
- Stop, cancellation, timeout, lost USB and partial initialization must close streams, attempt shutdown and surface unconfirmed shutdown. No firmware writes, unknown property probes, changes to laser power or automatic retries after a fault.
- **Go for paused keyframes** only if valid color and repeatable recovery are demonstrated without worsening active-scan losses or admitting uncertain poses. Otherwise use a separate registered texture pass. **No-go for moving interleaved capture** without proven exposure synchronization and repeatable clean IR recovery. Keep the existing guard and regression tests in either case.
