//! Clean-room closed-loop Auto-Exposure (AE) controller for 3D structured-light and laser scanners.
//!
//! Computes a fast strided ROI brightness histogram from live IR frames and adjusts
//! sensor exposure time first (for minimum noise) and gain second, with:
//! - Marker-safe Blue Laser metering (excludes retroreflective `>= 245` marker peaks from
//!   stripe brightness and saturation ratio so markers never trigger exposure pullback).
//! - Minimum Blue Laser AE floor (`2000 µs`): prop 2026 is the combined emitter drive —
//!   below ~1600 the laser/NIR emitters stop projecting (live sweep 2026-12-08), so the
//!   AE must never pull the drive under the firing margin.
//! - Consecutive out-of-band persistence filter + `700 ms` settle cooldown so `PROP_LASER_EXPOSURE`
//!   is only written on genuine scene-brightness changes, avoiding mid-stream rolling-shutter
//!   tearing and stereo desync.

use std::time::{Duration, Instant};

use scan_api::{ExposureHint, ScanMode};

/// Hardware limits and current settings passed into an AE evaluation step.
#[derive(Debug, Clone, Copy)]
pub struct AeInput {
    pub scan_mode: ScanMode,
    /// True while actively scanning (laser/emitter active); false during armed preview.
    pub scanning: bool,
    pub exposure_us: u32,
    pub gain: u32,
    pub exposure_range_us: (u32, u32),
    pub ae_laser_range_us: (u32, u32),
    pub ae_nir_max_us: u32,
    pub gain_range: (u32, u32),
}

/// Recommended hardware exposure/gain update produced by [`AutoExposureController`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AeUpdate {
    pub exposure_us: u32,
    pub gain: u32,
}

/// Metering summary extracted from a single grayscale IR frame.
#[derive(Debug, Clone, Copy)]
pub struct FrameMeter {
    /// Representative signal brightness in `0.0..=255.0`, saturated pixels (250..=255)
    /// EXCLUDED so dense retro markers never read as overexposure.
    pub brightness: f32,
    /// Same percentile with saturated pixels folded into the 249 bucket: genuinely
    /// saturated laser lines become visible. The AE picks this view near its ceiling.
    pub brightness_folded: f32,
    /// Fraction (`0.0..=1.0`) of **whole-ROI** pixels at or near sensor saturation (`>= 250`).
    pub saturated_fraction: f32,
}

/// Stateful host-side closed-loop auto-exposure controller.
#[derive(Debug)]
pub struct AutoExposureController {
    last_update: Option<Instant>,
    min_interval: Duration,
    smoothed_brightness: Option<f32>,
    /// Consecutive out-of-band frames in the same direction (`+N` brighten, `-N` darken).
    out_of_band_streak: i8,
}

impl Default for AutoExposureController {
    fn default() -> Self {
        Self::new()
    }
}

impl AutoExposureController {
    /// Cooldown between hardware XU/V4L2 exposure writes in active Blue Laser scanning.
    /// Long enough to avoid periodic mid-scan hunting/settle microfreezes while panning.
    pub const DEFAULT_COOLDOWN_MS: u64 = 4000;

    /// Fast cooldown during armed preview (no fusion running, so rapid convergence is safe).
    pub const ARMED_PREVIEW_COOLDOWN_MS: u64 = 600;

    /// Cooldown during active NIR scanning (30 fps GREY V4L2 exposure transitions cleanly).
    pub const NIR_SCAN_COOLDOWN_MS: u64 = 1500;

    /// Consecutive out-of-band evaluations required before issuing a hardware write in Blue Laser scan
    /// (~240 ms at 50 fps so transient reflections/motion never trigger XU writes).
    pub const REQUIRED_STREAK: i8 = 12;

    /// Shorter persistence streak during armed preview (~130 ms at 30 fps).
    pub const ARMED_PREVIEW_STREAK: i8 = 4;

    /// Persistence streak during active NIR scanning (~260 ms at 30 fps).
    pub const NIR_SCAN_STREAK: i8 = 8;

    /// Minimum auto-exposure floor in Blue Laser mode. Prop 2026 is the combined emitter
    /// drive (SDK: `combined_exposure_and_laser_current`): a live sweep on FW 1.5.7
    /// (2026-12-08) showed the laser is dark at 1200 (3 px >200) and healthy at 2403
    /// (2615 px >200), with emission failing entirely below ~1600. Note: AE no longer
    /// WRITES exposure in laser mode at all — any mid-session 2026 write re-latches
    /// the emitter subsystem and permanently dims the laser to ~22% (Q1-Q3/R1q/R2q).
    /// The floor still guards the explicit writers (TUI brightness keys, driver ctrl
    /// thread) so a manual pull-down can never kill the emitters.
    pub const BLUE_LASER_MIN_AE_US: u32 = 2000;

    /// Maximum safe auto-exposure ceiling in 50 fps Blue Laser mode. On Raptor FW 1.4.8 at
    /// 50 fps (`1920x1200` RLE), pushing `PROP_LASER_EXPOSURE` to `3000–3125 µs` triggers
    /// spontaneous MX6600 IR1 DMA horizontal readout wrapping; capping AE at `2400 µs` keeps
    /// DMA rock-solid and escalates sensor `gain` cleanly for dark surfaces instead.
    pub const BLUE_LASER_MAX_AE_US: u32 = 2400;

    /// Maximum auto-exposure ceiling in NIR mode (matches Raptor's V4L2 `exposure_time_absolute`
    /// hardware limit of `3000 µs`; darker scenes escalate sensor `gain` cleanly above this).
    pub const NIR_MAX_AE_US: u32 = 3000;

    pub fn new() -> Self {
        Self {
            last_update: None,
            min_interval: Duration::from_millis(Self::DEFAULT_COOLDOWN_MS),
            smoothed_brightness: None,
            out_of_band_streak: 0,
        }
    }

    /// Reset temporal smoothing, streak, and cooldown (call on mode change, scan start, or AE re-enable).
    pub fn reset(&mut self) {
        self.last_update = None;
        self.smoothed_brightness = None;
        self.out_of_band_streak = 0;
    }

    /// Evaluate one grayscale IR frame and return a new `(exposure_us, gain)` if an
    /// adjustment is persistently warranted and outside the cooldown window.
    pub fn evaluate(
        &mut self,
        gray8: &[u8],
        width: u32,
        height: u32,
        input: AeInput,
        now: Instant,
    ) -> Option<AeUpdate> {
        if width < 8 || height < 8 || gray8.len() < (width as usize) * (height as usize) {
            return None;
        }
        let is_blue = matches!(
            input.scan_mode,
            ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines
        );
        // AE ceilings are needed before metering: which brightness view wins (saturated
        // pixels excluded vs folded) depends on how close the current settings are to them.
        let (raw_exp_min, raw_exp_max) = input.exposure_range_us;
        let (gain_min, raw_gain_max) = input.gain_range;
        if raw_exp_min >= raw_exp_max {
            return None;
        }
        let (ae_laser_min, ae_laser_max) = input.ae_laser_range_us;
        let exp_max = if is_blue {
            raw_exp_max.min(ae_laser_max).max(raw_exp_min)
        } else {
            raw_exp_max.min(input.ae_nir_max_us).max(raw_exp_min)
        };
        let gain_max = if is_blue && !input.scanning {
            gain_min
        } else {
            raw_gain_max.max(gain_min)
        };
        let near_ceiling = is_blue
            && (input.exposure_us as f32 >= 0.9 * exp_max as f32
                || input.gain as f32 >= 0.9 * gain_max as f32);
        let cooldown = if !input.scanning {
            Duration::from_millis(Self::ARMED_PREVIEW_COOLDOWN_MS)
        } else if !is_blue {
            Duration::from_millis(Self::NIR_SCAN_COOLDOWN_MS)
        } else {
            self.min_interval
        };
        if let Some(prev) = self.last_update
            && now.duration_since(prev) < cooldown
        {
            return None;
        }

        let meter = meter_ir_frame(gray8, width, height, input.scan_mode, input.scanning);
        // At/near the AE ceiling the folded view wins: saturated laser lines must be seen
        // so the controller can darken (the excluded view reads the dark background
        // forever and the controller only ever increased — live runaway 2026-12-20).
        let metered = if near_ceiling {
            meter.brightness_folded
        } else {
            meter.brightness
        };
        let alpha = 0.35;
        let brightness = match self.smoothed_brightness {
            Some(prev) => prev * (1.0 - alpha) + metered * alpha,
            None => metered,
        };
        self.smoothed_brightness = Some(brightness);

        let (target, deadband, sat_limit) = match input.scan_mode {
            // Blue laser (both ArmedPreview and active Scanning have the 7 blue laser lines ON):
            // meter non-saturated 98th percentile of ROI so bright laser stripes / markers never
            // trick ArmedPreview into firing PROP_LASER_EXPOSURE 80 ms after STREAMON.
            ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines => {
                (165.0f32, 75.0f32, 0.08f32)
            }
            // NIR structured light: keep speckle pattern well-exposed even on narrow foreground objects.
            ScanMode::NirStructuredLight | ScanMode::NirBinned => (145.0f32, 28.0f32, 0.025f32),
        };

        let is_saturated = meter.saturated_fraction > sat_limit;
        let in_deadband = (brightness - target).abs() <= deadband;
        if in_deadband && !is_saturated {
            self.out_of_band_streak = 0;
            return None;
        }

        let dir: i8 = if is_saturated || brightness > target {
            -1
        } else {
            1
        };
        if self.out_of_band_streak.signum() == dir {
            self.out_of_band_streak = self.out_of_band_streak.saturating_add(dir);
        } else {
            self.out_of_band_streak = dir;
        }
        let required_streak = if is_blue {
            Self::REQUIRED_STREAK
        } else if !input.scanning {
            Self::ARMED_PREVIEW_STREAK
        } else {
            Self::NIR_SCAN_STREAK
        };
        if self.out_of_band_streak.abs() < required_streak {
            return None;
        }

        let exp_min = if is_blue {
            raw_exp_min.max(ae_laser_min).min(raw_exp_max)
        } else {
            raw_exp_min
        };
        // Cap AE exposure at the scanner profile's safe hardware ceiling (e.g. 3000 µs on
        // 50 fps Raptor); darker objects escalate sensor `gain` cleanly above this.
        let exp_max = if is_blue {
            raw_exp_max.min(ae_laser_max).max(exp_min)
        } else {
            raw_exp_max.min(input.ae_nir_max_us).max(exp_min)
        };
        let gain_max = if is_blue {
            // Laser-line extraction dies with sensor gain: the adaptive line threshold
            // rises with the amplified background and the thin lines vanish (live:
            // gain 1000 → 1082 pts, gain 3100 → ~10 pts, working-distance graph garbage).
            // Laser brightness is exposure-controlled only — gain stays pinned.
            gain_min
        } else if !input.scanning {
            gain_min
        } else {
            raw_gain_max.max(gain_min)
        };

        let base_gain = gain_min.max(1) as f32;
        let cur_exp = input.exposure_us.clamp(raw_exp_min, raw_exp_max) as f32;
        let cur_gain = input.gain.clamp(gain_min, raw_gain_max.max(gain_min)) as f32;
        let cur_total = cur_exp * (cur_gain / base_gain);

        let step_ratio = if is_saturated {
            let excess = (meter.saturated_fraction - sat_limit).clamp(0.0, 0.5);
            (0.80 - excess * 0.35).clamp(0.65, 0.85)
        } else {
            let desired_ratio = target / brightness.max(15.0);
            let damped = 1.0 + (desired_ratio - 1.0) * 0.35;
            damped.clamp(0.65, 1.55)
        };

        let max_total = (exp_max as f32) * (gain_max.max(1) as f32 / base_gain);
        let new_total = (cur_total * step_ratio).clamp(exp_min as f32, max_total);

        let (new_exp, new_gain) =
            split_exposure_and_gain(new_total, exp_min, exp_max, gain_min, gain_max);

        // Require a meaningful relative change (>= 12% or 150 µs) before perturbing hardware.
        let exp_min_delta = (input.exposure_us / 8).max(150);
        let exp_changed = new_exp.abs_diff(input.exposure_us) >= exp_min_delta
            || (new_exp == exp_min && input.exposure_us != exp_min)
            || (new_exp == exp_max && input.exposure_us != exp_max);
        let gain_changed = new_gain.abs_diff(input.gain) >= 200
            || (new_gain == gain_min && input.gain != gain_min);

        if !exp_changed && !gain_changed {
            self.out_of_band_streak = 0;
            return None;
        }

        let final_exp = if exp_changed {
            new_exp
        } else {
            input.exposure_us
        };
        let final_gain = if gain_changed { new_gain } else { input.gain };
        if final_exp == input.exposure_us && final_gain == input.gain {
            self.out_of_band_streak = 0;
            return None;
        }

        self.last_update = Some(now);
        self.out_of_band_streak = 0;
        Some(AeUpdate {
            exposure_us: final_exp,
            gain: final_gain,
        })
    }

    /// One-shot metering (Pentax Green Button): immediately compute optimal `(exposure_us, gain)`
    /// from the current live IR frame without waiting for multi-frame streaks or cooldowns.
    pub fn meter_one_shot(
        gray8: &[u8],
        width: u32,
        height: u32,
        input: AeInput,
    ) -> Option<AeUpdate> {
        if width < 8 || height < 8 || gray8.len() < (width as usize) * (height as usize) {
            return None;
        }
        let (raw_exp_min, raw_exp_max) = input.exposure_range_us;
        let (gain_min, raw_gain_max) = input.gain_range;
        if raw_exp_min >= raw_exp_max {
            return None;
        }
        let is_blue = matches!(
            input.scan_mode,
            ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines
        );
        let (ae_laser_min, ae_laser_max) = input.ae_laser_range_us;
        let exp_min = if is_blue {
            raw_exp_min.max(ae_laser_min).min(raw_exp_max)
        } else {
            raw_exp_min
        };
        let exp_max = if is_blue {
            raw_exp_max.min(ae_laser_max).max(exp_min)
        } else {
            raw_exp_max.min(input.ae_nir_max_us).max(exp_min)
        };
        let gain_max = if is_blue {
            // Gain pinned in laser mode — see `evaluate` (line extraction dies with gain).
            gain_min
        } else {
            raw_gain_max.max(gain_min)
        };

        let meter = meter_ir_frame(gray8, width, height, input.scan_mode, input.scanning);
        // Same two-view selection as `evaluate`: near the AE ceiling the folded view wins
        // so saturated laser lines trigger darkening instead of more boost.
        let near_ceiling = is_blue
            && (input.exposure_us as f32 >= 0.9 * exp_max as f32
                || input.gain as f32 >= 0.9 * gain_max as f32);
        let meter_brightness = if near_ceiling {
            meter.brightness_folded
        } else {
            meter.brightness
        };
        let (target, sat_limit) = match (input.scan_mode, input.scanning) {
            (ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines, _) => (165.0f32, 0.08f32),
            (ScanMode::NirStructuredLight | ScanMode::NirBinned, _) => (145.0f32, 0.025f32),
        };

        let base_gain = gain_min.max(1) as f32;
        let cur_exp = input.exposure_us.clamp(raw_exp_min, raw_exp_max) as f32;
        let cur_gain = input.gain.clamp(gain_min, gain_max) as f32;
        let cur_total = cur_exp * (cur_gain / base_gain);

        let ratio = if meter.saturated_fraction > sat_limit {
            let excess = (meter.saturated_fraction - sat_limit).clamp(0.0, 0.5);
            (0.65 - excess * 0.5).clamp(0.35, 0.70)
        } else {
            (target / meter_brightness.max(12.0)).clamp(0.25, 4.0)
        };

        let max_total = (exp_max as f32) * (gain_max.max(1) as f32 / base_gain);
        let new_total = (cur_total * ratio).clamp(exp_min as f32, max_total);
        let (exposure_us, gain) =
            split_exposure_and_gain(new_total, exp_min, exp_max, gain_min, gain_max);
        Some(AeUpdate { exposure_us, gain })
    }
}

/// Split combined sensitivity (`exposure_us * gain / gain_min`) into exposure first,
/// escalating gain only after exposure reaches `exp_max`. Gain is quantized to 100-unit steps.
fn split_exposure_and_gain(
    total: f32,
    exp_min: u32,
    exp_max: u32,
    gain_min: u32,
    gain_max: u32,
) -> (u32, u32) {
    if gain_max <= gain_min || total <= exp_max as f32 {
        let exp = (total.round() as u32).clamp(exp_min, exp_max);
        (exp, gain_min)
    } else {
        let raw_gain = (gain_min.max(1) as f32) * (total / (exp_max as f32));
        // Round to 100-unit V4L2 step.
        let stepped = ((raw_gain / 100.0).round() as u32) * 100;
        let gain = stepped.clamp(gain_min, gain_max);
        (exp_max, gain)
    }
}

/// Classify a live IR frame into an operator exposure hint (`TooDark` / `Optimal` / `TooBright`).
pub fn classify_exposure_hint(
    gray8: &[u8],
    width: u32,
    height: u32,
    scan_mode: ScanMode,
    scanning: bool,
) -> ExposureHint {
    if width < 8 || height < 8 || gray8.len() < (width as usize) * (height as usize) {
        return ExposureHint::Optimal;
    }
    let meter = meter_ir_frame(gray8, width, height, scan_mode, scanning);
    let (low, high, sat_limit) = match scan_mode {
        ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines => (85.0f32, 238.0f32, 0.05f32),
        ScanMode::NirStructuredLight | ScanMode::NirBinned => (95.0f32, 220.0f32, 0.025f32),
    };
    if meter.saturated_fraction > sat_limit || meter.brightness > high {
        ExposureHint::TooBright
    } else if meter.brightness < low {
        ExposureHint::TooDark
    } else {
        ExposureHint::Optimal
    }
}

/// Fast strided central-ROI histogram metering tailored to Blue Laser vs NIR frames.
pub fn meter_ir_frame(
    gray8: &[u8],
    width: u32,
    height: u32,
    scan_mode: ScanMode,
    _scanning: bool,
) -> FrameMeter {
    let w = width as usize;
    let h = height as usize;
    let x0 = (w * 15) / 100;
    let x1 = ((w * 85) / 100).max(x0 + 1).min(w);
    let y0 = (h * 15) / 100;
    let y1 = ((h * 85) / 100).max(y0 + 1).min(h);
    let stride = 4usize;

    let mut hist = [0u32; 256];
    let mut total_samples = 0u32;
    for y in (y0..y1).step_by(stride) {
        let row = &gray8[y * w..y * w + w];
        for &v in row[x0..x1].iter().step_by(stride) {
            hist[v as usize] += 1;
            total_samples += 1;
        }
    }
    if total_samples == 0 {
        return FrameMeter {
            brightness: 0.0,
            brightness_folded: 0.0,
            saturated_fraction: 0.0,
        };
    }

    let sat_count: u32 = hist[250..=255].iter().sum();
    // Always measure saturation relative to the whole ROI so tiny retroreflective markers
    // (< 0.5% of ROI) never look like frame-wide overexposure.
    let saturated_fraction = sat_count as f32 / total_samples as f32;
    let non_sat_total = total_samples.saturating_sub(sat_count);

    match scan_mode {
        ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines => {
            // Two views of the histogram: `brightness` excludes saturated pixels (250..=255)
            // so dense retro markers never read as overexposure; `brightness_folded` folds
            // them into the 249 bucket so genuinely saturated LASER LINES become visible.
            // The caller picks by exposure state: at/near the AE ceiling the folded view
            // must win (the decrease path needs brightness > 240, unreachable when the
            // lines saturate and are dropped — live runaway 2026-12-20); mid-range the
            // excluded view wins (dense markers + dim stripes must boost, not darken).
            let mut folded = hist;
            folded[249] += sat_count;
            let brightness = percentile_from_hist(&hist[..250], non_sat_total, 0.98);
            let brightness_folded = percentile_from_hist(&folded[..250], total_samples, 0.98);
            FrameMeter {
                brightness,
                brightness_folded,
                saturated_fraction,
            }
        }
        ScanMode::NirStructuredLight | ScanMode::NirBinned => {
            // 98th percentile of ROI meters narrow foreground objects accurately even against a
            // dark background without blowing them out to saturation.
            let brightness = percentile_from_hist(&hist, total_samples, 0.98);
            FrameMeter {
                brightness,
                brightness_folded: brightness,
                saturated_fraction,
            }
        }
    }
}

fn percentile_from_hist(hist: &[u32], total: u32, p: f32) -> f32 {
    if total == 0 {
        return 0.0;
    }
    let rank = ((total as f32) * p.clamp(0.0, 1.0)).ceil() as u32;
    let target = rank.max(1);
    let mut acc = 0u32;
    for (i, &c) in hist.iter().enumerate() {
        acc += c;
        if acc >= target {
            return i as f32;
        }
    }
    (hist.len().saturating_sub(1)) as f32
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_frame(
        w: u32,
        h: u32,
        bg: u8,
        stripe_val: u8,
        stripe_rows: std::ops::Range<u32>,
    ) -> Vec<u8> {
        let mut buf = vec![bg; (w * h) as usize];
        for y in stripe_rows {
            if y < h {
                let start = (y * w) as usize;
                buf[start..start + w as usize].fill(stripe_val);
            }
        }
        buf
    }

    fn base_input(scan_mode: ScanMode, scanning: bool, exp: u32, gain: u32) -> AeInput {
        AeInput {
            scan_mode,
            scanning,
            exposure_us: exp,
            gain,
            exposure_range_us: (100, 12000),
            ae_laser_range_us: (
                AutoExposureController::BLUE_LASER_MIN_AE_US,
                AutoExposureController::BLUE_LASER_MAX_AE_US,
            ),
            ae_nir_max_us: AutoExposureController::NIR_MAX_AE_US,
            gain_range: (1000, 15000),
        }
    }

    #[test]
    fn saturated_laser_lines_must_darken_not_ramp_forever() {
        // Thin fully-saturated laser lines (~1.5% of the ROI) on a dark background: the
        // metered p98 must SEE the saturation so the AE darkens. With the old metering
        // (saturated pixels excluded from the p98) the meter read the dark background
        // forever and the controller only ever increased — the live runaway to
        // exposure 3000 µs / gain 15000 with pts=0 (2026-12-20).
        let frame = make_frame(320, 200, 30, 255, 100..103);
        let meter = meter_ir_frame(&frame, 320, 200, ScanMode::BlueLaser7Line, true);
        assert!(
            meter.brightness_folded > 240.0,
            "folded view must see the saturated lines as overexposed, got brightness {:.1}",
            meter.brightness_folded
        );

        // Controller level: stuck at the AE ceiling, the same overexposed frame must
        // produce a DARKENING update instead of being ignored forever.
        let mut ae = AutoExposureController::new();
        let input = base_input(ScanMode::BlueLaser7Line, true, 3000, 15000);
        let upd = eval_streak(&mut ae, &frame, 320, 200, input, Instant::now())
            .expect("overexposed frame at the AE ceiling must still darken");
        assert!(
            upd.gain < 15000 || upd.exposure_us < 3000,
            "update must darken, got exp={} gain={}",
            upd.exposure_us,
            upd.gain
        );
    }

    #[test]
    fn laser_mode_pins_gain_at_minimum_even_when_dark() {
        // At the exposure ceiling (3000 µs) a dark frame must NOT escalate sensor gain:
        // the adaptive laser-line threshold rises with the amplified background and the
        // thin lines vanish from extraction (live: gain 1000 → 1082 pts, gain 3100 → ~10
        // pts, working-distance graph garbage). Laser brightness is exposure-controlled
        // only — gain stays pinned at the minimum in blue-laser mode.
        let mut ae = AutoExposureController::new();
        let frame = vec![10u8; 320 * 200];
        let input = base_input(ScanMode::BlueLaser7Line, true, 3000, 1000);
        if let Some(upd) = eval_streak(&mut ae, &frame, 320, 200, input, Instant::now()) {
            assert!(
                upd.gain <= 1000,
                "gain must stay pinned at the minimum in laser mode, got {}",
                upd.gain
            );
            assert!(upd.exposure_us <= 3000);
        }
        // If nothing can change (exposure at cap, gain pinned), holding steady is correct.
    }

    #[test]
    fn nir_mode_respects_profile_ae_nir_max_us() {
        let mut ae = AutoExposureController::new();
        let frame = vec![20u8; 640 * 400];
        let mut input = base_input(ScanMode::NirStructuredLight, true, 3000, 1000);
        input.exposure_range_us = (120, 5000);
        input.ae_nir_max_us = 5000;
        let upd = eval_streak(&mut ae, &frame, 640, 400, input, Instant::now())
            .expect("dim NIR frame should raise exposure above 3000 us when profile allows 5000 us");
        assert!(upd.exposure_us > 3000 && upd.exposure_us <= 5000);
        assert_eq!(upd.gain, 1000);
    }

    /// Feed up to `REQUIRED_STREAK` frames spaced by 20 ms and return the first emitted update.
    fn eval_streak(
        ae: &mut AutoExposureController,
        frame: &[u8],
        w: u32,
        h: u32,
        input: AeInput,
        t0: Instant,
    ) -> Option<AeUpdate> {
        for i in 0..AutoExposureController::REQUIRED_STREAK {
            if let Some(upd) = ae.evaluate(
                frame,
                w,
                h,
                input,
                t0 + Duration::from_millis((i as u64) * 20),
            ) {
                return Some(upd);
            }
        }
        None
    }

    #[test]
    fn laser_mode_holds_steady_in_deadband_even_with_saturated_markers() {
        let mut ae = AutoExposureController::new();
        // Dark background (5), normal laser stripes at 165 (~8% of ROI), plus bright
        // retroreflective markers at 255 occupying < 1% of the ROI -> p98 == 165.
        let mut frame = make_frame(320, 200, 5, 165, 90..102);
        for my in 115..121 {
            for mx in (80..200).step_by(40) {
                for dx in 0..4 {
                    frame[(my * 320 + mx + dx) as usize] = 255;
                }
            }
        }
        let t0 = Instant::now();
        let upd = eval_streak(
            &mut ae,
            &frame,
            320,
            200,
            base_input(ScanMode::BlueLaser7Line, true, 2400, 1000),
            t0,
        );
        assert!(
            upd.is_none(),
            "saturated markers must not trigger exposure pullback, got {upd:?}"
        );
    }

    #[test]
    fn laser_mode_ignores_dense_turntable_markers_and_boosts_dim_stripes() {
        let mut ae = AutoExposureController::new();
        // Dark matte turntable (5), dim laser stripes at 45 (~6% of ROI), plus dense
        // retro-reflective markers at 255 occupying ~4% of ROI (> 2%, which used to make
        // raw p98 == 255 and crush exposure!).
        let mut frame = make_frame(320, 200, 5, 45, 90..98);
        for y in 110..118 {
            for x in 80..220 {
                frame[(y * 320 + x) as usize] = 255;
            }
        }
        let t0 = Instant::now();
        let upd = eval_streak(
            &mut ae,
            &frame,
            320,
            200,
            base_input(ScanMode::BlueLaser7Line, true, 1800, 1000),
            t0,
        )
        .expect("dim stripes must boost exposure even with 4% saturated markers");
        assert!(
            upd.exposure_us > 1800,
            "expected exposure increase, got {upd:?}"
        );
    }

    #[test]
    fn laser_mode_increases_exposure_when_stripes_dim() {
        let mut ae = AutoExposureController::new();
        let frame = make_frame(320, 200, 4, 55, 90..102);
        let t0 = Instant::now();
        let upd = eval_streak(
            &mut ae,
            &frame,
            320,
            200,
            base_input(ScanMode::BlueLaser7Line, true, 1600, 1000),
            t0,
        )
        .expect("dim stripes should increase exposure after streak");
        assert!(upd.exposure_us > 1600);
        assert_eq!(upd.gain, 1000);
    }

    #[test]
    fn laser_mode_reduces_exposure_on_widespread_glare_but_keeps_floor() {
        let mut ae = AutoExposureController::new();
        // Large clipped glare region (> 10% of ROI at 255).
        let frame = make_frame(320, 200, 4, 255, 60..140);
        let t0 = Instant::now();
        let upd = eval_streak(
            &mut ae,
            &frame,
            320,
            200,
            base_input(ScanMode::BlueLaser7Line, true, 3000, 1000),
            t0,
        )
        .expect("widespread glare should reduce exposure");
        assert!(upd.exposure_us < 3000);
        assert!(
            upd.exposure_us >= AutoExposureController::BLUE_LASER_MIN_AE_US,
            "blue laser AE must not drop below the emitter firing floor, got {}",
            upd.exposure_us
        );
    }

    #[test]
    fn escalates_gain_only_after_exposure_hits_max() {
        // LASER MODE: gain is PINNED at the minimum (line extraction dies with gain —
        // see `evaluate`). At the exposure ceiling a dark frame holds steady: the AE
        // must not escalate gain into the line-destruction zone.
        let mut ae = AutoExposureController::new();
        let frame = make_frame(320, 200, 4, 50, 90..102);
        let t0 = Instant::now();
        let upd = eval_streak(
            &mut ae,
            &frame,
            320,
            200,
            base_input(
                ScanMode::BlueLaser7Line,
                true,
                AutoExposureController::BLUE_LASER_MAX_AE_US,
                1000,
            ),
            t0,
        );
        if let Some(upd) = upd {
            assert_eq!(
                upd.exposure_us,
                AutoExposureController::BLUE_LASER_MAX_AE_US
            );
            assert!(
                upd.gain <= 1000,
                "laser-mode gain must stay pinned, got {}",
                upd.gain
            );
        }
        // Holding steady (None) at exposure ceiling + pinned gain is also correct.
    }

    #[test]
    fn reduces_gain_before_exposure_when_overexposed() {
        let mut ae = AutoExposureController::new();
        let frame = make_frame(320, 200, 4, 255, 60..140);
        let t0 = Instant::now();
        let upd = eval_streak(
            &mut ae,
            &frame,
            320,
            200,
            base_input(
                ScanMode::BlueLaser7Line,
                true,
                AutoExposureController::BLUE_LASER_MAX_AE_US,
                4000,
            ),
            t0,
        )
        .expect("overexposed frame with high gain should reduce gain first");
        assert_eq!(
            upd.exposure_us,
            AutoExposureController::BLUE_LASER_MAX_AE_US
        );
        assert!(upd.gain < 4000);
    }

    #[test]
    fn requires_persistence_and_respects_cooldown() {
        let mut ae = AutoExposureController::new();
        let frame = make_frame(320, 200, 4, 50, 90..102);
        let t0 = Instant::now();
        let inp = base_input(ScanMode::BlueLaser7Line, true, 2000, 1000);
        // Frames before reaching REQUIRED_STREAK must not trigger a hardware write.
        for i in 0..(AutoExposureController::REQUIRED_STREAK - 1) {
            assert!(
                ae.evaluate(
                    &frame,
                    320,
                    200,
                    inp,
                    t0 + Duration::from_millis((i as u64) * 20)
                )
                .is_none()
            );
        }
        // Final frame of the streak triggers the update.
        let trigger_t =
            t0 + Duration::from_millis(((AutoExposureController::REQUIRED_STREAK - 1) as u64) * 20);
        let first = ae
            .evaluate(&frame, 320, 200, inp, trigger_t)
            .expect("persistent dim frames should trigger update");

        // During 1200 ms cooldown, even a full streak is skipped.
        let too_soon = eval_streak(
            &mut ae,
            &frame,
            320,
            200,
            base_input(ScanMode::BlueLaser7Line, true, first.exposure_us, 1000),
            trigger_t + Duration::from_millis(400),
        );
        assert!(too_soon.is_none(), "must skip during settle cooldown");

        // After cooldown, a new persistent streak can update again. The exposure is
        // lowered first so the streak has room below the 2400 µs ceiling (at the cap
        // with pinned laser gain, holding steady is the correct no-op).
        let after = eval_streak(
            &mut ae,
            &frame,
            320,
            200,
            base_input(
                ScanMode::BlueLaser7Line,
                true,
                first.exposure_us.min(1500),
                1000,
            ),
            trigger_t + Duration::from_millis(AutoExposureController::DEFAULT_COOLDOWN_MS + 200),
        );
        assert!(after.is_some(), "should update again after cooldown");
    }

    #[test]
    fn nir_mode_meters_speckle_percentile() {
        let mut ae = AutoExposureController::new();
        let dim = vec![50u8; 320 * 200];
        let t0 = Instant::now();
        let upd = eval_streak(
            &mut ae,
            &dim,
            320,
            200,
            base_input(ScanMode::NirStructuredLight, true, 2000, 1000),
            t0,
        )
        .expect("dim NIR frame should raise exposure");
        assert!(upd.exposure_us > 2000);
        assert!(upd.exposure_us <= AutoExposureController::NIR_MAX_AE_US);
    }

    #[test]
    fn nir_mode_pulls_back_overexposed_narrow_foreground_object() {
        let mut ae = AutoExposureController::new();
        // Narrow blown-out object occupying ~4% of the central ROI against a dark background.
        let frame = make_frame(320, 200, 12, 255, 155..165);
        let t0 = Instant::now();
        let upd = eval_streak(
            &mut ae,
            &frame,
            320,
            200,
            base_input(ScanMode::NirStructuredLight, false, 3000, 2000),
            t0,
        )
        .expect("blown-out narrow NIR object should reduce sensitivity");
        assert!(
            upd.gain < 2000 || upd.exposure_us < 3000,
            "expected pullback, got {upd:?}"
        );
    }

    #[test]
    fn nir_mode_caps_exposure_at_v4l2_limit_and_escalates_gain() {
        let mut ae = AutoExposureController::new();
        let dim = vec![40u8; 320 * 200];
        let t0 = Instant::now();
        let upd = eval_streak(
            &mut ae,
            &dim,
            320,
            200,
            base_input(ScanMode::NirStructuredLight, true, 3000, 1000),
            t0,
        )
        .expect("dim NIR frame at 3000 us ceiling should escalate gain");
        assert_eq!(upd.exposure_us, AutoExposureController::NIR_MAX_AE_US);
        assert!(upd.gain > 1000);
    }
}
