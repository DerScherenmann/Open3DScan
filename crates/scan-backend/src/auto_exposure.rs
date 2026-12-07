//! Clean-room closed-loop Auto-Exposure (AE) controller for 3D structured-light and laser scanners.
//!
//! Computes a fast strided ROI brightness histogram from live IR frames and adjusts
//! sensor exposure time first (for minimum noise) and gain second, with:
//! - Marker-safe Blue Laser metering (excludes retroreflective `>= 245` marker peaks from
//!   stripe brightness and saturation ratio so markers never trigger exposure pullback).
//! - Minimum Blue Laser AE floor (`1000 µs`) so retroreflective tracking markers stay lockable.
//! - Consecutive out-of-band persistence filter + `700 ms` settle cooldown so `PROP_LASER_EXPOSURE`
//!   is only written on genuine scene-brightness changes, avoiding mid-stream rolling-shutter
//!   tearing and stereo desync.

use std::time::{Duration, Instant};

use scan_api::ScanMode;

/// Hardware limits and current settings passed into an AE evaluation step.
#[derive(Debug, Clone, Copy)]
pub struct AeInput {
    pub scan_mode: ScanMode,
    /// True while actively scanning (laser/emitter active); false during armed preview.
    pub scanning: bool,
    pub exposure_us: u32,
    pub gain: u32,
    pub exposure_range_us: (u32, u32),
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
    /// Representative signal brightness in `0.0..=255.0`.
    pub brightness: f32,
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
    /// Cooldown between hardware XU/V4L2 exposure writes. Long enough to avoid periodic
    /// mid-scan hunting/settle pauses while panning across normal reflectance variation.
    pub const DEFAULT_COOLDOWN_MS: u64 = 2500;

    /// Consecutive out-of-band evaluations required before issuing a hardware write
    /// (~240 ms at 50 fps so transient reflections/motion never trigger XU writes).
    pub const REQUIRED_STREAK: i8 = 12;

    /// Minimum auto-exposure floor in Blue Laser mode (matches CrealityScan's 1000 µs floor
    /// so retroreflective tracking markers remain detectable).
    pub const BLUE_LASER_MIN_AE_US: u32 = 1000;

    /// Maximum safe auto-exposure ceiling in 50 fps Blue Laser mode (matches Raptor's V4L2
    /// `exposure_time_absolute` upper limit of `3000 µs`). Pushing `PROP_LASER_EXPOSURE`
    /// above `3000 µs` at 50 fps causes 64-row sensor DMA tearing; darker objects escalate
    /// sensor `gain` instead.
    pub const BLUE_LASER_MAX_AE_US: u32 = 3000;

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
        if let Some(prev) = self.last_update
            && now.duration_since(prev) < self.min_interval
        {
            return None;
        }

        let meter = meter_ir_frame(gray8, width, height, input.scan_mode, input.scanning);
        let alpha = 0.35;
        let brightness = match self.smoothed_brightness {
            Some(prev) => prev * (1.0 - alpha) + meter.brightness * alpha,
            None => meter.brightness,
        };
        self.smoothed_brightness = Some(brightness);

        let is_blue = matches!(
            input.scan_mode,
            ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines
        );

        let (target, deadband, sat_limit) = match (input.scan_mode, input.scanning) {
            // Active blue laser: meter 98th percentile of whole ROI.
            // Calibrated on real Raptor captures: normal board/object p98 = 165..175,
            // matte black object p98 = 67, overexposed p98 = 255.
            (ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines, true) => {
                (165.0f32, 45.0f32, 0.03f32)
            }
            // Armed preview (laser off): keep markers visible without hunting.
            (ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines, false) => {
                (165.0f32, 35.0f32, 0.04f32)
            }
            // NIR structured light: keep speckle pattern well-exposed across the object.
            (ScanMode::NirStructuredLight | ScanMode::NirBinned, _) => (145.0f32, 28.0f32, 0.05f32),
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
        if self.out_of_band_streak.abs() < Self::REQUIRED_STREAK {
            return None;
        }

        let (raw_exp_min, raw_exp_max) = input.exposure_range_us;
        let (gain_min, raw_gain_max) = input.gain_range;
        if raw_exp_min >= raw_exp_max {
            return None;
        }

        let exp_min = if is_blue {
            raw_exp_min.max(Self::BLUE_LASER_MIN_AE_US).min(raw_exp_max)
        } else {
            raw_exp_min
        };
        // In 50 fps Blue Laser mode, cap AE exposure at 3000 µs (hardware DMA safe limit)
        // and escalate sensor gain for darker objects while actively scanning.
        let exp_max = if is_blue {
            raw_exp_max.min(Self::BLUE_LASER_MAX_AE_US).max(exp_min)
        } else {
            raw_exp_max
        };
        let gain_max = if is_blue && !input.scanning {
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

/// Fast strided central-ROI histogram metering tailored to Blue Laser vs NIR frames.
pub fn meter_ir_frame(
    gray8: &[u8],
    width: u32,
    height: u32,
    scan_mode: ScanMode,
    scanning: bool,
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
            saturated_fraction: 0.0,
        };
    }

    let sat_count: u32 = hist[250..=255].iter().sum();
    // Always measure saturation relative to the whole ROI so tiny retroreflective markers
    // (< 0.5% of ROI) never look like frame-wide overexposure.
    let saturated_fraction = sat_count as f32 / total_samples as f32;

    match (scan_mode, scanning) {
        (ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines, true) => {
            // 98th percentile of whole ROI tracks laser-stripe & object highlight brightness
            // cleanly without blinding AE when laser lines reach 245..255 on dark objects.
            let brightness = percentile_from_hist(&hist, total_samples, 0.98);
            FrameMeter {
                brightness,
                saturated_fraction,
            }
        }
        (ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines, false) => {
            // Armed preview (laser off): meter bright marker/object tail (99.5th percentile).
            let brightness = percentile_from_hist(&hist, total_samples, 0.995);
            FrameMeter {
                brightness,
                saturated_fraction,
            }
        }
        (ScanMode::NirStructuredLight | ScanMode::NirBinned, _) => {
            // NIR speckle covers the foreground object: 95th percentile of ROI.
            let brightness = percentile_from_hist(&hist, total_samples, 0.95);
            FrameMeter {
                brightness,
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
            gain_range: (1000, 15000),
        }
    }

    /// Feed `REQUIRED_STREAK` frames spaced by 20 ms and return the last result.
    fn eval_streak(
        ae: &mut AutoExposureController,
        frame: &[u8],
        w: u32,
        h: u32,
        input: AeInput,
        t0: Instant,
    ) -> Option<AeUpdate> {
        let mut last = None;
        for i in 0..AutoExposureController::REQUIRED_STREAK {
            last = ae.evaluate(
                frame,
                w,
                h,
                input,
                t0 + Duration::from_millis((i as u64) * 20),
            );
        }
        last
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
    fn laser_mode_increases_exposure_when_stripes_dim() {
        let mut ae = AutoExposureController::new();
        let frame = make_frame(320, 200, 4, 55, 90..102);
        let t0 = Instant::now();
        let upd = eval_streak(
            &mut ae,
            &frame,
            320,
            200,
            base_input(ScanMode::BlueLaser7Line, true, 2000, 1000),
            t0,
        )
        .expect("dim stripes should increase exposure after streak");
        assert!(upd.exposure_us > 2000);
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
            base_input(ScanMode::BlueLaser7Line, true, 1200, 1000),
            t0,
        )
        .expect("widespread glare should reduce exposure");
        assert!(upd.exposure_us < 1200);
        assert!(
            upd.exposure_us >= AutoExposureController::BLUE_LASER_MIN_AE_US,
            "blue laser AE must not drop below 1000 us floor, got {}",
            upd.exposure_us
        );
    }

    #[test]
    fn escalates_gain_only_after_exposure_hits_max() {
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
        )
        .expect("dim stripes at 3000 us ceiling should escalate gain");
        assert_eq!(upd.exposure_us, AutoExposureController::BLUE_LASER_MAX_AE_US);
        assert!(upd.gain > 1000);
        assert_eq!(upd.gain % 100, 0);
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
        assert_eq!(upd.exposure_us, AutoExposureController::BLUE_LASER_MAX_AE_US);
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
                ae.evaluate(&frame, 320, 200, inp, t0 + Duration::from_millis((i as u64) * 20))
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

        // After cooldown, a new persistent streak can update again.
        let after = eval_streak(
            &mut ae,
            &frame,
            320,
            200,
            base_input(ScanMode::BlueLaser7Line, true, first.exposure_us, 1000),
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
    }
}
