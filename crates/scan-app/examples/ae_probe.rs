//! Probe the auto-exposure decision on REAL recorded IR frames.
//!
//! Usage: `ae_probe <capture.raptor-raw> [exposure_us] [gain]`
//!
//! Feeds every IR1 frame of the capture through the live AE at the simulated
//! exposure/gain state (default: the runaway ceiling 3000 µs / 15000) and reports
//! which direction the controller would take. Verifies on real data that the
//! two-view metering darkens at the ceiling instead of ramping forever.

use scan_api::ScanMode;
use scan_backend::auto_exposure::{AutoExposureController, AeInput};
use scan_io::raw_recording::{RawReader, StreamKind};
use std::io::BufReader;
use std::time::{Duration, Instant};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let path = std::env::args()
        .nth(1)
        .expect("usage: ae_probe <capture.raptor-raw> [exposure_us] [gain]");
    let exposure_us: u32 = std::env::args()
        .nth(2)
        .unwrap_or_else(|| "3000".into())
        .parse()?;
    let gain: u32 = std::env::args()
        .nth(3)
        .unwrap_or_else(|| "15000".into())
        .parse()?;

    let mut reader = RawReader::open(BufReader::new(std::fs::File::open(&path)?))?;
    let mut ae = AutoExposureController::new();
    let mut frames = 0usize;
    let mut darkened = 0usize;
    let mut boosted = 0usize;
    let mut held = 0usize;
    let mut skipped = 0usize;
    let mut p98_max = 0.0f32;
    let mut p98_folded_max = 0.0f32;
    let mut last_report = 0usize;

    while let Some(rec) = reader.next_record()? {
        if !matches!(rec.kind, StreamKind::Ir1) {
            continue;
        }
        frames += 1;
        let (w, h) = (u32::from(rec.width), u32::from(rec.height));
        let gray = if rec.fourcc == u32::from_le_bytes(*b"MJPG") {
            match scan_driver::transport::rle::decode_mjpg_gray(
                &rec.payload,
                w as usize,
                h as usize,
            ) {
                Ok(g) => g,
                Err(_) => {
                    skipped += 1;
                    continue;
                }
            }
        } else {
            rec.payload.clone()
        };
        if gray.len() != (w * h) as usize {
            continue;
        }
        let input = AeInput {
            scan_mode: ScanMode::BlueLaser7Line,
            scanning: true,
            exposure_us,
            gain,
            exposure_range_us: (100, 12000),
            ae_laser_range_us: (
                AutoExposureController::BLUE_LASER_MIN_AE_US,
                AutoExposureController::BLUE_LASER_MAX_AE_US,
            ),
            ae_nir_max_us: AutoExposureController::NIR_MAX_AE_US,
            gain_range: (1000, 15000),
        };
        // Cooldown-free decision: advance the virtual clock 1 s per frame.
        let now = Instant::now() + Duration::from_secs(frames as u64);
        if let Some(upd) = ae.evaluate(&gray, w, h, input, now) {
            if upd.exposure_us < exposure_us || upd.gain < gain {
                darkened += 1;
            } else {
                boosted += 1;
            }
            if frames - last_report >= 250 {
                last_report = frames;
                println!("frame {frames}: -> exp={} gain={}", upd.exposure_us, upd.gain);
            }
        } else {
            held += 1;
        }
        // Track meter views directly (controller state may hold decisions back).
        let meter = scan_backend::auto_exposure::meter_ir_frame(
            &gray,
            w,
            h,
            ScanMode::BlueLaser7Line,
            true,
        );
        p98_max = p98_max.max(meter.brightness);
        p98_folded_max = p98_folded_max.max(meter.brightness_folded);
    }

    println!(
        "frames={frames} darkened={darkened} boosted={boosted} held={held} skipped={skipped} | p98_max={p98_max:.0} p98_folded_max={p98_folded_max:.0} (sim: {exposure_us}us / gain {gain})"
    );
    Ok(())
}
