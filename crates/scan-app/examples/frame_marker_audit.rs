//! Audit recorded IR frames: brightness, laser visibility, retro-marker blob count.
//! Read-only, no device. Tells us whether tracking markers were illuminated in a
//! given recording (e.g. laser mode with the NIR emitter off).
//!
//! Usage: frame_marker_audit <recording.raptor-raw> [max-frames]
use scan_cal::board::{RetroDetectorTuning, detect_retro_markers};
use scan_cal::model::StripeOrientation;
use scan_io::raw_recording::{RawReader, StreamKind};
use std::fs::File;
use std::io::BufReader;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let path = args.next().ok_or("usage: frame_marker_audit <recording> [max-frames]")?;
    let max_frames: usize = args
        .next()
        .and_then(|s| s.parse().ok())
        .unwrap_or(50);

    let mut reader = RawReader::open(BufReader::new(File::open(path)?))?;
    let tuning = RetroDetectorTuning::default();
    let mut n = 0usize;
    let mut total_blobs = 0usize;
    while let Some(rec) = reader.next_record()? {
        if !matches!(rec.kind, StreamKind::Ir1 | StreamKind::Ir2) {
            continue;
        }
        let w = rec.width as usize;
        let h = rec.height as usize;
        if rec.payload.len() < w * h {
            println!("seq {} {}: short frame {}", rec.sequence, rec.kind as u8, rec.payload.len());
            continue;
        }
        let mut sum = 0u64;
        let mut max = 0u8;
        let mut bright = 0usize;
        for &b in &rec.payload[..w * h] {
            sum += b as u64;
            if b > max {
                max = b;
            }
            if b > 200 {
                bright += 1;
            }
        }
        let mean = sum as f64 / (w * h) as f64;
        let orientation = StripeOrientation::Vertical;
        let blobs =
            detect_retro_markers(&rec.payload, rec.width.into(), rec.height.into(), &tuning, orientation);
        total_blobs += blobs.len();
        if n.is_multiple_of(10) || !blobs.is_empty() {
            println!(
                "seq {:6} {:?} {}x{} mean {:6.1} max {:3} bright>200 {:7} retro_blobs {}",
                rec.sequence,
                rec.kind,
                w,
                h,
                mean,
                max,
                bright,
                blobs.len()
            );
        }
        n += 1;
        if n >= max_frames {
            break;
        }
    }
    println!("analyzed {n} frames, {total_blobs} total retro blobs");
    Ok(())
}
