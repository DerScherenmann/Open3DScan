//! Replay retained stereo frames through the production marker detector.
use scan_app::replay;
use std::{env, path::Path};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = env::args().collect();
    let raw = args
        .get(1)
        .ok_or("usage: replay_ir_markers INPUT.raptor-raw OUTPUT.csv CALIBRATION_DIR")?;
    let out = args.get(2).ok_or("missing output")?;
    let cal_dir = args.get(3).ok_or("missing calibration directory")?;
    let stats = replay::run(Path::new(raw), Path::new(out), Path::new(cal_dir))?;
    println!(
        "pairs={} tracked={} admitted={} final_map={}",
        stats.pairs, stats.tracked, stats.admitted, stats.final_map
    );
    Ok(())
}
