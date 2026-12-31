//! Offline grouped holdout. Arguments: BASE [POSITION ARCHIVE] ... (one-based).
use scan_backend::calibration_worker::review_cbr1_coverage;
use std::path::PathBuf;

fn main() -> Result<(), String> {
    let mut args = std::env::args_os().skip(1);
    let base = PathBuf::from(args.next().ok_or("BASE [POSITION ARCHIVE] ...")?);
    let mut extras = Vec::new();
    while let Some(slot) = args.next() {
        let slot = slot
            .to_str()
            .and_then(|v| v.parse::<usize>().ok())
            .ok_or("Position 1–9")?;
        extras.push((slot, PathBuf::from(args.next().ok_or("Archiv fehlt")?)));
    }
    let folds = review_cbr1_coverage(&base, &extras)?;
    println!(
        "view,position,pairs,rms_factory_mm,rms_trained_mm,z_rms_factory_mm,z_rms_trained_mm,n_factory,n_trained,valid_z,overlap_any,overlap_other_position"
    );
    for (slot, f, [valid, any, other]) in folds {
        let z = f
            .laser_depth_mm
            .map(|v| v.map_or_else(|| "NA".into(), |x| x.to_string()));
        println!(
            "{},{},{},{},{},{},{},{},{},{valid},{any},{other}",
            f.index + 1,
            slot,
            f.pairs.len(),
            f.rms_mm[0],
            f.rms_mm[1],
            z[0],
            z[1],
            f.laser_counts[0],
            f.laser_counts[1]
        );
    }
    Ok(())
}
