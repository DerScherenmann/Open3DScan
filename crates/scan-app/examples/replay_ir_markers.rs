//! Replay retained stereo frames through the production marker detector.
use scan_cal::board::{detect_nir_markers, triangulate_nir_markers};
use scan_io::raw_recording::{RawReader, StreamKind};
use std::{
    fs::File,
    io::{BufReader, Write},
};
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args().collect();
    let path = args
        .get(1)
        .ok_or("usage: replay_ir_markers INPUT.raptor-raw OUTPUT.csv CALIBRATION_DIR")?;
    let mut out = File::create(args.get(2).ok_or("missing output")?)?;
    let mut reader = RawReader::open(BufReader::new(File::open(path)?))?;
    let cal_dir = args.get(3).ok_or("missing calibration directory")?;
    let cal = scan_cal::orbbec_flash::nir_stereo_calibration(
        &std::fs::read(format!("{cal_dir}/prop_4026_baseline.bin"))?,
        &std::fs::read(format!("{cal_dir}/prop_4027_calib_table.bin"))?,
        1280,
        800,
    )?;
    let mut other: Option<(StreamKind, i64, Vec<scan_cal::board::DetectedBlob>)> = None;
    let mut pairs = 0;
    let mut tracked = 0;
    let mut additions = 0;
    let mut metrics = File::create(format!("{}.frames.csv", args[2]))?;
    writeln!(
        metrics,
        "sequence,left,right,stereo,map,matched,new,rms_mm,tx,ty,tz"
    )?;
    let mut map = scan_slam::GlobalMarkerMap::new();
    let mut pose = None;
    writeln!(
        out,
        "camera,sequence,timestamp_us,u,v,area,peak,circularity"
    )?;
    while let Some(rec) = reader.next_record()? {
        if !matches!(rec.kind, StreamKind::Ir1 | StreamKind::Ir2) {
            continue;
        }
        let blobs = detect_nir_markers(&rec.payload, u32::from(rec.width), u32::from(rec.height));
        for b in &blobs {
            writeln!(
                out,
                "{},{},{},{},{},{},{},{}",
                rec.kind as u8,
                rec.sequence,
                rec.timestamp_us,
                b.u,
                b.v,
                b.area_px,
                b.peak_intensity,
                b.circularity
            )?;
        }
        if let Some((kind, ts, ref prev)) = other
            && kind != rec.kind
            && ts.abs_diff(rec.timestamp_us) <= 5000
        {
            let (a, b) = if rec.kind == StreamKind::Ir1 {
                (&blobs, prev)
            } else {
                (prev, &blobs)
            };
            let pts = triangulate_nir_markers(a, b, &cal);
            let result = map.track_or_relocalize(&pts, pose, 2.5, 2.5, 4, 8.0);
            pairs += 1;
            if let Some(ref m) = result {
                pose = Some(m.pose);
                tracked += 1;
                additions += m.newly_added;
                writeln!(
                    metrics,
                    "{},{},{},{},{},{},{},{},{},{},{}",
                    rec.sequence,
                    a.len(),
                    b.len(),
                    pts.len(),
                    map.len(),
                    m.matched_known,
                    m.newly_added,
                    m.rms_mm,
                    m.pose.t[0],
                    m.pose.t[1],
                    m.pose.t[2]
                )?;
            } else {
                writeln!(
                    metrics,
                    "{},{},{},{},{},0,0,,,,",
                    rec.sequence,
                    a.len(),
                    b.len(),
                    pts.len(),
                    map.len()
                )?;
            }

            if rec.sequence.is_multiple_of(30) {
                println!(
                    "seq {} L/R {}/{} stereo {} map {} match {:?} z {:?}",
                    rec.sequence,
                    a.len(),
                    b.len(),
                    pts.len(),
                    map.len(),
                    result.map(|m| (m.matched_known, m.newly_added, m.rms_mm)),
                    pts.iter().map(|p| p[2].round()).collect::<Vec<_>>()
                );
            }
        }
        other = Some((rec.kind, rec.timestamp_us, blobs));
    }
    map.save_to_file(std::path::Path::new(&format!("{}.raptor-markers", args[2])))?;
    println!(
        "pairs={pairs} tracked={tracked} admitted={additions} final_map={}",
        map.len()
    );
    Ok(())
}
