//! Deterministic replay of retained stereo recordings through the production NIR marker path:
//! [`scan_cal::board::detect_nir_markers`] → [`scan_cal::board::triangulate_nir_markers`] →
//! [`scan_slam::GlobalMarkerMap`]. Shared by the `replay_ir_markers` example (CLI diagnostics)
//! and the replay regression tests, so both exercise identical glue.
use scan_cal::board::{detect_nir_markers, triangulate_nir_markers};
use scan_io::raw_recording::{RawReader, StreamKind};
use std::{
    fs::File,
    io::{BufReader, BufWriter, Write},
    path::Path,
};

/// Marker working-distance envelope used by replay diagnostics (mm).
const REPLAY_Z_MIN_MM: f64 = 150.0;
const REPLAY_Z_MAX_MM: f64 = 650.0;
/// Timestamp pairing limit between IR1 and IR2 frames (µs).
const REPLAY_PAIR_LIMIT_US: u64 = 5_000;

/// Aggregate outcome of one replay run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReplayStats {
    /// Stereo frame pairs within [`REPLAY_PAIR_LIMIT_US`].
    pub pairs: usize,
    /// Pairs whose track/relocalize step returned a pose.
    pub tracked: usize,
    /// Markers newly admitted to the map.
    pub admitted: usize,
    /// Map size after the final frame.
    pub final_map: usize,
}

/// Replay `raw_path` with the calibration in `cal_dir` (Orbbec flash property dumps 4026/4027).
///
/// Writes the candidate blob CSV to `{out}.csv`... callers pass the output prefix; this writes
/// `{out}` (blob CSV), `{out}.frames.csv` (per-pair metrics) and `{out}.raptor-markers` (saved
/// map). Progress lines print every 30th pair.
pub fn run(
    raw_path: &Path,
    out_prefix: &Path,
    cal_dir: &Path,
) -> Result<ReplayStats, Box<dyn std::error::Error>> {
    let cal = scan_cal::orbbec_flash::nir_stereo_calibration(
        &std::fs::read(cal_dir.join("prop_4026_baseline.bin"))?,
        &std::fs::read(cal_dir.join("prop_4027_calib_table.bin"))?,
        1280,
        800,
    )?;
    let mut out = BufWriter::new(File::create(format!("{}.csv", out_prefix.display()))?);
    writeln!(
        out,
        "camera,sequence,timestamp_us,u,v,area,peak,circularity"
    )?;
    let mut reader = RawReader::open(BufReader::new(File::open(raw_path)?))?;
    let mut metrics = BufWriter::new(File::create(format!(
        "{}.frames.csv",
        out_prefix.display()
    ))?);
    writeln!(
        metrics,
        "sequence,left,right,stereo,map,matched,new,rms_mm,tx,ty,tz"
    )?;
    let mut other: Option<(StreamKind, i64, Vec<scan_cal::board::DetectedBlob>)> = None;
    let mut stats = ReplayStats {
        pairs: 0,
        tracked: 0,
        admitted: 0,
        final_map: 0,
    };
    let mut map = scan_slam::GlobalMarkerMap::new();
    let mut pose = None;
    while let Some(rec) = reader.next_record()? {
        if !matches!(rec.kind, StreamKind::Ir1 | StreamKind::Ir2) {
            continue;
        }
        let blobs = detect_nir_markers(
            &rec.payload,
            u32::from(rec.width),
            u32::from(rec.height),
            Some(&cal),
            REPLAY_Z_MIN_MM,
            REPLAY_Z_MAX_MM,
        );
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
            && ts.abs_diff(rec.timestamp_us) <= REPLAY_PAIR_LIMIT_US
        {
            let (a, b) = if rec.kind == StreamKind::Ir1 {
                (&blobs, prev)
            } else {
                (prev, &blobs)
            };
            let pts = triangulate_nir_markers(a, b, &cal, REPLAY_Z_MIN_MM, REPLAY_Z_MAX_MM);
            let result = map.track_or_relocalize(&pts, pose, 2.5, 2.5, 4, 8.0);
            stats.pairs += 1;
            if let Some(ref m) = result {
                pose = Some(m.pose);
                stats.tracked += 1;
                stats.admitted += m.newly_added;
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
    out.flush()?;
    metrics.flush()?;
    stats.final_map = map.len();
    map.save_to_file(Path::new(&format!(
        "{}.raptor-markers",
        out_prefix.display()
    )))?;
    Ok(stats)
}
