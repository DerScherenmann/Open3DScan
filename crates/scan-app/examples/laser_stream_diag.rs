//! Diagnostic: stream timing ground truth from a `.raptor-raw` recording.
//! Prints per-stream frame counts, inter-frame intervals, IR1<->IR2 nearest-neighbor
//! delta-t distribution, frame dimensions and laser flags — no calibration or GPU needed.
//! Usage: laser_stream_diag <recording.raptor-raw>
use scan_io::raw_recording::{RawReader, StreamKind};
use std::{fs::File, io::BufReader};

fn pct(sorted: &mut [f64], p: f64) -> f64 {
    if sorted.is_empty() {
        return f64::NAN;
    }
    sorted[((sorted.len() - 1) as f64 * p).round() as usize]
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let path = std::env::args().nth(1).expect("usage: laser_stream_diag <recording>");
    let mut raw = RawReader::open(BufReader::new(File::open(&path)?))?;
    let mut ir1: Vec<(i64, u32, u32, usize, u32)> = Vec::new();
    let mut ir2: Vec<(i64, u32, u32, usize)> = Vec::new();
    let mut other = 0usize;
    while let Some(r) = raw.next_record()? {
        match r.kind {
            StreamKind::Ir1 => ir1.push((
                r.timestamp_us,
                r.width as u32,
                r.height as u32,
                r.payload.len(),
                r.fourcc,
            )),
            StreamKind::Ir2 => ir2.push((r.timestamp_us, r.width as u32, r.height as u32, r.payload.len())),
            _ => other += 1,
        }
    }
    println!(
        "records: ir1={} ir2={} other={} (ir1 span {:.2}s)",
        ir1.len(),
        ir2.len(),
        other,
        ir1.last().map_or(0, |f| f.0) as f64 / 1e6 - ir1.first().map_or(0, |f| f.0) as f64 / 1e6
    );
    for (name, dims_stream) in [
        ("ir1", ir1.iter().map(|f| (f.1, f.2, f.3)).collect::<Vec<_>>()),
        ("ir2", ir2.iter().map(|f| (f.1, f.2, f.3)).collect::<Vec<_>>()),
    ] {
        let mut dims: std::collections::BTreeMap<(u32, u32, usize), usize> = std::collections::BTreeMap::new();
        for d in &dims_stream {
            *dims.entry(*d).or_insert(0) += 1;
        }
        for ((w, h, len), n) in dims {
            println!("{name} dims {w}x{h} payload={len} x{n}");
        }
    }
    for (name, frames) in [
        ("ir1", ir1.iter().map(|f| f.0).collect::<Vec<_>>()),
        ("ir2", ir2.iter().map(|f| f.0).collect::<Vec<_>>()),
    ] {
        let mut gaps: Vec<f64> = frames
            .windows(2)
            .map(|w| (w[1] - w[0]) as f64 / 1000.0)
            .collect();
        gaps.sort_by(f64::total_cmp);
        println!(
            "{name} inter-frame ms: p10={:.2} p50={:.2} p90={:.2} max={:.2}",
            pct(&mut gaps.clone(), 0.10),
            pct(&mut gaps.clone(), 0.50),
            pct(&mut gaps.clone(), 0.90),
            gaps.last().copied().unwrap_or(f64::NAN)
        );
    }
    if let Some(&(_, _, _, _, fourcc)) = ir1.first() {
        println!("ir1 fourcc={fourcc:#010x}");
    }
    // Nearest-neighbor IR1->IR2 delta-t (pairing feasibility within the 5 ms tolerance).
    let mut dts: Vec<f64> = Vec::with_capacity(ir1.len());
    let mut j = 0usize;
    for &(t1, ..) in &ir1 {
        while j + 1 < ir2.len() && (ir2[j + 1].0 - t1).abs() < (ir2[j].0 - t1).abs() {
            j += 1;
        }
        if let Some(&(t2, ..)) = ir2.get(j) {
            dts.push((t2 - t1).abs() as f64 / 1000.0);
        }
    }
    dts.sort_by(f64::total_cmp);
    println!(
        "ir1->ir2 |dt| ms: p10={:.2} p50={:.2} p90={:.2} max={:.2} (<=5ms: {} / {})",
        pct(&mut dts.clone(), 0.10),
        pct(&mut dts.clone(), 0.50),
        pct(&mut dts.clone(), 0.90),
        dts.last().copied().unwrap_or(f64::NAN),
        dts.iter().filter(|d| **d <= 5.0).count(),
        dts.len()
    );
    Ok(())
}
