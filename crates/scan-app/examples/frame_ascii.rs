//! Coarse ASCII visualization of one recorded IR frame (structure: laser stripes vs dots).
//! Usage: frame_ascii <recording.raptor-raw> <kind 1=Ir1 2=Ir2> [frame-index]
use scan_io::raw_recording::{RawReader, StreamKind};
use std::fs::File;
use std::io::BufReader;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let path = args.next().ok_or("usage: frame_ascii <recording> <1|2> [frame]")?;
    let want: u8 = args.next().and_then(|s| s.parse().ok()).unwrap_or(1);
    let want_idx: usize = args.next().and_then(|s| s.parse().ok()).unwrap_or(10);
    let mut reader = RawReader::open(BufReader::new(File::open(path)?))?;
    let mut seen = 0usize;
    while let Some(rec) = reader.next_record()? {
        let k = if matches!(rec.kind, StreamKind::Ir1) { 1 } else { 2 };
        if k != want {
            continue;
        }
        seen += 1;
        if seen != want_idx {
            continue;
        }
        let w = rec.width as usize;
        let h = rec.height as usize;
        println!("seq {} {}x{} kind {:?}", rec.sequence, w, h, rec.kind);
        // Downsample to 120x36 by block max; map DN to ASCII ramp.
        let (cw, ch) = (120usize, 36usize);
        let ramp = " .:-=+*#%@";
        let mut out = String::new();
        for cy in 0..ch {
            out.push('|');
            for cx in 0..cw {
                let x0 = cx * w / cw;
                let x1 = ((cx + 1) * w / cw).max(x0 + 1);
                let y0 = cy * h / ch;
                let y1 = ((cy + 1) * h / ch).max(y0 + 1);
                let mut m = 0u8;
                for y in y0..y1 {
                    for x in x0..x1 {
                        let v = rec.payload[y * w + x];
                        if v > m {
                            m = v;
                        }
                    }
                }
                let idx = (m as usize * (ramp.len() - 1)) / 255;
                out.push_str(ramp.get(idx..idx + 1).unwrap_or(" "));
            }
            out.push_str("|\n");
        }
        print!("{out}");
        // Column brightness profile (laser = vertical stripes -> bright columns).
        let mut colsum = vec![0u64; w];
        for y in 0..h {
            for x in 0..w {
                colsum[x] += rec.payload[y * w + x] as u64;
            }
        }
        let cmean: f64 = colsum.iter().sum::<u64>() as f64 / (w * h) as f64;
        let mut hot: Vec<(usize, f64)> = colsum
            .iter()
            .enumerate()
            .map(|(x, &s)| (x, s as f64 / h as f64))
            .filter(|(_, m)| *m > cmean * 3.0)
            .collect();
        hot.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap());
        hot.truncate(20);
        println!("mean col DN {cmean:.1}; hottest columns: {hot:?}");
        break;
    }
    Ok(())
}
