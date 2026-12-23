//! Dump the prop_4026/4027 calibration blobs stored in a `.raptor-raw` recording.
//! Usage: cal_table <recording.raptor-raw>
use scan_io::raw_recording::{RawReader, StreamKind};
use std::{fs::File, io::BufReader};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let path = std::env::args().nth(1).expect("usage: cal_table <recording>");
    let mut reader = RawReader::open(BufReader::new(File::open(&path)?))?;
    let f32_at = |d: &[u8], o: usize| f32::from_le_bytes(d[o..o + 4].try_into().unwrap());
    while let Some(rec) = reader.next_record()? {
        if rec.kind != StreamKind::CalibBlob {
            continue;
        }
        match rec.sequence {
            4026 => println!(
                "[4026] mode={} baseline={:.3} z0={:.3} focal={:.3} unit={:.3} dispOffset={:.3} invalidDisp={:.3}",
                u32::from_le_bytes(rec.payload[0..4].try_into().unwrap()),
                f32_at(&rec.payload, 4),
                f32_at(&rec.payload, 8),
                f32_at(&rec.payload, 12),
                f32_at(&rec.payload, 16),
                f32_at(&rec.payload, 20),
                f32_at(&rec.payload, 24)
            ),
            4027 => {
                let recs = scan_cal::orbbec_flash::parse_prop_4027_table(&rec.payload)?;
                println!("[4027] {} records", recs.len());
                for (i, r) in recs.iter().enumerate() {
                    let d = &r.depth_intrinsics;
                    let g = &r.rgb_intrinsics;
                    println!(
                        "[4027 #{i}] depth K: {}x{} fx={:.3} fy={:.3} cx={:.3} cy={:.3} | rgb K: {}x{} fx={:.3} cx={:.3} cy={:.3}",
                        d.width, d.height, d.fx, d.fy, d.cx, d.cy,
                        g.width, g.height, g.fx, g.cx, g.cy
                    );
                }
            }
            _ => {}
        }
    }
    Ok(())
}
