//! Read-only NIR reconstruction check on existing stereo recordings. No device access.
use scan_api::ScanMode;
use scan_compute::compute::{ComputeContext, ComputeProfile, DepthPipeline};
use scan_driver::{SessionPacket, sync::StereoSynchronizer};
use scan_io::raw_recording::{RawReader, StreamKind};
use std::{fs::File, io::BufReader, path::PathBuf, sync::Arc, time::Instant};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if args.len() != 2 {
        return Err("replay_pointcloud <recording> <active-NIR-calibration-directory>".into());
    }
    let dir = PathBuf::from(&args[1]);
    let params = std::fs::read(dir.join("prop_4026_baseline.bin"))?;
    let table = std::fs::read(dir.join("prop_4027_calib_table.bin"))?;
    let ctx = Arc::new(pollster::block_on(ComputeContext::new_vulkan())?);
    let profile = ComputeProfile::default();
    let gpu = DepthPipeline::vulkan(ctx, profile.clone());
    let cpu_pipe = DepthPipeline::cpu_reference(profile);
    let mut raw = RawReader::open(BufReader::new(File::open(&args[0])?))?;
    let mut sync = StereoSynchronizer::default();
    let mut count = 0;
    while let Some(r) = raw.next_record()? {
        if !matches!(r.kind, StreamKind::Ir1 | StreamKind::Ir2) {
            continue;
        }
        if r.fourcc != u32::from_le_bytes(*b"GREY") {
            return Err("This diagnostic requires GREY NIR recordings".into());
        }
        let p = if r.kind == StreamKind::Ir1 {
            SessionPacket::Ir1 {
                sequence: r.sequence,
                timestamp_us: r.timestamp_us,
                width: r.width as u32,
                height: r.height as u32,
                gray8: r.payload,
                is_laser_frame: false,
            }
        } else {
            SessionPacket::Ir2 {
                sequence: r.sequence,
                timestamp_us: r.timestamp_us,
                width: r.width as u32,
                height: r.height as u32,
                gray8: r.payload,
            }
        };
        let Some(pair) = sync.push(p) else {
            continue;
        };
        let SessionPacket::Ir1 {
            width,
            height,
            gray8: left,
            ..
        } = pair.ir1
        else {
            unreachable!()
        };
        let SessionPacket::Ir2 { gray8: right, .. } = pair.ir2 else {
            unreachable!()
        };
        let cal = scan_cal::orbbec_flash::nir_stereo_calibration(&params, &table, width, height)?;
        let now = Instant::now();
        let pts = gpu.reconstruct_depth(
            ScanMode::NirStructuredLight,
            &left,
            &right,
            width,
            height,
            &cal,
        )?;
        let elapsed = now.elapsed();
        let mut z: Vec<_> = pts.iter().map(|p| p[2]).collect();
        z.sort_by(f64::total_cmp);
        println!(
            "pair {count}: {} points, median z {:?} mm, Vulkan {:?}",
            pts.len(),
            z.get(z.len() / 2),
            elapsed
        );
        if count == 0 {
            let now = Instant::now();
            let cpu = cpu_pipe.reconstruct_depth(
                ScanMode::NirStructuredLight,
                &left,
                &right,
                width,
                height,
                &cal,
            )?;
            let max = if pts.len() == cpu.len() {
                pts.iter()
                    .zip(&cpu)
                    .flat_map(|(a, b)| (0..3).map(move |i| (a[i] - b[i]).abs()))
                    .fold(0., f64::max)
            } else {
                f64::INFINITY
            };
            println!(
                "CPU {} points in {:?}; max paired coordinate difference {} mm",
                cpu.len(),
                now.elapsed(),
                max
            );
        }
        count += 1;
        if count == 3 {
            break;
        }
    }
    if count == 0 {
        return Err("no synchronized frames".into());
    }
    Ok(())
}
