//! Diagnostic: run the LIVE NIR depth path (reconstruct_nir_with_normals) with the
//! driver's NirStructuredLight compute overrides on a retained capture, comparing
//! Vulkan (postprocess_nir_grid) against the CPU reference. Read-only, no device.
use scan_compute::compute::{ComputeContext, ComputeProfile, DepthPipeline};
use scan_driver::{SessionPacket, sync::StereoSynchronizer};
use scan_io::raw_recording::{RawReader, StreamKind};
use std::{fs::File, io::BufReader, path::PathBuf, sync::Arc};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if args.len() != 2 {
        return Err("nir_live_path_diag <recording> <calib-dir>".into());
    }
    let dir = PathBuf::from(&args[1]);
    let params = std::fs::read(dir.join("prop_4026_baseline.bin"))?;
    let table = std::fs::read(dir.join("prop_4027_calib_table.bin"))?;
    let ctx = Arc::new(pollster::block_on(ComputeContext::new_vulkan())?);

    // Mirror OrbbecFamilyDriver::compute_overrides(NirStructuredLight) on top of the
    // creality-raptor TOML scanner defaults.
    let mut profile = ComputeProfile::default();
    profile.nir.stride = 4;
    profile.nir.z_min_mm = 170.0;
    profile.nir.z_max_mm = 400.0;
    profile.nir.min_zncc = 0.72;
    profile.nir.min_separation = 0.05;
    let gpu = DepthPipeline::vulkan(ctx, profile.clone());
    let cpu = DepthPipeline::cpu_reference(profile);

    let mut raw = RawReader::open(BufReader::new(File::open(&args[0])?))?;
    let mut sync = StereoSynchronizer::default();
    let mut count = 0;
    while let Some(r) = raw.next_record()? {
        if !matches!(r.kind, StreamKind::Ir1 | StreamKind::Ir2) {
            continue;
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
        let Some(pair) = sync.push(p) else { continue };
        let SessionPacket::Ir1 { width, height, gray8: left, .. } = pair.ir1 else { unreachable!() };
        let SessionPacket::Ir2 { gray8: right, .. } = pair.ir2 else { unreachable!() };
        let cal = scan_cal::orbbec_flash::nir_stereo_calibration(&params, &table, width, height)?;

        let g = gpu.reconstruct_nir_with_normals(&left, &right, width, height, &cal)?;
        let c = cpu.reconstruct_nir_with_normals(&left, &right, width, height, &cal)?;
        let gz = {
            let mut v: Vec<f64> = g.points.iter().map(|p| p[2]).collect();
            v.sort_by(f64::total_cmp);
            v.get(v.len() / 2).copied()
        };
        let cz = {
            let mut v: Vec<f64> = c.points.iter().map(|p| p[2]).collect();
            v.sort_by(f64::total_cmp);
            v.get(v.len() / 2).copied()
        };
        println!(
            "pair {count}: {}x{} -> Vulkan(with_normals) {} pts (med z {:?}), CPU {} pts (med z {:?}), vuln normals {}",
            width,
            height,
            g.points.len(),
            gz,
            c.points.len(),
            cz,
            g.normals.len(),
        );
        count += 1;
        if count == 5 {
            break;
        }
    }
    Ok(())
}
