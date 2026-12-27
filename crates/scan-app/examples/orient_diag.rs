//! Orientation diagnostic: reconstruct the per-frame CAMERA-FRAME point cloud (no fusion)
//! from a `.raptor-raw` recording and print count/centroid/bbox, so NIR and laser
//! reconstructions of the same scene can be compared for mirroring/rotation.
//! Usage: orient_diag <recording.raptor-raw> [pairs]
use scan_api::ScanMode;
use scan_cal::orbbec_flash::{nir_stereo_calibration, parse_laser_flash_blob};
use scan_compute::compute::{ComputeProfile, DepthPipeline};
use scan_driver::sync::StereoSynchronizer;
use scan_driver::SessionPacket;
use scan_io::raw_recording::{RawReader, StreamKind};
use std::{fs::File, io::BufReader};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let path = std::env::args().nth(1).expect("usage: orient_diag <recording> [pairs]");
    let max_pairs: usize = std::env::args().nth(2).and_then(|s| s.parse().ok()).unwrap_or(10);
    let mut reader = RawReader::open(BufReader::new(File::open(&path)?))?;

    let mut baseline: Option<Vec<u8>> = None;
    let mut runtime: Option<Vec<u8>> = None;
    let mut flash: Option<scan_cal::ScannerCalibration> = None;
    let mut mode = ScanMode::NirStructuredLight;
    // Collect raw IR packets until we have enough pairs.
    let mut sync = StereoSynchronizer::default();
    let mut pairs: Vec<(Vec<u8>, Vec<u8>, u32, u32)> = Vec::new();

    while let Some(rec) = reader.next_record()? {
        match rec.kind {
            StreamKind::CalibBlob => match rec.sequence {
                4026 => baseline = Some(rec.payload),
                4027 => runtime = Some(rec.payload),
                0 | 0x200000 => flash = Some(parse_laser_flash_blob(&rec.payload)?.remove(0)),
                _ => {}
            },
            StreamKind::CaptureConfig => {
                if rec.payload.len() == 3 {
                    mode = match rec.payload[1] {
                        0 => ScanMode::BlueLaser7Line,
                        1 => ScanMode::NirStructuredLight,
                        2 => ScanMode::NirBinned,
                        3 => ScanMode::BlueLaserCrossLines,
                        _ => mode,
                    };
                }
            }
            StreamKind::Ir1 | StreamKind::Ir2 => {
                let (w, h) = (rec.width as u32, rec.height as u32);
                let gray = if rec.fourcc == u32::from_le_bytes(*b"MJPG") {
                    scan_driver::rle::decode_mjpg_gray(&rec.payload, w as usize, h as usize)?
                } else {
                    rec.payload
                };
                let packet = if rec.kind == StreamKind::Ir1 {
                    SessionPacket::Ir1 {
                        sequence: rec.sequence,
                        timestamp_us: rec.timestamp_us,
                        width: w,
                        height: h,
                        gray8: gray,
                        is_laser_frame: matches!(mode, ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines),
                    }
                } else {
                    SessionPacket::Ir2 {
                        sequence: rec.sequence,
                        timestamp_us: rec.timestamp_us,
                        width: w,
                        height: h,
                        gray8: gray,
                    }
                };
                if let Some(pair) = sync.push(packet) {
                    let SessionPacket::Ir1 { gray8: l, width, height, .. } = pair.ir1 else { unreachable!() };
                    let SessionPacket::Ir2 { gray8: r, .. } = pair.ir2 else { unreachable!() };
                    pairs.push((l, r, width, height));
                    if pairs.len() >= max_pairs {
                        break;
                    }
                }
            }
            _ => {}
        }
    }

    let is_laser = matches!(mode, ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines);
    let cal = if is_laser {
        flash.ok_or("recording lacks laser flash calibration")?
    } else {
        nir_stereo_calibration(
            baseline.as_ref().ok_or("missing NIR baseline (4026)")?,
            runtime.as_ref().ok_or("missing NIR runtime table (4027)")?,
            pairs.first().map(|p| p.2).unwrap_or(1920),
            pairs.first().map(|p| p.3).unwrap_or(1200),
        )?
    };

    let mut profile = ComputeProfile::default();
    profile.markers.use_nir_detector = !is_laser;
    profile.nir.stride = 20;
    let pipe = DepthPipeline::cpu_reference(profile);

    let mut all: Vec<[f64; 3]> = Vec::new();
    for (l, r, w, h) in &pairs {
        if let Ok(pts) = pipe.reconstruct_depth(mode, l, r, *w, *h, &cal) {
            all.extend(pts);
        }
    }

    println!("mode={mode:?} laser={is_laser} pairs={} points={}", pairs.len(), all.len());
    // Dump the calibration geometry actually used (live values from the recording).
    println!(
        "cal ir1 K fx={:.3} cx={:.3} cy={:.3} | ir2 fx={:.3} cx={:.3} | t={:?}",
        cal.ir1_intrinsics.fx, cal.ir1_intrinsics.cx, cal.ir1_intrinsics.cy,
        cal.ir2_intrinsics.fx, cal.ir2_intrinsics.cx, cal.ir1_to_ir2.translation
    );
    if let Some(b) = &baseline {
        let f32_at = |o: usize| f32::from_le_bytes(b[o..o + 4].try_into().unwrap());
        println!(
            "raw prop_4026: mode={} baseline={:.3} focal={:.3} unit={:.3} dispOffset={:.3}",
            u32::from_le_bytes(b[0..4].try_into().unwrap()), f32_at(4), f32_at(12), f32_at(16), f32_at(20)
        );
    }
    if let Some(p) = scan_cal::triangulate::rectified_stereo_parameters(&cal, cal.ir1_intrinsics.width, cal.ir1_intrinsics.height) {
        println!("rectified [fx,fy,cx,cy,offset,baseline] = [{:.3},{:.3},{:.3},{:.3},{:.3},{:.3}]",
            p[0], p[1], p[2], p[3], p[4], p[5]);
    }
    if all.is_empty() {
        println!("NO POINTS");
        return Ok(());
    }
    // Optional: dump the camera-frame cloud to a binary PLY for offline comparison.
    if let Some(out) = std::env::args().nth(3) {
        use std::io::Write;
        let mut f = std::io::BufWriter::new(std::fs::File::create(&out)?);
        writeln!(f, "ply\nformat binary_little_endian 1.0\nelement vertex {}", all.len())?;
        writeln!(f, "property float x\nproperty float y\nproperty float z\nend_header")?;
        for p in &all {
            f.write_all(&[p[0] as f32, p[1] as f32, p[2] as f32]
                .iter()
                .flat_map(|v| v.to_le_bytes())
                .collect::<Vec<u8>>())?;
        }
        println!("wrote {} points to {out}", all.len());
    }
    let mut xs: Vec<f64> = all.iter().map(|p| p[0]).collect();
    let mut ys: Vec<f64> = all.iter().map(|p| p[1]).collect();
    let mut zs: Vec<f64> = all.iter().map(|p| p[2]).collect();
    xs.sort_by(f64::total_cmp);
    ys.sort_by(f64::total_cmp);
    zs.sort_by(f64::total_cmp);
    let mean = |v: &mut Vec<f64>| v.iter().sum::<f64>() / v.len() as f64;
    println!(
        "centroid  x={:8.2} y={:8.2} z={:8.2}",
        mean(&mut xs.clone()),
        mean(&mut ys.clone()),
        mean(&mut zs.clone())
    );
    let q = |v: &Vec<f64>, p: f64| v[((v.len() - 1) as f64 * p).round() as usize];
    println!(
        "x p05/p50/p95  {:8.2} {:8.2} {:8.2}",
        q(&xs, 0.05), q(&xs, 0.50), q(&xs, 0.95)
    );
    println!(
        "y p05/p50/p95  {:8.2} {:8.2} {:8.2}",
        q(&ys, 0.05), q(&ys, 0.50), q(&ys, 0.95)
    );
    println!(
        "z p05/p50/p95  {:8.2} {:8.2} {:8.2}",
        q(&zs, 0.05), q(&zs, 0.50), q(&zs, 0.95)
    );
    // Sign structure: fraction of points with x>0, and mean z for x<0 vs x>0 (asymmetry cue).
    let x_pos = all.iter().filter(|p| p[0] > 0.0).count();
    let z_left: Vec<f64> = all.iter().filter(|p| p[0] < 0.0).map(|p| p[2]).collect();
    let z_right: Vec<f64> = all.iter().filter(|p| p[0] > 0.0).map(|p| p[2]).collect();
    let mz = |v: &Vec<f64>| if v.is_empty() { f64::NAN } else { v.iter().sum::<f64>() / v.len() as f64 };
    println!(
        "x>0 frac={:.2}  mean_z(x<0)={:8.2} mean_z(x>0)={:8.2}",
        x_pos as f64 / all.len() as f64,
        mz(&z_left),
        mz(&z_right)
    );
    Ok(())
}
