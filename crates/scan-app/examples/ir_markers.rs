//! Bounded NIR diagnostic: retain both raw streams and per-frame marker detections.
use scan_api::{ScanMode, TrackingMode};
use scan_driver::{CameraRole, ScannerRegistry, SessionConfig, SessionPacket};
use scan_io::raw_recording::{RawRecord, RawWriter, StreamKind};
use std::{
    fs::File,
    io::{BufWriter, Write},
    time::{Duration, Instant},
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args().collect();
    let dir = args
        .get(1)
        .ok_or("usage: ir_markers OUTPUT_DIR [SECONDS]")?;
    let seconds: u64 = args.get(2).map(|s| s.parse()).transpose()?.unwrap_or(8);
    std::fs::create_dir_all(dir)?;
    let registry = ScannerRegistry::with_builtin_drivers();
    let dev = registry
        .discover_all()?
        .into_iter()
        .next()
        .ok_or("scanner missing")?;
    let driver = registry
        .driver_for(&dev.info.driver_id)
        .ok_or("driver missing")?;
    let session = driver.start_session(
        &dev,
        SessionConfig {
            scan_mode: ScanMode::NirStructuredLight,
            tracking_mode: TrackingMode::Marker,
            enable_imu: false,
            start_armed: false,
            ..Default::default()
        },
    )?;
    let ir1 = dev.camera(CameraRole::Ir1).ok_or("IR1 missing")?;
    let xu = scan_driver::xu::XuHandle::open(&ir1.dev_path)?;
    let client = scan_driver::orbbec_xu::OrbbecXuClient::new(&xu);
    for (property, name) in [
        (4026, "prop_4026_baseline.bin"),
        (4027, "prop_4027_calib_table.bin"),
    ] {
        std::fs::write(format!("{dir}/{name}"), client.read_raw_data(property)?)?;
    }
    let mut raw = RawWriter::create(BufWriter::new(File::create(format!(
        "{dir}/stereo.raptor-raw"
    ))?))?;
    let mut csv = BufWriter::new(File::create(format!("{dir}/markers.csv"))?);
    writeln!(
        csv,
        "camera,sequence,timestamp_us,u,v,area,peak,circularity"
    )?;
    let start = Instant::now();
    let mut counts = [0usize; 2];
    while start.elapsed() < Duration::from_secs(seconds) {
        let Some(packet) = session.try_recv() else {
            std::thread::sleep(Duration::from_millis(1));
            continue;
        };
        let (cam, sequence, timestamp_us, width, height, gray8) = match packet {
            SessionPacket::Ir1 {
                sequence,
                timestamp_us,
                width,
                height,
                gray8,
                ..
            } => (0, sequence, timestamp_us, width, height, gray8),
            SessionPacket::Ir2 {
                sequence,
                timestamp_us,
                width,
                height,
                gray8,
            } => (1, sequence, timestamp_us, width, height, gray8),
            _ => continue,
        };
        counts[cam] += 1;
        let blobs = scan_cal::board::detect_nir_markers(&gray8, width, height, None, 150.0, 650.0);
        if counts[cam].is_multiple_of(30) {
            println!("IR{} seq={} markers={}", cam + 1, sequence, blobs.len());
        }
        for b in blobs {
            writeln!(
                csv,
                "{},{sequence},{timestamp_us},{:.3},{:.3},{},{},{:.3}",
                cam + 1,
                b.u,
                b.v,
                b.area_px,
                b.peak_intensity,
                b.circularity
            )?;
        }
        if counts[cam] == 60 {
            let mut pgm = File::create(format!("{dir}/ir{}.pgm", cam + 1))?;
            write!(pgm, "P5\n{width} {height}\n255\n")?;
            pgm.write_all(&gray8)?;
        }
        raw.write_record(&RawRecord {
            kind: if cam == 0 {
                StreamKind::Ir1
            } else {
                StreamKind::Ir2
            },
            width: width as u16,
            height: height as u16,
            fourcc: scan_driver::v4l2::FOURCC_GREY,
            sequence,
            timestamp_us,
            payload: gray8,
        })?;
    }
    drop(session);
    raw.flush()?;
    csv.flush()?;
    println!("Captured {counts:?}; emitters stopped");
    if counts.contains(&0) {
        return Err("missing IR stream".into());
    }
    Ok(())
}
