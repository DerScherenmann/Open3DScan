//! Bounded live backend measurement without a viewport. Physical Start begins fusion.
use scan_api::{BackendEvent, CaptureCmd, ScanMode, ScannerBackend, UiCommand};
use scan_backend::WorkerBackend;
use std::time::{Duration, Instant};

fn main() -> Result<(), String> {
    let mut args = std::env::args().skip(1);
    let mode = match args.next().as_deref().unwrap_or("laser") {
        "laser" => ScanMode::BlueLaser7Line,
        "nir" => ScanMode::NirStructuredLight,
        _ => return Err("usage: measure_live [laser|nir] [seconds]".into()),
    };
    let seconds: u64 = args
        .next()
        .unwrap_or("60".into())
        .parse()
        .map_err(|_| "invalid seconds")?;
    if !(1..=120).contains(&seconds) {
        return Err("seconds must be 1..=120".into());
    }
    let mut backend = WorkerBackend::new();
    backend.send(UiCommand::Capture(CaptureCmd::SetScanMode(mode)))?;
    backend.send(UiCommand::Capture(CaptureCmd::StartScan))?;
    let start = Instant::now();
    let mut status_at = start;
    while start.elapsed() < Duration::from_secs(seconds) {
        backend.tick(1.0 / 60.0);
        for event in backend.poll_events() {
            println!("{:.3}s {event:?}", start.elapsed().as_secs_f64());
            if let BackendEvent::ToastError(message) = event {
                return Err(message);
            }
        }
        if status_at.elapsed() >= Duration::from_secs(1) {
            let state = backend.snapshot();
            println!(
                "{:.3}s status={:?} fps={:.1} tracking={:?} points={}",
                start.elapsed().as_secs_f64(),
                state.device.session_state,
                state.device.fps,
                state.device.tracking_health,
                state.device.total_points
            );
            status_at = Instant::now();
        }
        std::thread::sleep(Duration::from_secs_f64(1.0 / 60.0));
    }
    backend.send(UiCommand::Capture(CaptureCmd::StopScan))?;
    let stop = Instant::now();
    while stop.elapsed() < Duration::from_secs(6) {
        backend.tick(1.0 / 60.0);
        for event in backend.poll_events() {
            println!("{:.3}s {event:?}", start.elapsed().as_secs_f64());
        }
        std::thread::sleep(Duration::from_secs_f64(1.0 / 60.0));
    }
    Ok(())
}
