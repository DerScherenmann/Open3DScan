//! Bounded, explicitly launched transport shutdown check; never runs under cargo test.
use scan_api::{BackendEvent, CaptureCmd, ScanMode, ScanSessionState, ScannerBackend, UiCommand};
use scan_backend::WorkerBackend;
use std::time::{Duration, Instant};

fn video_fds() -> usize {
    std::fs::read_dir("/proc/self/fd")
        .into_iter()
        .flatten()
        .flatten()
        .filter_map(|fd| std::fs::read_link(fd.path()).ok())
        .filter(|target| target.to_string_lossy().starts_with("/dev/video"))
        .count()
}

fn poll(backend: &mut WorkerBackend) {
    backend.tick(0.01);
    for event in backend.poll_events() {
        if let BackendEvent::ToastError(message) = event {
            eprintln!("backend: {message}");
        }
    }
    std::thread::sleep(Duration::from_millis(10));
}

fn main() -> Result<(), String> {
    if std::env::args().nth(1).as_deref() != Some("--confirmed-safe-scanner") {
        return Err(
            "Requires explicit safe physical scanner placement and --confirmed-safe-scanner".into(),
        );
    }
    let mut backend = WorkerBackend::new();
    let run = (|| {
        backend.send(UiCommand::Capture(CaptureCmd::SetScanMode(
            ScanMode::BlueLaser7Line,
        )))?;
        if std::env::args().nth(2).as_deref() == Some("--p6") {
            for cmd in [
                CaptureCmd::SetMemoryPolicy {
                    automatic: true,
                    manual_mb: 2048,
                    reserve_pct: 20,
                },
                CaptureCmd::SetNoiseFilter(scan_api::NoiseFilter::Adaptive),
                CaptureCmd::SetManualResolution(0.4),
            ] {
                backend.send(UiCommand::Capture(cmd))?;
            }
        }
        backend.send(UiCommand::Capture(CaptureCmd::StartScan))?;
        let arm = Instant::now();
        while backend.snapshot().device.session_state != ScanSessionState::Paused
            || backend.snapshot().device.waiting_for_stereo
            || video_fds() == 0
        {
            if arm.elapsed() > Duration::from_secs(8) {
                return Err("arm did not reach Armed".into());
            }
            poll(&mut backend);
        }
        backend.send(UiCommand::Capture(CaptureCmd::ToggleScan))?;
        let scan = Instant::now();
        let mut was_scanning = false;
        while scan.elapsed() < Duration::from_secs(2) {
            poll(&mut backend);
            was_scanning |= backend.snapshot().device.session_state == ScanSessionState::Scanning;
        }
        let d = backend.snapshot().device;
        println!(
            "noise={:?} manual={} memory_auto={} budget={} available={} rss={} blocked={} fps={} adaptive={:?}",
            d.noise_filter,
            d.manual_mode,
            d.fusion_ram_auto,
            d.volume_budget_mb,
            d.available_mb,
            d.process_rss_mb,
            d.memory_blocked,
            d.fps,
            d.live_adaptive_stats
        );
        let fds = video_fds();
        println!(
            "before stop: scanning_seen={was_scanning} video_fds={fds} laser_flag={}",
            backend.snapshot().device.laser_enabled
        );
        if !was_scanning || fds == 0 {
            return Err("physical acquisition was not established".into());
        }
        Ok::<(), String>(())
    })();
    let stopped = Instant::now();
    backend.send(UiCommand::Capture(CaptureCmd::StopScan))?;
    let mut released_at = None;
    while stopped.elapsed() < Duration::from_secs(8) {
        poll(&mut backend);
        let snap = backend.snapshot();
        if video_fds() == 0 && released_at.is_none() {
            released_at = Some(stopped.elapsed());
            println!(
                "video descriptors closed after {} ms",
                stopped.elapsed().as_millis()
            );
        }
        if released_at.is_some()
            && !snap.device.laser_enabled
            && snap.device.session_state == ScanSessionState::Ready
        {
            println!(
                "Ready after {} ms; video_fds=0; laser_flag=false",
                stopped.elapsed().as_millis()
            );
            if stopped.elapsed() > Duration::from_secs(1) {
                return Err("Stop acknowledgement exceeded one second".into());
            }
            return run;
        }
    }
    Err(format!(
        "stop confirmation timed out: video_fds={} laser_flag={}",
        video_fds(),
        backend.snapshot().device.laser_enabled
    ))
}
