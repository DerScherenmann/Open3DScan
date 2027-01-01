//! Hardware-agnostic live, worker, and mock 3D scanning backends.
//!
//! Orchestrates [`scan_driver::ScannerRegistry`], [`scan_compute::DepthPipeline`],
//! [`scan_slam`], [`scan_geom`], and [`scan_io`] behind the [`scan_api::ScannerBackend`] trait.

pub mod auto_exposure;
pub mod benchmark_worker;
pub mod board_qr;
mod capture_session;
pub mod calibration_worker;
mod fusion_worker;
pub mod live;
mod mesh_job;
pub mod mock;
pub mod ops;
mod performance;
mod surface;
mod timeline;
pub mod worker;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CaptureProfile {
    #[default]
    Standard,
    RawArchive,
}

pub fn capture_directory() -> Option<std::path::PathBuf> {
    std::env::var_os("XDG_DATA_HOME").map(std::path::PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| std::path::PathBuf::from(h).join(".local/share")))
        .map(|base| base.join("open3dscan/captures"))
}

impl CaptureProfile {
    pub fn from_recording(value: scan_api::RecordingSettings) -> Self {
        if value.mode == scan_api::RecordingMode::Standard { Self::Standard } else { Self::RawArchive }
    }
}

/// Presentation only. Default keeps CLI and non-Studio clients at native cadence.
static PREVIEW_LEVEL: std::sync::atomic::AtomicU8 = std::sync::atomic::AtomicU8::new(5);

pub fn set_preview_profile(p: scan_api::preview_profile::Profile) {
    PREVIEW_LEVEL.store(p.level, std::sync::atomic::Ordering::Relaxed);
}

pub fn current_preview_profile() -> scan_api::preview_profile::Profile {
    scan_api::preview_profile::profile(PREVIEW_LEVEL.load(std::sync::atomic::Ordering::Relaxed), 5)
}

pub use live::LiveScannerBackend;
pub use mock::MockScannerBackend;
pub use ops::clean_unused_recovery;
pub use scan_api::*;
pub use worker::WorkerBackend;
