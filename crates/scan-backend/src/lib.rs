//! Hardware-agnostic live, worker, and mock 3D scanning backends.
//!
//! Orchestrates [`scan_driver::ScannerRegistry`], [`scan_compute::DepthPipeline`],
//! [`scan_slam`], [`scan_geom`], and [`scan_io`] behind the [`scan_api::ScannerBackend`] trait.

pub mod auto_exposure;
mod fusion_worker;
pub mod live;
mod mesh_job;
pub mod mock;
pub mod ops;
mod performance;
mod surface;
pub mod worker;

pub use live::LiveScannerBackend;
pub use mock::MockScannerBackend;
pub use scan_api::*;
pub use worker::WorkerBackend;
