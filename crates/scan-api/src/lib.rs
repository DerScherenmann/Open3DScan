//! Shared, zero-dependency UI ↔ Compute ↔ Backend contract for multi-scanner 3D scanning.
//!
//! Keeping this crate dependency-free prevents circular dependencies between `scan-compute`
//! (compute pipelines + 3D viewport renderer) and `scan-app` (desktop frontend), while giving
//! every workflow domain its own isolated command enum.

pub mod backend;
pub mod commands;
pub mod memory;
pub mod preview_profile;
pub mod reconstruction;
pub mod resolution;
pub mod scanner_profile;
pub mod types;

pub use backend::{PreviewCamera, ScannerBackend};
pub use resolution::{
    AdaptiveRange, NormalizedVoxel, ResolutionMode, ResolutionPreset, normalize_voxel_mm,
};
pub use commands::{
    BackendEvent, CaptureCmd, EditCmd, MeshCmd, MetrologyCmd, ProjectCmd, ReplayMethod, SceneCmd, UiCommand,
};
pub use types::*;
