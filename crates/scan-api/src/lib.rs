//! Shared, zero-dependency UI ↔ Compute ↔ Backend contract for multi-scanner 3D scanning.
//!
//! Keeping this crate dependency-free prevents circular dependencies between `scan-compute`
//! (compute pipelines + 3D viewport renderer) and `scan-app` (desktop frontend), while giving
//! every workflow domain its own isolated command enum.

pub mod backend;
pub mod commands;
pub mod types;

pub use backend::{PreviewCamera, ScannerBackend};
pub use commands::{
    BackendEvent, CaptureCmd, EditCmd, MeshCmd, MetrologyCmd, ProjectCmd, SceneCmd, UiCommand,
};
pub use types::*;
