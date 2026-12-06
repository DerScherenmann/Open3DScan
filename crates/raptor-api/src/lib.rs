//! Shared, zero-dependency UI ↔ GPU ↔ Backend contract for CrealityRaptorReverse.
//!
//! Keeping this crate dependency-free prevents circular dependencies between `raptor-gpu`
//! (3D viewport renderer) and `raptor-app` (desktop frontend), while giving every workflow
//! domain its own isolated command enum.

pub mod backend;
pub mod commands;
pub mod types;

pub use backend::{PreviewCamera, RaptorBackend};
pub use commands::{
    BackendEvent, CaptureCmd, EditCmd, MeshCmd, MetrologyCmd, ProjectCmd, SceneCmd, UiCommand,
};
pub use types::*;
