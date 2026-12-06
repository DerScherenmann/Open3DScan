//! Vulkan/wgpu compute pipelines (laser extraction, ICP, sparse TSDF) and 3D viewport renderer.
//!
//! Shares zero-copy buffer types directly from [`raptor_api`] without circular dependencies.

pub use raptor_api::{MeshBuffer, PointCloudBuffer, ShadingMode};
