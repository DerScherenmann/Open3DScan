//! Modular Vulkan/CPU compute pipelines (stripes, NIR stereo, markers, sparse TSDF)
//! and 3D viewport renderer.
//!
//! Shares zero-copy buffer types directly from [`scan_api`] without circular dependencies.

pub mod camera;
pub mod compute;
pub mod gpu;
pub mod live_preview;
pub mod mesh_compare;
pub mod renderer;

pub use camera::{OrbitCamera, identity_mat4, mat4_mul};
pub use compute::{ComputeContext, ComputeProfile, DepthPipeline};
pub use renderer::{LaserLineRenderItem, MarkerRenderItem, RenderItem, ViewportRenderer};
pub use scan_api::{MeshBuffer, PointCloudBuffer, ShadingMode};
