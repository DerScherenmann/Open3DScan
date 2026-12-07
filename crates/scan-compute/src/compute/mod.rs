//! Modular Vulkan & CPU-reference compute stages for multi-scanner 3D reconstruction.

pub mod context;
pub mod markers;
pub mod nir;
pub mod pipeline;
pub mod profile;
pub mod stripes;
pub mod tsdf;

pub use context::ComputeContext;
pub use markers::{CpuMarkerDetector, MarkerDetector, MarkerObservation, VulkanMarkerDetector};
pub use nir::{CpuNirMatcher, NirDepthFrame, StereoMatcher, VulkanNirMatcher};
pub use pipeline::DepthPipeline;
pub use profile::{
    ComputeProfile, MarkerConfig, NirStereoConfig, ScannerQuirks, StripeConfig, StripeOrientation,
    TsdfConfig,
};
pub use stripes::{CpuStripeExtractor, StripeExtractor, VulkanStripeExtractor};
pub use tsdf::{CpuTsdfIntegrator, TsdfIntegrator, VulkanTsdfIntegrator};
