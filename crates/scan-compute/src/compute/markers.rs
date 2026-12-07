//! Modular reflective / NIR tracking marker detection and stereo triangulation stage.

use scan_cal::ScannerCalibration;
use scan_cal::board::{
    DetectedBlob, StereoMarker3D, detect_nir_markers, detect_retro_markers,
    triangulate_nir_markers, triangulate_nir_markers_sized, triangulate_stereo_markers,
    triangulate_stereo_markers_sized,
};

use super::profile::MarkerConfig;

#[derive(Debug, Clone, Default)]
pub struct MarkerObservation {
    pub ir1_blobs: Vec<DetectedBlob>,
    pub ir2_blobs: Vec<DetectedBlob>,
    pub markers_3d: Vec<[f64; 3]>,
}

pub trait MarkerDetector: Send + Sync {
    fn detect_blobs(
        &self,
        gray: &[u8],
        width: u32,
        height: u32,
        cfg: &MarkerConfig,
    ) -> Vec<DetectedBlob>;

    fn triangulate_stereo(
        &self,
        ir1_blobs: &[DetectedBlob],
        ir2_blobs: &[DetectedBlob],
        cal: &ScannerCalibration,
        cfg: &MarkerConfig,
    ) -> Vec<[f64; 3]>;

    fn triangulate_stereo_sized(
        &self,
        ir1_blobs: &[DetectedBlob],
        ir2_blobs: &[DetectedBlob],
        cal: &ScannerCalibration,
        cfg: &MarkerConfig,
    ) -> Vec<StereoMarker3D>;

    fn detect_and_triangulate(
        &self,
        ir1: &[u8],
        ir2: &[u8],
        width: u32,
        height: u32,
        cal: Option<&ScannerCalibration>,
        cfg: &MarkerConfig,
    ) -> MarkerObservation {
        let ir1_blobs = self.detect_blobs(ir1, width, height, cfg);
        let ir2_blobs = self.detect_blobs(ir2, width, height, cfg);
        let markers_3d = match cal {
            Some(c) if !ir1_blobs.is_empty() && !ir2_blobs.is_empty() => {
                self.triangulate_stereo(&ir1_blobs, &ir2_blobs, c, cfg)
            }
            _ => Vec::new(),
        };
        MarkerObservation {
            ir1_blobs,
            ir2_blobs,
            markers_3d,
        }
    }
}

#[derive(Debug, Default, Clone, Copy)]
pub struct CpuMarkerDetector;

impl MarkerDetector for CpuMarkerDetector {
    fn detect_blobs(
        &self,
        gray: &[u8],
        width: u32,
        height: u32,
        cfg: &MarkerConfig,
    ) -> Vec<DetectedBlob> {
        if cfg.use_nir_detector {
            detect_nir_markers(gray, width, height)
        } else {
            detect_retro_markers(gray, width, height)
        }
    }

    fn triangulate_stereo(
        &self,
        ir1_blobs: &[DetectedBlob],
        ir2_blobs: &[DetectedBlob],
        cal: &ScannerCalibration,
        cfg: &MarkerConfig,
    ) -> Vec<[f64; 3]> {
        if cfg.use_nir_detector {
            triangulate_nir_markers(ir1_blobs, ir2_blobs, cal)
        } else {
            triangulate_stereo_markers(
                ir1_blobs,
                ir2_blobs,
                cal,
                cfg.epipolar_tol_px,
                cfg.z_min_mm,
                cfg.z_max_mm,
            )
        }
    }

    fn triangulate_stereo_sized(
        &self,
        ir1_blobs: &[DetectedBlob],
        ir2_blobs: &[DetectedBlob],
        cal: &ScannerCalibration,
        cfg: &MarkerConfig,
    ) -> Vec<StereoMarker3D> {
        if cfg.use_nir_detector {
            triangulate_nir_markers_sized(ir1_blobs, ir2_blobs, cal)
        } else {
            triangulate_stereo_markers_sized(
                ir1_blobs,
                ir2_blobs,
                cal,
                cfg.epipolar_tol_px.min(0.6),
                cfg.z_min_mm,
                cfg.z_max_mm,
            )
        }
    }
}
