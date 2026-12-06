//! Working-distance telemetry & 16-bin histogram matching CrealityScan's HUD convention:
//! - `< 150 mm`  -> `TooNear` (Red)
//! - `150..=400` -> `Optimal` (Green)
//! - `> 400 mm`  -> `TooFar`  (Blue)

pub const OPTIMAL_MIN_MM: f64 = 150.0;
pub const OPTIMAL_MAX_MM: f64 = 400.0;
pub const HIST_MIN_MM: f64 = 100.0;
pub const HIST_MAX_MM: f64 = 500.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DistanceZone {
    NoTarget,
    /// `< 150 mm` (Red)
    TooNear,
    /// `150..=400 mm` (Green)
    Optimal,
    /// `> 400 mm` (Blue)
    TooFar,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DistanceTelemetry {
    pub median_mm: Option<f32>,
    pub zone: DistanceZone,
    /// 16-bin normalized histogram across `100..500 mm` (matches `raptor_api::DeviceStatus`).
    pub histogram: [f32; 16],
    /// Fraction of observed points/markers inside the optimal `150..=400 mm` window.
    pub optimal_ratio: f32,
}

impl Default for DistanceTelemetry {
    fn default() -> Self {
        Self {
            median_mm: None,
            zone: DistanceZone::NoTarget,
            histogram: [0.0; 16],
            optimal_ratio: 0.0,
        }
    }
}

/// Evaluate working distance, zone, and 16-bin normalized histogram from 3D laser points
/// and/or triangulated 3D marker Z-depths (in mm).
pub fn evaluate_distance_z(z_samples_mm: &[f64]) -> DistanceTelemetry {
    let mut valid: Vec<f64> = z_samples_mm
        .iter()
        .copied()
        .filter(|&z| z.is_finite() && z > 20.0 && z < 1500.0)
        .collect();
    if valid.is_empty() {
        return DistanceTelemetry::default();
    }

    valid.sort_by(|a, b| a.total_cmp(b));
    let median = valid[valid.len() / 2];

    let mut bins = [0u32; 16];
    let mut optimal_count = 0usize;
    let span = HIST_MAX_MM - HIST_MIN_MM;
    for &z in &valid {
        if (OPTIMAL_MIN_MM..=OPTIMAL_MAX_MM).contains(&z) {
            optimal_count += 1;
        }
        let norm = ((z - HIST_MIN_MM) / span).clamp(0.0, 0.9999);
        let idx = (norm * 16.0) as usize;
        bins[idx] += 1;
    }

    let max_bin = bins.iter().copied().max().unwrap_or(1).max(1) as f32;
    let mut histogram = [0.0f32; 16];
    for (dst, &cnt) in histogram.iter_mut().zip(bins.iter()) {
        *dst = cnt as f32 / max_bin;
    }

    let zone = if median < OPTIMAL_MIN_MM {
        DistanceZone::TooNear
    } else if median <= OPTIMAL_MAX_MM {
        DistanceZone::Optimal
    } else {
        DistanceZone::TooFar
    };

    DistanceTelemetry {
        median_mm: Some(median as f32),
        zone,
        histogram,
        optimal_ratio: optimal_count as f32 / valid.len() as f32,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn classifies_near_optimal_and_far_zones() {
        assert_eq!(evaluate_distance_z(&[120.0, 130.0]).zone, DistanceZone::TooNear);
        let opt = evaluate_distance_z(&[260.0, 275.0, 290.0]);
        assert_eq!(opt.zone, DistanceZone::Optimal);
        assert!((opt.optimal_ratio - 1.0).abs() < 1e-6);
        assert!(opt.histogram.iter().any(|&v| (v - 1.0).abs() < 1e-6));
        assert_eq!(evaluate_distance_z(&[450.0, 480.0]).zone, DistanceZone::TooFar);
    }
}
