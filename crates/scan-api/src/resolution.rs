//! Central voxel-resolution domain for TSDF fusion and meshing.
//!
//! Single source of truth for the allowed fixed voxel range, the experimental
//! fine-resolution band, and the adaptive-resolution configuration (research branch
//! `research/precision-adaptive-tsdf`). Every UI, CLI, API, and backend entry point that
//! accepts a voxel resolution must route the raw value through [`normalize_voxel_mm`] and
//! report the returned effective resolution — silent `f32::clamp` calls along the
//! pipeline are forbidden because they decouple the selected from the actually used
//! resolution (previously `crates/scan-backend/src/ops/mesh.rs` clamped 0.02..=2.00 mm
//! requests to 1.0..=12.0 mm without notice while naming meshes after the request).

/// Smallest supported voxel size in mm.
pub const MIN_VOXEL_MM: f32 = 0.02;
/// Largest supported voxel size in mm.
pub const MAX_VOXEL_MM: f32 = 2.0;

/// Voxel sizes below this threshold are flagged experimental: their benefit and
/// performance on real Raptor data are not yet validated (Stage 0/3 of
/// `docs/architecture/precision-reconstruction-research.md` are pending).
pub const EXPERIMENTAL_BELOW_MM: f32 = 0.10;

/// Fallback applied to non-finite or unparsable resolution input.
pub const DEFAULT_VOXEL_MM: f32 = 0.5;

/// Result of normalizing a requested voxel resolution.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NormalizedVoxel {
    /// The resolution as requested by the user (after non-finite fallback).
    pub requested_mm: f32,
    /// The resolution that will actually be used (clamped into
    /// `MIN_VOXEL_MM..=MAX_VOXEL_MM`).
    pub effective_mm: f32,
    /// True when `effective_mm != requested_mm` — callers must surface this
    /// in mesh names, logs, or metadata instead of reporting the request.
    pub clamped: bool,
    /// True when the effective resolution is below [`EXPERIMENTAL_BELOW_MM`].
    pub experimental: bool,
}

/// Normalize a raw requested voxel resolution into the supported fixed range.
///
/// Non-finite input (NaN, ±inf, unparsable strings mapped to NaN) falls back to
/// [`DEFAULT_VOXEL_MM`]. The return value carries clamp/experimental flags so callers
/// can report the *effective* resolution — never re-derive it.
pub fn normalize_voxel_mm(requested: f32) -> NormalizedVoxel {
    let requested_mm = if requested.is_finite() {
        requested
    } else {
        DEFAULT_VOXEL_MM
    };
    let effective_mm = requested_mm.clamp(MIN_VOXEL_MM, MAX_VOXEL_MM);
    NormalizedVoxel {
        requested_mm,
        effective_mm,
        clamped: effective_mm != requested_mm,
        experimental: effective_mm < EXPERIMENTAL_BELOW_MM,
    }
}

impl Default for ResolutionMode {
    fn default() -> Self {
        Self::Fixed {
            voxel_mm: DEFAULT_VOXEL_MM,
        }
    }
}

/// Resolution operating mode of the TSDF configuration (fixed vs adaptive).
///
/// Adaptive reconstruction (Stage 3 of the research proposal) is **not implemented
/// yet**: the configuration below prepares the interfaces and persistence, but backends
/// must refuse adaptive requests with an explicit error instead of silently falling
/// back to a fixed resolution.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ResolutionMode {
    /// Single manually selected voxel size, [`MIN_VOXEL_MM`]..=[`MAX_VOXEL_MM`] mm.
    Fixed { voxel_mm: f32 },
    /// Bounded multiresolution refinement between `min_mm` and `max_mm`
    /// (interfaces prepared; fusion not yet implemented — see [`ResolutionMode`] docs).
    Adaptive { min_mm: f32, max_mm: f32 },
}

impl ResolutionMode {
    /// Human-readable summary of the actually used resolution level(s).
    /// For [`ResolutionMode::Adaptive`] this reports "not implemented" rather than
    /// inventing levels that no adaptive backend has produced.
    pub fn effective_description(&self) -> String {
        match *self {
            ResolutionMode::Fixed { voxel_mm } => {
                let n = normalize_voxel_mm(voxel_mm);
                if n.experimental {
                    format!("{:.2} mm (experimental)", n.effective_mm)
                } else {
                    format!("{:.2} mm", n.effective_mm)
                }
            }
            ResolutionMode::Adaptive { .. } => {
                "adaptive: not implemented yet (no resolution levels available)".to_string()
            }
        }
    }
}

/// Default adaptive resolution bounds in mm (interim task specification).
pub const ADAPTIVE_DEFAULT_MIN_MM: f32 = 0.20;
pub const ADAPTIVE_DEFAULT_MAX_MM: f32 = 0.50;

/// Validated adaptive-resolution bounds with the built-in presets.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AdaptiveRange {
    pub min_mm: f32,
    pub max_mm: f32,
}

impl Default for AdaptiveRange {
    fn default() -> Self {
        Self {
            min_mm: ADAPTIVE_DEFAULT_MIN_MM,
            max_mm: ADAPTIVE_DEFAULT_MAX_MM,
        }
    }
}

impl AdaptiveRange {
    /// Effective (fine, coarse) cell edges for the current two-level solver.
    pub fn two_level_mm(&self) -> Result<(f32, f32), String> {
        self.validate()?;
        let fine_mm = self.max_mm * 0.5;
        if fine_mm < self.min_mm {
            return Err("two-level adaptive reconstruction requires a max/min ratio of at least two".into());
        }
        Ok((fine_mm, self.max_mm))
    }

    /// Validate user-edited bounds: finite, within the global voxel range, and
    /// `min <= max`. Returns the error message for UI display.
    pub fn validate(&self) -> Result<(), String> {
        for (label, v) in [("Minimum", self.min_mm), ("Maximum", self.max_mm)] {
            if !v.is_finite() {
                return Err(format!("Adaptive {label} is not a finite number"));
            }
            if !(MIN_VOXEL_MM..=MAX_VOXEL_MM).contains(&v) {
                return Err(format!(
                    "Adaptive {label} {v:.2} mm outside supported range {MIN_VOXEL_MM:.2}–{MAX_VOXEL_MM:.2} mm"
                ));
            }
        }
        if self.min_mm > self.max_mm {
            return Err(format!(
                "Adaptive minimum {:.2} mm exceeds maximum {:.2} mm",
                self.min_mm, self.max_mm
            ));
        }
        Ok(())
    }
}

/// Built-in adaptive resolution presets (minimum / maximum voxel size in mm).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResolutionPreset {
    MaximumPrecision,
    HighDetail,
    Standard,
    Fast,
    LargeObjects,
}

impl ResolutionPreset {
    /// All presets in UI order with their display labels.
    pub const ALL: [(Self, &'static str); 5] = [
        (Self::MaximumPrecision, "Maximum Precision"),
        (Self::HighDetail, "High Detail"),
        (Self::Standard, "Standard"),
        (Self::Fast, "Fast"),
        (Self::LargeObjects, "Large Objects"),
    ];

    /// Bounds defined by the preset table.
    pub const fn range(self) -> AdaptiveRange {
        match self {
            Self::MaximumPrecision => AdaptiveRange {
                min_mm: 0.02,
                max_mm: 0.10,
            },
            Self::HighDetail => AdaptiveRange {
                min_mm: 0.05,
                max_mm: 0.20,
            },
            Self::Standard => AdaptiveRange {
                min_mm: 0.20,
                max_mm: 0.50,
            },
            Self::Fast => AdaptiveRange {
                min_mm: 0.50,
                max_mm: 1.00,
            },
            Self::LargeObjects => AdaptiveRange {
                min_mm: 1.00,
                max_mm: 2.00,
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn normalize_keeps_supported_range() {
        let n = normalize_voxel_mm(0.5);
        assert_eq!(n.effective_mm, 0.5);
        assert!(!n.clamped);
        assert!(!n.experimental);
    }

    #[test]
    fn normalize_clamps_silently_requested_out_of_range_values() {
        // The historical bug: 0.1 mm requested became 1.0 mm used.
        let n = normalize_voxel_mm(0.1);
        assert_eq!(n.effective_mm, 0.1);
        assert!(!n.clamped);

        let n = normalize_voxel_mm(0.005);
        assert_eq!(n.effective_mm, MIN_VOXEL_MM);
        assert!(n.clamped);
        assert!(n.experimental);

        let n = normalize_voxel_mm(5.0);
        assert_eq!(n.effective_mm, MAX_VOXEL_MM);
        assert!(n.clamped);
        assert!(!n.experimental);
    }

    #[test]
    fn normalize_falls_back_on_non_finite_input() {
        let n = normalize_voxel_mm(f32::NAN);
        assert_eq!(n.effective_mm, DEFAULT_VOXEL_MM);
        assert!(!n.clamped);
        let n = normalize_voxel_mm(f32::INFINITY);
        assert_eq!(n.effective_mm, DEFAULT_VOXEL_MM);
    }

    #[test]
    fn experimental_band_flags_very_fine_resolutions() {
        assert!(normalize_voxel_mm(0.02).experimental);
        assert!(normalize_voxel_mm(0.09).experimental);
        assert!(!normalize_voxel_mm(0.10).experimental);
        assert!(!normalize_voxel_mm(2.0).experimental);
    }

    #[test]
    fn adaptive_range_default_matches_spec() {
        let r = AdaptiveRange::default();
        assert_eq!(r.min_mm, 0.20);
        assert_eq!(r.max_mm, 0.50);
        assert!(r.validate().is_ok());
    }

    #[test]
    fn adaptive_range_validation_rejects_bad_bounds() {
        assert!(AdaptiveRange {
            min_mm: 0.6,
            max_mm: 0.5
        }
        .validate()
        .is_err());
        assert!(AdaptiveRange {
            min_mm: 0.01,
            max_mm: 0.5
        }
        .validate()
        .is_err());
        assert!(AdaptiveRange {
            min_mm: 0.2,
            max_mm: 3.0
        }
        .validate()
        .is_err());
        assert!(AdaptiveRange {
            min_mm: f32::NAN,
            max_mm: 0.5
        }
        .validate()
        .is_err());
        assert!(AdaptiveRange {
            min_mm: 0.2,
            max_mm: 0.2
        }
        .validate()
        .is_ok());
    }

    #[test]
    fn presets_match_interim_task_table() {
        assert_eq!(
            ResolutionPreset::MaximumPrecision.range(),
            AdaptiveRange {
                min_mm: 0.02,
                max_mm: 0.10
            }
        );
        assert_eq!(
            ResolutionPreset::HighDetail.range(),
            AdaptiveRange {
                min_mm: 0.05,
                max_mm: 0.20
            }
        );
        assert_eq!(
            ResolutionPreset::Standard.range(),
            AdaptiveRange {
                min_mm: 0.20,
                max_mm: 0.50
            }
        );
        assert_eq!(
            ResolutionPreset::Fast.range(),
            AdaptiveRange {
                min_mm: 0.50,
                max_mm: 1.00
            }
        );
        assert_eq!(
            ResolutionPreset::LargeObjects.range(),
            AdaptiveRange {
                min_mm: 1.00,
                max_mm: 2.00
            }
        );
        assert_eq!(ResolutionPreset::ALL.len(), 5);
    }

    #[test]
    fn adaptive_effective_description_does_not_invent_levels() {
        assert!(ResolutionMode::Adaptive {
            min_mm: 0.2,
            max_mm: 0.5
        }
        .effective_description()
        .contains("not implemented"));
    }
}
