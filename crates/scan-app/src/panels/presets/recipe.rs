//! Portable capture choices. No scanner IDs, marker maps, paths or start permission.
use scan_api::{AppStateSnapshot, CaptureCmd, MarkerMode, ResolutionMode, ScanMode, TrackingMode};
use scan_backend::CaptureProfile;

pub const SIZE: [usize; 2] = [160, 80];
pub(super) const RGB_LEN: usize = SIZE[0] * SIZE[1] * 3;

#[derive(Clone, Debug, PartialEq)]
pub struct Recipe {
    pub profile: CaptureProfile,
    pub mode: ScanMode,
    pub tracking: TrackingMode,
    pub markers: MarkerMode,
    pub color: bool,
    pub white: u8,
    pub mask: u8,
    pub light: Option<bool>,
    pub hybrid: bool,
    pub adaptive: Option<(f32, f32, bool)>,
}

#[cfg(test)]
#[test]
fn scan_gallery_blocks_unsupported_tracking_and_missing_references() {
    let mut s = AppStateSnapshot::default();
    let mut r = Recipe::blue();
    s.device.scan_mode = r.mode;
    s.device.tracking_mode = TrackingMode::Geometry;
    s.device.capabilities.supported_tracking = vec![TrackingMode::Geometry];
    assert!(!r.supported(&s));
    s.device
        .capabilities
        .supported_tracking
        .push(TrackingMode::Marker);
    r.markers = MarkerMode::Hybrid;
    assert!(!r.supported(&s));
    s.reference_count = 4;
    assert!(r.supported(&s));
    let cmds = r.commands(&s, 0.2);
    assert!(
        cmds.iter()
            .any(|c| matches!(c, CaptureCmd::SetMarkerMode(MarkerMode::Hybrid)))
    );
    assert!(cmds.iter().all(|c| matches!(
        c,
        CaptureCmd::SetTrackingMode(_)
            | CaptureCmd::SetMarkerMode(_)
            | CaptureCmd::SetLiveResolution(_)
            | CaptureCmd::SetBlueOptions { .. }
    )));
}

impl Recipe {
    pub fn blue() -> Self {
        Self {
            profile: CaptureProfile::HighEnd,
            mode: ScanMode::BlueLaser7Line,
            tracking: TrackingMode::Marker,
            markers: MarkerMode::Local,
            color: false,
            white: 0,
            mask: 127,
            light: None,
            hybrid: false,
            adaptive: None,
        }
    }

    pub fn current(s: &AppStateSnapshot, profile: CaptureProfile) -> Self {
        let d = &s.device;
        Self {
            profile,
            mode: d.scan_mode,
            tracking: d.tracking_mode,
            markers: s.marker_mode,
            color: d.color_mapping,
            white: d.white_led_level,
            mask: d.blue_line_mask.clamp(1, 127),
            light: d.blue_marker_light,
            hybrid: d.hybrid_tracking,
            adaptive: match d.live_resolution {
                ResolutionMode::Fixed { .. } => None,
                ResolutionMode::Adaptive { min_mm, max_mm } => {
                    Some((min_mm, max_mm, d.manual_mode))
                }
            },
        }
    }

    pub fn nir(&self) -> bool {
        matches!(
            self.mode,
            ScanMode::NirBinned | ScanMode::NirStructuredLight
        )
    }

    pub fn supported(&self, s: &AppStateSnapshot) -> bool {
        let d = &s.device;
        (d.scan_mode == self.mode || d.capabilities.supported_modes.contains(&self.mode))
            && (d.tracking_mode == self.tracking
                || d.capabilities.supported_tracking.contains(&self.tracking))
            && (!self.nir() || !self.color || d.capabilities.has_rgb)
            && (self.tracking != TrackingMode::Marker
                || self.markers == MarkerMode::Local
                || s.reference_count >= 4)
            && (self.mode != ScanMode::BlueLaser7Line
                || d.driver_id == "creality-raptor"
                || (self.mask == 127 && self.light.is_none() && !self.hybrid))
    }

    pub fn commands(&self, s: &AppStateSnapshot, live: f32) -> Vec<CaptureCmd> {
        let d = &s.device;
        let mut out = vec![];
        if self.mode != d.scan_mode {
            out.push(CaptureCmd::SetScanMode(self.mode));
        }
        if self.tracking != d.tracking_mode {
            out.push(CaptureCmd::SetTrackingMode(self.tracking));
        }
        if self.tracking == TrackingMode::Marker && self.markers != s.marker_mode {
            out.push(CaptureCmd::SetMarkerMode(self.markers));
        }
        if self.nir() {
            out.push(CaptureCmd::SetColorMapping(self.color));
            out.push(CaptureCmd::SetWhiteLedLevel(self.white));
        } else if self.mode == ScanMode::BlueLaser7Line && d.driver_id == "creality-raptor" {
            out.push(CaptureCmd::SetBlueOptions {
                mask: self.mask,
                marker_light: self.light,
            });
            if self.tracking == TrackingMode::Marker && self.hybrid != d.hybrid_tracking {
                out.push(CaptureCmd::SetHybridTracking(self.hybrid));
            }
        }
        out.push(match self.adaptive {
            None => CaptureCmd::SetLiveResolution(ResolutionMode::Fixed { voxel_mm: live }),
            Some((_, max, true)) => CaptureCmd::SetManualResolution(max),
            Some((min_mm, max_mm, false)) => {
                CaptureCmd::SetLiveResolution(ResolutionMode::Adaptive { min_mm, max_mm })
            }
        });
        out
    }

    pub(super) fn encode(&self) -> String {
        serde_json::json!([
            format!("{:?}", self.profile),
            format!("{:?}", self.mode),
            format!("{:?}", self.tracking),
            format!("{:?}", self.markers),
            self.color,
            self.white,
            self.mask,
            self.light,
            self.hybrid,
            self.adaptive
        ])
        .to_string()
    }
    pub(super) fn decode(v: &str) -> Option<Self> {
        type Fields<'a> = (
            &'a str,
            &'a str,
            &'a str,
            &'a str,
            bool,
            u8,
            u8,
            Option<bool>,
            bool,
            Option<(f32, f32, bool)>,
        );
        let (p, m, t, r, color, white, mask, light, hybrid, adaptive): Fields<'_> =
            serde_json::from_str(v).ok()?;
        if white > 4 || !(1..=127).contains(&mask) {
            return None;
        }
        if let Some((min_mm, max_mm, _)) = adaptive {
            scan_api::AdaptiveRange { min_mm, max_mm }
                .two_level_mm()
                .ok()?;
        }
        Some(Self {
            profile: match p {
                "HighEnd" => CaptureProfile::HighEnd,
                "Classic" => CaptureProfile::Classic,
                "LaserPlus" => CaptureProfile::LaserPlus,
                _ => return None,
            },
            mode: match m {
                "BlueLaser7Line" => ScanMode::BlueLaser7Line,
                "BlueLaserCrossLines" => ScanMode::BlueLaserCrossLines,
                "NirStructuredLight" => ScanMode::NirStructuredLight,
                "NirBinned" => ScanMode::NirBinned,
                _ => return None,
            },
            tracking: match t {
                "Marker" => TrackingMode::Marker,
                "Geometry" => TrackingMode::Geometry,
                "Texture" => TrackingMode::Texture,
                _ => return None,
            },
            markers: match r {
                "Local" => MarkerMode::Local,
                "Hybrid" => MarkerMode::Hybrid,
                "Reference" => MarkerMode::Reference,
                _ => return None,
            },
            color,
            white,
            mask,
            light,
            hybrid,
            adaptive,
        })
    }
}
