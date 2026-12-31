use super::*;
use scan_api::resolution::{MAX_VOXEL_MM, MIN_VOXEL_MM};

pub(super) fn pitch(p: &ScanPreset) -> f32 {
    match p.mesh_resolution {
        ResolutionMode::Fixed { voxel_mm } => voxel_mm,
        ResolutionMode::Adaptive { min_mm, .. } => min_mm,
    }
}

pub(super) fn valid(p: &ScanPreset) -> bool {
    let range = MIN_VOXEL_MM..=MAX_VOXEL_MM;
    range.contains(&p.tuning.live_voxel_mm)
        && p.finish.valid()
        && range.contains(&pitch(p))
        && p.recipe.as_ref().is_some_and(|r| {
            r.adaptive.is_none_or(|(min_mm, max_mm, _)| {
                scan_api::AdaptiveRange { min_mm, max_mm }
                    .two_level_mm()
                    .is_ok()
            })
        })
        && !matches!(p.ram,PresetRam::Manual(mb) if !(scan_api::FUSION_RAM_MIN_MB..=scan_api::FUSION_RAM_MAX_MB).contains(&mb))
}
fn mm(ui: &mut Ui, v: &mut f32, min: f32) {
    ui.add(
        egui::DragValue::new(v)
            .speed(0.01)
            .range(min..=MAX_VOXEL_MM)
            .custom_parser(parse_mm)
            .max_decimals(3)
            .suffix(" mm"),
    );
}
pub(super) fn fields(ui: &mut Ui, p: &mut ScanPreset, s: &AppStateSnapshot, de: bool) {
    let t = |a, b| tr(de, a, b);
    let d = &s.device;
    let caps = &d.capabilities;
    let r = p.recipe.as_mut().unwrap();
    ui.add_space(5.);
    crate::settings::capture_options(ui, &mut r.profile, de);
    ui.separator();
    // Older presets inherit the current policy without becoming edited on selection.
    let mut policy = p.recording.unwrap_or(s.recording);
    recording::options(ui, &mut policy, r.profile, de);
    if policy != s.recording || p.recording.is_some() {
        p.recording = Some(policy);
    }
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        ui.strong(t("Scanmodus", "Scan mode"));
        for (m, label) in [
            (ScanMode::BlueLaser7Line, t("7 Linien", "7 lines")),
            (
                ScanMode::BlueLaserCrossLines,
                t("Kreuzlinien", "Cross lines"),
            ),
            (ScanMode::NirStructuredLight, "NIR"),
            (ScanMode::NirBinned, "NIR 2×2"),
        ] {
            if caps.supported_modes.contains(&m) || r.mode == m || d.scan_mode == m {
                ui.selectable_value(&mut r.mode, m, label);
            }
        }
    });
    ui.horizontal_wrapped(|ui| {
        ui.strong("Tracking");
        ui.selectable_value(
            &mut r.tracking,
            TrackingMode::Marker,
            t("Marker", "Markers"),
        );
        ui.selectable_value(
            &mut r.tracking,
            TrackingMode::Geometry,
            t("Geometrie", "Geometry"),
        );
        if r.tracking == TrackingMode::Texture || d.tracking_mode == TrackingMode::Texture {
            ui.selectable_value(
                &mut r.tracking,
                TrackingMode::Texture,
                t("Textur", "Texture"),
            );
        }
    });
    if r.tracking == TrackingMode::Marker {
        ui.horizontal_wrapped(|ui| {
            ui.label(t("Drehteller", "Turntable"));
            ui.selectable_value(&mut r.markers, MarkerMode::Local, t("Lokal", "Local"));
            ui.selectable_value(
                &mut r.markers,
                MarkerMode::Reference,
                t("Nur Referenz", "Reference only"),
            );
            ui.selectable_value(&mut r.markers, MarkerMode::Hybrid, "Hybrid");
            ui.small(format!(
                "{} {}",
                s.reference_count,
                t("Referenzmarker", "reference markers")
            ));
        });
    }
    if r.nir() {
        ui.horizontal_wrapped(|ui| {
            if caps.has_rgb {
                ui.checkbox(&mut r.color, t("Farbe", "Color"));
            }
            ui.label(t("Weiße LEDs", "White LEDs"));
            ui.add(egui::DragValue::new(&mut r.white).range(0..=4));
        });
    } else if r.mode == ScanMode::BlueLaser7Line && d.driver_id == "creality-raptor" {
        ui.horizontal_wrapped(|ui| {
            ui.label(t("Scanlinien", "Scan lines"));
            if ui
                .selectable_label(r.mask == 127, t("Alle", "All"))
                .clicked()
            {
                r.mask = 127;
            }
            for i in 0..7 {
                let bit = 1 << i;
                if ui
                    .selectable_label(r.mask & bit != 0, (i + 1).to_string())
                    .clicked()
                    && r.mask != bit
                {
                    r.mask = if r.mask == 127 { bit } else { r.mask ^ bit };
                }
            }
        });
        ui.horizontal_wrapped(|ui| {
            ui.label(t("Markerlicht", "Marker light"));
            ui.selectable_value(&mut r.light, None, "Auto");
            ui.selectable_value(&mut r.light, Some(true), t("Ein", "On"));
            ui.selectable_value(&mut r.light, Some(false), t("Aus", "Off"));
            if r.tracking == TrackingMode::Marker {
                ui.checkbox(
                    &mut r.hybrid,
                    t(
                        "Hybridtracking · experimentell",
                        "Hybrid tracking · experimental",
                    ),
                );
            }
        });
    }
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        ui.strong(t("Live-Fusion", "Live fusion"));
        if ui
            .selectable_label(r.adaptive.is_none(), t("Fest", "Fixed"))
            .clicked()
        {
            r.adaptive = None;
        }
        for (manual, label) in [(false, "Auto"), (true, t("Manuell", "Manual"))] {
            if ui
                .selectable_label(r.adaptive.is_some_and(|a| a.2 == manual), label)
                .clicked()
            {
                let hi = p.tuning.live_voxel_mm.max(2. * MIN_VOXEL_MM);
                r.adaptive = Some((hi * 0.5, hi, manual));
            }
        }
        if let Some((lo, hi, manual)) = &mut r.adaptive {
            ui.label(t("Grob", "Coarse"));
            mm(ui, hi, 2. * MIN_VOXEL_MM);
            if *manual {
                *lo = *hi * 0.5;
            } else {
                ui.label("Min.");
                mm(ui, lo, MIN_VOXEL_MM);
            }
            ui.small(format!("{}: {:.3} mm", t("Fein", "Fine"), *hi * 0.5));
        } else {
            mm(ui, &mut p.tuning.live_voxel_mm, MIN_VOXEL_MM);
        }
    });
    ui.horizontal_wrapped(|ui| {
        ui.strong(t("Nach Stopp", "After Stop"));
        ui.selectable_value(&mut p.finish.mode, FinishMode::Live, "Live");
        ui.selectable_value(&mut p.finish.mode, FinishMode::Auto, "Auto");
        ui.selectable_value(&mut p.finish.mode, FinishMode::Manual, t("Manuell", "Manual"));
    });
    if p.finish.mode == FinishMode::Live {
        ui.small(t("Live-Punktwolke direkt behalten. Keine zweite Fusion.", "Keep the live cloud without a second fusion."));
    } else {
        ui.horizontal_wrapped(|ui| {
            ui.label(t("Qualitätsfusion · Voxel", "Quality fusion · voxel"));
            mm(ui, &mut p.finish.voxel, MIN_VOXEL_MM);
        });
        crate::panels::support_weighting(ui, de, &mut p.finish.supported);
        ui.small(t("V2 · lokale Normalen · keine Ausschlussfilter", "V2 · local normals · no exclusion filters"));
        ui.small(if p.finish.mode == FinishMode::Auto {
            t("Nach Stopp einmal aus den Originalmessungen fusionieren. Die fertige Wolke direkt weiterverwenden.", "Fuse original measurements once after Stop. Use the resulting cloud directly.")
        } else {
            t("Qualitätsfusion über der Zeitleiste des Originalscans starten.", "Start quality fusion above the original scan timeline.")
        });
        if r.adaptive.is_some() || r.mode != ScanMode::BlueLaser7Line || r.tracking != TrackingMode::Marker {
            ui.colored_label(STATUS_YELLOW, t("Ohne Messzeitleiste bleibt die Live-Wolke. Für neue Zeitleisten: 7 Linien, Marker, festes Live-Raster.", "Without a timeline the live cloud remains. New timelines require 7 lines, markers and a fixed live grid."));
        }
    }
    ui.horizontal_wrapped(|ui| {
        ui.strong(t("Netzraster", "Mesh grid"));
        if let ResolutionMode::Fixed { voxel_mm } = &mut p.mesh_resolution {
            mm(ui, voxel_mm, MIN_VOXEL_MM);
        } else if ui
            .button(t("Auf festes Raster wechseln", "Switch to fixed grid"))
            .clicked()
        {
            p.mesh_resolution = ResolutionMode::Fixed { voxel_mm: 0.5 };
        }
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(t("Rauschfilter", "Noise filter"));
        for f in [
            NoiseFilter::Off,
            NoiseFilter::Classic,
            NoiseFilter::Adaptive,
            NoiseFilter::Strict,
        ] {
            ui.selectable_value(&mut p.noise_filter, f, filter_name(f, de));
        }
    });
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        ui.strong(t("Belichtung", "Exposure"));
        ui.checkbox(&mut p.auto_exposure, "Auto");
        ui.add_enabled(
            !p.auto_exposure,
            egui::DragValue::new(&mut p.exposure_us)
                .range(caps.exposure_range_us.0..=caps.exposure_range_us.1)
                .suffix(" µs"),
        );
        ui.label(t("Verstärkung", "Gain"));
        ui.add_enabled(
            !p.auto_exposure,
            egui::DragValue::new(&mut p.gain).range(caps.gain_range.0..=caps.gain_range.1),
        );
    });
    let a = &mut p.tuning;
    ui.horizontal_wrapped(|ui| {
        ui.label(t("Marker · Minimum / Offset", "Markers · minimum / offset"));
        ui.add(egui::DragValue::new(&mut a.marker_threshold_min).range(16..=220));
        ui.add(egui::DragValue::new(&mut a.marker_threshold_offset).range(4..=80));
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(t("Laser · Minimum / Offset", "Laser · minimum / offset"));
        ui.add(egui::DragValue::new(&mut a.laser_threshold_min).range(8..=120));
        ui.add(egui::DragValue::new(&mut a.laser_threshold_offset).range(4..=40));
    });
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        ui.strong("RAM");
        ui.selectable_value(&mut p.ram, PresetRam::Keep, t("Beibehalten", "Keep"));
        ui.selectable_value(&mut p.ram, PresetRam::Auto, "Auto");
        if ui
            .selectable_label(
                matches!(p.ram, PresetRam::Manual(_)),
                t("Manuell", "Manual"),
            )
            .clicked()
        {
            p.ram = PresetRam::Manual(d.fusion_ram_mb);
        }
        if let PresetRam::Manual(v) = &mut p.ram {
            ui.add(
                egui::DragValue::new(v)
                    .range(scan_api::FUSION_RAM_MIN_MB..=scan_api::FUSION_RAM_MAX_MB)
                    .speed(64)
                    .suffix(" MiB"),
            );
        }
        if p.ram != PresetRam::Keep {
            ui.label(t("Reserve", "Reserve"));
            ui.add(
                egui::DragValue::new(&mut p.reserve_pct)
                    .range(10..=40)
                    .suffix(" %"),
            );
        }
    });
}

// Ordinal design guidance, never an uncertainty estimate or measured accuracy.
fn ratings(p: &ScanPreset) -> [usize; 5] {
    let r = p.recipe.as_ref().unwrap();
    let live = r.adaptive.map_or(p.tuning.live_voxel_mm, |a| a.1 * 0.5);
    let granularity = |h: f32| -> usize {
        if h < 0.1 {
            5
        } else if h <= 0.15 {
            4
        } else if h <= 0.3 {
            3
        } else if h <= 0.5 {
            2
        } else {
            1
        }
    };
    let grid = granularity(pitch(p));
    let detail = grid.min(granularity(live) + 1);
    let fine = live < 0.1 || pitch(p) < 0.1;
    let accuracy = if fine {
        2
    } else {
        detail.min(if r.nir() {
            2
        } else if r.tracking == TrackingMode::Marker {
            4
        } else {
            3
        })
    };
    let edges = if fine {
        2
    } else {
        detail
            .saturating_sub(usize::from(p.noise_filter == NoiseFilter::Strict))
            .max(1)
    };
    [
        accuracy,
        grid,
        edges,
        6 - granularity(live),
        6 - granularity(live.min(pitch(p))),
    ]
}
impl Gallery {
    pub(super) fn rating(&mut self, ui: &mut Ui, de: bool) {
        let t = |a, b| tr(de, a, b);
        ui.strong(t("Eignung · Schätzung", "Suitability · estimate"));
        self.picture_controls(ui, de);
        let p = &self.draft;
        let r = p.recipe.as_ref().unwrap();
        ui.label(
            RichText::new(if p.name.is_empty() {
                t("Aktuelle Werte", "Current settings")
            } else {
                preset_name(p, de)
            })
            .strong()
            .color(ACCENT_CYAN),
        );
        let live = r.adaptive.map_or(p.tuning.live_voxel_mm, |a| a.1 * 0.5);
        let live_label = r
            .adaptive
            .map_or_else(|| live.to_string(), |a| format!("{} / {}", live, a.1));
        ui.label(format!(
            "Live: {live_label} mm   ·   {}: {} mm",
            t("Netz", "Mesh"),
            pitch(p)
        ));
        let mode = match p.finish.mode {
            FinishMode::Live => "Live",
            FinishMode::Auto => "Auto",
            FinishMode::Manual => t("Manuell", "Manual"),
        };
        if p.finish.mode == FinishMode::Live {
            ui.label(t("Nach Stopp: Live-Punktwolke", "After Stop: live cloud"));
        } else {
            ui.label(format!("{}: {mode} · {} mm", t("Qualitätsfusion", "Quality fusion"), p.finish.voxel));
        }
        ui.separator();
        for (label, n) in [
            t("Genauigkeitspotenzial", "Accuracy potential"),
            t("Voxel-Feinheit · Netz", "Voxel fineness · mesh"),
            t("Kantenerhalt", "Edge retention"),
            t("Große Flächen", "Large surfaces"),
            t("Speichereffizienz", "Memory efficiency"),
        ]
        .into_iter()
        .zip(ratings(p))
        {
            let color = match n {
                1 => STATUS_RED,
                2 | 3 => STATUS_YELLOW,
                _ => STATUS_GREEN,
            };
            ui.horizontal(|ui| {
                ui.label(label);
                ui.colored_label(color, format!("{n}/5"));
            });
            let (rect, _) =
                ui.allocate_exact_size(vec2(ui.available_width(), 7.), egui::Sense::hover());
            let step = (rect.width() + 3.) / 5.;
            for i in 0..5 {
                ui.painter().rect_filled(
                    Rect::from_min_size(rect.min + vec2(i as f32 * step, 0.), vec2(step - 3., 7.)),
                    2,
                    if i < n { color } else { SURFACE_BG },
                );
            }
            ui.add_space(5.);
        }
        ui.small(t("Orientierung nach Raster, Modus und Filter. Keine Messwerte. Abdeckung und Kalibrierung entscheiden mit.","Guidance based on grid, mode and filter, not measurements. Coverage and calibration also matter."));
        if live < 0.1 || pitch(p) < 0.1 {
            ui.colored_label(STATUS_YELLOW,t("Experimentell: Unter 0,10 mm können bei geringer Punktdichte Löcher entstehen.","Experimental: below 0.10 mm, sparse data may cause holes."));
        }
        if p.name == "Präzisionsteil · Drehteller" {
            ui.small(t("Mit geladener Markerkarte: Hybrid für zusätzliche Aufkleber am Teil. Sonst lokal scannen.","With a marker map use Hybrid for extra stickers on the part. Otherwise scan locally."));
        }
    }
}
