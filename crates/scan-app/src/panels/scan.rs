//! Scan stage inspector: hardware session control, scan mode presets, exposure tuning
//! with quick presets, and collapsible Raw Recording & Global Marker Map cards.

use std::path::PathBuf;

use egui::RichText;
use scan_api::{
    ButtonMappingConfig, CaptureCmd, ScanMode, ScanSessionState, ScannerButtonAction, TrackingMode,
    UiCommand,
};

use super::PanelCtx;
use super::presets::{PresetStore, ScanPreset, load_button_config, save_button_config};
use crate::icons::Icon;
use crate::theme::{STATUS_GREEN, STATUS_RED, STATUS_YELLOW, TEXT_MUTED, TEXT_SECONDARY};
use crate::ui_kit::{
    card, collapsible_card, danger_button, icon_button, labeled_slider, labeled_slider_log,
    labeled_stepped_slider, primary_button, secondary_button, section_title, segmented_pills,
    status_pill,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PrimaryScanMode {
    BlueLight,
    Nir,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TuningTab {
    PresetsAndLive,
    ScannerButtons,
}

pub struct ScanPanel {
    primary_mode: PrimaryScanMode,
    use_markers: bool,
    color_mapping: bool,
    cross_lines: bool,
    nir_binned: bool,
    raw_path: String,
    markers_path: String,
    last_exposure_sent: Option<(u32, std::time::Instant)>,
    last_gain_sent: Option<(u32, std::time::Instant)>,
    presets: PresetStore,
    selected_preset: usize,
    new_preset_name: String,
    tuning_window_open: bool,
    tuning_tab: TuningTab,
    button_config: ButtonMappingConfig,
    button_config_synced: bool,
    photo_units: bool,
}

/// Standard 1/3-EV camera shutter speed denominators (1/10000 s .. 1/83 s).
const SHUTTER_STOPS_DENOM: &[u32] = &[
    10000, 8000, 6400, 5000, 4000, 3200, 2500, 2000, 1600, 1250, 1000, 800, 640, 500, 400, 320,
    250, 200, 160, 125, 100, 83,
];

/// Standard 1/3-EV camera ISO stops (ISO 100 .. 1500, base ISO 100 = 1.0×).
const ISO_STOPS: &[u32] = &[
    100, 125, 160, 200, 250, 320, 400, 500, 640, 800, 1000, 1250, 1500,
];

fn shutter_stops_for_range(exp_min: u32, exp_max: u32) -> Vec<(u32, u32)> {
    let mut stops: Vec<(u32, u32)> = SHUTTER_STOPS_DENOM
        .iter()
        .filter_map(|&denom| {
            let us = (1_000_000.0 / denom as f64).round() as u32;
            let clamped = us.clamp(exp_min, exp_max);
            if us >= exp_min.saturating_sub(15) && us <= exp_max.saturating_add(100) {
                Some((denom, clamped))
            } else {
                None
            }
        })
        .collect();
    stops.dedup_by_key(|s| s.1);
    stops
}

fn iso_stops_for_range(gain_min: u32, gain_max: u32) -> Vec<(u32, u32)> {
    let base = gain_min.max(1) as f64;
    let mut stops: Vec<(u32, u32)> = ISO_STOPS
        .iter()
        .filter_map(|&iso| {
            let g = ((iso as f64 / 100.0) * base).round() as u32;
            if g >= gain_min && g <= gain_max {
                Some((iso, g))
            } else {
                None
            }
        })
        .collect();
    if stops.last().is_none_or(|&(_, g)| g < gain_max) {
        let max_iso = ((gain_max as f64 / base) * 100.0).round() as u32;
        stops.push((max_iso, gain_max));
    }
    stops.dedup_by_key(|s| s.1);
    stops
}

fn nearest_log_index(val: u32, values: &[(u32, u32)]) -> usize {
    let lv = (val.max(1) as f64).ln();
    values
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| {
            let da = ((a.1.max(1) as f64).ln() - lv).abs();
            let db = ((b.1.max(1) as f64).ln() - lv).abs();
            da.total_cmp(&db)
        })
        .map(|(i, _)| i)
        .unwrap_or(0)
}

fn exposure_slider(
    ui: &mut egui::Ui,
    exposure: &mut u32,
    exp_min: u32,
    exp_max: u32,
    photo_units: bool,
) -> bool {
    if !photo_units {
        return labeled_slider_log(ui, "Exposure", exposure, exp_min..=exp_max, |v| {
            format_exposure(v, false)
        });
    }
    let stops = shutter_stops_for_range(exp_min, exp_max);
    if stops.len() < 2 {
        return labeled_slider_log(ui, "Exposure", exposure, exp_min..=exp_max, |v| {
            format_exposure(v, true)
        });
    }
    let mut idx = nearest_log_index(*exposure, &stops);
    let (denom, us) = stops[idx];
    let label = format!("1/{denom} s ({:.1} ms)", us as f64 / 1000.0);
    if labeled_stepped_slider(ui, "Exposure", &mut idx, stops.len() - 1, label) {
        *exposure = stops[idx].1;
        true
    } else {
        false
    }
}

fn gain_slider(
    ui: &mut egui::Ui,
    gain: &mut u32,
    gain_min: u32,
    gain_max: u32,
    photo_units: bool,
) -> bool {
    if !photo_units {
        return labeled_slider_log(ui, "Gain", gain, gain_min..=gain_max, |v| {
            format_gain(v, gain_min, false)
        });
    }
    let stops = iso_stops_for_range(gain_min, gain_max);
    if stops.len() < 2 {
        return labeled_slider_log(ui, "Gain", gain, gain_min..=gain_max, |v| {
            format_gain(v, gain_min, true)
        });
    }
    let mut idx = nearest_log_index(*gain, &stops);
    let (iso, g) = stops[idx];
    let factor = g as f32 / gain_min.max(1) as f32;
    let label = format!("ISO {iso} ({factor:.1}×)");
    if labeled_stepped_slider(ui, "Gain", &mut idx, stops.len() - 1, label) {
        *gain = stops[idx].1;
        true
    } else {
        false
    }
}

fn format_exposure(us: u32, photo_units: bool) -> String {
    if !photo_units {
        return format!("{us} µs");
    }
    if us >= 1_000_000 {
        format!("{:.2} s", us as f64 / 1_000_000.0)
    } else {
        let denom = (1_000_000.0 / us.max(1) as f64).round().max(1.0) as u32;
        format!("1/{denom} s ({:.1} ms)", us as f64 / 1000.0)
    }
}

fn format_gain(gain: u32, gain_min: u32, photo_units: bool) -> String {
    let factor = gain as f32 / gain_min.max(1) as f32;
    if !photo_units {
        return format!("{factor:.1}×");
    }
    let iso = (factor * 100.0).round() as u32;
    format!("ISO {iso} ({factor:.1}×)")
}

impl Default for ScanPanel {
    fn default() -> Self {
        Self {
            primary_mode: PrimaryScanMode::BlueLight,
            use_markers: true,
            color_mapping: false,
            cross_lines: false,
            nir_binned: false,
            raw_path: "capture.raptor-raw".into(),
            markers_path: "captures/global_markers.raptor-markers".into(),
            last_exposure_sent: None,
            last_gain_sent: None,
            presets: PresetStore::default(),
            selected_preset: 0,
            new_preset_name: String::new(),
            tuning_window_open: false,
            tuning_tab: TuningTab::PresetsAndLive,
            button_config: load_button_config(),
            button_config_synced: false,
            photo_units: true,
        }
    }
}

impl ScanPanel {
    fn apply_preset(preset: &ScanPreset, commands: &mut Vec<UiCommand>) {
        commands.push(UiCommand::Capture(CaptureCmd::SetAutoExposure(
            preset.auto_exposure,
        )));
        if !preset.auto_exposure {
            commands.push(UiCommand::Capture(CaptureCmd::SetExposureUs(
                preset.exposure_us,
            )));
            commands.push(UiCommand::Capture(CaptureCmd::SetGain(preset.gain)));
        }
        commands.push(UiCommand::Capture(CaptureCmd::SetPruneNoiseVoxels(
            preset.prune_noise_voxels,
        )));
        commands.push(UiCommand::Capture(CaptureCmd::SetDetectionTuning(
            preset.tuning,
        )));
    }

    fn show_tuning_window(&mut self, egui_ctx: &egui::Context, ctx: &mut PanelCtx<'_>) {
        if !self.button_config_synced {
            self.button_config_synced = true;
            ctx.commands
                .push(UiCommand::Capture(CaptureCmd::SetButtonConfig(
                    self.button_config,
                )));
        }
        if !self.tuning_window_open {
            return;
        }
        let dev = &ctx.snap.device;
        let mut open = self.tuning_window_open;
        egui::Window::new("Live Preview Setup, Presets & Buttons")
            .open(&mut open)
            .resizable(true)
            .default_width(360.0)
            .show(egui_ctx, |ui| {
                let tabs = [
                    (TuningTab::PresetsAndLive, "Presets & Live"),
                    (TuningTab::ScannerButtons, "Scanner Buttons"),
                ];
                if let Some(t) = segmented_pills(ui, self.tuning_tab, &tabs) {
                    self.tuning_tab = t;
                }
                ui.add_space(6.0);

                if self.tuning_tab == TuningTab::ScannerButtons {
                    section_title(ui, "Raptor Physical Buttons");
                    ui.label(
                        RichText::new(
                            "Center Long Press uses the Raptor firmware's built-in hold trigger (~1.5–2 s, HID action=2).",
                        )
                        .size(10.5)
                        .color(TEXT_MUTED),
                    );
                    ui.add_space(6.0);

                    let mut cfg = self.button_config;
                    let mut changed = false;

                    let mut combo_row = |ui: &mut egui::Ui,
                                         id: &str,
                                         label: &str,
                                         val: &mut ScannerButtonAction| {
                        ui.horizontal(|ui| {
                            ui.label(RichText::new(label).size(11.5));
                            ui.with_layout(
                                egui::Layout::right_to_left(egui::Align::Center),
                                |ui| {
                                    egui::ComboBox::from_id_salt(id)
                                        .width(175.0)
                                        .selected_text(val.label())
                                        .show_ui(ui, |ui| {
                                            for act in ScannerButtonAction::ALL {
                                                if ui
                                                    .selectable_value(val, act, act.label())
                                                    .clicked()
                                                {
                                                    changed = true;
                                                }
                                            }
                                        });
                                },
                            );
                        });
                    };

                    combo_row(ui, "btn_center_short", "Center (Short Press)", &mut cfg.center_short);
                    combo_row(ui, "btn_center_long", "Center (Long Press)", &mut cfg.center_long);
                    ui.separator();
                    combo_row(ui, "btn_bright_up", "Brightness + (Up)", &mut cfg.brightness_up);
                    combo_row(ui, "btn_bright_dn", "Brightness − (Down)", &mut cfg.brightness_down);
                    combo_row(ui, "btn_zoom_in", "Zoom + (Left/Right)", &mut cfg.zoom_in);
                    combo_row(ui, "btn_zoom_out", "Zoom − (Left/Right)", &mut cfg.zoom_out);

                    ui.separator();
                    if labeled_slider(
                        ui,
                        "Exposure Button Step",
                        &mut cfg.exposure_step_us,
                        50..=1000,
                        |v| format!("{v} µs"),
                    ) {
                        changed = true;
                    }
                    ui.add_space(4.0);
                    if ui
                        .checkbox(
                            &mut cfg.center_double_press_stop,
                            "Double-Press Center → Stop Scan",
                        )
                        .on_hover_text(
                            "Alternative to hardware Long Press: press Center twice quickly to stop & finish the scan",
                        )
                        .changed()
                    {
                        changed = true;
                    }
                    ui.add_enabled_ui(cfg.center_double_press_stop, |ui| {
                        if labeled_slider(
                            ui,
                            "Double-Press Window",
                            &mut cfg.double_press_ms,
                            250..=1000,
                            |v| format!("{v} ms"),
                        ) {
                            changed = true;
                        }
                    });

                    ui.add_space(6.0);
                    if secondary_button(ui, "Reset Button Defaults", true).clicked() {
                        cfg = ButtonMappingConfig::default();
                        changed = true;
                    }

                    if changed {
                        self.button_config = cfg;
                        save_button_config(&cfg);
                        ctx.commands
                            .push(UiCommand::Capture(CaptureCmd::SetButtonConfig(cfg)));
                    }
                    return;
                }

                // 1. Presets
                section_title(ui, "Scan Presets");
                ui.add_space(3.0);
                if self.selected_preset >= self.presets.presets.len() {
                    self.selected_preset = 0;
                }
                let current_name = self
                    .presets
                    .presets
                    .get(self.selected_preset)
                    .map_or("Standard", |p| p.name.as_str())
                    .to_string();
                ui.horizontal(|ui| {
                    egui::ComboBox::from_id_salt("scan_preset_combo")
                        .width(ui.available_width() - 64.0)
                        .selected_text(&current_name)
                        .show_ui(ui, |ui| {
                            for (idx, p) in self.presets.presets.iter().enumerate() {
                                let label = if p.builtin {
                                    p.name.clone()
                                } else {
                                    format!("★ {}", p.name)
                                };
                                if ui
                                    .selectable_value(&mut self.selected_preset, idx, label)
                                    .clicked()
                                {
                                    Self::apply_preset(p, ctx.commands);
                                }
                            }
                        });
                    if ui.button("Apply").clicked()
                        && let Some(p) = self.presets.presets.get(self.selected_preset)
                    {
                        Self::apply_preset(p, ctx.commands);
                    }
                });

                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    let is_custom = self
                        .presets
                        .presets
                        .get(self.selected_preset)
                        .is_some_and(|p| !p.builtin);
                    let btn_space = if is_custom { 112.0 } else { 58.0 };
                    ui.add(
                        egui::TextEdit::singleline(&mut self.new_preset_name)
                            .hint_text("Preset name (e.g. 3D-Spray)…")
                            .desired_width((ui.available_width() - btn_space).max(80.0)),
                    );
                    if ui
                        .add_enabled(
                            !self.new_preset_name.trim().is_empty(),
                            egui::Button::new("Save"),
                        )
                        .clicked()
                    {
                        let preset = ScanPreset {
                            name: self.new_preset_name.trim().to_string(),
                            builtin: false,
                            auto_exposure: dev.auto_exposure,
                            exposure_us: dev.exposure_us,
                            gain: dev.gain,
                            prune_noise_voxels: dev.prune_noise_voxels,
                            tuning: dev.tuning,
                        };
                        let saved_name = preset.name.clone();
                        self.presets.save_custom(preset);
                        if let Some(pos) = self
                            .presets
                            .presets
                            .iter()
                            .position(|p| !p.builtin && p.name == saved_name)
                        {
                            self.selected_preset = pos;
                        }
                        self.new_preset_name.clear();
                    }
                    if is_custom
                        && ui
                            .button(RichText::new("Del").color(STATUS_RED))
                            .on_hover_text("Delete selected custom preset")
                            .clicked()
                    {
                        let del_name = current_name.clone();
                        self.presets.delete_custom(&del_name);
                        self.selected_preset = 0;
                    }
                });

                ui.separator();

                // 2. Optics
                ui.horizontal(|ui| {
                    section_title(ui, "Optics (Live)");
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.checkbox(&mut self.photo_units, "1/s · ISO")
                            .on_hover_text(
                                "Display shutter speed as fraction (1/x s) and gain as ISO equivalent (base ISO 100)",
                            );
                    });
                });
                ui.horizontal(|ui| {
                    let mut auto_exp = dev.auto_exposure;
                    if ui.checkbox(&mut auto_exp, "Auto Exposure").changed() {
                        ctx.commands
                            .push(UiCommand::Capture(CaptureCmd::SetAutoExposure(auto_exp)));
                    }
                    let green_btn = egui::Button::new(
                        RichText::new("● Auto 1×")
                            .size(10.5)
                            .strong()
                            .color(egui::Color32::from_rgb(12, 24, 16)),
                    )
                    .fill(STATUS_GREEN)
                    .corner_radius(egui::CornerRadius::same(10));
                    if ui
                        .add(green_btn)
                        .on_hover_text(
                            "One-shot Auto Exposure (Pentax Green Button): meter once and lock into manual mode",
                        )
                        .clicked()
                    {
                        ctx.commands
                            .push(UiCommand::Capture(CaptureCmd::AutoExposeOnce));
                    }
                });
                let photo_units = self.photo_units;
                ui.add_enabled_ui(!dev.auto_exposure, |ui| {
                    let (exp_min, exp_max) = dev.capabilities.exposure_range_us;
                    let mut exposure = dev.exposure_us;
                    if exposure_slider(ui, &mut exposure, exp_min, exp_max, photo_units) {
                        ctx.commands
                            .push(UiCommand::Capture(CaptureCmd::SetExposureUs(exposure)));
                    }
                    let (gain_min, gain_max) = dev.capabilities.gain_range;
                    if gain_max > gain_min {
                        let mut gain = dev.gain;
                        if gain_slider(ui, &mut gain, gain_min, gain_max, photo_units) {
                            ctx.commands
                                .push(UiCommand::Capture(CaptureCmd::SetGain(gain)));
                        }
                    }
                });

                if self.primary_mode == PrimaryScanMode::Nir
                    || dev.color_mapping
                    || dev.tracking_mode == TrackingMode::Texture
                {
                    let mut led_idx = usize::from(dev.white_led_level.min(4));
                    let led_label = if led_idx == 0 {
                        "Off".to_string()
                    } else {
                        format!("Level {led_idx} / 4")
                    };
                    if labeled_stepped_slider(ui, "White LEDs", &mut led_idx, 4, led_label) {
                        ctx.commands
                            .push(UiCommand::Capture(CaptureCmd::SetWhiteLedLevel(
                                led_idx as u8,
                            )));
                    }
                }

                ui.separator();

                // 3. Marker Sensitivity
                section_title(ui, "Marker Sensitivity (Live)");
                ui.label(
                    RichText::new("Higher = stricter (suppresses false markers on shiny parts)")
                        .size(10.5)
                        .color(TEXT_MUTED),
                );
                let mut tuning = dev.tuning;
                let mut tuning_changed = false;
                let mut m_min = u32::from(tuning.marker_threshold_min);
                if labeled_slider(ui, "Marker Min Brightness", &mut m_min, 16..=220, |v| {
                    format!("{v} DN")
                }) {
                    tuning.marker_threshold_min = m_min as u8;
                    tuning_changed = true;
                }
                let mut m_off = u32::from(tuning.marker_threshold_offset);
                if labeled_slider(ui, "Marker Contrast Offset", &mut m_off, 4..=80, |v| {
                    format!("+{v} DN")
                }) {
                    tuning.marker_threshold_offset = m_off as u8;
                    tuning_changed = true;
                }

                ui.separator();

                // 4. Laser Sensitivity
                section_title(ui, "Laser Sensitivity (Live)");
                ui.label(
                    RichText::new("Lower = captures darker parts · Higher = less noise")
                        .size(10.5)
                        .color(TEXT_MUTED),
                );
                if labeled_slider(
                    ui,
                    "Laser Min Brightness",
                    &mut tuning.laser_threshold_min,
                    8..=120,
                    |v| format!("{v} DN"),
                ) {
                    tuning_changed = true;
                }
                if labeled_slider(
                    ui,
                    "Laser Contrast Offset",
                    &mut tuning.laser_threshold_offset,
                    4..=40,
                    |v| format!("+{v} DN"),
                ) {
                    tuning_changed = true;
                }

                ui.separator();

                // 5. Fusion Quality
                section_title(ui, "Live Fusion & Filter");
                if labeled_slider(
                    ui,
                    "Live Voxel Size",
                    &mut tuning.live_voxel_mm,
                    0.2..=2.0,
                    |v| format!("{v:.2} mm"),
                ) {
                    tuning_changed = true;
                }
                let mut prune = dev.prune_noise_voxels;
                if ui.checkbox(&mut prune, "Prune Noise Voxels").changed() {
                    ctx.commands
                        .push(UiCommand::Capture(CaptureCmd::SetPruneNoiseVoxels(prune)));
                }

                if tuning_changed {
                    ctx.commands
                        .push(UiCommand::Capture(CaptureCmd::SetDetectionTuning(tuning)));
                }

                ui.add_space(6.0);
                if secondary_button(ui, "Reset to Defaults", true).clicked() {
                    let def = ScanPreset::builtins().into_iter().next().unwrap();
                    Self::apply_preset(&def, ctx.commands);
                    self.selected_preset = 0;
                }
            });
        self.tuning_window_open = open;
    }
    fn emit_mode_commands(&self, commands: &mut Vec<UiCommand>) {
        let scan_mode = match self.primary_mode {
            PrimaryScanMode::BlueLight => {
                if self.cross_lines {
                    ScanMode::BlueLaserCrossLines
                } else {
                    ScanMode::BlueLaser7Line
                }
            }
            PrimaryScanMode::Nir => {
                if self.nir_binned {
                    ScanMode::NirBinned
                } else {
                    ScanMode::NirStructuredLight
                }
            }
        };
        let color_mapping = self.primary_mode == PrimaryScanMode::Nir && self.color_mapping;
        let tracking_mode = if self.use_markers {
            TrackingMode::Marker
        } else if color_mapping {
            TrackingMode::Texture
        } else {
            TrackingMode::Geometry
        };
        commands.push(UiCommand::Capture(CaptureCmd::SetScanMode(scan_mode)));
        commands.push(UiCommand::Capture(CaptureCmd::SetTrackingMode(
            tracking_mode,
        )));
        commands.push(UiCommand::Capture(CaptureCmd::SetColorMapping(
            color_mapping,
        )));
    }
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>) {
        let dev = &ctx.snap.device;

        // Card 1: Scanner & Session Control
        card(ui, |ui| {
            ui.horizontal(|ui| {
                section_title(ui, "Scanner");
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if icon_button(ui, Icon::Refresh, TEXT_MUTED, "Refresh USB scanner").clicked() {
                        ctx.commands
                            .push(UiCommand::Capture(CaptureCmd::RefreshDevice));
                    }
                    ui.label(
                        RichText::new(format!(
                            "FW {} · {}M",
                            dev.firmware_version, dev.usb_speed_mbps
                        ))
                        .monospace()
                        .size(10.5)
                        .color(TEXT_MUTED),
                    );
                });
            });

            if ctx.snap.available_scanners.len() > 1 {
                let selected_label = dev.product_name.clone();
                egui::ComboBox::from_id_salt("scanner_selector")
                    .selected_text(selected_label)
                    .width(ui.available_width())
                    .show_ui(ui, |ui| {
                        for sc in &ctx.snap.available_scanners {
                            let is_active = dev.active_scanner_id.as_ref() == Some(&sc.id);
                            let label = if sc.verified {
                                format!("{} ({})", sc.product_name, sc.driver_id)
                            } else {
                                format!("{} ({}, unverified)", sc.product_name, sc.driver_id)
                            };
                            if ui.selectable_label(is_active, label).clicked() && !is_active {
                                ctx.commands
                                    .push(UiCommand::Capture(CaptureCmd::SelectScanner(
                                        sc.id.clone(),
                                    )));
                            }
                        }
                    });
            } else {
                ui.label(
                    RichText::new(&dev.product_name)
                        .strong()
                        .size(13.0)
                        .color(TEXT_SECONDARY),
                );
            }

            ui.add_space(5.0);
            let scanning = dev.session_state == ScanSessionState::Scanning;
            let armed = dev.session_state == ScanSessionState::Paused;
            let ready = dev.session_state == ScanSessionState::Ready;
            let has_scans = !ctx.snap.scene.is_empty();

            if armed {
                status_pill(ui, "ARMED — Press Start on Scanner", STATUS_YELLOW);
                ui.add_space(5.0);
            } else if scanning {
                status_pill(ui, "SCANNING — Press Button to Pause", STATUS_GREEN);
                ui.add_space(5.0);
            }

            if !scanning && !armed {
                let (label, hover) = if has_scans {
                    (
                        "Create New Scan",
                        "Creates a new scan, resets the fusion volume, and arms the scanner; press physical Start on scanner to begin",
                    )
                } else {
                    (
                        "Arm Scanner",
                        "Starts camera preview & hardware buttons with laser OFF; press physical Start on Raptor to scan",
                    )
                };
                if primary_button(ui, label, ready && dev.connected)
                    .on_hover_text(hover)
                    .clicked()
                {
                    ctx.commands.push(UiCommand::Capture(CaptureCmd::StartScan));
                }
            } else {
                ui.columns(if scanning { 2 } else { 1 }, |cols| {
                    if scanning {
                        if secondary_button(&mut cols[0], "Pause", true).clicked() {
                            ctx.commands.push(UiCommand::Capture(CaptureCmd::PauseScan));
                        }
                        if danger_button(&mut cols[1], "Stop / Disarm", true).clicked() {
                            ctx.commands.push(UiCommand::Capture(CaptureCmd::StopScan));
                        }
                    } else if danger_button(&mut cols[0], "Disarm Scanner", armed).clicked() {
                        ctx.commands.push(UiCommand::Capture(CaptureCmd::StopScan));
                    }
                });
            }
        });

        ui.add_space(8.0);

        // Card 2: Scan Mode (Blue Light / NIR) + per-mode options below
        card(ui, |ui| {
            section_title(ui, "Scan Mode");
            ui.add_space(3.0);
            let caps = &dev.capabilities;
            let editable = matches!(
                dev.session_state,
                ScanSessionState::Ready | ScanSessionState::Disconnected
            );

            let mut mode_opts: Vec<(PrimaryScanMode, &str)> = Vec::new();
            let supports_blue = caps.supported_modes.contains(&ScanMode::BlueLaser7Line)
                || caps
                    .supported_modes
                    .contains(&ScanMode::BlueLaserCrossLines);
            let supports_nir = caps.supported_modes.contains(&ScanMode::NirStructuredLight)
                || caps.supported_modes.contains(&ScanMode::NirBinned);
            if supports_blue {
                mode_opts.push((PrimaryScanMode::BlueLight, "Blue Light"));
            }
            if supports_nir {
                mode_opts.push((PrimaryScanMode::Nir, "NIR"));
            }

            let mut changed = false;
            ui.add_enabled_ui(editable, |ui| {
                if let Some(m) = segmented_pills(ui, self.primary_mode, &mode_opts) {
                    self.primary_mode = m;
                    // Sensible default tracking when switching primary mode
                    self.use_markers = m == PrimaryScanMode::BlueLight;
                    changed = true;
                }

                ui.add_space(6.0);
                ui.label(RichText::new("Options").size(10.5).color(TEXT_MUTED));
                ui.add_space(2.0);

                match self.primary_mode {
                    PrimaryScanMode::BlueLight => {
                        if ui
                            .checkbox(&mut self.use_markers, "Use Markers")
                            .on_hover_text("Uncheck to scan without markers (geometry tracking)")
                            .changed()
                        {
                            changed = true;
                        }
                        if caps
                            .supported_modes
                            .contains(&ScanMode::BlueLaserCrossLines)
                            && ui
                                .checkbox(&mut self.cross_lines, "Cross-Line Laser")
                                .changed()
                        {
                            changed = true;
                        }
                    }
                    PrimaryScanMode::Nir => {
                        if ui
                            .checkbox(&mut self.use_markers, "Use Markers")
                            .on_hover_text("Uncheck to scan without markers (geometry tracking)")
                            .changed()
                        {
                            changed = true;
                        }
                        if caps.supported_modes.contains(&ScanMode::NirBinned)
                            && ui
                                .checkbox(&mut self.nir_binned, "Binned Resolution (Faster)")
                                .on_hover_text("960×600 binned NIR mode for higher frame rate")
                                .changed()
                        {
                            changed = true;
                        }
                        if caps.has_rgb
                            && ui
                                .checkbox(&mut self.color_mapping, "Color Mapping")
                                .on_hover_text("Capture synchronized RGB texture color")
                                .changed()
                        {
                            changed = true;
                        }
                    }
                }
            });
            if changed {
                self.emit_mode_commands(ctx.commands);
            }
            if !editable {
                ui.add_space(2.0);
                ui.label(
                    RichText::new("Disarm scanner to change mode or options")
                        .size(10.0)
                        .italics()
                        .color(TEXT_MUTED),
                );
            }
        });

        ui.add_space(8.0);

        // Card 3: Sensor & Optics
        card(ui, |ui| {
            ui.horizontal(|ui| {
                section_title(ui, "Sensor & Optics");
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let mut auto_exp = dev.auto_exposure;
                    if ui
                        .checkbox(&mut auto_exp, "Auto")
                        .on_hover_text(
                            "Automatically adjust exposure and gain from live IR brightness; uncheck for manual control",
                        )
                        .changed()
                    {
                        ctx.commands
                            .push(UiCommand::Capture(CaptureCmd::SetAutoExposure(auto_exp)));
                    }
                    let green_btn = egui::Button::new(
                        RichText::new("● 1×")
                            .size(10.0)
                            .strong()
                            .color(egui::Color32::from_rgb(12, 24, 16)),
                    )
                    .fill(STATUS_GREEN)
                    .corner_radius(egui::CornerRadius::same(10));
                    if ui
                        .add(green_btn)
                        .on_hover_text(
                            "One-shot Auto Exposure (Pentax Green Button): meter once from live camera and lock in manual mode",
                        )
                        .clicked()
                    {
                        ctx.commands
                            .push(UiCommand::Capture(CaptureCmd::AutoExposeOnce));
                    }
                    ui.checkbox(&mut self.photo_units, "1/s·ISO")
                        .on_hover_text(
                            "Toggle between photo units (1/x s, ISO) and raw sensor units (µs, ×)",
                        );
                });
            });
            ui.add_space(2.0);
            let photo_units = self.photo_units;
            ui.add_enabled_ui(!dev.auto_exposure, |ui| {
                let (exp_min, exp_max) = dev.capabilities.exposure_range_us;
                let mut exposure = dev.exposure_us;
                if exposure_slider(ui, &mut exposure, exp_min, exp_max, photo_units) {
                    let now = std::time::Instant::now();
                    let due = self.last_exposure_sent.is_none_or(|(prev, t)| {
                        prev != exposure && now.duration_since(t).as_millis() >= 60
                    });
                    if due {
                        self.last_exposure_sent = Some((exposure, now));
                        ctx.commands
                            .push(UiCommand::Capture(CaptureCmd::SetExposureUs(exposure)));
                    }
                }
                let (gain_min, gain_max) = dev.capabilities.gain_range;
                if gain_max > gain_min {
                    ui.add_space(3.0);
                    let mut gain = dev.gain;
                    if gain_slider(ui, &mut gain, gain_min, gain_max, photo_units) {
                        let now = std::time::Instant::now();
                        let due = self.last_gain_sent.is_none_or(|(prev, t)| {
                            prev != gain && now.duration_since(t).as_millis() >= 60
                        });
                        if due {
                            self.last_gain_sent = Some((gain, now));
                            ctx.commands
                                .push(UiCommand::Capture(CaptureCmd::SetGain(gain)));
                        }
                    }
                }
                ui.add_space(3.0);
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Quick").size(10.5).color(TEXT_MUTED));
                    let quick = if photo_units {
                        [
                            ("1/667 s", 1500u32, 1000u32),
                            ("1/333 s", 3000, 1000),
                            ("ISO 600", 6000, 6000),
                        ]
                    } else {
                        [
                            ("1.5 ms", 1500u32, 1000u32),
                            ("3.0 ms", 3000, 1000),
                            ("Dark", 6000, 6000),
                        ]
                    };
                    for (label, us, g) in quick {
                        if ui
                            .small_button(RichText::new(label).monospace().size(10.5))
                            .clicked()
                        {
                            ctx.commands
                                .push(UiCommand::Capture(CaptureCmd::SetExposureUs(us)));
                            ctx.commands
                                .push(UiCommand::Capture(CaptureCmd::SetGain(g)));
                        }
                    }
                });
            });
            if self.primary_mode == PrimaryScanMode::Nir
                || dev.color_mapping
                || dev.tracking_mode == TrackingMode::Texture
            {
                ui.add_space(4.0);
                let mut led_idx = usize::from(dev.white_led_level.min(4));
                let led_label = if led_idx == 0 {
                    "Off".to_string()
                } else {
                    format!("Level {led_idx} / 4")
                };
                if labeled_stepped_slider(ui, "White LEDs", &mut led_idx, 4, led_label) {
                    ctx.commands
                        .push(UiCommand::Capture(CaptureCmd::SetWhiteLedLevel(
                            led_idx as u8,
                        )));
                }
            }
            if dev.auto_exposure {
                ui.label(
                    RichText::new("Auto-exposure active — sliders mirror live exposure & gain")
                        .size(10.5)
                        .italics()
                        .color(TEXT_MUTED),
                );
            }
            ui.add_space(2.0);
            if !dev.auto_exposure && dev.connected {
                match dev.exposure_hint {
                    scan_api::ExposureHint::TooDark => {
                        ui.label(
                            RichText::new("Too dark — increase exposure or gain")
                                .size(10.5)
                                .color(STATUS_YELLOW),
                        );
                    }
                    scan_api::ExposureHint::TooBright => {
                        ui.label(
                            RichText::new("Overexposed — decrease exposure or gain")
                                .size(10.5)
                                .color(STATUS_RED),
                        );
                    }
                    scan_api::ExposureHint::Optimal => {}
                }
            }
            ui.add_space(6.0);
            if secondary_button(ui, "Live Setup & Presets…", true)
                .on_hover_text(
                    "Open floating window for Marker/Laser sensitivity, Exposure, Voxel size & custom Presets",
                )
                .clicked()
            {
                self.tuning_window_open = !self.tuning_window_open;
            }
        });

        self.show_tuning_window(ui.ctx(), ctx);

        ui.add_space(8.0);

        // Card 4: Fusion Volume Settings
        collapsible_card(ui, "scan_fusion_settings", "Fusion Settings", true, |ui| {
            let mut ram_mb = dev.fusion_ram_mb;
            if labeled_slider(
                ui,
                "Volume RAM",
                &mut ram_mb,
                scan_api::FUSION_RAM_MIN_MB..=scan_api::FUSION_RAM_MAX_MB,
                |mb| {
                    let vox_m = scan_api::max_voxels_for_ram_mb(mb) as f32 / 1_000_000.0;
                    if mb >= 1024 {
                        format!("{:.1} GB ({vox_m:.1}M vox)", mb as f32 / 1024.0)
                    } else {
                        format!("{mb} MB ({vox_m:.1}M vox)")
                    }
                },
            ) {
                ctx.commands
                    .push(UiCommand::Capture(CaptureCmd::SetFusionRamMb(ram_mb)));
            }
            ui.add_space(4.0);
            let mut prune = dev.prune_noise_voxels;
            if ui
                .checkbox(&mut prune, "Prune Noise Voxels")
                .on_hover_text(
                    "Filter and periodically prune isolated single-hit (weight < 2) noise voxels in both live scan and viewport",
                )
                .changed()
            {
                ctx.commands
                    .push(UiCommand::Capture(CaptureCmd::SetPruneNoiseVoxels(prune)));
            }
        });

        ui.add_space(8.0);

        // Card 5: Collapsible Raw Stream Recording
        collapsible_card(
            ui,
            "scan_raw_recording",
            "Raw Stream Recording",
            false,
            |ui| {
                ui.horizontal(|ui| {
                    ui.add(
                        egui::TextEdit::singleline(&mut self.raw_path)
                            .desired_width(ui.available_width() - 68.0),
                    );
                    let rec_col = if ctx.snap.recording_raw {
                        STATUS_RED
                    } else {
                        STATUS_YELLOW
                    };
                    if ui
                        .button(
                            RichText::new(if ctx.snap.recording_raw {
                                "Stop"
                            } else {
                                "Rec"
                            })
                            .color(rec_col)
                            .strong(),
                        )
                        .clicked()
                    {
                        let target = if ctx.snap.recording_raw {
                            None
                        } else {
                            Some(PathBuf::from(&self.raw_path))
                        };
                        ctx.commands
                            .push(UiCommand::Capture(CaptureCmd::ToggleRawRecording(target)));
                    }
                });
            },
        );

        ui.add_space(8.0);

        // Card 5: Collapsible Global Marker Map
        collapsible_card(
            ui,
            "scan_global_markers",
            "Global Marker Map",
            false,
            |ui| {
                ui.add(
                    egui::TextEdit::singleline(&mut self.markers_path)
                        .desired_width(ui.available_width()),
                );
                ui.add_space(4.0);
                ui.columns(2, |cols| {
                    if secondary_button(&mut cols[0], "Save Map", true).clicked() {
                        ctx.commands
                            .push(UiCommand::Capture(CaptureCmd::SaveGlobalMarkers(
                                PathBuf::from(&self.markers_path),
                            )));
                    }
                    if secondary_button(&mut cols[1], "Load Map", true).clicked() {
                        ctx.commands
                            .push(UiCommand::Capture(CaptureCmd::LoadGlobalMarkers(
                                PathBuf::from(&self.markers_path),
                            )));
                    }
                });
            },
        );
    }
}
