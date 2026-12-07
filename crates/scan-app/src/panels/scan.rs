//! Scan stage inspector: hardware session control, scan mode presets, exposure tuning
//! with quick presets, and collapsible Raw Recording & Global Marker Map cards.

use std::path::PathBuf;

use egui::RichText;
use scan_api::{CaptureCmd, ScanMode, ScanSessionState, TrackingMode, UiCommand};

use super::PanelCtx;
use crate::icons::Icon;
use crate::theme::{STATUS_GREEN, STATUS_RED, STATUS_YELLOW, TEXT_MUTED, TEXT_SECONDARY};
use crate::ui_kit::{
    card, collapsible_card, danger_button, icon_button, labeled_slider, primary_button,
    secondary_button, section_title, segmented_pills, status_pill,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PrimaryScanMode {
    BlueLight,
    Nir,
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
        }
    }
}

impl ScanPanel {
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
                });
            });
            ui.add_space(2.0);
            ui.add_enabled_ui(!dev.auto_exposure, |ui| {
                let (exp_min, exp_max) = dev.capabilities.exposure_range_us;
                let mut exposure = dev.exposure_us;
                if labeled_slider(ui, "Exposure", &mut exposure, exp_min..=exp_max, |v| {
                    format!("{v} µs")
                }) {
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
                    if labeled_slider(ui, "Gain", &mut gain, gain_min..=gain_max, |v| {
                        format!("{:.1}×", v as f32 / 1000.0)
                    }) {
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
                    for (label, us, g) in [
                        ("1.5 ms", 1500u32, 1000u32),
                        ("3.0 ms", 3000, 1000),
                        ("Dark", 6000, 6000),
                    ] {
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
            ui.label(
                RichText::new("Laser power control not yet verified on hardware")
                    .size(10.5)
                    .italics()
                    .color(TEXT_MUTED),
            );
        });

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
