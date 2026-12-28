//! Fixed transport above one continuous parameter list or separate diagnostics.
use crate::app::ribbon::catalog::{SCAN_PARAMETERS, Tool};

use std::path::PathBuf;

use egui::RichText;
use scan_api::{CaptureCmd, MeshCmd, ScanMode, ScanSessionState, TrackingMode, UiCommand};

use super::PanelCtx;

use super::presets::{PresetRam, PresetStore, ScanPreset};
use crate::icons::Icon;
use crate::theme::{STATUS_GREEN, STATUS_RED, STATUS_YELLOW, TEXT_MUTED, TEXT_SECONDARY};
use crate::ui_kit::{
    card, collapsible_card, danger_button, icon_button, labeled_slider, labeled_slider_log,
    labeled_stepped_slider, secondary_button, section_title, segmented_pills,
    status_pill,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PrimaryScanMode {
    BlueLight,
    Nir,
}

mod timeline;
mod markers;
mod transport;
use transport::Action;
#[cfg(test)]
mod marker_tests;
#[cfg(test)]
mod preset_tests;

enum PresetError {
    Save(std::io::Error),
    Delete(std::io::Error),
}

pub(crate) struct ScanPanel {
    pub(crate) jump_to: Option<Tool>,
    timeline_preview: timeline::Preview,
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
    preset_error: Option<PresetError>,
    pub(crate) request_settings: bool,
    last_profile_mode: Option<(Option<scan_api::ScannerId>, ScanMode, TrackingMode, bool)>,
    photo_units: bool,
    pub(crate) calibrations: crate::calibration_library::Library,
    live_resolution_draft: Option<(scan_api::ResolutionMode, bool)>,
    timeline_draft: Option<(u64, scan_api::SceneNodeId, usize, usize)>,
    has_recorded: bool,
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
    de: bool,
) -> bool {
    if !photo_units {
        return labeled_slider_log(
            ui,
            tr(de, "Belichtung", "Exposure"),
            exposure,
            exp_min..=exp_max,
            |v| format_exposure(v, false),
        );
    }
    let stops = shutter_stops_for_range(exp_min, exp_max);
    if stops.len() < 2 {
        return labeled_slider_log(
            ui,
            tr(de, "Belichtung", "Exposure"),
            exposure,
            exp_min..=exp_max,
            |v| format_exposure(v, true),
        );
    }
    let mut idx = nearest_log_index(*exposure, &stops);
    let (denom, us) = stops[idx];
    let label = format!("1/{denom} s ({:.1} ms)", us as f64 / 1000.0);
    if labeled_stepped_slider(
        ui,
        tr(de, "Belichtung", "Exposure"),
        &mut idx,
        stops.len() - 1,
        label,
    ) {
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
    de: bool,
) -> bool {
    if !photo_units {
        return labeled_slider_log(
            ui,
            tr(de, "Verstärkung", "Gain"),
            gain,
            gain_min..=gain_max,
            |v| format_gain(v, gain_min, false),
        );
    }
    let stops = iso_stops_for_range(gain_min, gain_max);
    if stops.len() < 2 {
        return labeled_slider_log(
            ui,
            tr(de, "Verstärkung", "Gain"),
            gain,
            gain_min..=gain_max,
            |v| format_gain(v, gain_min, true),
        );
    }
    let mut idx = nearest_log_index(*gain, &stops);
    let (iso, g) = stops[idx];
    let factor = g as f32 / gain_min.max(1) as f32;
    let label = format!("ISO {iso} ({factor:.1}×)");
    if labeled_stepped_slider(
        ui,
        tr(de, "Verstärkung", "Gain"),
        &mut idx,
        stops.len() - 1,
        label,
    ) {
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

pub(super) fn parse_mm(text: &str) -> Option<f64> {
    text.trim()
        .replace(',', ".")
        .parse::<f64>()
        .ok()
        .filter(|v| v.is_finite())
}

fn live_voxel_slider(
    ui: &mut egui::Ui,
    mm: &mut f32,
    commands: &mut Vec<UiCommand>,
) -> egui::Response {
    use scan_api::resolution::{MAX_VOXEL_MM, MIN_VOXEL_MM};
    let response = ui.add(
        egui::Slider::new(mm, MIN_VOXEL_MM..=MAX_VOXEL_MM)
            .logarithmic(true)
            .show_value(false)
            .smart_aim(false)
            .max_decimals(3),
    );
    if ui.is_enabled() && response.changed() {
        set_fixed_live(*mm, commands);
    }
    response
}

pub(super) fn set_fixed_live(voxel_mm: f32, commands: &mut Vec<UiCommand>) {
    commands.push(UiCommand::Capture(CaptureCmd::SetLiveResolution(
        scan_api::ResolutionMode::Fixed { voxel_mm },
    )));
}

fn fixed_voxel_input(
    ui: &mut egui::Ui,
    voxel_mm: &mut f32,
    commands: &mut Vec<UiCommand>,
) -> egui::Response {
    let range = scan_api::resolution::MIN_VOXEL_MM..=scan_api::resolution::MAX_VOXEL_MM;
    let response = ui.add(
        egui::DragValue::new(voxel_mm)
            .range(range)
            .speed(0.01)
            .custom_parser(parse_mm)
            .update_while_editing(false)
            .suffix(" mm")
            .max_decimals(3)
            .prefix("Voxel: "),
    );
    if ui.is_enabled() && response.changed() {
        set_fixed_live(*voxel_mm, commands);
    }
    response
}

fn tr(de: bool, german: &'static str, english: &'static str) -> &'static str {
    if de { german } else { english }
}
fn locked(dev: &scan_api::DeviceStatus) -> bool {
    matches!(
        dev.session_state,
        ScanSessionState::Scanning | ScanSessionState::Paused
    )
}
fn filter_name(filter: scan_api::NoiseFilter, de: bool) -> &'static str {
    use scan_api::NoiseFilter::*;
    match filter {
        Off => tr(de, "Aus", "Off"),
        Classic => tr(de, "Klassisch", "Classic"),
        Adaptive => tr(de, "Adaptiv", "Adaptive"),
        Strict => tr(de, "Streng", "Strict"),
    }
}
fn preset_name(p: &ScanPreset, de: bool) -> &str {
    if !p.builtin {
        return &p.name;
    }
    match p.name.as_str() {
        "Standard (Default)" if de => "Standard",
        "3D-Scanspray (Matt / Weiß)" if !de => "3D spray (matte / white)",
        "Dunkles / Schwarzes Bauteil" if !de => "Dark / black part",
        "Glänzend / Metallisch" if !de => "Shiny / metallic",
        other => other,
    }
}

impl Default for ScanPanel {
    fn default() -> Self {
        Self {
            jump_to: None,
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
            preset_error: None,
            request_settings: false,
            last_profile_mode: None,
            photo_units: true,
            calibrations: Default::default(),
            live_resolution_draft: None,
            timeline_draft: None,
            has_recorded: false,
            timeline_preview: Default::default(),
        }
    }
}

impl ScanPanel {
    pub(crate) fn preview_timeline(&mut self, snap: &mut scan_api::AppStateSnapshot) {
        self.timeline_preview.display(snap, self.timeline_draft);
    }

    fn apply_preset(
        preset: &ScanPreset,
        dev: &scan_api::DeviceStatus,
        commands: &mut Vec<UiCommand>,
    ) {
        commands.push(UiCommand::Capture(CaptureCmd::SetAutoExposure(
            preset.auto_exposure,
        )));
        if !preset.auto_exposure {
            commands.push(UiCommand::Capture(CaptureCmd::SetExposureUs(
                preset.exposure_us,
            )));
            commands.push(UiCommand::Capture(CaptureCmd::SetGain(preset.gain)));
        }
        commands.extend(
            preset
                .fusion_commands(dev)
                .into_iter()
                .map(UiCommand::Capture),
        );
        commands.push(UiCommand::Capture(CaptureCmd::SetDetectionTuning(
            preset.tuning,
        )));
        commands.push(UiCommand::Mesh(MeshCmd::SetResolution {
            mode: preset.mesh_resolution,
        }));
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
        } else if matches!(
            self.last_profile_mode,
            Some((_, _, TrackingMode::Texture, _))
        ) {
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
    pub fn ui(
        &mut self,
        ui: &mut egui::Ui,
        ctx: &mut PanelCtx<'_>,
        tool: Tool,
        de: bool,
        profile: &mut scan_backend::CaptureProfile,
        tree: &mut super::scene_tree::SceneTreePanel,
    ) {
        let dev = &ctx.snap.device;

        let current = (
            dev.active_scanner_id.clone(),
            dev.scan_mode,
            dev.tracking_mode,
            dev.color_mapping,
        );
        if self.last_profile_mode.as_ref() != Some(&current) {
            // An unconfirmed resolution belongs to one device, not the next USB session.
            if self.last_profile_mode.as_ref().is_some_and(|last| last.0 != current.0) {
                self.live_resolution_draft = None;
            }
            self.primary_mode = if matches!(
                dev.scan_mode,
                ScanMode::NirStructuredLight | ScanMode::NirBinned
            ) {
                PrimaryScanMode::Nir
            } else {
                PrimaryScanMode::BlueLight
            };
            self.use_markers = dev.tracking_mode == TrackingMode::Marker;
            self.cross_lines = dev.scan_mode == ScanMode::BlueLaserCrossLines;
            self.nir_binned = dev.scan_mode == ScanMode::NirBinned;
            self.color_mapping = dev.color_mapping;
            self.last_exposure_sent = None;
            self.last_gain_sent = None;
            self.last_profile_mode = Some(current);
        }

        if locked(dev) || self.live_resolution_draft == Some((dev.live_resolution, dev.manual_mode))
        {
            self.live_resolution_draft = None;
        }
        let timeline = ctx.snap.timelines.iter()
            .find(|t| Some(t.node) == ctx.snap.active_node && !crate::app::capture_active(ctx.snap))
            .cloned();
        if timeline.is_none() {
            self.timeline_draft = None;
        }
        ui.push_id(("scan_transport", &dev.active_scanner_id, ctx.snap.project_epoch), |ui| {
            self.transport(ui, ctx, de, timeline.as_ref());
        });
        ui.add_space(6.);
        egui::CollapsingHeader::new(tr(de, "Szenenobjekte", "Scene objects"))
            .id_salt(("scan_scene", ctx.snap.project_epoch))
            .default_open(false)
            .show(ui, |ui| {
                // Allow inspection during capture without enabling scene commands.
                ui.add_enabled_ui(!crate::app::capture_active(ctx.snap), |ui| {
                    tree.ui_with_scan(ui, ctx, de, Some(self));
                });
            });
        let diagnostics = tool == Tool::ScanDiagnostics;
        let jump = self.jump_to.take();
        egui::ScrollArea::vertical()
            .id_salt(("scan_list", diagnostics))
            .auto_shrink([false, false])
            .show(ui, |ui| {
                if let Some(t) = &timeline {
                    card(ui, |ui| self.measurements(ui, ctx, de, t));
                }
                if diagnostics {
                    card(ui, |ui| { self.marker_list(ui, ctx, de); });
                    ui.push_id(tool, |ui| self.diagnostics(ui, ctx, de));
                    return;
                }
                for &section in SCAN_PARAMETERS {
                    if jump == Some(section) {
                        ui.scroll_to_cursor(Some(egui::Align::Min));
                    }
                    ui.push_id(section, |ui| match section {
                        Tool::CaptureMode => {
                            card(ui, |ui| {
                                section_title(ui, tr(de, "Aufnahmeprofil", "Capture profile"));
                                let active = locked(&ctx.snap.device) || ctx.snap.recording_raw;
                                ui.add_enabled_ui(!active, |ui| {
                                    crate::settings::capture_options(ui, profile, de);
                                });
                                if active {
                                    ui.small(tr(de, "Profilwechsel nach Stopp", "Stop to change profile"));
                                }
                            });
                        }
                        Tool::Device => self.device(ui, ctx, de),
                        Tool::CaptureSetup => self.capture_setup(ui, ctx, de),
                        Tool::Exposure => self.exposure(ui, ctx, de),
                        Tool::Fusion => self.fusion(ui, ctx, de),
                        Tool::MarkerMap => self.marker_map(ui, ctx, de),
                        Tool::ScanProfiles => self.profiles(ui, ctx, de),
                        _ => unreachable!("not a scan parameter"),
                    });
                }
            });
    }

    fn transport(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool, timeline: Option<&scan_api::ScanTimeline>) {
        let dev = &ctx.snap.device;
        let scanning = dev.session_state == ScanSessionState::Scanning;
        let armed = dev.session_state == ScanSessionState::Paused;
        self.has_recorded = scanning || (armed && self.has_recorded);
        let ready = dev.session_state == ScanSessionState::Ready;
        let has_scans = !ctx.snap.scene.is_empty();
        let pending = self
            .live_resolution_draft
            .is_some_and(|v| v != (dev.live_resolution, dev.manual_mode));
        card(ui, |ui| {
            if !scanning && !armed {
                let (label, hover) = if has_scans {
                    (
                        tr(de, "Neuen Scan anlegen", "Create New Scan"),
                        tr(
                            de,
                            "Legt einen Scan an, setzt das Fusionsvolumen zurück und aktiviert den Scanner. Zum Start die Scannertaste drücken.",
                            "Creates a new scan, resets the fusion volume, and arms the scanner; press physical Start on scanner to begin",
                        ),
                    )
                } else {
                    (
                        tr(de, "Scanner aktivieren", "Arm Scanner"),
                        tr(
                            de,
                            "Startet die beleuchtete Vorschau. Vor dem Start auf IR1/IR2 warten.",
                            "Starts illuminated aiming preview; wait for IR1/IR2 before pressing Start",
                        ),
                    )
                };
                let can_start = ready && dev.connected && !pending && ctx.snap.active_job.is_none() && !ctx.snap.recording_raw;
                let start = |ui: &mut egui::Ui| Action::Start.button(ui, label, can_start).on_hover_text(hover).clicked();
                let new_scan = if has_scans {
                    ui.columns(2, |cols| {
                        let new_scan = start(&mut cols[0]);
                        let reason = if ctx.snap.active_node.is_none() {
                            tr(de, "Zuerst einen Scan in der Szene auswählen.", "Select a scan in the scene first.")
                        } else if timeline.is_none() {
                            tr(de, "Keine Messdaten zum Fortsetzen. Wähle einen Originalscan mit Zeitleiste.", "No measurements to resume. Select an original scan with a timeline.")
                        } else {
                            tr(de, "Scanner, Sperre und Einstellungen prüfen. Offene Vorschau zuerst übernehmen oder zurücksetzen.", "Check the scanner, lock and settings. Apply or reset any pending preview first.")
                        };
                        cols[1].push_id(("continue", timeline.map(|t| (t.node, t.cursor))), |ui| {
                            let enabled = timeline.is_some_and(|t| self.resume_enabled(ctx.snap, t));
                            if Action::Continue.button(ui, tr(de, "Weiter scannen", "Resume scan"), enabled)
                                .on_hover_text(tr(de, "Den ausgewählten Laserscan am geladenen Messstand fortsetzen.", "Continue the selected laser scan from its loaded step."))
                                .on_disabled_hover_text(reason)
                                .clicked() && let Some(t) = timeline
                            {
                                ctx.commands.push(UiCommand::Capture(CaptureCmd::ContinueScan {
                                    node: t.node, epoch: ctx.snap.project_epoch,
                                }));
                            }
                        });
                        new_scan
                    })
                } else {
                    start(ui)
                };
                if new_scan {
                    ctx.commands.push(UiCommand::Capture(CaptureCmd::StartScan));
                }
                if ready && dev.connected && dev.driver_id == "creality-raptor"
                    && (dev.quiet_fan || matches!(dev.firmware_version.as_str(), "" | "—" | "1.5.9"))
                    && let Some(scanner) = &dev.active_scanner_id
                {
                    let label = if dev.quiet_fan { tr(de, "Lüfter ein", "Enable fan") }
                        else { tr(de, "Lüfter aus", "Quiet fan") };
                    let enabled = ctx.snap.active_job.is_none() && !ctx.snap.recording_raw && !dev.laser_enabled;
                    if ui.add_enabled(enabled, egui::Button::new(label).corner_radius(8.))
                        .on_hover_text(tr(de, "Im Leerlauf bleibt der ausgeschaltete Lüfter beim Schließen aus. Danach keine Temperaturüberwachung. Open3DScan schaltet die Kühlung vor dem Scan ein.",
                            "In idle mode the fan stays off on exit. Temperature monitoring ends. Open3DScan enables cooling before scanning."))
                        .clicked()
                    {
                        ctx.commands.push(UiCommand::Capture(CaptureCmd::SetQuietFan {
                            scanner: scanner.clone(), quiet: !dev.quiet_fan,
                        }));
                    }
                }
                if dev.idle_start_enabled {
                    let label = tr(de, "Starttaste deaktivieren", "Disable Start button");
                    if ui.small_button(label).clicked() {
                        ctx.commands.push(UiCommand::Capture(CaptureCmd::CancelStartListener));
                    }
                } else if ready && dev.connected && let Some(id) = &dev.active_scanner_id {
                    ui.push_id((ctx.snap.project_epoch, &id.0), |ui| {
                        let label = tr(de, "Starttaste aktivieren", "Enable Start button");
                        if ui.add_enabled(!pending && ctx.snap.active_job.is_none(), egui::Button::new(label).small())
                            .on_hover_text(tr(de,
                                "Ohne Zeitlimit: Ein Druck auf die Scannertaste startet die beleuchtete Vorschau. Einstellungen oder Verlassen von Scannen hebt die Freigabe auf.",
                                "No time limit: press the scanner button once to start the illuminated preview. Opening settings or leaving Scan cancels permission."))
                            .clicked()
                        {
                            ctx.commands.push(UiCommand::Capture(CaptureCmd::ListenForStart(id.clone())));
                        }
                    });
                }
            } else {
                ui.columns(2, |cols| {
                    if scanning {
                        if Action::Pause.button(&mut cols[0], "Pause", true)
                            .on_hover_text(tr(de, "Pause hält die Kameras bereit. Stopp gibt den Scanner frei.",
                                "Pause keeps the cameras ready. Stop releases the scanner."))
                            .clicked() {
                            ctx.commands.push(UiCommand::Capture(CaptureCmd::PauseScan));
                        }
                    } else {
                        let (action, label) = if self.has_recorded {
                            (Action::Continue, tr(de, "Weiter scannen", "Resume scan"))
                        } else {
                            (Action::Start, tr(de, "Scan starten", "Start scan"))
                        };
                        if action.button(&mut cols[0], label, armed && !dev.waiting_for_stereo)
                            .on_hover_text(tr(de, "Aufnahme mit den aktiven Einstellungen starten oder fortsetzen.", "Start or resume capture with the current settings."))
                            .on_disabled_hover_text(tr(de, "Warte auf IR1 / IR2 …", "Waiting for IR1 / IR2 …"))
                            .clicked()
                        {
                            ctx.commands.push(UiCommand::Capture(CaptureCmd::ToggleScan));
                        }
                    }
                    if Action::Stop.button(&mut cols[1], tr(de, "Stopp", "Stop"), true)
                        .on_hover_text(tr(
                            de,
                            "Aufnahme beenden und Scanner deaktivieren",
                            "Stop capture and disarm the scanner",
                        ))
                        .clicked()
                    {
                        ctx.commands.push(UiCommand::Capture(CaptureCmd::StopScan));
                    }
                });
            }
            if armed {
                status_pill(
                    ui,
                    if dev.waiting_for_stereo {
                        tr(de, "Warte auf IR1 / IR2 …", "Waiting for IR1 / IR2 …")
                    } else if self.has_recorded {
                        tr(de, "PAUSE · Scanner bereit", "PAUSED · Scanner ready")
                    } else {
                        tr(
                            de,
                            "AKTIV · Start am Scanner drücken",
                            "ARMED — Press Start on Scanner",
                        )
                    },
                    STATUS_YELLOW,
                );
                ui.add_space(5.0);
            } else if scanning {
                status_pill(
                    ui,
                    tr(
                        de,
                        "SCAN LÄUFT · Taste zum Pausieren",
                        "SCANNING — Press Button to Pause",
                    ),
                    STATUS_GREEN,
                );
                ui.add_space(5.0);
            }

            if scanning || armed {
                if ctx.snap.laser_plus {
                    if dev.scan_mode == ScanMode::BlueLaser7Line && dev.tracking_mode == TrackingMode::Marker
                        && matches!(dev.live_resolution, scan_api::ResolutionMode::Fixed { .. }) {
                        ui.small(tr(de, "Laser+ · Nach dem Scan Projekt speichern", "Laser+ · Save the project after scanning"));
                    } else {
                        ui.colored_label(STATUS_YELLOW, tr(de, "Laser+ inaktiv · 7 Linien, Marker und festes Raster nötig", "Laser+ inactive · Requires 7 lines, markers and a fixed grid"));
                    }
                }
                if ctx.snap.recording_raw {
                    ui.small(tr(de, "RAW · Aufnahme läuft", "RAW · Recording"));
                } else {
                    ui.colored_label(
                        STATUS_YELLOW,
                        tr(de, "Live · Keine RAW-Aufnahme", "Live · No RAW recording"),
                    );
                }
            }
            if pending {
                ui.colored_label(
                    STATUS_YELLOW,
                    tr(
                        de,
                        "Unter Fusion die Auflösung übernehmen oder den Entwurf verwerfen.",
                        "Apply the resolution in Fusion or discard the draft.",
                    ),
                );
            }
            if pending && ui.small_button(tr(de, "Entwurf verwerfen", "Discard draft")).clicked() {
                self.live_resolution_draft = None;
            }
            if dev.session_state == ScanSessionState::Scanning
                && let scan_api::ResolutionMode::Adaptive { max_mm, .. } = dev.live_resolution
            {
                let (label, size) = if dev.detail_active {
                    ("DETAIL", max_mm * 0.5)
                } else if dev.manual_mode {
                    (tr(de, "Grundgröße", "Base size"), max_mm)
                } else {
                    (
                        tr(de, "Adaptiv (WIP) · Basis", "Adaptive (WIP) · Base"),
                        max_mm,
                    )
                };
                ui.label(
                    RichText::new(format!("{label} · {size:.3} mm"))
                        .strong()
                        .color(if dev.detail_active {
                            STATUS_GREEN
                        } else {
                            TEXT_SECONDARY
                        }),
                );
                if dev.live_adaptive_stats.is_some_and(|s| s.capacity_limited) {
                    ui.colored_label(
                        STATUS_YELLOW,
                        tr(
                            de,
                            "Speicherlimit: Verfeinerung unvollständig",
                            "Memory limit: refinement incomplete",
                        ),
                    );
                }
            }
            if dev.memory_blocked {
                ui.colored_label(
                    STATUS_RED,
                    tr(
                        de,
                        "Speicher knapp: Live-Fusion blockiert. RAM freigeben.",
                        "Low memory: live fusion blocked. Free up RAM.",
                    ),
                );
            }
        });
    }

    fn device(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool) {
        let dev = &ctx.snap.device;
        ui.add_enabled_ui(!locked(dev), |ui| {
            card(ui, |ui| {
                ui.horizontal(|ui| {
                    section_title(ui, "Scanner");
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if icon_button(
                            ui,
                            Icon::Settings,
                            TEXT_MUTED,
                            tr(
                                de,
                                "Scanner: Grundeinstellungen und Tastenbelegung",
                                "Scanner preferences and button mapping",
                            ),
                        )
                        .clicked()
                        {
                            self.request_settings = true;
                        }
                        if icon_button(
                            ui,
                            Icon::Refresh,
                            TEXT_MUTED,
                            tr(de, "Firmware und Werkskalibrierung abfragen", "Read firmware and factory calibration"),
                        )
                        .clicked()
                        {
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
                                    format!(
                                        "{} ({}, {})",
                                        sc.product_name,
                                        sc.driver_id,
                                        tr(de, "ungeprüft", "unverified")
                                    )
                                };
                                if ui.selectable_label(is_active, label).clicked() && !is_active {
                                    ctx.commands.push(UiCommand::Capture(
                                        CaptureCmd::SelectScanner(sc.id.clone()),
                                    ));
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
                ui.small(tr(
                    de,
                    "Automatisches Geräteprofil nach Firmware",
                    "Automatic device profile based on firmware",
                ));
                self.calibrations.picker(ui, ctx.snap, ctx.commands, de);
            });
        });
        if locked(dev) {
            ui.small(tr(
                de,
                "Zum Konfigurieren Aufnahme beenden",
                "Stop capture before changing devices or settings",
            ));
        }
    }

    fn capture_setup(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool) {
        let dev = &ctx.snap.device;
        card(ui, |ui| {
            section_title(ui, tr(de, "Scanmodus", "Scan Mode"));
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
                mode_opts.push((
                    PrimaryScanMode::BlueLight,
                    tr(de, "Blaulicht", "Blue Light"),
                ));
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
                ui.label(RichText::new(tr(de, "Optionen", "Options")).size(10.5).color(TEXT_MUTED));
                ui.add_space(2.0);

                        if ui
                            .checkbox(&mut self.use_markers, tr(de, "Marker verwenden", "Use Markers"))
                            .on_hover_text(tr(de, "Für geometrisches Tracking ohne Marker abwählen", "Uncheck to scan without markers (geometry tracking)"))
                            .changed()
                        {
                            changed = true;
                        }
                match self.primary_mode {
                    PrimaryScanMode::BlueLight => {
                        if dev.scan_mode == ScanMode::BlueLaser7Line && dev.driver_id == "creality-raptor" {
                            if self.use_markers && dev.tracking_mode == TrackingMode::Marker {
                                let mut hybrid = dev.hybrid_tracking;
                                let label = tr(de, "Hybridtracking · experimentell", "Hybrid tracking · experimental");
                                if crate::ui_kit::fields::toggle(ui, &mut hybrid, label) && editable {
                                    ctx.commands.push(UiCommand::Capture(CaptureCmd::SetHybridTracking(hybrid)));
                                }
                                if hybrid {
                                    ui.small(tr(de, "Laserflächen prüfen die Rückkehr und überbrücken kurze Lücken mit mindestens zwei Markern.", "Laser surfaces check relocalization and bridge brief gaps with at least two markers."));
                                }
                            }
                            let mut marker_light = dev.blue_marker_light;
                            let mut mask = dev.blue_line_mask;
                            ui.label(tr(de, "Blaue Markerbeleuchtung · experimentell", "Blue marker light · experimental"));
                            if let Some(value) = segmented_pills(ui, marker_light,
                                &[(None, "Auto"), (Some(true), tr(de, "Ein", "On")), (Some(false), tr(de, "Aus", "Off"))]) {
                                marker_light = value;
                            }
                            if self.use_markers && marker_light == Some(false) {
                                ui.small(tr(de, "Aus kann die Markerverfolgung verhindern. Auto folgt der Markeroption.", "Off can prevent marker tracking. Auto follows Use Markers."));
                            }
                            ui.horizontal_wrapped(|ui| {
                                ui.label(tr(de, "Scanlinien", "Scan lines"));
                                if ui.selectable_label(mask == 127, tr(de, "Alle", "All")).clicked() { mask = 127; }
                                if ui.selectable_label(mask == 8, tr(de, "Mitte (4)", "Center (4)")).clicked() { mask = 8; }
                            });
                            ui.horizontal_wrapped(|ui| {
                                for i in 0..7 {
                                    let bit = 1u8 << i;
                                    if ui.selectable_label(mask & bit != 0, (i + 1).to_string()).clicked() {
                                        mask = if mask == 127 || mask == bit {
                                            bit
                                        } else { mask ^ bit };
                                    }
                                }
                            });
                            ui.small(tr(de, "Softwarefilter nur für Vorschau und Fusion. Alle 7 Linien bleiben für das Tracking aktiv.", "Software filter: preview and fusion only. All 7 lines still project and support tracking."));
                            if (mask, marker_light) != (dev.blue_line_mask, dev.blue_marker_light) {
                                ctx.commands.push(UiCommand::Capture(CaptureCmd::SetBlueOptions { mask, marker_light }));
                            }
                        }
                        if caps
                            .supported_modes
                            .contains(&ScanMode::BlueLaserCrossLines)
                            && ui
                                .checkbox(&mut self.cross_lines, tr(de, "Kreuzlinienlaser", "Cross-Line Laser"))
                                .changed()
                        {
                            changed = true;
                        }
                    }
                    PrimaryScanMode::Nir => {
                        if caps.supported_modes.contains(&ScanMode::NirBinned)
                            && ui
                                .checkbox(&mut self.nir_binned, tr(de, "Reduzierte Auflösung (schneller)", "Binned Resolution (Faster)"))
                                .on_hover_text(tr(de, "NIR mit 960×600 Pixeln für höhere Bildrate", "960×600 binned NIR mode for higher frame rate"))
                                .changed()
                        {
                            changed = true;
                        }
                        if caps.has_rgb
                            && ui
                                .checkbox(&mut self.color_mapping, tr(de, "Farbzuordnung", "Color Mapping"))
                                .on_hover_text(tr(de, "Synchrone RGB-Textur aufnehmen", "Capture synchronized RGB texture color"))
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
                    RichText::new(tr(
                        de,
                        "Zum Ändern der Optionen Scanner deaktivieren",
                        "Disarm scanner to change mode or options",
                    ))
                    .size(10.0)
                    .italics()
                    .color(TEXT_MUTED),
                );
            }
        });
    }

    fn exposure(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool) {
        let dev = &ctx.snap.device;
        card(ui, |ui| {
            section_title(ui, tr(de, "Sensor und Optik", "Sensor & Optics"));
            ui.horizontal_wrapped(|ui|{                    let mut auto_exp = dev.auto_exposure;
                    if ui
                        .checkbox(&mut auto_exp, "Auto")
                        .on_hover_text(
                            tr(de, "Belichtung und Verstärkung automatisch nach IR-Helligkeit regeln. Für manuelle Steuerung abwählen.", "Automatically adjust exposure and gain from live IR brightness; uncheck for manual control"),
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
                            tr(de, "Einmal automatisch belichten und die Werte manuell beibehalten", "One-shot Auto Exposure (Pentax Green Button): meter once from live camera and lock in manual mode"),
                        )
                        .clicked()
                    {
                        ctx.commands
                            .push(UiCommand::Capture(CaptureCmd::AutoExposeOnce));
                    }
                    ui.checkbox(&mut self.photo_units, "1/s·ISO")
                        .on_hover_text(
                            tr(de, "Zwischen Fotoeinheiten (1/x s, ISO) und Sensorwerten (µs, ×) wechseln", "Toggle between photo units (1/x s, ISO) and raw sensor units (µs, ×)"),
                        );
                });
            ui.add_space(2.0);
            let photo_units = self.photo_units;
            ui.add_enabled_ui(!dev.auto_exposure, |ui| {
                let (exp_min, exp_max) = dev.capabilities.exposure_range_us;
                let mut exposure = dev.exposure_us;
                if exposure_slider(ui, &mut exposure, exp_min, exp_max, photo_units, de) {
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
                    if gain_slider(ui, &mut gain, gain_min, gain_max, photo_units, de) {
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
                ui.horizontal_wrapped(|ui| {
                    ui.label(
                        RichText::new(tr(de, "Schnellwahl", "Quick"))
                            .size(10.5)
                            .color(TEXT_MUTED),
                    );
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
                            (tr(de, "Dunkel", "Dark"), 6000, 6000),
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
                    tr(de, "Aus", "Off").to_string()
                } else {
                    format!("{} {led_idx} / 4", tr(de, "Stufe", "Level"))
                };
                if labeled_stepped_slider(
                    ui,
                    tr(de, "Weiße LEDs", "White LEDs"),
                    &mut led_idx,
                    4,
                    led_label,
                ) {
                    ctx.commands
                        .push(UiCommand::Capture(CaptureCmd::SetWhiteLedLevel(
                            led_idx as u8,
                        )));
                }
            }
            if dev.auto_exposure {
                ui.label(
                    RichText::new(tr(
                        de,
                        "Automatik aktiv – Regler zeigen aktuelle Belichtung und Verstärkung",
                        "Auto-exposure active — sliders mirror live exposure & gain",
                    ))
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
                            RichText::new(tr(
                                de,
                                "Zu dunkel – Belichtung oder Verstärkung erhöhen",
                                "Too dark — increase exposure or gain",
                            ))
                            .size(10.5)
                            .color(STATUS_YELLOW),
                        );
                    }
                    scan_api::ExposureHint::TooBright => {
                        ui.label(
                            RichText::new(tr(
                                de,
                                "Überbelichtet – Belichtung oder Verstärkung verringern",
                                "Overexposed — decrease exposure or gain",
                            ))
                            .size(10.5)
                            .color(STATUS_RED),
                        );
                    }
                    scan_api::ExposureHint::Optimal => {}
                }
            }
        });
    }

    fn profiles(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool) {
        let dev = &ctx.snap.device;
        card(ui, |ui| {
            section_title(ui, tr(de, "Scanvorlagen", "Scan Presets"));
            ui.add_space(3.0);
            if self.selected_preset >= self.presets.presets.len() {
                self.selected_preset = 0;
            }
            let current_name = self
                .presets
                .presets
                .get(self.selected_preset)
                .map_or("Standard", |p| preset_name(p, de))
                .to_string();
            ui.add_enabled_ui(!locked(dev), |ui| {
                ui.horizontal(|ui| {
                    egui::ComboBox::from_id_salt("scan_preset_combo")
                        .width(ui.available_width() - 96.0)
                        .selected_text(&current_name)
                        .show_ui(ui, |ui| {
                            for (idx, p) in self.presets.presets.iter().enumerate() {
                                let label = if p.builtin {
                                    preset_name(p, de).to_owned()
                                } else {
                                    match p.ram {
                                        PresetRam::Keep => format!("★ {}", p.name),
                                        PresetRam::Auto => format!("★ {} · RAM: Auto", p.name),
                                        PresetRam::Manual(mb) => format!("★ {} · {mb} MiB", p.name),
                                    }
                                };
                                if ui
                                    .selectable_value(&mut self.selected_preset, idx, label)
                                    .clicked()
                                    && !p.needs_confirmation(dev)
                                {
                                    Self::apply_preset(p, dev, ctx.commands);
                                }
                            }
                        });
                    if ui.button(tr(de, "Übernehmen", "Apply")).clicked()
                        && let Some(p) = self.presets.presets.get(self.selected_preset)
                    {
                        Self::apply_preset(p, dev, ctx.commands);
                    }
                });
            });
            if locked(dev) {
                ui.small(tr(
                    de,
                    "Aufnahme beenden, um Vorlagen anzuwenden.",
                    "Stop capture to apply presets.",
                ));
            } else if self
                .presets
                .presets
                .get(self.selected_preset)
                .is_some_and(|p| p.needs_confirmation(dev))
            {
                ui.small(tr(
                    de,
                    "Diese Vorlage aktiviert RAM-Auto. Mit Übernehmen bestätigen.",
                    "This preset switches to automatic RAM. Confirm with Apply.",
                ));
            }

            ui.add_space(4.0);
            ui.horizontal(|ui| {
                let is_custom = self
                    .presets
                    .presets
                    .get(self.selected_preset)
                    .is_some_and(|p| !p.builtin);
                let btn_space = if is_custom { 150.0 } else { 85.0 };
                ui.add(
                    egui::TextEdit::singleline(&mut self.new_preset_name)
                        .hint_text(tr(de, "Vorlagenname …", "Preset name (e.g. 3D-Spray)…"))
                        .desired_width((ui.available_width() - btn_space).max(80.0)),
                );
                if ui
                    .add_enabled(
                        !self.new_preset_name.trim().is_empty(),
                        egui::Button::new(tr(de, "Speichern", "Save")),
                    )
                    .clicked()
                {
                    let preset = ScanPreset {
                        name: self.new_preset_name.trim().to_string(),
                        builtin: false,
                        auto_exposure: dev.auto_exposure,
                        exposure_us: dev.exposure_us,
                        gain: dev.gain,
                        noise_filter: dev.noise_filter,
                        ram: if dev.fusion_ram_auto {
                            PresetRam::Auto
                        } else {
                            PresetRam::Manual(dev.fusion_ram_mb)
                        },
                        reserve_pct: dev.reserve_pct,
                        tuning: dev.tuning,
                        mesh_resolution: ctx.snap.mesh_resolution,
                    };
                    match self.presets.save_custom(preset) {
                        Ok(index) => {
                            self.selected_preset = index;
                            self.new_preset_name.clear();
                            self.preset_error = None;
                        }
                        Err(error) => self.preset_error = Some(PresetError::Save(error)),
                    }
                }
                if is_custom
                    && ui
                        .button(RichText::new(tr(de, "Löschen", "Del")).color(STATUS_RED))
                        .on_hover_text(tr(
                            de,
                            "Eigene Vorlage löschen",
                            "Delete selected custom preset",
                        ))
                        .clicked()
                {
                    let name = self.presets.presets[self.selected_preset].name.clone();
                    match self.presets.delete_custom(&name) {
                        Ok(()) => {
                            self.selected_preset = 0;
                            self.preset_error = None;
                        }
                        Err(error) => self.preset_error = Some(PresetError::Delete(error)),
                    }
                }
            });
            if let Some(error) = &self.preset_error {
                let (message, cause) = match error {
                    PresetError::Save(e) => (
                        tr(de, "Vorlage konnte nicht gespeichert werden", "Could not save preset"),
                        e,
                    ),
                    PresetError::Delete(e) => (
                        tr(de, "Vorlage konnte nicht gelöscht werden", "Could not delete preset"),
                        e,
                    ),
                };
                ui.colored_label(STATUS_RED, format!("{message}: {cause}"));
            }
            ui.add_space(6.0);
            if secondary_button(
                ui,
                tr(de, "Auf Standard zurücksetzen", "Reset to Defaults"),
                !locked(dev),
            )
            .clicked()
            {
                let def = ScanPreset::builtins().into_iter().next().unwrap();
                Self::apply_preset(&def, dev, ctx.commands);
                self.selected_preset = 0;
            }
        });
    }

    fn fusion(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool) {
        let dev = &ctx.snap.device;
        card(ui, |ui| {
            section_title(ui, "Live Fusion");
            use scan_api::{AdaptiveRange, ResolutionMode};
            let locked = locked(dev);
            let current = dev.live_resolution;
            let applied = (current, dev.manual_mode);
            let (mut draft, mut manual) = self
                .live_resolution_draft
                .filter(|_| !locked)
                .unwrap_or(applied);
            ui.add_enabled_ui(!locked, |ui| {
                ui.horizontal(|ui| {
                    if ui
                        .selectable_label(
                            matches!(draft, ResolutionMode::Fixed { .. }),
                            tr(de, "Fix", "Fixed"),
                        )
                        .clicked()
                        && !matches!(draft, ResolutionMode::Fixed { .. })
                    {
                        manual = false;
                        draft = ResolutionMode::Fixed {
                            voxel_mm: dev.tuning.live_voxel_mm,
                        };
                    }
                    if ui
                        .selectable_label(manual, tr(de, "Manuell", "Manual"))
                        .clicked()
                        && !manual
                    {
                        manual = true;
                        let max_mm = match draft {
                            ResolutionMode::Fixed { voxel_mm } => voxel_mm,
                            ResolutionMode::Adaptive { max_mm, .. } => max_mm,
                        }
                        .max(2.0 * scan_api::resolution::MIN_VOXEL_MM);
                        draft = ResolutionMode::Adaptive {
                            min_mm: max_mm * 0.5,
                            max_mm,
                        };
                    }
                    let auto = !manual && matches!(draft, ResolutionMode::Adaptive { .. });
                    if ui
                        .selectable_label(auto, tr(de, "Adaptiv (WIP)", "Adaptive (WIP)"))
                        .clicked()
                        && !auto
                    {
                        manual = false;
                        let AdaptiveRange { min_mm, max_mm } = AdaptiveRange::default();
                        draft = ResolutionMode::Adaptive { min_mm, max_mm };
                    }
                });
                let range = scan_api::resolution::MIN_VOXEL_MM..=scan_api::resolution::MAX_VOXEL_MM;
                let mut valid = true;
                match &mut draft {
                    ResolutionMode::Fixed { voxel_mm } => {
                        ui.small(tr(
                            de,
                            "Voxelgröße für die Live-Aufnahme",
                            "Live capture voxel size",
                        ));
                        ui.horizontal_wrapped(|ui| {
                            live_voxel_slider(ui, voxel_mm, ctx.commands);
                            fixed_voxel_input(ui, voxel_mm, ctx.commands);
                        });
                        ui.horizontal_wrapped(|ui| {
                            for mm in [0.02_f32, 0.05, 0.10, 0.20, 0.50] {
                                if ui
                                    .selectable_label(*voxel_mm == mm, format!("{mm:.2}"))
                                    .clicked()
                                {
                                    *voxel_mm = mm;
                                    set_fixed_live(mm, ctx.commands);
                                }
                            }
                            ui.small("mm");
                        });
                        if *voxel_mm < scan_api::resolution::EXPERIMENTAL_BELOW_MM {
                            ui.small(tr(
                                de,
                                "Unter 0,10 mm experimentell.",
                                "Below 0.10 mm is experimental.",
                            ));
                        }
                    }
                    ResolutionMode::Adaptive { min_mm, max_mm } if manual => {
                        let lo = scan_api::resolution::MIN_VOXEL_MM;
                        let hi = scan_api::resolution::MAX_VOXEL_MM;
                        if ui
                            .add(
                                egui::DragValue::new(max_mm)
                                    .custom_parser(parse_mm)
                                    .range(2.0 * lo..=hi)
                                    .speed(0.01)
                                    .suffix(" mm")
                                    .max_decimals(3)
                                    .prefix(tr(de, "Grundgröße: ", "Base size: ")),
                            )
                            .changed()
                        {
                            *min_mm = *max_mm * 0.5;
                        }
                        if ui
                            .add(
                                egui::DragValue::new(min_mm)
                                    .custom_parser(parse_mm)
                                    .range(lo..=hi * 0.5)
                                    .speed(0.005)
                                    .suffix(" mm")
                                    .max_decimals(3)
                                    .prefix(tr(de, "Detailgröße: ", "Detail size: ")),
                            )
                            .changed()
                        {
                            *max_mm = *min_mm * 2.0;
                        }
                        ui.small(tr(
                            de,
                            "Gekoppelt 2:1 · Taste unter Scanner ⚙ → Voxel: Umschalten belegen.",
                            "Linked 2:1 · Assign the voxel toggle in scanner settings.",
                        ));
                    }
                    ResolutionMode::Adaptive { min_mm, max_mm } => {
                        ui.horizontal(|ui| {
                            ui.add(
                                egui::DragValue::new(min_mm)
                                    .custom_parser(parse_mm)
                                    .range(range.clone())
                                    .speed(0.01)
                                    .suffix(" mm")
                                    .max_decimals(3)
                                    .prefix("Min: "),
                            );
                            ui.add(
                                egui::DragValue::new(max_mm)
                                    .custom_parser(parse_mm)
                                    .range(range)
                                    .speed(0.01)
                                    .suffix(" mm")
                                    .max_decimals(3)
                                    .prefix("Max: "),
                            );
                        });
                        match (AdaptiveRange {
                            min_mm: *min_mm,
                            max_mm: *max_mm,
                        })
                        .two_level_mm()
                        {
                            Ok((fine, coarse)) => {
                                ui.small(if de {
                                    format!("Rasterstufen: {fine:.3} / {coarse:.3} mm")
                                } else {
                                    format!("Grid levels: {fine:.3} / {coarse:.3} mm")
                                });
                            }
                            Err(_) => {
                                valid = false;
                                ui.small(tr(
                                    de,
                                    "Max. muss mindestens doppelt so groß sein wie Min.",
                                    "Maximum must be at least twice the minimum.",
                                ));
                            }
                        }
                    }
                }
                if (draft, manual) != applied
                    && ui
                        .add_enabled(valid, egui::Button::new(tr(de, "Übernehmen", "Apply")))
                        .clicked()
                {
                    let cmd = match draft {
                        ResolutionMode::Adaptive { max_mm, .. } if manual => {
                            CaptureCmd::SetManualResolution(max_mm)
                        }
                        _ => CaptureCmd::SetLiveResolution(draft),
                    };
                    ctx.commands.push(UiCommand::Capture(cmd));
                }
            });
            self.live_resolution_draft =
                (!locked && (draft, manual) != applied).then_some((draft, manual));
            if locked {
                ui.small(tr(
                    de,
                    "Voxelgrößen, Speicher und Filter vor dem Scharfschalten einstellen.",
                    "Set voxel sizes, memory and filter before arming.",
                ));
            }
            if let Some(stats) = dev.live_adaptive_stats {
                ui.small(if de {
                    format!(
                        "Aktiv: {} grobe Zellen ({:.3} mm), {} feine Zellen ({:.3} mm)",
                        stats.coarse_cells, stats.coarse_mm, stats.fine_cells, stats.fine_mm
                    )
                } else {
                    format!(
                        "Active: {} coarse cells ({:.3} mm), {} fine cells ({:.3} mm)",
                        stats.coarse_cells, stats.coarse_mm, stats.fine_cells, stats.fine_mm
                    )
                });
                ui.small(if de {
                    format!(
                        "Letzter Fusionsframe: {} übernommen, {} redundant · Cache: {} Punkte",
                        stats.retained_points, stats.reduced_points, stats.cached_points
                    )
                } else {
                    format!(
                        "Last fusion frame: {} retained, {} redundant · Cache: {} points",
                        stats.retained_points, stats.reduced_points, stats.cached_points
                    )
                });
                if stats.shift_rejections > 0 {
                    ui.small(if de { format!("Registrierung prüfen: {} Frames wegen gemeinsamem Flächenversatz nicht fusioniert.",stats.shift_rejections)} else { format!("Check registration: {} frames not fused due to shared surface shift.",stats.shift_rejections)});
                }
                if stats.capacity_limited {
                    ui.small(tr(de, "Adaptives Budget erreicht: Live-Fusion kann unvollständig sein. Raw-Aufzeichnung ist davon unabhängig.", "Adaptive budget reached: live fusion may be incomplete. RAW capture is unaffected."));
                }
            }
            if matches!(current, ResolutionMode::Adaptive { .. }) {
                #[cfg(feature = "experimental-t14")]
                {
                    use crate::interaction::VoxelDisplay;
                    let mut live = ctx.interaction.voxel_display == VoxelDisplay::Live;
                    if ui
                        .checkbox(
                            &mut live,
                            tr(de, "Live-Voxel im 3D-View", "Live voxels in 3D view"),
                        )
                        .changed()
                    {
                        ctx.interaction.voxel_display = if live {
                            VoxelDisplay::Live
                        } else {
                            VoxelDisplay::Off
                        };
                    }
                    if live {
                        ui.small(tr(de, "Stichprobe: Gold = grob, Türkis = fein. Maus über Zellmitte für Diagnose der Basisregion.", "Sample: gold = coarse, turquoise = fine. Hover over cell centers for base region diagnostics."));
                        if secondary_button(
                            ui,
                            tr(de, "Voxel-Detailzoom", "Voxel detail zoom"),
                            dev.live_voxels.is_some(),
                        )
                        .clicked()
                        {
                            ctx.interaction.focus_voxels = true;
                        }
                    }
                }
            }
            ui.separator();
            ui.add_enabled_ui(!locked, |ui| {
                use scan_api::NoiseFilter;
                let mut automatic = dev.fusion_ram_auto;
                let mut manual_mb = dev.fusion_ram_mb;
                let mut reserve_pct = dev.reserve_pct;
                ui.horizontal(|ui| {
                    ui.label(tr(de, "Speicher", "Memory"));
                    ui.selectable_value(&mut automatic, true, "Auto");
                    ui.selectable_value(&mut automatic, false, tr(de, "Manuell", "Manual"));
                });
                if dev.fusion_ram_auto && !automatic && dev.available_mb > 0
                    && manual_mb == scan_api::DEFAULT_FUSION_RAM_MB
                {
                    let reading = scan_api::memory::MemoryReading {
                        available_mib: dev.available_mb,
                        rss_mib: dev.process_rss_mb,
                    };
                    manual_mb = reading.budget(None, reserve_pct).max(scan_api::FUSION_RAM_MIN_MB);
                }
                if !automatic {
                    ui.horizontal(|ui| {
                        ui.label(tr(de, "Volumenlimit", "Volume limit"));
                        ui.add(
                            egui::DragValue::new(&mut manual_mb)
                                .clamp_existing_to_range(false)
                                .range(scan_api::FUSION_RAM_MIN_MB..=scan_api::FUSION_RAM_MAX_MB)
                                .speed(64)
                                .suffix(" MiB"),
                        );
                    });
                }
                ui.add(
                    egui::Slider::new(&mut reserve_pct, 10..=40)
                        .clamping(egui::SliderClamping::Edits)
                        .suffix(" %")
                        .text("Reserve"),
                );
                if !locked
                    && (automatic, manual_mb, reserve_pct)
                        != (dev.fusion_ram_auto, dev.fusion_ram_mb, dev.reserve_pct)
                {
                    ctx.commands
                        .push(UiCommand::Capture(CaptureCmd::SetMemoryPolicy {
                            automatic,
                            manual_mb,
                            reserve_pct,
                        }));
                }
                let mut filter = dev.noise_filter;
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr(de, "Rauschfilter", "Noise filter"));
                    for option in [
                        NoiseFilter::Off,
                        NoiseFilter::Classic,
                        NoiseFilter::Adaptive,
                        NoiseFilter::Strict,
                    ] {
                        ui.selectable_value(&mut filter, option, filter_name(option, de));
                    }
                });
                if !locked && filter != dev.noise_filter {
                    ctx.commands
                        .push(UiCommand::Capture(CaptureCmd::SetNoiseFilter(filter)));
                }
            });
            ui.small(if de {
                format!(
                    "Volumenbudget: {} MiB · Verfügbar: {} MiB · Prozess (RSS): {} MiB",
                    dev.volume_budget_mb, dev.available_mb, dev.process_rss_mb
                )
            } else {
                format!(
                    "Volume budget: {} MiB · Available: {} MiB · Process (RSS): {} MiB",
                    dev.volume_budget_mb, dev.available_mb, dev.process_rss_mb
                )
            });
            ui.small(tr(
                de,
                "Das Volumenbudget begrenzt nicht den gesamten Prozess. Raw bleibt unverändert.",
                "The volume budget does not limit the entire process. RAW is unchanged.",
            ));
        });

        ui.add_space(8.0);
        card(ui, |ui| {
            section_title(
                ui,
                tr(
                    de,
                    "Marker-Empfindlichkeit (live)",
                    "Marker Sensitivity (Live)",
                ),
            );
            ui.label(
                RichText::new(tr(
                    de,
                    "Höhere Werte unterdrücken falsche Marker auf glänzenden Teilen.",
                    "Higher = stricter (suppresses false markers on shiny parts)",
                ))
                .size(10.5)
                .color(TEXT_MUTED),
            );
            let mut tuning = dev.tuning;
            let mut tuning_changed = false;
            let mut m_min = u32::from(tuning.marker_threshold_min);
            if labeled_slider(
                ui,
                tr(de, "Marker: Mindesthelligkeit", "Marker Min Brightness"),
                &mut m_min,
                16..=220,
                |v| format!("{v} DN"),
            ) {
                tuning.marker_threshold_min = m_min as u8;
                tuning_changed = true;
            }
            let mut m_off = u32::from(tuning.marker_threshold_offset);
            if labeled_slider(
                ui,
                tr(de, "Marker: Kontrastversatz", "Marker Contrast Offset"),
                &mut m_off,
                4..=80,
                |v| format!("+{v} DN"),
            ) {
                tuning.marker_threshold_offset = m_off as u8;
                tuning_changed = true;
            }

            ui.separator();

            // 4. Laser Sensitivity
            section_title(
                ui,
                tr(
                    de,
                    "Laser-Empfindlichkeit (live)",
                    "Laser Sensitivity (Live)",
                ),
            );
            ui.label(
                RichText::new(tr(
                    de,
                    "Niedriger: dunklere Teile erfassen · Höher: weniger Rauschen",
                    "Lower = captures darker parts · Higher = less noise",
                ))
                .size(10.5)
                .color(TEXT_MUTED),
            );
            if labeled_slider(
                ui,
                tr(de, "Laser: Mindesthelligkeit", "Laser Min Brightness"),
                &mut tuning.laser_threshold_min,
                8..=120,
                |v| format!("{v} DN"),
            ) {
                tuning_changed = true;
            }
            if labeled_slider(
                ui,
                tr(de, "Laser: Kontrastversatz", "Laser Contrast Offset"),
                &mut tuning.laser_threshold_offset,
                4..=40,
                |v| format!("+{v} DN"),
            ) {
                tuning_changed = true;
            }

            ui.separator();

            if tuning_changed {
                ctx.commands
                    .push(UiCommand::Capture(CaptureCmd::SetDetectionTuning(tuning)));
            }
        });
    }

    pub(super) fn resume_enabled(&self, snap: &scan_api::AppStateSnapshot, t: &scan_api::ScanTimeline) -> bool {
        let dev = &snap.device;
        let pending = self.live_resolution_draft.is_some_and(|v| v != (dev.live_resolution, dev.manual_mode));
        let preview = matches!(self.timeline_draft, Some((epoch, id, base, frame))
            if epoch == snap.project_epoch && id == t.node && base == t.cursor && frame != base);
        dev.connected && dev.session_state == ScanSessionState::Ready
            && !snap.recording_raw && snap.active_job.is_none() && !pending && !preview
            && snap.scene.iter().any(|n| n.id == t.node && !n.locked)
            && Self::compatible(dev, t)
    }

    fn compatible(dev: &scan_api::DeviceStatus, t: &scan_api::ScanTimeline) -> bool {
        matches!(dev.live_resolution, scan_api::ResolutionMode::Fixed { voxel_mm } if voxel_mm == t.voxel_mm)
            && dev.noise_filter == t.noise
            && dev.scan_mode == ScanMode::BlueLaser7Line
            && dev.tracking_mode == TrackingMode::Marker
    }

    fn measurements(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool, t: &scan_api::ScanTimeline) {
        let dev = &ctx.snap.device;
        let epoch = ctx.snap.project_epoch;
        let node = t.node;
        let idle = ctx.snap.active_job.is_none();
        let frame = match self.timeline_draft {
            Some((e, id, c, f)) if e == epoch && id == node && c == t.cursor => {
                f.min(t.frames)
            }
            _ => t.cursor,
        };
        let mut frame = frame;
        ui.strong(tr(de, "Zeitleiste · Messdaten", "Timeline · Measurements"));
        ui.small(format!(
            "{}: {} / {} · {:.3} mm · {}",
            tr(de, "Aktiv", "Active"),
            t.cursor,
            t.frames,
            t.voxel_mm,
            filter_name(t.noise, de)
        ));
        ui.add_enabled(
            idle,
            egui::Slider::new(&mut frame, 1..=t.frames).text(tr(de, "Schritt", "Step")),
        );
        let step = &t.steps[frame - 1];
        if let Some(detail) = step.laser {
            let count: u64 = detail.counts.iter().map(|&n| u64::from(n)).sum();
            egui::CollapsingHeader::new(format!("Laser+ · {count} {}", tr(de, "Punkte", "points")))
                .id_salt(("laser_step", epoch, node.0)).show(ui, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        for (i, n) in detail.counts.iter().enumerate() {
                            ui.monospace(format!("L{}: {n}", i + 1));
                        }
                    });
                    let [x, y, z] = detail.camera_mm;
                    ui.small(format!("{}: {x:.2} / {y:.2} / {z:.2} mm", tr(de, "Kamera", "Camera")));
                    if let Some(rms) = detail.marker_rms_mm {
                        ui.small(format!("{}: {rms:.3} mm", tr(de, "Marker-RMS", "Marker RMS")));
                    } else {
                        ui.small(tr(de, "Marker-RMS nicht verfügbar", "Marker RMS unavailable"));
                    }
                });
        }
        if step.parent > 0 {
            let dt = step
                .timestamp_us
                .saturating_sub(t.steps[step.parent - 1].timestamp_us);
            ui.horizontal_wrapped(|ui| {
                if ui.small_button(tr(de, "← Vorgänger", "← Parent")).clicked() {
                    frame = step.parent;
                }
                if (0..=1_000_000).contains(&dt) {
                    ui.small(format!("+{:.1} ms", dt as f64 / 1000.));
                } else {
                    ui.small(tr(de, "Aufnahmepause", "Capture gap"));
                }
            });
        }
        if frame != t.cursor {
            ui.colored_label(
                STATUS_YELLOW,
                tr(
                    de,
                    "Reduzierte Vorschau · noch nicht übernommen",
                    "Reduced preview · not yet applied",
                ),
            );
        }
        if t.steps[frame - 1].parent != frame - 1 {
            ui.small(if de {
                format!("Fortsetzung ab Schritt {}", t.steps[frame - 1].parent)
            } else {
                format!("Continuing from step {}", t.steps[frame - 1].parent)
            });
        }
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(
                    idle && frame != t.cursor,
                    egui::Button::new(tr(de, "Messstand laden", "Load step")),
                )
                .clicked()
            {
                ctx.commands.push(UiCommand::Capture(CaptureCmd::SeekScan {
                    node,
                    epoch,
                    frame,
                }));
            }
            if ui.small_button(tr(de, "Ende", "End")).clicked() {
                frame = t.frames;
            }
            if ui.small_button(tr(de, "Aktuell", "Current")).clicked() {
                frame = t.cursor;
            }
        });
        self.timeline_draft = Some((epoch, node, t.cursor, frame));
        ui.small(tr(de, "Spätere Messungen bleiben abrufbar. Weiter scannen ergänzt den geladenen Stand.", "Later measurements remain available. Continuing adds to the loaded step."));
        if !Self::compatible(dev, t) {
            ui.colored_label(STATUS_YELLOW,tr(de, "Zum Fortsetzen: 7 Linien, Marker, Raster und Filter wie oben einstellen.", "To continue, use 7 lines, markers and the grid and filter shown above."));
        }
    }

    fn diagnostics(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool) {
        let dev = &ctx.snap.device;
        card(ui, |ui| {
            section_title(ui, tr(de, "Diagnose", "Diagnostics"));
            ui.small(if de { format!("IR1 verpasst ≈ {} · Verworfene Puffer {}",
                    dev.ir1_missing_estimate, dev.rejected_frames)} else { format!("IR1 missed ≈ {} · Rejected buffers {}",
                    dev.ir1_missing_estimate, dev.rejected_frames)})
                    .on_hover_text(tr(de, "Schätzung aus Lücken der IR1-Zeitstempel. Mehrere verworfene Puffer pro Belichtung sind möglich. Start und Ende zählen nicht.", "Estimated from gaps between decoded IR1 timestamps. Several rejected camera buffers can belong to one exposure. Startup and shutdown gaps are not estimated."));
            ui.small(if de { format!("Warteschlange {} · Ungepaart {} · Fusion {}",
                    dev.dropped_packets, dev.unpaired_frames, dev.skipped_fusion)} else { format!("Queue {} · Unpaired {} · Fusion {}",
                    dev.dropped_packets, dev.unpaired_frames, dev.skipped_fusion)})
                    .on_hover_text(tr(de, "Seit Aktivierung: nicht eingereihte Pakete, ungepaarte Stereobilder und übersprungene Fusionen. Überschneidungen sind möglich.", "Since arming: packets not queued, unmatched stereo frames and skipped fusion batches. Counts can overlap."));
            if let scan_api::ResolutionMode::Fixed { voxel_mm } = dev.live_resolution {
                ui.small(format!(
                    "Live Fusion · {} {voxel_mm:.3} mm · {}",
                    tr(de, "Fix", "Fixed"),
                    filter_name(dev.noise_filter, de)
                ));
            }
        });
        ui.add_space(8.);
        collapsible_card(
            ui,
            "scan_raw_recording",
            tr(de, "RAW-Aufzeichnung", "Raw Stream Recording"),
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
                    let label = if ctx.snap.recording_raw {
                        tr(de, "Stopp", "Stop")
                    } else {
                        tr(de, "Aufn.", "Rec")
                    };
                    if ui
                        .add_enabled(
                            raw_enabled(ctx.snap.device.session_state, ctx.snap.recording_raw),
                            egui::Button::new(RichText::new(label).color(rec_col).strong()),
                        )
                        .on_disabled_hover_text(tr(de, "Zuerst Scan starten", "Start a scan first"))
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
    }

    fn marker_map(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool) {
        let dev = &ctx.snap.device;
        card(ui, |ui| {
            section_title(ui, tr(de, "Globale Markerkarte", "Global Marker Map"));
            if dev.hybrid_tracking {
                ui.small(format!("{} {} · {} {} · {} {}",
                    tr(de, "Prüfungen", "Checks"), dev.hybrid_checks,
                    tr(de, "Verworfen", "Rejected"), dev.hybrid_vetoes,
                    tr(de, "Überbrückt", "Bridged"), dev.hybrid_bridges));
            }
            let idle = self.marker_list(ui, ctx, de);
            let snap = ctx.snap;
            let save = idle && snap.scan_marker_mode == scan_api::MarkerMode::Local
                && snap.markers.len() >= 4 && ctx.interaction.scan_markers.selectable();
            ui.small(tr(de,
                "Vorlage: leeren Drehteller separat lokal scannen, stoppen und speichern. Laden wählt Hybrid.",
                "Template: scan the empty turntable separately in Local mode, stop and save. Loading selects Hybrid."));
            ui.add(
                egui::TextEdit::singleline(&mut self.markers_path)
                    .desired_width(ui.available_width()),
            );
            ui.add_space(4.0);
            let template_id = ("template", snap.project_epoch, ctx.interaction.scan_markers.generation,
                snap.reference_count, &self.markers_path);
            ui.push_id(template_id, |ui| ui.columns(3, |cols| {
                if secondary_button(&mut cols[0], tr(de, "Speichern", "Save Map"), save).clicked() {
                    ctx.commands
                        .push(UiCommand::Capture(CaptureCmd::SaveGlobalMarkers(
                            PathBuf::from(&self.markers_path),
                        )));
                }
                if secondary_button(&mut cols[1], tr(de, "Laden", "Load Map"), idle)
                    .clicked()
                {
                    ctx.commands
                        .push(UiCommand::Capture(CaptureCmd::LoadGlobalMarkers(
                            PathBuf::from(&self.markers_path),
                        )));
                }
                if danger_button(&mut cols[2], tr(de, "Löschen", "Reset"), idle && snap.reference_count > 0)
                    .on_hover_text(tr(
                        de,
                        "Vorlage für neue Scans entfernen. Die Datei bleibt erhalten.",
                        "Unload the template for new scans. Keep the saved file.",
                    ))
                    .clicked()
                {
                    ctx.commands
                        .push(UiCommand::Capture(CaptureCmd::ClearGlobalMarkers));
                }
            }));
        });
    }
}

fn raw_enabled(state: ScanSessionState, recording: bool) -> bool {
    recording || matches!(state, ScanSessionState::Scanning | ScanSessionState::Paused)
}

#[cfg(test)]
mod profile_sync_tests {
    use super::*;
    #[test]
    fn raw_requires_session_but_stop_remains_available() {
        use ScanSessionState::*;
        for state in [Disconnected, Ready, Scanning, Paused] {
            assert_eq!(
                raw_enabled(state, false),
                matches!(state, Scanning | Paused)
            );
            assert!(raw_enabled(state, true));
        }
    }

    #[test]
    fn hybrid_scan_labels_and_quality_in_both_languages() {
        for de in [true, false] {
            let mut snap = scan_api::AppStateSnapshot::default();
            snap.device.scan_mode = ScanMode::BlueLaser7Line;
            snap.device.tracking_mode = TrackingMode::Marker;
            snap.device.session_state = ScanSessionState::Paused;
            snap.markers.push(scan_api::DetectedMarker {
                image_uv: [0.; 2], position_mm: [0.; 3], normal: [0., 0., 1.],
                curvature: [0.; 3], distance_mm: 200., diameter_mm: 6., visible: true,
            });
            snap.device.marker_assessments.push(scan_api::MarkerAssessment {
                trusted: false, score: Some(87), samples: 121, views: 3,
                position_rms_mm: Some(0.25), spacing_rms_mm: Some(0.13), reprojection_rms_px: None,
            });
            let mut commands = Vec::new();
            let mut panel = ScanPanel::default();
            let mut out = egui::Context::default().run_ui(Default::default(), |ui| {
                panel.ui(ui, &mut PanelCtx {
                    snap: &snap, commands: &mut commands, fit_node: &mut None,
                    selected_points: 0, interaction: &mut Default::default(),
                }, Tool::CaptureSetup, de, &mut Default::default(), &mut Default::default());
            });
            out.textures_delta.clear();
            let labels: Vec<_> = out.shapes.iter().filter_map(|s| match &s.shape {
                egui::Shape::Text(t) => Some(t.galley.text()), _ => None,
            }).collect();
            assert!(commands.is_empty());
            assert!(labels.contains(&tr(de, "Hybridtracking · experimentell", "Hybrid tracking · experimental")));
            assert!(labels.iter().any(|label| label.contains("87/100") && label.contains(tr(de, "Kandidat", "Candidate"))));
        }
    }

    #[test]
    fn restored_scan_access() {
        use scan_api::{ScannerBackend, ScanStep, ScanTimeline};
        use egui::{Event, PointerButton};
        for (menu, studio, seek) in [(false, false, false), (true, false, false), (true, true, false), (false, false, true)] {
            let mut snap = scan_backend::MockScannerBackend::new().snapshot();
            let node = snap.scene[0].id;
            snap.scene[0].name = "LiveScan_7".into();
            snap.active_node = Some(node);
            snap.project_epoch = 17;
            snap.device.session_state = ScanSessionState::Ready;
            snap.device.connected = true;
            snap.device.scan_mode = ScanMode::BlueLaser7Line;
            snap.device.tracking_mode = TrackingMode::Marker;
            snap.device.live_resolution = scan_api::ResolutionMode::Fixed { voxel_mm: 0.1 };
            snap.timelines = vec![ScanTimeline {
                node, cursor: 2, frames: 2, voxel_mm: 0.1, noise: snap.device.noise_filter,
                steps: std::sync::Arc::new((0..2).map(|parent| ScanStep {
                    parent, timestamp_us: 0, laser: None, sample: vec![[0.; 3]],
                }).collect()),
            }];
            let mut panel = ScanPanel::default();
            let mut tree = crate::panels::scene_tree::SceneTreePanel::default();
            let egui = egui::Context::default();
            let mut render = |events| {
                let mut commands = vec![];
                let mut out = egui.run_ui(egui::RawInput {
                    events, screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(320., 820.))),
                    ..Default::default()
                }, |ui| {
                    let mut ctx = PanelCtx { snap: &snap, commands: &mut commands, fit_node: &mut None,
                        selected_points: 0, interaction: &mut Default::default() };
                    if menu {
                        tree.ui_with_scan(ui, &mut ctx, true, (!studio).then_some(&panel));
                    } else {
                        panel.ui(ui, &mut ctx, Tool::CaptureMode, true, &mut scan_backend::CaptureProfile::HighEnd, &mut tree);
                    }
                });
                out.textures_delta.clear();
                let labels = out.shapes.iter().filter_map(|s| match &s.shape {
                    egui::Shape::Text(t) => Some((t.galley.text().to_owned(), t.visual_bounding_rect().center())),
                    _ => None,
                }).collect::<std::collections::HashMap<_, _>>();
                (labels, commands)
            };
            let click = |pos, button, pressed| Event::PointerButton { pos, button, pressed, modifiers: Default::default() };
            let (labels, _) = render(vec![]);
            if menu {
                let pos = labels["LiveScan_7"];
                render(vec![Event::PointerMoved(pos), click(pos, PointerButton::Secondary, true)]);
                render(vec![click(pos, PointerButton::Secondary, false)]);
            } else {
                assert!(labels.contains_key("Zeitleiste · Messdaten"));
                assert!(labels.contains_key("Messstand laden"));
                let fixed = labels["Weiter scannen"];
                let header = labels["Szenenobjekte"];
                assert!(!labels.contains_key("LiveScan_7"));
                let new_scan = labels["Neuen Scan anlegen"];
                assert!(fixed.x > new_scan.x && (fixed.y - new_scan.y).abs() < 2.);
                assert!(fixed.y < labels["Zeitleiste · Messdaten"].y);
                if !seek {
                    render(vec![Event::PointerMoved(header), click(header, PointerButton::Primary, true)]);
                    render(vec![click(header, PointerButton::Primary, false)]);
                    for _ in 0..15 { render(vec![]); }
                    let expanded = render(vec![]).0;
                    let row = expanded["LiveScan_7"];
                    render(vec![Event::PointerMoved(egui::pos2(150., 600.)), Event::MouseWheel {
                        phase: egui::TouchPhase::Move, source: egui::MouseWheelSource::Unknown,
                        unit: egui::MouseWheelUnit::Point, delta: egui::vec2(0., -480.), modifiers: Default::default(),
                    }]);
                    let moved = render(vec![]).0;
                    assert_eq!(moved["Weiter scannen"], fixed);
                    assert_ne!(moved.get("Zeitleiste · Messdaten"), expanded.get("Zeitleiste · Messdaten"));
                    assert_eq!(moved["Szenenobjekte"], header);
                    assert_eq!(moved["LiveScan_7"], row);
                }
            }
            let (labels, cmds) = render(vec![]);
            assert!(cmds.is_empty());
            if studio {
                assert!(labels.contains_key("Objekt exportieren…"));
                assert!(!labels.contains_key("Weiter scannen · Laser"));
                continue;
            }
            let pos = if seek {
                let pos = labels["← Vorgänger"];
                render(vec![Event::PointerMoved(pos), click(pos, PointerButton::Primary, true)]);
                render(vec![click(pos, PointerButton::Primary, false)]);
                render(vec![]).0["Messstand laden"]
            } else {
                labels[if menu { "Weiter scannen · Laser" } else { "Weiter scannen" }]
            };
            assert!(render(vec![Event::PointerMoved(pos), click(pos, PointerButton::Primary, true)]).1.is_empty());
            let (_, cmds) = render(vec![click(pos, PointerButton::Primary, false)]);
            if seek {
                assert!(matches!(cmds.as_slice(), [UiCommand::Capture(CaptureCmd::SeekScan { node: id, epoch: 17, frame: 1 })] if *id == node));
            } else {
                assert!(matches!(cmds.as_slice(), [UiCommand::Capture(CaptureCmd::ContinueScan { node: id, epoch: 17 })] if *id == node), "menu={menu}: {cmds:?}");
            }
        }
    }

    #[test]
    fn transport_precedes_all_parameters_or_separate_diagnostics() {
        let mut panel = ScanPanel::default();
        for (tool, title) in [
            (Tool::CaptureMode, "CAPTURE PROFILE"),
            (Tool::MarkerMap, "GLOBAL MARKER MAP"),
            (Tool::Device, "SCANNER"),
            (Tool::CaptureSetup, "SCAN MODE"),
            (Tool::Exposure, "SENSOR & OPTICS"),
            (Tool::Fusion, "LIVE FUSION"),
            (Tool::ScanProfiles, "SCAN PRESETS"),
            (Tool::ScanDiagnostics, "DIAGNOSTICS"),
        ] {
            let mut snap = scan_api::AppStateSnapshot::default();
            snap.device.session_state = ScanSessionState::Scanning;
            // Legacy values outside current UI ranges must not trigger writes on display.
            snap.device.reserve_pct = 0;
            let mut commands = vec![];
            let mut output = egui::Context::default().run_ui(Default::default(), |ui| {
                panel.ui(
                    ui,
                    &mut PanelCtx {
                        snap: &snap,
                        commands: &mut commands,
                        fit_node: &mut None,
                        selected_points: 0,
                        interaction: &mut Default::default(),
                    },
                    tool,
                    false,
                    &mut Default::default(),
                    &mut Default::default(),
                );
            });
            output.textures_delta.clear();
            let labels: Vec<_> = output
                .shapes
                .iter()
                .filter_map(|s| match &s.shape {
                    egui::Shape::Text(t) => Some(t.galley.text()),
                    _ => None,
                })
                .collect();
            assert!(commands.is_empty());
            assert_eq!(labels.first(), Some(&"Pause"));
            assert_eq!(labels.get(1), Some(&"Stop"));
            assert!(labels.contains(&"Scene objects"));
            assert!(labels.contains(&title), "{tool:?}: {labels:?}");
            // The noise filter also has a Classic option. Check the profile row as a unit.
            assert_eq!(
                labels.windows(3).any(|w| w == ["Classic", "Laser+", "High-End"]),
                tool != Tool::ScanDiagnostics
            );
            for heading in [
                "SCANNER",
                "SCAN MODE",
                "SENSOR & OPTICS",
                "LIVE FUSION",
                "SCAN PRESETS",
                "GLOBAL MARKER MAP",
                "CAPTURE PROFILE",
            ] {
                assert_eq!(
                    labels.iter().filter(|&&s| s == heading).count(),
                    usize::from(tool != Tool::ScanDiagnostics),
                    "{tool:?}: {heading}"
                );
            }
            assert_eq!(
                labels.contains(&"DIAGNOSTICS"),
                tool == Tool::ScanDiagnostics
            );
        }
    }

    #[test]
    fn reconnect_does_not_block_arm_with_a_stale_fusion_draft() {
        let mut panel = ScanPanel::default();
        let mut snap = scan_api::AppStateSnapshot::default();
        let ctx = egui::Context::default();
        let render = |panel: &mut ScanPanel, snap: &scan_api::AppStateSnapshot| {
            let mut commands = vec![];
            let mut output = ctx.run_ui(Default::default(), |ui| {
                panel.ui(ui, &mut PanelCtx {
                    snap, commands: &mut commands, fit_node: &mut None,
                    selected_points: 0, interaction: &mut Default::default(),
                }, Tool::Device, true, &mut Default::default(), &mut Default::default());
            });
            output.textures_delta.clear();
            assert!(commands.is_empty());
        };
        snap.device.connected = true;
        snap.device.session_state = ScanSessionState::Ready;
        snap.device.active_scanner_id = Some(scan_api::ScannerId("first".into()));
        render(&mut panel, &snap);
        panel.live_resolution_draft = Some((scan_api::ResolutionMode::Adaptive {
            min_mm: 0.1, max_mm: 0.2,
        }, true));
        render(&mut panel, &snap);
        assert!(panel.live_resolution_draft.is_some());
        snap.device.active_scanner_id = Some(scan_api::ScannerId("second".into()));
        render(&mut panel, &snap);
        assert!(panel.live_resolution_draft.is_none(), "old device blocks new scanner");
    }

    #[test]
    fn transport_requires_explicit_click_and_stereo_readiness() {
        use ScanSessionState::*;
        use egui::{Event, PointerButton, RawInput};
        for (state, waiting, button, expected) in [
            (
                Ready,
                false,
                "Scanner aktivieren",
                Some(CaptureCmd::StartScan),
            ),
            (Paused, true, "Scan starten", None),
            (Ready, false, "Weiter scannen", None),
            (Ready, false, "Lüfter aus", Some(CaptureCmd::SetQuietFan { scanner: scan_api::ScannerId("test".into()), quiet: true })),
            (Ready, false, "Lüfter ein", Some(CaptureCmd::SetQuietFan { scanner: scan_api::ScannerId("test".into()), quiet: false })),
            (Ready, false, "Starttaste aktivieren", Some(CaptureCmd::ListenForStart(scan_api::ScannerId("test".into())))),
            (Ready, false, "Starttaste deaktivieren", Some(CaptureCmd::CancelStartListener)),
            (Paused, false, "Scan starten", Some(CaptureCmd::ToggleScan)),
            (Scanning, false, "Pause", Some(CaptureCmd::PauseScan)),
            (Scanning, false, "Stopp", Some(CaptureCmd::StopScan)),
        ] {
            let mut snap = scan_api::AppStateSnapshot::default();
            snap.device.session_state = state;
            if button == "Weiter scannen" {
                use scan_api::ScannerBackend;
                snap.scene = scan_backend::MockScannerBackend::new().snapshot().scene;
                snap.active_node = Some(snap.scene[0].id);
                assert!(snap.timelines.is_empty());
            }
            snap.device.connected = true;
            snap.device.waiting_for_stereo = waiting;
            snap.device.driver_id = "creality-raptor".into();
            // Passive discovery has no firmware result until the first explicit action.
            snap.device.firmware_version = if button == "Lüfter aus" { "—" } else { "1.5.9" }.into();
            snap.device.quiet_fan = button == "Lüfter ein";
            snap.device.active_scanner_id = Some(scan_api::ScannerId("test".into()));
            if button.starts_with("Starttaste deaktivieren") {
                snap.device.idle_start_enabled = true;
            }
            let mut panel = ScanPanel::default();
            let egui = egui::Context::default();
            let frame = |panel: &mut ScanPanel, events| {
                let mut commands = vec![];
                let mut output = egui.run_ui(
                    RawInput {
                        events,
                        screen_rect: Some(egui::Rect::from_min_size(
                            egui::Pos2::ZERO,
                            egui::vec2(320., 240.),
                        )),
                        ..Default::default()
                    },
                    |ui| {
                        panel.ui(
                            ui,
                            &mut PanelCtx {
                                snap: &snap,
                                commands: &mut commands,
                                fit_node: &mut None,
                                selected_points: 0,
                                interaction: &mut Default::default(),
                            },
                            Tool::Fusion,
                            true,
                            &mut Default::default(),
                            &mut Default::default(),
                        );
                    },
                );
                output.textures_delta.clear();
                let pos = output
                    .shapes
                    .iter()
                    .find_map(|s| match &s.shape {
                        egui::Shape::Text(t) if t.galley.text() == button => {
                            Some(t.visual_bounding_rect().center())
                        }
                        _ => None,
                    })
                    .expect("visible transport button");
                (pos, commands)
            };
            let (pos, commands) = frame(&mut panel, vec![]);
            assert!(commands.is_empty());
            let click = |pressed| Event::PointerButton {
                pos,
                button: PointerButton::Primary,
                pressed,
                modifiers: Default::default(),
            };
            assert!(
                frame(&mut panel, vec![Event::PointerMoved(pos), click(true)])
                    .1
                    .is_empty()
            );
            let (_, commands) = frame(&mut panel, vec![click(false)]);
            match expected {
                Some(CaptureCmd::SetQuietFan { scanner, quiet }) => assert!(matches!(commands.as_slice(),
                    [UiCommand::Capture(CaptureCmd::SetQuietFan { scanner: id, quiet: value })] if *id == scanner && *value == quiet)),
                None => assert!(commands.is_empty()),
                Some(action) => assert!(
                    matches!(commands.as_slice(), [UiCommand::Capture(actual)] if std::mem::discriminant(actual)==std::mem::discriminant(&action)),
                    "{button}: {commands:?}"
                ),
            }
        }
    }

    #[test]
    fn live_slider_drag_changes_capture_not_mesh() {
        use scan_api::{ResolutionMode, ScannerBackend};
        let ctx = egui::Context::default();
        let mut mm = 0.5;
        let mut commands = vec![];
        let mut frame = |events| {
            let mut rect = egui::Rect::NOTHING;
            ctx.run_ui(
                egui::RawInput {
                    events,
                    ..Default::default()
                },
                |ui| {
                    rect = live_voxel_slider(ui, &mut mm, &mut commands).rect;
                },
            )
            .textures_delta
            .clear();
            rect
        };
        let rect = frame(vec![]);
        let start = rect.center();
        let end = rect.left_center();
        let click = |pos, pressed| egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: Default::default(),
        };
        frame(vec![egui::Event::PointerMoved(start), click(start, true)]);
        frame(vec![egui::Event::PointerMoved(end)]);
        frame(vec![click(end, false)]);
        let mut backend = scan_backend::MockScannerBackend::new();
        let mesh = backend.snapshot().mesh_resolution;
        for cmd in commands {
            backend.send(cmd).unwrap();
        }
        assert_eq!(
            backend.snapshot().device.live_resolution,
            ResolutionMode::Fixed { voxel_mm: 0.02 }
        );
        assert_eq!(backend.snapshot().mesh_resolution, mesh);
    }

    #[test]
    fn live_voxel_input_commits_decimal_comma_before_arm() {
        use scan_api::{ResolutionMode, ScannerBackend};
        for text in ["0,05", "0.05"] {
            let ctx = egui::Context::default();
            let mut mm = 0.5;
            let mut commands = Vec::new();
            let mut frame = |events| {
                let mut pos = egui::Pos2::ZERO;
                ctx.run_ui(
                    egui::RawInput {
                        events,
                        ..Default::default()
                    },
                    |ui| {
                        pos = fixed_voxel_input(ui, &mut mm, &mut commands).rect.center();
                    },
                )
                .textures_delta
                .clear();
                pos
            };
            let pos = frame(vec![]);
            for pressed in [true, false] {
                frame(vec![
                    egui::Event::PointerMoved(pos),
                    egui::Event::PointerButton {
                        pos,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: Default::default(),
                    },
                ]);
            }
            frame(vec![egui::Event::Text(text.into())]);
            frame(vec![egui::Event::Key {
                key: egui::Key::Enter,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers: Default::default(),
            }]);
            let mut backend = scan_backend::MockScannerBackend::new();
            for cmd in commands {
                backend.send(cmd).unwrap();
            }
            assert_eq!(
                backend.snapshot().device.live_resolution,
                ResolutionMode::Fixed { voxel_mm: 0.05 },
                "{text}"
            );
        }
    }

    #[test]
    fn binning_and_color_mapping_preserve_profile_tracking() {
        for tracking in [TrackingMode::Texture, TrackingMode::Geometry] {
            let mut panel = ScanPanel {
                primary_mode: PrimaryScanMode::Nir,
                last_profile_mode: Some((None, ScanMode::NirStructuredLight, tracking, false)),
                use_markers: false,
                ..Default::default()
            };
            panel.nir_binned = true;
            for color in [false, true] {
                panel.color_mapping = color;
                let mut commands = vec![];
                panel.emit_mode_commands(&mut commands);
                assert!(matches!(commands.as_slice(), [
                    UiCommand::Capture(CaptureCmd::SetScanMode(ScanMode::NirBinned)),
                    UiCommand::Capture(CaptureCmd::SetTrackingMode(mode)),
                    UiCommand::Capture(CaptureCmd::SetColorMapping(mapping)),
                ] if *mode == tracking && *mapping == color));
            }
        }
    }
}
