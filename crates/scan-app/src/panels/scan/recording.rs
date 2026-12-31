use super::tr;
use egui::Ui;
use scan_api::{AppStateSnapshot, LogLevel, RecordingMode, RecordingSettings};
use scan_backend::CaptureProfile;

pub(super) fn options(
    ui: &mut Ui,
    value: &mut RecordingSettings,
    profile: CaptureProfile,
    de: bool,
) {
    let t = |a, b| tr(de, a, b);
    ui.strong(t("Aufzeichnung und Leistung", "Recording and performance"));
    let enabled = profile == CaptureProfile::HighEnd;
    if !enabled {
        ui.small(t(
            "Nur für High-End. Dieses Profil startet keine automatische RAW-Aufzeichnung.",
            "High-End only. This profile does not start automatic RAW recording.",
        ));
    }
    ui.add_enabled_ui(enabled, |ui| {
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(&mut value.mode, RecordingMode::Standard, "Standard");
            ui.selectable_value(&mut value.mode, RecordingMode::Full, t("Vollständig", "Full"));
            ui.selectable_value(&mut value.mode, RecordingMode::Diagnostics, t("Diagnose", "Diagnostics"));
        });
        ui.small(match value.mode {
            RecordingMode::Standard => t("Messdaten ohne automatisches Kamera-RAW.", "Measurements without automatic camera RAW."),
            RecordingMode::Full => t("Messdaten und Kamera-RAW mit Zeitstempeln. Schneller Speicher und viel Platz nötig.", "Measurements and camera RAW with timestamps. Requires fast storage and ample disk space."),
            RecordingMode::Diagnostics => t("Wie Vollständig, zusätzlich ausführliches Leistungsprotokoll.", "Full recording plus verbose performance logging."),
        });
        ui.add_enabled_ui(value.mode != RecordingMode::Standard, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(t("RAW-Puffer", "RAW buffer"));
                ui.selectable_value(&mut value.buffer_mib, 0, "Auto");
                for mib in [256, 512, 1024, 2048, 4096] {
                    ui.selectable_value(&mut value.buffer_mib, mib, format!("{mib} MiB"));
                }
            });
            ui.small(t("Auto: 2048 MiB. Maximal 1/8 des verfügbaren RAM, auch bei manueller Wahl. Gilt nur für die Schreibwarteschlange, nicht für den gesamten RAM-Verbrauch.", "Auto: 2048 MiB. Capped at 1/8 of available RAM even with a manual limit. Applies to the write queue, not total RAM usage."));
        });
    });
}

pub(super) fn stereo_status(ui: &mut Ui, d: &scan_api::DeviceStatus, de: bool) {
    use crate::theme::{STATUS_GREEN, STATUS_RED, STATUS_YELLOW};
    use scan_api::StereoIntegrity;

    if !d.connected
        || !super::locked(d)
        || d.driver_id != "creality-raptor"
        || d.scan_mode != scan_api::ScanMode::BlueLaser7Line
    {
        return;
    }
    let t = |a, b| tr(de, a, b);
    let (color, label, explanation) = match d.stereo_integrity {
        StereoIntegrity::Idle => return,
        StereoIntegrity::Stable => (
            STATUS_GREEN,
            t("Stereo stabil", "Stereo stable"),
            t(
                "Kein Blockversatz in IR2 erkannt. Das ist keine Aussage zur Messgenauigkeit.",
                "No IR2 block shift detected. This does not assess measurement accuracy.",
            ),
        ),
        StereoIntegrity::Corrected => (
            STATUS_YELLOW,
            t("IR2-Versatz kompensiert", "IR2 offset compensated"),
            t(
                "Der Blockversatz wurde in Schritten von 8 Pixeln für Marker und Laserlinien ausgeglichen. Die Rohbilder bleiben unverändert.",
                "The marker and laser coordinates were corrected in 8-pixel steps. Raw images are unchanged.",
            ),
        ),
        StereoIntegrity::Invalid => (
            STATUS_RED,
            t(
                "Stereo ungültig · keine Integration",
                "Invalid stereo · no integration",
            ),
            t(
                "Die Blockausrichtung ist unsicher. Dieses Bildpaar wird nicht ins Modell integriert.",
                "Block alignment is uncertain. This image pair is not integrated into the model.",
            ),
        ),
    };
    ui.colored_label(color, label).on_hover_text(explanation);
    ui.small(format!(
        "{}: {} · {}: {}",
        t("Korrigiert", "Corrected"),
        d.ir2_corrected,
        t("Blockiert", "Blocked"),
        d.stereo_blocked,
    ))
    .on_hover_text(explanation);
}

pub(super) fn performance(ui: &mut Ui, s: &AppStateSnapshot, de: bool) {
    let t = |a, b| tr(de, a, b);
    egui::CollapsingHeader::new(t("Live-Leistung", "Live performance"))
        .id_salt("scan.recording.performance")
        .show_unindented(ui, |ui| {
            let stats = s.recording_stats;
            if stats.budget_bytes > 0 {
                let mib = |bytes: u64| bytes as f64 / 1_048_576.;
                ui.small(format!("{} {:.1} / {:.0} MiB", t("Puffer / Limit", "Queue / limit"), mib(stats.queued_bytes), mib(stats.budget_bytes)));
                ui.small(format!("{} {:.1} MiB · {:.1} MB/s", t("Spitze", "Peak"), mib(stats.peak_bytes), stats.write_mbps))
                    .on_hover_text(t("Höchste Pufferbelegung und Schreibdurchsatz", "Peak queue size and write throughput"));
            } else {
                ui.small(t("RAW-Puffer · keine Daten", "RAW queue · no data"));
            }
            let d = &s.device;
            ui.small(format!("{:.1} FPS · {} {}", d.fps, t("Verworfene Puffer", "Rejected buffers"), d.rejected_frames));
            let errors = s.logs.iter().filter(|e| e.level == LogLevel::Error).count();
            ui.small(format!("{} {} · {} {}", t("Nicht eingereiht", "Not queued"), d.dropped_packets, t("Fehler im Log", "Log errors"), errors))
                .on_hover_text(t("Nicht eingereihte Pakete seit Aktivierung. Fehler im aktuellen Anwendungsprotokoll, nicht nur für diesen Scan.", "Packets not queued since arming. Errors in the current application log, not just this scan."));
        });
}
