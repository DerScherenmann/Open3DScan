use super::{installer::{self, Action, Outcome}, probe::{self, Access, Report}};
use crate::theme::{STATUS_GREEN, STATUS_YELLOW, STATUS_RED};
use scan_api::{AppStateSnapshot, CaptureCmd, ScanSessionState, UiCommand};
use std::{thread, time::{Duration, Instant}};

#[derive(Default)]
pub struct Wizard {
    reports: Vec<Report>,
    error: Option<String>,
    last: Option<Instant>,
    job: Option<thread::JoinHandle<Outcome>>,
    deployment: Option<Action>,
    checking: Option<thread::JoinHandle<Action>>,
    outcome: Option<Outcome>,
    confirm: Option<Action>,
}

fn idle(s: &AppStateSnapshot) -> bool {
    matches!(s.device.session_state, ScanSessionState::Ready | ScanSessionState::Disconnected)
        && !s.recording_raw && !s.device.laser_enabled
}

impl Wizard {
    fn refresh(&mut self) {
        self.last = Some(Instant::now());
        self.error = None;
        self.reports = probe::scan().unwrap_or_else(|e| {self.error=Some(e.to_string());Vec::new()});
    }
    fn ready(&self) -> bool {
        !self.reports.is_empty() && self.reports.iter().all(Report::ready)
    }
    pub fn needs_setup(&mut self) -> bool {
        self.refresh();
        !self.reports.is_empty() && !self.ready()
    }
    pub fn poll(&mut self, ctx: &egui::Context, snap: &AppStateSnapshot, commands: &mut Vec<UiCommand>) {
        let Some(job) = &self.job else {return};
        if !job.is_finished() {
            ctx.request_repaint_after(Duration::from_millis(150));
            return;
        }
        self.outcome = Some(self.job.take().unwrap().join().unwrap_or(Outcome::Failed));
        self.deployment = None;
        self.refresh();
        if self.ready() && idle(snap) {commands.push(UiCommand::Capture(CaptureCmd::RefreshPresence));}
    }
    pub fn show(&mut self, ui: &mut egui::Ui, snap: &AppStateSnapshot, commands: &mut Vec<UiCommand>, de: bool) {
        let t = |a: &'static str,b: &'static str| if de {a} else {b};
        let period = Duration::from_secs(2);
        ui.ctx().request_repaint_after(period);
        let manual = ui.horizontal_wrapped(|ui| {
            ui.strong(t("Scanner-Ersteinrichtung", "Scanner setup"));
            ui.button(t("Erneut prüfen", "Check again")).clicked()
        }).inner;
        if manual || self.last.is_none_or(|t| t.elapsed() >= period) {
            let was_ready = self.ready();
            self.refresh();
            if idle(snap) && (manual || (!was_ready && self.ready())) {
                commands.push(UiCommand::Capture(CaptureCmd::RefreshPresence));
            }
        }
        if let Some(e) = &self.error {ui.colored_label(STATUS_RED, format!("USB / sysfs: {e}"));}
        if self.reports.is_empty() {
            ui.label(t("CR-Scan Raptor (2bc5:06a8) anschließen. Die Prüfung startet automatisch.","Connect a CR-Scan Raptor (2bc5:06a8). Checks start automatically."));
            self.confirm=None;
        }
        for r in &self.reports {
            ui.separator();
            ui.strong(format!("CR-Scan Raptor · USB {}",r.port));
            for node in &r.nodes {
                let (color,status) = match node.status {
                    Access::Ok => (STATUS_GREEN,"OK"),
                    Access::Denied => (STATUS_RED,t("Zugriff fehlt","Permission denied")),
                    Access::Missing => (STATUS_YELLOW,t("Geräteknoten fehlt","Device node missing")),
                    Access::Unknown => (STATUS_YELLOW,t("Nicht prüfbar","Unknown")),
                };
                ui.horizontal_wrapped(|ui| {
                    ui.label(node.name);
                    if let Some(path)=&node.path {ui.weak(path.display().to_string());}
                    ui.colored_label(color,status);
                });
            }
            let label = match r.control.as_str() {
                "on" => t("gesperrt","disabled"),
                "auto" if r.delay.parse::<i64>().is_ok_and(|v|v<0) => t("per Verzögerung gesperrt","disabled by delay"),
                "auto" => t("erlaubt","allowed"),
                _ => t("unbekannt","unknown"),
            };
            ui.colored_label(if probe::power_ok(&r.control,&r.runtime) {STATUS_GREEN} else {STATUS_YELLOW},
                format!("Autosuspend: {label} · control={} · runtime_status={} · {} ms",r.control,r.runtime,r.delay));
        }
        ui.separator();
        if self.job.is_some() {ui.spinner();ui.label(t("Warte auf Systembestätigung …", "Waiting for system authorization …"));return;}
        // Never start rpm-ostree on the render thread or once per repaint.
        let platform = installer::platform_action();
        let action = if platform == Action::Atomic && !self.ready() {
            if manual { self.deployment = None; self.confirm = None; }
            if self.checking.as_ref().is_some_and(|job| job.is_finished()) {
                self.deployment = Some(self.checking.take().unwrap().join().unwrap_or(Action::StatusUnknown));
            }
            let Some(action) = self.deployment else {
                self.checking.get_or_insert_with(|| thread::spawn(installer::action));
                ui.spinner();
                ui.label(t("Bazzite-Systemstand wird geprüft …", "Checking Bazzite deployment …"));
                ui.ctx().request_repaint_after(Duration::from_millis(150));
                return;
            };
            action
        } else { platform };
        if action == Action::RebootRequired {
            self.confirm = None;
            ui.colored_label(STATUS_YELLOW, t("Helfer bereits vorgemerkt – Computer neu starten.", "Helper already staged – restart the computer."));
            ui.label(t("Danach Einstellungen → Hardware → udev-Regel installieren. Erst nach der Polkit-Freigabe den Scanner neu anschließen.", "Then open Settings → Hardware → Install udev rule. Reconnect the scanner after Polkit approval."));
            return;
        }
        if let Some(outcome) = self.outcome {
            let message = match outcome {
                Outcome::Recheck if self.ready() => "",
                Outcome::Recheck => t("Regeln neu geladen. Scanner abziehen und wieder anschließen. Bleibt ein Fehler, Geräteknoten und Sitzungsrechte prüfen.","Rules reloaded. Unplug and reconnect the scanner. If errors persist, check device nodes and seat permissions."),
                Outcome::Cancelled => t("Abgebrochen. Keine Freigabe erteilt.","Cancelled. No authorization granted."),
                Outcome::Denied => t("Polkit verweigert oder kein grafischer Agent verfügbar.","Polkit denied or no graphical agent available."),
                Outcome::Conflict => t("Abweichende lokale Regel gefunden. Nicht überschrieben.","Conflicting local rule found. Not overwritten."),
                Outcome::ReloadFailed => t("Regel geschrieben, udev konnte nicht neu laden. Nach Neustart erneut prüfen.","Rule written but reload failed. Recheck after reboot."),
                Outcome::Failed => t("Einrichtung fehlgeschlagen. Systempaket und Berechtigungen prüfen.","Setup failed. Check the system package and permissions."),
                #[cfg(bundled_setup)]
                Outcome::PackageOpened if action==Action::Install => t("Helfer verfügbar. Jetzt Regel installieren.","Helper available. Install the rule now."),
                #[cfg(bundled_setup)]
                Outcome::PackageOpened => t("Installation im Paketmanager abschließen und erneut prüfen.","Finish installation in your package manager and recheck."),
                #[cfg(bundled_setup)]
                Outcome::Reboot => t("Helfer vorgemerkt. Rechner neu starten und Einrichtung erneut öffnen.","Helper staged. Restart the computer and reopen setup."),
            };
            if !message.is_empty() {ui.colored_label(STATUS_YELLOW,message);}
        }
        if self.ready() {self.confirm=None; ui.colored_label(STATUS_GREEN,t("Zugriff und Energieeinstellung geprüft.","Access and power policy verified."));return;}
        if !idle(snap) || self.reports.is_empty() {return;}
        ui.label(t("Nur für Raptor 2bc5:06a8: Zugriff für die aktive lokale Sitzung und Autosuspend aus. Keine globalen USB-Änderungen.","Only for Raptor 2bc5:06a8: grant access to the active local seat and disable autosuspend. No global USB changes."));
        let button = match action {
            Action::RebootRequired => return,
            Action::StatusUnknown => {ui.colored_label(STATUS_YELLOW,t("rpm-ostree-Status nicht lesbar. Bitte erneut prüfen.","Cannot read rpm-ostree status. Please check again."));return;}
            Action::Install => t("udev-Regel installieren …", "Install udev rule …"),
            Action::Atomic => t("Helfer auf Bazzite installieren …", "Install helper on Bazzite …"),
            Action::Package => t("Helferpaket öffnen …", "Open helper package …"),
            Action::Container => {ui.label(t("Open3DScan direkt auf dem Host starten, nicht im Container.","Run Open3DScan on the host, not in a container."));return;}
            Action::NoPolkit => {ui.label(t("pkexec fehlt. Polkit im Softwarezentrum installieren.","Install pkexec / Polkit in Software Center."));return;}
            Action::Missing => {ui.label(t("Systempaket open3dscan-setup fehlt. Version mit Helferpaket verwenden.","Missing open3dscan-setup. Use a release with bundled helper packages."));return;}
        };
        if self.confirm != Some(action) {
            if ui.button(button).clicked() { self.confirm=Some(action); }
            return;
        }
        ui.label(match action {
            Action::Install => t("Polkit fragt nach Freigabe für /etc/udev/rules.d/70-open3dscan-raptor.rules. Eine unveränderte alte Raptor-Regel wird ersetzt.","Polkit authorizes /etc/udev/rules.d/70-open3dscan-raptor.rules. The unmodified legacy Raptor rule will be replaced."),
            Action::Atomic => t("Das mitgelieferte Helfer-RPM per rpm-ostree installieren? Neustart erforderlich. Danach die udev-Regel freigeben.","Layer the bundled helper RPM via rpm-ostree? Reboot required. Then authorize the udev rule."),
            _ => t("Mitgeliefertes Helferpaket im System-Paketmanager öffnen? Danach die udev-Regel freigeben.","Open the bundled helper in the system package manager? Then authorize the udev rule."),
        });
        ui.horizontal_wrapped(|ui| {
            if ui.button(t("Abbrechen","Cancel")).clicked(){self.confirm=None;}
            if ui.button(t("Fortfahren","Continue")).clicked(){
                self.confirm=None;
                self.outcome=None;
                self.job=Some(thread::spawn(move || installer::run(action)));
                ui.ctx().request_repaint();
            }
        });
    }
}
