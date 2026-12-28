use super::*;
use scan_api::AppStateSnapshot;
use scan_slam::ssd::Usage;
use std::thread::JoinHandle;

type Outcome = Result<u64, String>;

#[derive(Default)]
pub(super) struct Cleanup {
    worker: Option<JoinHandle<Outcome>>,
    result: Option<Outcome>,
}

fn size(bytes: u64) -> String {
    for (unit, divisor) in [
        ("TiB", 1u64 << 40),
        ("GiB", 1 << 30),
        ("MiB", 1 << 20),
        ("KiB", 1024),
    ] {
        if bytes >= divisor {
            return format!("{:.2} {unit}", bytes as f64 / divisor as f64);
        }
    }
    format!("{bytes} B")
}

impl Cleanup {
    pub(super) fn running(&self) -> bool {
        self.worker.is_some()
    }

    fn allowed(&self, snap: &AppStateSnapshot, usage: Option<Usage>) -> bool {
        !self.running()
            && usage.is_some_and(|u| u.writable)
            && snap.active_job.is_none()
            && !crate::app::capture_active(snap)
    }

    fn start(
        &mut self,
        snap: &AppStateSnapshot,
        usage: Option<Usage>,
        clean: impl FnOnce() -> Outcome + Send + 'static,
    ) {
        if !self.allowed(snap, usage) {
            return;
        }
        self.result = None;
        match std::thread::Builder::new()
            .name("ssd-cleanup".into())
            .spawn(clean)
        {
            Ok(worker) => self.worker = Some(worker),
            Err(err) => self.result = Some(Err(err.to_string())),
        }
    }

    pub(super) fn poll(&mut self) {
        if self.worker.as_ref().is_some_and(JoinHandle::is_finished) {
            self.result = Some(
                self.worker
                    .take()
                    .unwrap()
                    .join()
                    .unwrap_or_else(|_| Err("SSD worker panic".into())),
            );
        }
    }

    pub(super) fn show(
        &mut self,
        ui: &mut Ui,
        snap: &AppStateSnapshot,
        de: bool,
        usage: Option<Usage>,
    ) {
        let t = |a: &'static str, b: &'static str| if de { a } else { b };
        if let Some(u) = usage {
            for (label, bytes) in [
                (t("Aktuell belegt", "Currently used"), u.used),
                (t("Verfügbares Budget", "Available budget"), u.available),
                (t("Temporär", "Temporary"), u.temporary),
                (t("Wiederherstellung", "Recovery"), u.recovery),
            ] {
                ui.label(format!("{label}: {}", size(bytes)));
            }
        }
        ui.add_space(5.);
        if ui
            .add_enabled(
                self.allowed(snap, usage),
                egui::Button::new(t(
                    "Nicht mehr benötigte Daten bereinigen",
                    "Clean up unused data",
                ))
                .wrap(),
            )
            .clicked()
        {
            self.start(snap, usage, scan_backend::clean_unused_recovery);
        }
        ui.small(t(
            "Entfernt nur ersetzte Datenblöcke, niemals wiederherstellbare Sicherungen.",
            "Removes only superseded data blocks, never recoverable backups.",
        ));
        if self.running() {
            ui.label(t("Bereinigung läuft …", "Cleaning up…"));
        } else if usage.is_none() {
            ui.weak(t(
                "SSD-Speicher nicht verfügbar.",
                "SSD storage unavailable.",
            ));
        } else if usage.is_some_and(|u| !u.writable) {
            ui.weak(t(
                "SSD-Speicher ist schreibgeschützt.",
                "SSD storage is read-only.",
            ));
        } else if !self.allowed(snap, usage) {
            ui.weak(t(
                "Aufnahme oder Auftrag zuerst beenden.",
                "Finish capture or the current job first.",
            ));
        }
        match &self.result {
            Some(Ok(bytes)) => {
                ui.label(format!("{}: {}", t("Freigegeben", "Freed"), size(*bytes)));
            }
            Some(Err(err)) => {
                ui.colored_label(
                    STATUS_RED,
                    format!(
                        "{}: {err}",
                        t("Bereinigung fehlgeschlagen", "Cleanup failed")
                    ),
                );
            }
            None => {}
        }
        ui.separator();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn current_storage_and_outcome_fit_in_a_narrow_column() {
        let usage = Usage {
            used: 3 << 30,
            available: 4 << 30,
            temporary: 1 << 30,
            recovery: 2 << 30,
            writable: true,
        };
        for (de, values, outcome) in [
            (
                true,
                [
                    "Aktuell belegt: 3.00 GiB",
                    "Verfügbares Budget: 4.00 GiB",
                    "Temporär: 1.00 GiB",
                    "Wiederherstellung: 2.00 GiB",
                    "Freigegeben: 42 B",
                ],
                Ok(42),
            ),
            (
                false,
                [
                    "Currently used: 3.00 GiB",
                    "Available budget: 4.00 GiB",
                    "Temporary: 1.00 GiB",
                    "Recovery: 2.00 GiB",
                    "Cleanup failed: IO",
                ],
                Err("IO".to_owned()),
            ),
        ] {
            let mut job = Cleanup {
                result: Some(outcome),
                ..Default::default()
            };
            let mut out = egui::Context::default().run_ui(Default::default(), |ui| {
                ui.set_width(240.);
                job.show(ui, &Default::default(), de, Some(usage));
                assert!(ui.min_rect().width() <= 241.);
            });
            out.textures_delta.clear();
            for label in values {
                assert!(
                    out.shapes.iter().any(|s| matches!(&s.shape,
                    egui::epaint::Shape::Text(t) if t.galley.text() == label)),
                    "{label}"
                );
            }
        }
    }

    #[test]
    fn cleanup_requires_idle_writable_storage_and_runs_once_off_thread() {
        let mut job = Cleanup::default();
        let mut snap = AppStateSnapshot::default();
        let mut usage = Usage {
            used: 33,
            temporary: 1,
            recovery: 32,
            available: 0,
            writable: true,
        };
        assert!(!job.allowed(&snap, None));
        usage.writable = false;
        assert!(!job.allowed(&snap, Some(usage)));
        usage.writable = true;
        snap.recording_raw = true;
        assert!(!job.allowed(&snap, Some(usage)));
        snap.recording_raw = false;
        for state in [
            scan_api::ScanSessionState::Scanning,
            scan_api::ScanSessionState::Paused,
        ] {
            snap.device.session_state = state;
            assert!(!job.allowed(&snap, Some(usage)));
        }
        snap = Default::default();
        snap.active_job = Some(scan_api::JobProgress {
            label: "Saving".into(),
            fraction: None,
        });
        assert!(!job.allowed(&snap, Some(usage)));
        snap.active_job = None;
        let caller = std::thread::current().id();
        job.start(&snap, Some(usage), move || {
            assert_ne!(std::thread::current().id(), caller);
            Ok(32)
        });
        assert!(!job.allowed(&snap, Some(usage)));
        job.start(&snap, Some(usage), || panic!("overlapping cleanup"));
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        for result in [Ok(32), Err("read error".into())] {
            while job.running() {
                assert!(std::time::Instant::now() < deadline);
                std::thread::yield_now();
                job.poll();
            }
            assert_eq!(job.result, Some(result.clone()));
            if result.is_ok() {
                job.start(&snap, Some(usage), || Err("read error".into()));
            }
        }
    }
}
