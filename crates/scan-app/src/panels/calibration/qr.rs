//! Local QR preview only. The wizard owns persistence and board changes.
use crate::panels::file_dialog::AsyncFileDialog;
use scan_api::ScannerId;
use scan_backend::board_qr::{self, Webcam};
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    time::{Duration, Instant},
};

enum ResultView {
    Cameras(Vec<Webcam>),
    Code(String),
    NoCode,
    Unavailable,
    Timeout,
}
struct Job {
    stop: Arc<AtomicBool>,
    rx: mpsc::Receiver<ResultView>,
    deadline: Instant,
}
impl Drop for Job {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

#[derive(Default)]
pub(super) struct QrReader {
    owner: Option<ScannerId>,
    dialog: AsyncFileDialog<()>,
    job: Option<Job>,
    pending: Option<String>,
    photo_path: Option<String>,
    cameras: Vec<Webcam>,
    error: Option<ResultView>,
}
impl QrReader {
    pub(super) fn awaiting_decision(&self) -> bool {
        self.pending.is_some()
    }

    pub(super) fn busy(&self) -> bool {
        self.job.is_some() || self.dialog.is_open()
    }
    fn guard(&mut self, idle: bool, id: &ScannerId) {
        let owner = idle.then_some(id);
        if self.owner.as_ref() != owner {
            *self = Self {
                owner: owner.cloned(),
                ..Default::default()
            };
        }
    }
    fn launch(&mut self, f: impl FnOnce(&AtomicBool, Instant) -> ResultView + Send + 'static) {
        let (tx, rx) = mpsc::channel();
        let stop = Arc::new(AtomicBool::new(false));
        let cancel = stop.clone();
        let deadline = Instant::now() + Duration::from_secs(15);
        self.error = None;
        self.cameras.clear();
        if std::thread::Builder::new()
            .name("board-qr".into())
            .spawn(move || {
                let result = f(&cancel, deadline);
                let _ = tx.send(if Instant::now() >= deadline {
                    ResultView::Timeout
                } else {
                    result
                });
            })
            .is_ok()
        {
            self.job = Some(Job { stop, rx, deadline });
        } else {
            self.error = Some(ResultView::Unavailable);
        }
    }
    fn open_photo(&mut self, path: std::path::PathBuf) {
        self.launch(move |_, _| {
            board_qr::photo(&path).map_or(ResultView::NoCode, ResultView::Code)
        });
    }
    fn poll(&mut self, ctx: &egui::Context) {
        if let Some(chosen) = self.dialog.poll(ctx) {
            if let Some(path) = chosen.path {
                self.open_photo(path);
            } else {
                self.photo_path = Some(String::new());
            }
        }
        let Some(job) = &self.job else {
            return;
        };
        let result = match job.rx.try_recv() {
            Ok(value) => value,
            Err(mpsc::TryRecvError::Disconnected) => ResultView::Unavailable,
            Err(mpsc::TryRecvError::Empty) if Instant::now() >= job.deadline => ResultView::Timeout,
            Err(_) => {
                ctx.request_repaint_after(Duration::from_millis(80));
                return;
            }
        };
        self.job = None;
        match result {
            ResultView::Code(text) => self.pending = Some(text),
            ResultView::Cameras(list) if !list.is_empty() => self.cameras = list,
            other => self.error = Some(other),
        }
    }
    pub(super) fn show(
        &mut self,
        ui: &mut egui::Ui,
        de: bool,
        idle: bool,
        id: &ScannerId,
    ) -> Option<String> {
        let tr = |a, b| if de { a } else { b };
        self.guard(idle, id);
        if !idle {
            ui.label(tr(
                "QR-Lesen nur im Leerlauf",
                "QR reading requires an idle scanner",
            ));
            return None;
        }
        self.poll(ui.ctx());
        if self.busy() {
            ui.horizontal_wrapped(|ui| {
                ui.spinner();
                ui.label(tr("CBR1-QR lesen …", "Reading CBR1 QR …"));
                if self.job.is_some() && ui.button(tr("Abbrechen", "Cancel")).clicked() {
                    self.job = None;
                }
            });
        } else if let Some(text) = &self.pending {
            let board = scan_cal::CalibrationBoard::from_qr_payload(text).ok()?;
            ui.label(format!("CBR1 · {} {}", tr("Platte", "Board"), board.serial));
            return ui
                .horizontal_wrapped(|ui| {
                    if ui.button(tr("QR übernehmen", "Accept QR")).clicked() {
                        return self.pending.take();
                    }
                    if ui.button(tr("Verwerfen", "Discard")).clicked() {
                        self.pending = None;
                    }
                    None
                })
                .inner;
        } else {
            ui.horizontal_wrapped(|ui| {
                if ui.button(tr("Webcam suchen", "Find webcam")).clicked() {
                    self.launch(|_, _| {
                        board_qr::webcams().map_or(ResultView::Unavailable, ResultView::Cameras)
                    });
                }
                if ui
                    .button(tr("QR-Foto öffnen …", "Open QR photo …"))
                    .clicked()
                {
                    self.error = None;
                    self.cameras.clear();
                    self.dialog.pick_open(
                        tr("CBR1-Foto wählen", "Select CBR1 photo"),
                        "CBR1",
                        "jpg *.jpeg *.png *.JPG *.JPEG *.PNG",
                        tr("Foto", "Photo"),
                        (),
                    );
                }
            });
            if let Some(path) = &mut self.photo_path {
                ui.add(
                    egui::TextEdit::singleline(path)
                        .hint_text(tr("Pfad zum QR-Foto", "QR photo path")),
                );
                if ui
                    .add_enabled(
                        !path.trim().is_empty(),
                        egui::Button::new(tr("Foto lesen", "Read photo")),
                    )
                    .clicked()
                {
                    let file = path.trim().into();
                    self.open_photo(file);
                }
            }
            if !self.cameras.is_empty() {
                ui.label(tr(
                    "QR mittig zeigen. Webcam für bis zu 15 s öffnen:",
                    "Center the QR. Open webcam for up to 15 s:",
                ));
                if let Some(camera) = self
                    .cameras
                    .iter()
                    .find(|cam| ui.button(cam.label()).clicked())
                    .cloned()
                {
                    self.launch(move |stop, deadline| {
                        match board_qr::camera(&camera, stop, deadline) {
                            Ok(Some(text)) => ResultView::Code(text),
                            Ok(None) => ResultView::Timeout,
                            Err(_) => ResultView::Unavailable,
                        }
                    });
                }
            }
            if let Some(error) = &self.error {
                ui.label(match error {
                    ResultView::Timeout => tr(
                        "Zeit abgelaufen. QR näher zeigen oder Foto wählen.",
                        "Timed out. Move QR closer or select a photo.",
                    ),
                    ResultView::NoCode => tr(
                        "Kein lesbarer CBR1-QR. JPG oder PNG wählen.",
                        "No readable CBR1 QR. Select a JPG or PNG.",
                    ),
                    _ => tr(
                        "Keine kompatible Webcam verfügbar. QR-Foto verwenden.",
                        "No compatible webcam available. Use a QR photo.",
                    ),
                });
            }
        }
        if self.busy() {
            ui.ctx().request_repaint_after(Duration::from_millis(80));
        }
        None
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn explicit_acceptance_only() {
        let ctx = egui::Context::default();
        let id = ScannerId("test".into());
        let mut reader = QrReader::default();
        let payload = format!("{}TEST", "0 ".repeat(80));
        let frame = |reader: &mut QrReader, events| {
            let mut result = None;
            let mut out = ctx.run_ui(
                egui::RawInput {
                    events,
                    ..Default::default()
                },
                |ui| {
                    result = reader.show(ui, false, true, &id);
                },
            );
            out.textures_delta.clear();
            let target = out.shapes.iter().find_map(|s| match &s.shape {
                egui::Shape::Text(t) if t.galley.text() == "Accept QR" => {
                    Some(t.pos + t.galley.size() * 0.5)
                }
                _ => None,
            });
            (result, target)
        };
        assert!(frame(&mut reader, vec![]).0.is_none());
        assert!(!reader.busy());
        reader.pending = Some(payload.clone());
        let (result, target) = frame(&mut reader, vec![]);
        assert!(result.is_none());
        let pos = target.unwrap();
        for pressed in [true, false] {
            let events = vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: Default::default(),
                },
            ];
            let value = frame(&mut reader, events).0;
            if pressed {
                assert!(value.is_none())
            } else {
                assert_eq!(value.as_ref(), Some(&payload));
            }
        }
        assert!(reader.pending.is_none());
    }
    #[test]
    fn no_picker_offers_path_without_automatic_read() {
        let mut reader = QrReader::default();
        reader
            .dialog
            .complete_for_test(crate::panels::file_dialog::DialogResult {
                path: None,
                payload: (),
            });
        reader.poll(&egui::Context::default());
        assert!(reader.photo_path.is_some());
        assert!(!reader.busy());
    }
    #[test]
    fn expired_job_is_cancelled() {
        let mut reader = QrReader::default();
        let (_tx, rx) = mpsc::channel();
        let stop = Arc::new(AtomicBool::new(false));
        reader.job = Some(Job {
            stop: stop.clone(),
            rx,
            deadline: Instant::now(),
        });
        reader.poll(&egui::Context::default());
        assert!(stop.load(Ordering::Relaxed));
        assert!(!reader.busy());
        assert!(matches!(reader.error, Some(ResultView::Timeout)));
    }
    #[test]
    fn pending_code_is_bound_to_idle_scanner() {
        let a = ScannerId("a".into());
        let b = ScannerId("b".into());
        for (idle, id) in [(true, &b), (false, &a)] {
            let mut reader = QrReader {
                owner: Some(a.clone()),
                pending: Some("candidate".into()),
                ..Default::default()
            };
            reader.guard(true, &a);
            assert!(reader.pending.is_some());
            reader.guard(idle, id);
            assert!(reader.pending.is_none());
        }
    }
}
