//! Non-blocking native Linux file dialog helper (`kdialog` on KDE, `zenity` fallback).

use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::mpsc::{self, Receiver};
use std::time::Duration;

use scan_api::ExportFormat;

/// Result of a completed native file dialog, carrying caller-defined context `T`.
pub struct DialogResult<T> {
    pub path: Option<PathBuf>,
    pub payload: T,
}

/// Non-blocking single-flight file dialog runner so the egui/Vulkan UI stays responsive.
pub struct AsyncFileDialog<T> {
    rx: Option<Receiver<DialogResult<T>>>,
    last_dir: PathBuf,
}

impl<T> Default for AsyncFileDialog<T> {
    fn default() -> Self {
        Self {
            rx: None,
            last_dir: default_export_dir(),
        }
    }
}

impl<T: Send + 'static> AsyncFileDialog<T> {
    #[cfg(test)]
    pub(crate) fn complete_for_test(&mut self, result: DialogResult<T>) {
        let (tx, rx) = mpsc::channel();
        tx.send(result).ok();
        self.rx = Some(rx);
    }

    pub fn is_open(&self) -> bool {
        self.rx.is_some()
    }

    pub fn last_dir(&self) -> &Path {
        &self.last_dir
    }

    /// Open a native Save File dialog on a background thread.
    pub fn pick_save(
        &mut self,
        title: impl Into<String>,
        suggested_name: &str,
        ext: &'static str,
        filter_label: &'static str,
        payload: T,
    ) {
        if self.rx.is_some() {
            return;
        }
        let start = resolve_start_path(&self.last_dir, suggested_name, ext);
        let title = title.into();
        let (tx, rx) = mpsc::channel();
        self.rx = Some(rx);
        std::thread::spawn(move || {
            let chosen = run_save_dialog(&title, &start, ext, filter_label)
                .map(|p| ensure_extension(p, ext));
            let _ = tx.send(DialogResult {
                path: chosen,
                payload,
            });
        });
    }

    /// Open a native Open File dialog on a background thread.
    pub fn pick_open(
        &mut self,
        title: impl Into<String>,
        suggested_name: &str,
        ext: &'static str,
        filter_label: &'static str,
        payload: T,
    ) {
        if self.rx.is_some() {
            return;
        }
        let start = resolve_start_path(&self.last_dir, suggested_name, ext);
        let title = title.into();
        let (tx, rx) = mpsc::channel();
        self.rx = Some(rx);
        std::thread::spawn(move || {
            let chosen = run_open_dialog(&title, &start, ext, filter_label);
            let _ = tx.send(DialogResult {
                path: chosen,
                payload,
            });
        });
    }

    /// Poll for dialog completion. Requests periodic repaints while a dialog is open.
    pub fn poll(&mut self, ctx: &egui::Context) -> Option<DialogResult<T>> {
        let rx = self.rx.as_ref()?;
        match rx.try_recv() {
            Ok(res) => {
                self.rx = None;
                if let Some(ref p) = res.path
                    && let Some(parent) = p.parent()
                    && !parent.as_os_str().is_empty()
                {
                    self.last_dir = parent.to_path_buf();
                }
                Some(res)
            }
            Err(mpsc::TryRecvError::Empty) => {
                ctx.request_repaint_after(Duration::from_millis(100));
                None
            }
            Err(mpsc::TryRecvError::Disconnected) => {
                self.rx = None;
                None
            }
        }
    }
}

pub fn format_meta(format: ExportFormat) -> (&'static str, &'static str) {
    match format {
        ExportFormat::Ply => ("ply", "PLY Point Cloud / Mesh"),
        ExportFormat::Stl => ("stl", "STL Mesh"),
        ExportFormat::StepSolid => ("step", "STEP Solid (planar B-rep)"),
        ExportFormat::Obj => ("obj", "Wavefront OBJ Mesh"),
        ExportFormat::ThreeMf => ("3mf", "3MF Mesh"),
        ExportFormat::Glb => ("glb", "glTF Binary Mesh"),
        ExportFormat::E57 => ("e57", "E57 Point Cloud"),
        ExportFormat::DxfCrossSection => ("dxf", "DXF 2D Cross-Section"),
    }
}

pub fn sanitize_filename(name: &str) -> String {
    let cleaned: String = name
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '.') {
                c
            } else {
                '_'
            }
        })
        .collect();
    let trimmed = cleaned.trim_matches(|c| c == '_' || c == '.');
    if trimmed.is_empty() {
        "raptor_export".into()
    } else {
        trimmed.to_string()
    }
}

fn default_export_dir() -> PathBuf {
    if let Ok(home) = std::env::var("HOME") {
        let home_p = PathBuf::from(&home);
        for candidate in ["Dokumente", "Documents"] {
            let p = home_p.join(candidate);
            if p.is_dir() {
                return p;
            }
        }
        return home_p;
    }
    std::env::current_dir().unwrap_or_else(|_| PathBuf::from("."))
}

fn resolve_start_path(last_dir: &Path, suggested: &str, ext: &str) -> PathBuf {
    let p = PathBuf::from(suggested);
    let base = if p.is_absolute() { p } else { last_dir.join(p) };
    ensure_extension(base, ext)
}

fn ensure_extension(mut path: PathBuf, ext: &str) -> PathBuf {
    let has_ext = path
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case(ext));
    if !has_ext {
        path.set_extension(ext);
    }
    path
}

fn run_save_dialog(title: &str, start: &Path, ext: &str, filter_label: &str) -> Option<PathBuf> {
    let kdialog_filter = format!("{filter_label} (*.{ext})");
    if let Ok(out) = Command::new("kdialog")
        .arg("--title")
        .arg(title)
        .arg("--getsavefilename")
        .arg(start)
        .arg(&kdialog_filter)
        .output()
    {
        if out.status.success() {
            let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
            if !s.is_empty() {
                return Some(PathBuf::from(s));
            }
        }
        return None;
    }

    let zenity_filter = format!("{filter_label} | *.{ext}");
    if let Ok(out) = Command::new("zenity")
        .arg("--file-selection")
        .arg("--save")
        .arg("--confirm-overwrite")
        .arg("--title")
        .arg(title)
        .arg(format!("--filename={}", start.display()))
        .arg("--file-filter")
        .arg(&zenity_filter)
        .output()
        && out.status.success()
    {
        let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
        if !s.is_empty() {
            return Some(PathBuf::from(s));
        }
    }
    None
}

fn run_open_dialog(title: &str, start: &Path, ext: &str, filter_label: &str) -> Option<PathBuf> {
    let kdialog_filter = format!("{filter_label} (*.{ext})");
    if let Ok(out) = Command::new("kdialog")
        .arg("--title")
        .arg(title)
        .arg("--getopenfilename")
        .arg(start)
        .arg(&kdialog_filter)
        .output()
    {
        if out.status.success() {
            let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
            if !s.is_empty() {
                return Some(PathBuf::from(s));
            }
        }
        return None;
    }

    let zenity_filter = format!("{filter_label} | *.{ext}");
    if let Ok(out) = Command::new("zenity")
        .arg("--file-selection")
        .arg("--title")
        .arg(title)
        .arg(format!("--filename={}", start.display()))
        .arg("--file-filter")
        .arg(&zenity_filter)
        .output()
        && out.status.success()
    {
        let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
        if !s.is_empty() {
            return Some(PathBuf::from(s));
        }
    }
    None
}
