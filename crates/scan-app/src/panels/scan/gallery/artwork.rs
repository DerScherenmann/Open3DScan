use super::*;
use std::{path::Path, process::Command};

fn thumbnail(path: &Path) -> Result<Vec<u8>, ()> {
    let info = path.metadata().map_err(|_| ())?;
    if !info.is_file() || info.len() > 32 * 1024 * 1024 {
        return Err(());
    }
    let mut reader = image::ImageReader::open(path)
        .map_err(|_| ())?
        .with_guessed_format()
        .map_err(|_| ())?;
    if !matches!(
        reader.format(),
        Some(image::ImageFormat::Png | image::ImageFormat::Jpeg)
    ) {
        return Err(());
    }
    let mut limits = image::Limits::default();
    limits.max_image_width = Some(8192);
    limits.max_image_height = Some(8192);
    limits.max_alloc = Some(192 * 1024 * 1024);
    reader.limits(limits);
    let im = reader.decode().map_err(|_| ())?;
    Ok(im
        .resize_to_fill(
            SIZE[0] as u32,
            SIZE[1] as u32,
            image::imageops::FilterType::Triangle,
        )
        .into_rgb8()
        .into_raw())
}
#[cfg(test)]
#[test]
fn scan_gallery_thumbnail_and_expert_fields_survive_restart() {
    let folder = std::env::temp_dir().join(format!("gallery-image-{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    let file = folder.join("preset.ini");
    let mut store = PresetStore::load(file.clone());
    let mut p = store.presets[5].clone();
    p.builtin = false;
    p.name = "Rascal".into();
    p.recording = Some(scan_api::RecordingSettings {
        mode: scan_api::RecordingMode::Diagnostics,
        buffer_mib: 4096,
    });
    p.tuning.live_voxel_mm = 0.125;
    p.finish.mode = FinishMode::Manual;
    p.finish.voxel = 0.08;
    p.finish.supported = false;
    p.mesh_resolution = ResolutionMode::Fixed { voxel_mm: 0.1234 };
    let r = p.recipe.as_mut().unwrap();
    r.adaptive = Some((0.05, 0.2, false));
    r.markers = MarkerMode::Hybrid;
    r.mask = 12;
    r.profile = CaptureProfile::RawArchive;
    for suffix in ["png", "jpg"] {
        let source = folder.join(format!("preview.{suffix}"));
        image::RgbImage::from_pixel(100, 50, image::Rgb([14, 66, 201]))
            .save(&source)
            .unwrap();
        p.preview = thumbnail(&source).unwrap();
        assert_eq!(p.preview.len(), SIZE[0] * SIZE[1] * 3);
        std::fs::remove_file(source).unwrap();
    }
    let idx = store.save_custom(p.clone()).unwrap();
    let restored = PresetStore::load(file).presets.remove(idx);
    std::fs::remove_dir_all(folder).unwrap();
    assert_eq!(p.preview, restored.preview);
    assert_eq!(p.recipe, restored.recipe);
    assert_eq!(p.finish, restored.finish);
    assert_eq!(p.recording, restored.recording);
    assert_eq!(p.mesh_resolution, restored.mesh_resolution);
    assert_eq!(p.tuning, restored.tuning);
}

fn pick() -> Result<Option<Vec<u8>>, ()> {
    for (app, args) in [
        (
            "zenity",
            vec![
                "--file-selection",
                "--file-filter=PNG / JPEG | *.png *.jpg *.jpeg *.PNG *.JPG *.JPEG",
            ],
        ),
        (
            "kdialog",
            vec![
                "--getopenfilename",
                ".",
                "*.png *.jpg *.jpeg *.PNG *.JPG *.JPEG",
            ],
        ),
    ] {
        let output = Command::new(app).args(&args).output().or_else(|e| {
            if e.kind() != std::io::ErrorKind::NotFound {
                return Err(e);
            }
            // Distrobox may have only the host's desktop picker installed.
            Command::new("distrobox-host-exec")
                .arg(app)
                .args(&args)
                .output()
        });
        let Ok(out) = output else {
            continue;
        };
        if !out.status.success() {
            if out.status.code() == Some(1) {
                return Ok(None);
            }
            continue;
        }
        let s = String::from_utf8(out.stdout).map_err(|_| ())?;
        return thumbnail(Path::new(s.trim_end_matches(['\r', '\n']))).map(Some);
    }
    Err(())
}
impl Gallery {
    pub(super) fn poll(&mut self, eg: &egui::Context, de: bool) {
        if self.picker.as_ref().is_some_and(|p| p.is_finished()) {
            match self.picker.take().unwrap().join().unwrap_or(Err(())) {
                Ok(Some(data)) => {
                    self.draft.preview = data;
                    self.message = None;
                }
                Ok(None) => (),
                Err(()) => {
                    self.message = Some((
                        STATUS_RED,
                        tr(
                            de,
                            "Bild nicht geladen. PNG/JPEG bis 32 MiB ins Fenster ziehen.",
                            "Image not loaded. Drop a PNG/JPEG up to 32 MiB here.",
                        )
                        .into(),
                    ))
                }
            }
        }
        if self.picker.is_some() {
            eg.request_repaint_after(std::time::Duration::from_millis(100));
        } else if let Some(path) =
            eg.input(|i| i.raw.dropped_files.first().map(|f| f.path().to_owned()))
        {
            self.picker = Some(std::thread::spawn(move || thumbnail(&path).map(Some)));
        }
    }
    pub(super) fn picture_controls(&mut self, ui: &mut Ui, de: bool) {
        let (rect, _) =
            ui.allocate_exact_size(vec2(ui.available_width(), 86.), egui::Sense::hover());
        ui.painter().rect_filled(rect, 7, CARD_BG);
        let p = self.draft.clone();
        self.art(
            ui,
            &p,
            Rect::from_center_size(rect.center(), vec2(164., 82.)),
        );
        ui.horizontal_wrapped(|ui| {
            let button = egui::Button::new(tr(de, "Bild wählen …", "Choose image …"));
            let hint = tr(
                de,
                "PNG oder JPEG wählen oder ins Fenster ziehen. Nur die Miniatur wird gespeichert.",
                "Select or drop a PNG or JPEG. Only the thumbnail is saved.",
            );
            if ui
                .add_enabled(self.picker.is_none(), button)
                .on_hover_text(hint)
                .clicked()
            {
                self.picker = Some(std::thread::spawn(pick));
            }
            if !self.draft.preview.is_empty() && ui.button(tr(de, "Entfernen", "Remove")).clicked()
            {
                self.draft.preview.clear();
            }
            if self.picker.is_some() {
                ui.spinner();
            }
        });
    }
    pub(super) fn art(&mut self, ui: &Ui, p: &ScanPreset, rect: Rect) {
        let painter = ui.painter();
        if !p.preview.is_empty() {
            use std::hash::{Hash, Hasher};
            let mut h = std::collections::hash_map::DefaultHasher::new();
            p.preview.hash(&mut h);
            let tex = self
                .textures
                .entry(h.finish().to_string())
                .or_insert_with(|| {
                    ui.ctx().load_texture(
                        "scan-thumbnail",
                        egui::ColorImage::from_rgb(SIZE, &p.preview),
                        egui::TextureOptions::LINEAR,
                    )
                });
            painter.image(
                tex.id(),
                rect,
                Rect::from_min_max(egui::Pos2::ZERO, egui::pos2(1., 1.)),
                Color32::WHITE,
            );
            return;
        }
        let scale = rect.width() / 116.;
        let pos = |x, y| rect.center() + vec2(x, y) * scale;
        let color = match p.name.as_str() {
            "Präzisionsteil · Drehteller" => Color32::from_rgb(77, 222, 184),
            "Glänzend / Metallisch" => Color32::from_rgb(255, 195, 104),
            "Dunkles / Schwarzes Bauteil" => Color32::from_rgb(181, 153, 252),
            "3D-Scanspray (Matt / Weiß)" => TEXT_PRIMARY,
            _ => ACCENT_CYAN,
        };
        let line = Stroke::new(1.6 * scale, color);
        let path = |pts: &[(f32, f32)]| {
            painter.add(egui::Shape::line(
                pts.iter().map(|&(x, y)| pos(x, y)).collect(),
                line,
            ))
        };
        let ring = |x, y, r| painter.circle_stroke(pos(x, y), r * scale, line);
        match p.name.as_str() {
            "Großes Autoteil" => {
                path(&[
                    (-48., 10.),
                    (-46., -4.),
                    (-28., -8.),
                    (-15., -20.),
                    (13., -20.),
                    (29., -7.),
                    (47., -2.),
                    (50., 10.),
                    (39., 10.),
                ]);
                path(&[(-48., 10.), (-38., 10.)]);
                path(&[(-20., 10.), (21., 10.)]);
                path(&[(-25., -6.), (24., -6.)]);
                path(&[(-3., -19.), (-3., 7.)]);
                for x in [-29., 30.] {
                    ring(x, 10., 9.);
                    ring(x, 10., 3.);
                }
            }
            "Präzisionsteil · Drehteller" => {
                for y in [12., 17.] {
                    painter.add(egui::Shape::ellipse_stroke(
                        pos(0., y),
                        vec2(41., 8.) * scale,
                        line,
                    ));
                }
                painter.circle_filled(pos(0., -5.), 16. * scale, CARD_BG);
                ring(0., -5., 15.);
                ring(0., -5., 6.);
                for i in 0..12 {
                    let a = i as f32 * std::f32::consts::TAU / 12.;
                    let (x, y) = a.sin_cos();
                    path(&[(15. * x, -5. + 15. * y), (19. * x, -5. + 19. * y)]);
                }
            }
            "3D-Scanspray (Matt / Weiß)" => {
                path(&[
                    (-21., 21.),
                    (-21., -12.),
                    (-16., -16.),
                    (-5., -16.),
                    (0., -12.),
                    (0., 21.),
                    (-21., 21.),
                ]);
                path(&[(-14., -16.), (-14., -22.), (-6., -22.), (-6., -16.)]);
                for x in 1..6 {
                    for y in -1..=1 {
                        painter.circle_filled(
                            pos(x as f32 * 6., -16. + (x * y) as f32 * 2.),
                            1.4 * scale,
                            color,
                        );
                    }
                }
            }
            "Glänzend / Metallisch" => {
                ring(-8., 1., 21.);
                ring(-8., 1., 12.);
                for (x, y) in [(19., -13.), (31., 6.)] {
                    path(&[(x - 7., y), (x + 7., y)]);
                    path(&[(x, y - 7.), (x, y + 7.)]);
                }
            }
            _ => {
                path(&[
                    (-25., -11.),
                    (0., -23.),
                    (25., -11.),
                    (25., 12.),
                    (0., 24.),
                    (-25., 12.),
                    (-25., -11.),
                    (0., 1.),
                    (25., -11.),
                ]);
                path(&[(0., 1.), (0., 24.)]);
                if p.name.starts_with("Dunkles") {
                    for i in 0..5 {
                        let y = i as f32 * 4.;
                        path(&[(-22., y - 7.), (-3., y + 2.)]);
                    }
                }
            }
        }
    }
}
