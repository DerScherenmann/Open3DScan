//! Right Camera HUD Panel:
//! - Live Camera Preview (IR1 / IR2 / RGB) with distance-colored marker overlays
//! - CrealityScan-compatible Working Distance Gauge (Red <150 mm, Green 150–400 mm, Blue >400 mm)
//! - Always-visible Live Capture Telemetry (FPS, Points, Markers, IMU Temp)

use egui::{
    Color32, ColorImage, CornerRadius, Frame, Pos2, Rect, RichText, Stroke, StrokeKind,
    TextureHandle, TextureOptions, Vec2,
};
use scan_api::{DetectedMarker, DeviceStatus, PreviewCamera, ScannerBackend, TrackingHealth};

use crate::icons::Icon;
use crate::theme::{
    ACCENT_CYAN, BORDER_CRISP, BORDER_SUBTLE, STATUS_BLUE, STATUS_GREEN, STATUS_RED, STATUS_YELLOW,
    TEXT_MUTED, WELL_BG, distance_color,
};
use crate::ui_kit::{
    card, format_count, metric_tile, metric_tile_colored, section_title_with_icon, segmented_pills,
    status_pill,
};

pub struct CameraPipPanel {
    active_cam: PreviewCamera,
    texture: Option<TextureHandle>,
    last_ts: i64,
    last_cam: PreviewCamera,
    last_transform: (u8, bool, bool),
    rot_quarters: u8,
    flip_h: bool,
    flip_v: bool,
    show_marker_overlay: bool,
}

impl Default for CameraPipPanel {
    fn default() -> Self {
        Self {
            active_cam: PreviewCamera::Ir1,
            texture: None,
            last_ts: i64::MIN,
            last_cam: PreviewCamera::Ir1,
            last_transform: (0, false, false),
            rot_quarters: 0,
            flip_h: false,
            flip_v: false,
            show_marker_overlay: true,
        }
    }
}

impl CameraPipPanel {
    pub fn ui(
        &mut self,
        ui: &mut egui::Ui,
        backend: &dyn ScannerBackend,
        dev: &DeviceStatus,
        markers: &[DetectedMarker],
    ) {
        // Card 1: Live Camera Preview
        card(ui, |ui| {
            ui.horizontal(|ui| {
                section_title_with_icon(ui, Icon::Camera, "Live Camera");
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let cams = [
                        (PreviewCamera::Ir1, "IR1"),
                        (PreviewCamera::Ir2, "IR2"),
                        (PreviewCamera::Rgb, "RGB"),
                    ];
                    if let Some(c) = segmented_pills(ui, self.active_cam, &cams) {
                        self.active_cam = c;
                    }
                });
            });
            backend.set_preview_camera(self.active_cam);

            if let Some(frame) = backend.camera_preview(self.active_cam) {
                let xform = (self.rot_quarters, self.flip_h, self.flip_v);
                let needs_upload = self.texture.is_none()
                    || self.last_ts != frame.timestamp_us
                    || self.last_cam != self.active_cam
                    || self.last_transform != xform;
                if needs_upload
                    && frame.width > 0
                    && frame.height > 0
                    && frame.rgba8.len() == (frame.width * frame.height * 4) as usize
                {
                    let base_img = rotated_preview_image(frame, self.active_cam);
                    let img = apply_preview_transform(base_img, self.rot_quarters, self.flip_h, self.flip_v);
                    match &mut self.texture {
                        Some(tex) => tex.set(img, TextureOptions::LINEAR),
                        None => {
                            self.texture = Some(ui.ctx().load_texture(
                                "camera_pip_tex",
                                img,
                                TextureOptions::LINEAR,
                            ));
                        }
                    }
                    self.last_ts = frame.timestamp_us;
                    self.last_cam = self.active_cam;
                    self.last_transform = xform;
                }
            }

            ui.add_space(4.0);
            let avail_w = ui.available_width().max(140.0);
            let box_w = avail_w - 2.0;
            let box_h = (avail_w * 0.95).clamp(160.0, 280.0);

            let img_rect = Frame::new()
                .fill(WELL_BG)
                .stroke(Stroke::new(1.0, BORDER_CRISP))
                .corner_radius(CornerRadius::same(5))
                .show(ui, |ui| {
                    let (box_rect, _) =
                        ui.allocate_exact_size(Vec2::new(box_w, box_h), egui::Sense::hover());
                    if let Some(tex) = &self.texture
                        && backend.camera_preview(self.active_cam).is_some()
                    {
                        let tex_size = tex.resolution_vec2();
                        let scale = (box_w / tex_size.x.max(1.0)).min(box_h / tex_size.y.max(1.0));
                        let draw_size = tex_size * scale;
                        let draw_rect = Rect::from_center_size(box_rect.center(), draw_size);
                        ui.painter().image(
                            tex.id(),
                            draw_rect,
                            Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)),
                            Color32::WHITE,
                        );
                        draw_rect
                    } else {
                        let msg = if self.active_cam == PreviewCamera::Rgb
                            && !dev.color_mapping
                            && dev.tracking_mode != scan_api::TrackingMode::Texture
                        {
                            "Enable Color Mapping for RGB stream"
                        } else {
                            "No camera stream"
                        };
                        ui.painter().text(
                            box_rect.center(),
                            egui::Align2::CENTER_CENTER,
                            msg,
                            egui::FontId::proportional(11.5),
                            TEXT_MUTED,
                        );
                        box_rect
                    }
                })
                .inner;

            // Distance-colored marker overlays (live 2D blobs while armed or actively scanning)
            if self.show_marker_overlay
                && self.active_cam == PreviewCamera::Ir1
                && matches!(
                    dev.session_state,
                    scan_api::ScanSessionState::Scanning | scan_api::ScanSessionState::Paused
                )
                && !markers.is_empty()
            {
                let p = ui.painter_at(img_rect);
                for m in markers {
                    if !m.visible
                        || ((m.image_uv[0] - 0.5).abs() < 1e-4
                            && (m.image_uv[1] - 0.5).abs() < 1e-4)
                    {
                        continue;
                    }
                    let col = distance_color(m.distance_mm, dev.capabilities.working_distance_mm);
                    // IR1 preview is rotated 90° clockwise: (u, v) -> (1 - v, u), then user transform.
                    let (ru, rv) = transform_uv(
                        1.0 - m.image_uv[1],
                        m.image_uv[0],
                        self.rot_quarters,
                        self.flip_h,
                        self.flip_v,
                    );
                    let pos = Pos2::new(
                        img_rect.left() + ru.clamp(0.0, 1.0) * img_rect.width(),
                        img_rect.top() + rv.clamp(0.0, 1.0) * img_rect.height(),
                    );
                    let glow = Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 65);
                    p.circle_filled(pos, 8.0, glow);
                    p.circle_stroke(pos, 5.5, Stroke::new(1.6, col));
                    p.circle_filled(pos, 1.8, Color32::WHITE);
                }
            }

            // Subtle camera info footer + view orientation controls
            ui.add_space(3.0);
            ui.horizontal(|ui| {
                let cam_name = match self.active_cam {
                    PreviewCamera::Ir1 => "IR1",
                    PreviewCamera::Ir2 => "IR2",
                    PreviewCamera::Rgb => "RGB",
                };
                ui.label(RichText::new(cam_name).size(10.5).color(TEXT_MUTED));
                let rot_lbl = if self.rot_quarters == 0 {
                    "↻".to_string()
                } else {
                    format!("↻{}°", u16::from(self.rot_quarters) * 90)
                };
                if ui
                    .small_button(RichText::new(rot_lbl).size(10.5))
                    .on_hover_text("Rotate live camera preview 90° clockwise")
                    .clicked()
                {
                    self.rot_quarters = (self.rot_quarters + 1) % 4;
                }
                ui.toggle_value(&mut self.flip_h, RichText::new("⇄").size(10.5))
                    .on_hover_text("Mirror live camera preview horizontally");
                ui.toggle_value(&mut self.flip_v, RichText::new("⇅").size(10.5))
                    .on_hover_text("Flip live camera preview vertically");
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if self.active_cam == PreviewCamera::Ir1 {
                        ui.toggle_value(&mut self.show_marker_overlay, "Highlight")
                            .on_hover_text("Highlight detected markers in live IR1 camera preview");
                    }
                    if dev.tracking_mode == scan_api::TrackingMode::Marker {
                        ui.label(
                            RichText::new(format!("{} mkr", markers.len()))
                                .monospace()
                                .size(10.5)
                                .color(if markers.is_empty() {
                                    TEXT_MUTED
                                } else {
                                    ACCENT_CYAN
                                }),
                        );
                    } else {
                        let mode_lbl = match dev.tracking_mode {
                            scan_api::TrackingMode::Geometry => "Geometry",
                            scan_api::TrackingMode::Texture => "Texture",
                            scan_api::TrackingMode::Marker => unreachable!(),
                        };
                        ui.label(RichText::new(mode_lbl).size(10.5).color(TEXT_MUTED));
                    }
                });
            });
        });

        ui.add_space(8.0);

        // Card 2: Working Distance Gauge
        card(ui, |ui| {
            paint_distance_hud(ui, dev);
        });

        ui.add_space(8.0);

        // Card 3: Live Capture Telemetry
        card(ui, |ui| {
            ui.horizontal(|ui| {
                section_title_with_icon(ui, Icon::Scan, "Live Telemetry");
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let (t_label, t_col) = match dev.tracking_health {
                        TrackingHealth::Idle => ("Idle", TEXT_MUTED),
                        TrackingHealth::Locked => ("Locked", STATUS_GREEN),
                        TrackingHealth::Degraded => ("Degraded", STATUS_YELLOW),
                        TrackingHealth::Lost => ("Lost", STATUS_RED),
                    };
                    status_pill(ui, t_label, t_col);
                });
            });
            // Specific failure reason while tracking struggles (reference SDK
            // surfaces per-frame failure taxonomy, not just a generic state).
            if let Some(issue) = dev.tracking_issue
                && dev.tracking_health != TrackingHealth::Locked
            {
                ui.colored_label(
                    if dev.tracking_health == TrackingHealth::Lost {
                        STATUS_RED
                    } else {
                        STATUS_YELLOW
                    },
                    format!(
                        "Why: {}",
                        crate::viewport::overlays::tracking_issue_hint(issue)
                    ),
                );
            }
            match dev.marker_distance_advice {
                scan_api::MarkerDistanceAdvice::TooClose => {
                    ui.colored_label(STATUS_YELLOW, "Markers too close — move scanner back");
                }
                scan_api::MarkerDistanceAdvice::TooFar => {
                    ui.colored_label(STATUS_YELLOW, "Markers too far — move scanner closer");
                }
                _ => {}
            }
            ui.add_space(4.0);
            let temp = dev
                .imu_temp_c
                .map(|t| format!("{t:.1} °C"))
                .unwrap_or_else(|| "—".into());
            ui.columns(2, |cols| {
                metric_tile_colored(
                    &mut cols[0],
                    "FRAME RATE",
                    &format!("{:.1} fps", dev.fps),
                    if dev.fps >= 30.0 {
                        STATUS_GREEN
                    } else if dev.fps > 0.0 {
                        STATUS_YELLOW
                    } else {
                        TEXT_MUTED
                    },
                );
                cols[0].add_space(5.0);
                let marker_val = if dev.tracking_mode == scan_api::TrackingMode::Marker {
                    format!("{}", dev.detected_markers)
                } else {
                    "Off".to_string()
                };
                metric_tile(&mut cols[0], "MARKERS", &marker_val);

                metric_tile_colored(
                    &mut cols[1],
                    "POINTS",
                    &format_count(dev.total_points),
                    ACCENT_CYAN,
                );
                cols[1].add_space(5.0);
                metric_tile(&mut cols[1], "IMU TEMP", &temp);
            });
        });
    }
}

fn paint_distance_hud(ui: &mut egui::Ui, dev: &DeviceStatus) {
    // All zone bounds come from the device capabilities the backend telemetry used
    // (`evaluate_distance_z_range`), so the HUD cannot drift from the reported zone.
    let [opt_min, opt_max] = dev.capabilities.working_distance_mm;
    let [bar_min, bar_max] = dev.capabilities.distance_bar_range_mm;
    let span = (bar_max - bar_min).max(1.0);
    let (zone_label, zone_color) = match dev.working_distance_mm {
        None => ("NO TARGET".to_string(), TEXT_MUTED),
        Some(d) if d < opt_min => (format!("TOO NEAR (<{opt_min:.0} mm)"), STATUS_RED),
        Some(d) if d <= opt_max => (
            format!("OPTIMAL ({opt_min:.0}–{opt_max:.0} mm)"),
            STATUS_GREEN,
        ),
        Some(_) => (format!("TOO FAR (>{opt_max:.0} mm)"), STATUS_BLUE),
    };

    ui.horizontal(|ui| {
        section_title_with_icon(ui, Icon::Metrology, "Working Distance");
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let dist_str = dev
                .working_distance_mm
                .map(|d| format!("{d:.0} mm"))
                .unwrap_or_else(|| "— mm".into());
            ui.label(
                RichText::new(dist_str)
                    .monospace()
                    .size(15.0)
                    .strong()
                    .color(zone_color),
            );
        });
    });
    ui.add_space(2.0);
    status_pill(ui, &zone_label, zone_color);
    ui.add_space(6.0);

    let bar_w = ui.available_width().max(120.0);
    let bar_h = 56.0;
    let (rect, _) = ui.allocate_exact_size(Vec2::new(bar_w, bar_h), egui::Sense::hover());
    let p = ui.painter_at(rect);

    p.rect_filled(rect, 5.0, WELL_BG);

    // Zone backdrop bands across the bar range: red below the optimal zone, green inside it,
    // blue above. Positions derive from the same capability bounds as the zone label.
    let frac = |mm: f32| ((mm - bar_min) / span).clamp(0.0, 1.0);
    let x_opt_min = rect.left() + rect.width() * frac(opt_min);
    let x_opt_max = rect.left() + rect.width() * frac(opt_max);
    p.rect_filled(
        Rect::from_min_max(rect.min, Pos2::new(x_opt_min, rect.bottom())),
        0.0,
        Color32::from_rgba_unmultiplied(239, 68, 68, 30),
    );
    p.rect_filled(
        Rect::from_min_max(
            Pos2::new(x_opt_min, rect.top()),
            Pos2::new(x_opt_max, rect.bottom()),
        ),
        0.0,
        Color32::from_rgba_unmultiplied(34, 197, 94, 24),
    );
    p.rect_filled(
        Rect::from_min_max(Pos2::new(x_opt_max, rect.top()), rect.max),
        0.0,
        Color32::from_rgba_unmultiplied(59, 130, 246, 30),
    );

    // Crisp zone divider hairlines
    let div_stroke = Stroke::new(1.0, Color32::from_rgba_unmultiplied(255, 255, 255, 28));
    p.line_segment(
        [
            Pos2::new(x_opt_min, rect.top()),
            Pos2::new(x_opt_min, rect.bottom()),
        ],
        div_stroke,
    );
    p.line_segment(
        [
            Pos2::new(x_opt_max, rect.top()),
            Pos2::new(x_opt_max, rect.bottom()),
        ],
        div_stroke,
    );

    // 16-bin histogram bars (bin centers match the backend's bar-range binning)
    let bin_w = rect.width() / 16.0;
    let bin_w_mm = span / 16.0;
    for (i, &val) in dev.distance_histogram.iter().enumerate() {
        let h = (val.clamp(0.0, 1.0) * (rect.height() - 8.0)).max(0.0);
        if h <= 0.5 {
            continue;
        }
        let bin_center_mm = bar_min + (i as f32 + 0.5) * bin_w_mm;
        let col = distance_color(bin_center_mm, [opt_min, opt_max]);
        let x0 = rect.left() + i as f32 * bin_w + 1.5;
        let x1 = x0 + (bin_w - 3.0).max(1.0);
        p.rect_filled(
            Rect::from_min_max(
                Pos2::new(x0, rect.bottom() - h),
                Pos2::new(x1, rect.bottom()),
            ),
            1.5,
            col,
        );
    }

    // Median distance needle with subtle glow halo
    if let Some(d) = dev.working_distance_mm {
        let norm = ((d - bar_min) / span).clamp(0.0, 1.0);
        let nx = rect.left() + norm * rect.width();
        p.line_segment(
            [Pos2::new(nx, rect.top()), Pos2::new(nx, rect.bottom())],
            Stroke::new(5.0, Color32::from_rgba_unmultiplied(255, 255, 255, 36)),
        );
        p.line_segment(
            [Pos2::new(nx, rect.top()), Pos2::new(nx, rect.bottom())],
            Stroke::new(2.0, Color32::WHITE),
        );
    }

    p.rect_stroke(
        rect,
        5.0,
        Stroke::new(1.0, BORDER_SUBTLE),
        StrokeKind::Inside,
    );

    // Scale tick labels
    ui.add_space(2.0);
    let (tick_rect, _) = ui.allocate_exact_size(Vec2::new(bar_w, 12.0), egui::Sense::hover());
    let tp = ui.painter();
    let font = egui::FontId::monospace(9.5);
    tp.text(
        Pos2::new(tick_rect.left(), tick_rect.center().y),
        egui::Align2::LEFT_CENTER,
        format!("{bar_min:.0}"),
        font.clone(),
        TEXT_MUTED,
    );
    tp.text(
        Pos2::new(x_opt_min, tick_rect.center().y),
        egui::Align2::CENTER_CENTER,
        format!("{opt_min:.0}"),
        font.clone(),
        STATUS_RED,
    );
    tp.text(
        Pos2::new(x_opt_max, tick_rect.center().y),
        egui::Align2::CENTER_CENTER,
        format!("{opt_max:.0}"),
        font.clone(),
        STATUS_BLUE,
    );
    tp.text(
        Pos2::new(tick_rect.right(), tick_rect.center().y),
        egui::Align2::RIGHT_CENTER,
        format!("{bar_max:.0} mm"),
        font,
        TEXT_MUTED,
    );
}

/// Rotate live preview images to upright operator orientation:
/// - `Ir1` / `Ir2`: 90° clockwise (right)
/// - `Rgb`: 90° counter-clockwise (left)
fn rotated_preview_image(frame: &scan_api::CameraPreviewFrame, cam: PreviewCamera) -> ColorImage {
    let w = frame.width as usize;
    let h = frame.height as usize;
    let out_w = h;
    let out_h = w;
    let mut out = vec![0u8; out_w * out_h * 4];
    match cam {
        PreviewCamera::Ir1 | PreviewCamera::Ir2 => {
            // 90° clockwise: (x, y) -> (h - 1 - y, x)
            for y in 0..h {
                let dx = h - 1 - y;
                for x in 0..w {
                    let src = (y * w + x) * 4;
                    let dst = (x * out_w + dx) * 4;
                    out[dst..dst + 4].copy_from_slice(&frame.rgba8[src..src + 4]);
                }
            }
        }
        PreviewCamera::Rgb => {
            // 90° counter-clockwise: (x, y) -> (y, w - 1 - x)
            for y in 0..h {
                for x in 0..w {
                    let dy = w - 1 - x;
                    let src = (y * w + x) * 4;
                    let dst = (dy * out_w + y) * 4;
                    out[dst..dst + 4].copy_from_slice(&frame.rgba8[src..src + 4]);
                }
            }
        }
    }
    ColorImage::from_rgba_unmultiplied([out_w, out_h], &out)
}

fn transform_uv(u: f32, v: f32, rot_quarters: u8, flip_h: bool, flip_v: bool) -> (f32, f32) {
    let (mut ru, mut rv) = match rot_quarters % 4 {
        1 => (1.0 - v, u),
        2 => (1.0 - u, 1.0 - v),
        3 => (v, 1.0 - u),
        _ => (u, v),
    };
    if flip_h {
        ru = 1.0 - ru;
    }
    if flip_v {
        rv = 1.0 - rv;
    }
    (ru, rv)
}

fn apply_preview_transform(
    img: ColorImage,
    rot_quarters: u8,
    flip_h: bool,
    flip_v: bool,
) -> ColorImage {
    let rot = rot_quarters % 4;
    if rot == 0 && !flip_h && !flip_v {
        return img;
    }
    let [w, h] = img.resolution();
    let src_pixels = img.pixels();
    let (out_w, out_h) = if rot % 2 == 1 { (h, w) } else { (w, h) };
    let mut out = vec![Color32::TRANSPARENT; out_w * out_h];
    for y in 0..h {
        for x in 0..w {
            let (mut dx, mut dy) = match rot {
                1 => (h - 1 - y, x),
                2 => (w - 1 - x, h - 1 - y),
                3 => (y, w - 1 - x),
                _ => (x, y),
            };
            if flip_h {
                dx = out_w - 1 - dx;
            }
            if flip_v {
                dy = out_h - 1 - dy;
            }
            out[dy * out_w + dx] = src_pixels[y * w + x];
        }
    }
    ColorImage::new([out_w, out_h], out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn preview_rotation_maps_ir_cw_and_rgb_ccw() {
        // 3x2 image with distinct top-left (R=10) and top-right (R=20) pixels
        let mut rgba8 = vec![0u8; 3 * 2 * 4];
        rgba8[0..4].copy_from_slice(&[10, 0, 0, 255]); // (0, 0)
        rgba8[2 * 4..3 * 4].copy_from_slice(&[20, 0, 0, 255]); // (2, 0)
        let frame = scan_api::CameraPreviewFrame {
            width: 3,
            height: 2,
            rgba8,
            timestamp_us: 1,
        };

        let ir = rotated_preview_image(&frame, PreviewCamera::Ir1);
        assert_eq!(ir.resolution(), [2, 3]);
        // 90° CW: (0,0) -> (1,0), (2,0) -> (1,2)
        assert_eq!(ir[(1, 0)].r(), 10);
        assert_eq!(ir[(1, 2)].r(), 20);

        let rgb = rotated_preview_image(&frame, PreviewCamera::Rgb);
        assert_eq!(rgb.resolution(), [2, 3]);
        // 90° CCW: (0,0) -> (0,2), (2,0) -> (0,0)
        assert_eq!(rgb[(0, 2)].r(), 10);
        assert_eq!(rgb[(0, 0)].r(), 20);
    }
}
