//! Live 3D guidance rendering inside the unified Vulkan viewport for Benchmark & Calibration.
//!
//! Renders:
//! - The 3D physical target mesh (`bench-target-v1.stl` triangle or CBR1 glass board) in Vulkan
//! - 3D target markers (green when locked, gray when unseen)
//! - 3D waypoint path + numbered 3D waypoint badges
//! - 3D stylized Raptor Scanner Ghost Model (body + twin lenses + grip + optical FOV frustum)
//!   with full 6-DoF position AND rotation at both Target Pose (cyan) and Live Pose (yellow/green).

use std::sync::OnceLock;

use egui::{Align2, Color32, FontId, Pos2, Rect, Stroke, Vec2};
use scan_api::{MeshBuffer, SceneNodeId, ShadingMode};
use scan_backend::benchmark_worker::TargetVariant;
use scan_compute::{MarkerRenderItem, RenderItem, identity_mat4};
use scan_slam::Pose3;

use super::{ViewportWidget, picking::project_to_screen};
use crate::theme::{ACCENT_CYAN, STATUS_GREEN, STATUS_YELLOW, TEXT_MUTED};

const GUIDANCE_MESH_6MM_ID: SceneNodeId = SceneNodeId(900_001);
const GUIDANCE_MESH_3MM_ID: SceneNodeId = SceneNodeId(900_002);
const GUIDANCE_MESH_MIXED_ID: SceneNodeId = SceneNodeId(900_003);
const GUIDANCE_MESH_CBR1_ID: SceneNodeId = SceneNodeId(900_004);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GuidanceTargetMesh {
    Triangle(TargetVariant),
    Cbr1Board,
}

#[derive(Debug, Clone)]
pub struct GuidanceMarker {
    pub pos_mm: [f32; 3],
    pub normal: [f32; 3],
    pub diameter_mm: f32,
    pub locked: bool,
}

#[derive(Debug, Clone)]
pub struct GuidanceWaypoint {
    pub id: u32,
    pub pos_mm: [f32; 3],
    pub done: bool,
    pub active: bool,
}

pub struct GuidanceScene<'a> {
    pub target_mesh: GuidanceTargetMesh,
    pub markers: Vec<GuidanceMarker>,
    pub waypoints: Vec<GuidanceWaypoint>,
    pub target_scanner: Option<Pose3>,
    pub live_scanner: Option<Pose3>,
    pub laser_hits_3d: &'a [[f32; 3]],
    pub banner_text: Option<&'a str>,
}

// CAD, guidance and the viewport share XY table coordinates with +Z above the table.
fn triangle_stl_mesh_buffer(variant: TargetVariant) -> &'static MeshBuffer {
    static CACHE_6MM: OnceLock<MeshBuffer> = OnceLock::new();
    static CACHE_3MM: OnceLock<MeshBuffer> = OnceLock::new();
    static CACHE_MIXED: OnceLock<MeshBuffer> = OnceLock::new();
    match variant {
        TargetVariant::Mm6 => CACHE_6MM
            .get_or_init(|| parse_stl_to_mesh_buffer(variant.stl_bytes(), [165, 175, 188, 255], 1)),
        TargetVariant::Mm3 => CACHE_3MM
            .get_or_init(|| parse_stl_to_mesh_buffer(variant.stl_bytes(), [165, 175, 188, 255], 2)),
        TargetVariant::Mixed => CACHE_MIXED
            .get_or_init(|| parse_stl_to_mesh_buffer(variant.stl_bytes(), [165, 175, 188, 255], 3)),
    }
}

const BOARD_UP: [[f32; 3]; 2] = [[0., 101., 0.5], [0., 123., 0.5]];

#[test]
fn cbr1_up_points_above_markers_and_x_projects_right() {
    let mut viewport = ViewportWidget::new(None);
    viewport.frame_guidance_camera(GuidanceTargetMesh::Cbr1Board);
    let rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(800., 600.));
    let screen = |p| project_to_screen(&viewport.main_pane.camera, rect, 4. / 3., p).unwrap();
    assert!(screen([0., 0., 90.]).y < screen([0.; 3]).y);
    let [base, tip] = BOARD_UP.map(screen);
    assert!(rect.contains(tip) && tip.y < base.y && base.y < screen([0., 90., 0.5]).y);
    assert!(screen([-15., 30., 0.5]).x < screen([15., 0., 0.5]).x);
}

fn cbr1_board_mesh_buffer() -> &'static MeshBuffer {
    static CACHE: OnceLock<MeshBuffer> = OnceLock::new();
    CACHE.get_or_init(|| make_box_mesh_buffer([180.0, 260.0, 4.0], [0.0, 0.0, -2.0], [52, 62, 74, 255]))
}

fn parse_stl_to_mesh_buffer(bytes: &[u8], color: [u8; 4], revision: u64) -> MeshBuffer {
    if bytes.len() < 84 {
        return MeshBuffer::default();
    }
    let count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
    let mut positions = Vec::with_capacity(count * 3);
    let mut normals = Vec::with_capacity(count * 3);
    let mut colors_rgba = Vec::with_capacity(count * 3);
    let mut indices = Vec::with_capacity(count);
    let read_f32 = |off: usize| -> f32 {
        f32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
    };
    for i in 0..count {
        let base = 84 + i * 50;
        if base + 48 > bytes.len() {
            break;
        }
        let n = [read_f32(base), read_f32(base + 4), read_f32(base + 8)];
        let v0 = [read_f32(base + 12), read_f32(base + 16), read_f32(base + 20)];
        let v1 = [read_f32(base + 24), read_f32(base + 28), read_f32(base + 32)];
        let v2 = [read_f32(base + 36), read_f32(base + 40), read_f32(base + 44)];
        let idx = positions.len() as u32;
        positions.extend_from_slice(&[v0, v1, v2]);
        normals.extend_from_slice(&[n, n, n]);
        colors_rgba.extend_from_slice(&[color, color, color]);
        indices.push([idx, idx + 1, idx + 2]);
    }
    MeshBuffer {
        positions,
        normals,
        colors_rgba,
        uvs: Vec::new(),
        indices,
        quad_indices: None,
        deviation_mm: None,
        revision,
    }
}

fn make_box_mesh_buffer(size: [f32; 3], center: [f32; 3], color: [u8; 4]) -> MeshBuffer {
    let hx = size[0] * 0.5;
    let hy = size[1] * 0.5;
    let hz = size[2] * 0.5;
    let c = center;
    let faces: [([[f32; 3]; 4], [f32; 3]); 6] = [
        (
            [
                [c[0] - hx, c[1] - hy, c[2] + hz],
                [c[0] + hx, c[1] - hy, c[2] + hz],
                [c[0] + hx, c[1] + hy, c[2] + hz],
                [c[0] - hx, c[1] + hy, c[2] + hz],
            ],
            [0.0, 0.0, 1.0],
        ),
        (
            [
                [c[0] - hx, c[1] + hy, c[2] - hz],
                [c[0] + hx, c[1] + hy, c[2] - hz],
                [c[0] + hx, c[1] - hy, c[2] - hz],
                [c[0] - hx, c[1] - hy, c[2] - hz],
            ],
            [0.0, 0.0, -1.0],
        ),
        (
            [
                [c[0] - hx, c[1] - hy, c[2] - hz],
                [c[0] + hx, c[1] - hy, c[2] - hz],
                [c[0] + hx, c[1] - hy, c[2] + hz],
                [c[0] - hx, c[1] - hy, c[2] + hz],
            ],
            [0.0, -1.0, 0.0],
        ),
        (
            [
                [c[0] + hx, c[1] + hy, c[2] - hz],
                [c[0] - hx, c[1] + hy, c[2] - hz],
                [c[0] - hx, c[1] + hy, c[2] + hz],
                [c[0] + hx, c[1] + hy, c[2] + hz],
            ],
            [0.0, 1.0, 0.0],
        ),
        (
            [
                [c[0] + hx, c[1] - hy, c[2] - hz],
                [c[0] + hx, c[1] + hy, c[2] - hz],
                [c[0] + hx, c[1] + hy, c[2] + hz],
                [c[0] + hx, c[1] - hy, c[2] + hz],
            ],
            [1.0, 0.0, 0.0],
        ),
        (
            [
                [c[0] - hx, c[1] + hy, c[2] - hz],
                [c[0] - hx, c[1] - hy, c[2] - hz],
                [c[0] - hx, c[1] - hy, c[2] + hz],
                [c[0] - hx, c[1] + hy, c[2] + hz],
            ],
            [-1.0, 0.0, 0.0],
        ),
    ];
    let mut positions = Vec::with_capacity(24);
    let mut normals = Vec::with_capacity(24);
    let mut colors_rgba = Vec::with_capacity(24);
    let mut indices = Vec::with_capacity(12);
    for (quad, n) in faces {
        let base = positions.len() as u32;
        positions.extend_from_slice(&quad);
        normals.extend_from_slice(&[n; 4]);
        colors_rgba.extend_from_slice(&[color; 4]);
        indices.push([base, base + 1, base + 2]);
        indices.push([base, base + 2, base + 3]);
    }
    MeshBuffer {
        positions,
        normals,
        colors_rgba,
        uvs: Vec::new(),
        indices,
        quad_indices: None,
        deviation_mm: None,
        revision: 2,
    }
}

impl ViewportWidget {
    /// Reset the 3D orbit camera to frame the guidance scene (target + surrounding scanner path).
    pub fn frame_guidance_camera(&mut self, target_mesh: GuidanceTargetMesh) {
        self.main_pane.camera.reset();
        match target_mesh {
            GuidanceTargetMesh::Triangle(_) => {
                self.main_pane.camera.target = [0.0, 0.0, 55.0];
                self.main_pane.camera.distance = 680.0;
            }
            GuidanceTargetMesh::Cbr1Board => {
                let half_pitch = 40.0_f32.to_radians() * 0.5;
                self.main_pane.camera.orientation = [half_pitch.cos(), half_pitch.sin(), 0., 0.];
                self.main_pane.camera.target = [0.0, 0.0, 90.0];
                self.main_pane.camera.distance = 760.0;
            }
        }
    }

    /// Render the unified 3D guidance viewport (Vulkan target mesh + markers + 3D path +
    /// 6-DoF rotated Target & Live Scanner Models).
    pub fn ui_guidance(
        &mut self,
        ui: &mut egui::Ui,
        render_state: Option<&egui_wgpu::RenderState>,
        scene: &GuidanceScene<'_>,
    ) {
        let rect = ui.available_rect_before_wrap();
        if rect.width() < 16.0 || rect.height() < 16.0 {
            return;
        }
        let resp = ui.allocate_rect(rect, egui::Sense::click_and_drag());
        let cube = super::view_cube::Cube::new(ui, &resp, rect, 38.);
        cube.input(&mut self.main_pane.camera);
        self.main_pane.handle_camera_input(ui, &resp, false);

        // 1. Render 3D target mesh + 3D markers via the real Vulkan renderer
        if let (Some(rs), Some(renderer), Some(tid)) = (
            render_state,
            self.main_pane.renderer.as_mut(),
            self.main_pane.texture_id,
        ) {
            let ppp = ui.ctx().pixels_per_point();
            let px_w = (rect.width() * ppp).round().max(1.0) as u32;
            let px_h = (rect.height() * ppp).round().max(1.0) as u32;
            if renderer.resize(&rs.device, px_w, px_h) {
                rs.renderer.write().update_egui_texture_from_wgpu_texture(
                    &rs.device,
                    renderer.color_view(),
                    wgpu::FilterMode::Linear,
                    tid,
                );
            }

            let (mesh_id, mesh_buf) = match scene.target_mesh {
                GuidanceTargetMesh::Triangle(TargetVariant::Mm6) => {
                    (GUIDANCE_MESH_6MM_ID, triangle_stl_mesh_buffer(TargetVariant::Mm6))
                }
                GuidanceTargetMesh::Triangle(TargetVariant::Mm3) => {
                    (GUIDANCE_MESH_3MM_ID, triangle_stl_mesh_buffer(TargetVariant::Mm3))
                }
                GuidanceTargetMesh::Triangle(TargetVariant::Mixed) => {
                    (GUIDANCE_MESH_MIXED_ID, triangle_stl_mesh_buffer(TargetVariant::Mixed))
                }
                GuidanceTargetMesh::Cbr1Board => (GUIDANCE_MESH_CBR1_ID, cbr1_board_mesh_buffer()),
            };
            renderer.retain_nodes(&[mesh_id]);
            renderer.sync_mesh(&rs.device, mesh_id, mesh_buf);

            let marker_items: Vec<MarkerRenderItem> = scene
                .markers
                .iter()
                .map(|m| MarkerRenderItem {
                    position_mm: m.pos_mm,
                    normal: m.normal,
                    outer_radius_mm: (m.diameter_mm * 0.5).max(2.0),
                    inner_radius_ratio: if scene.target_mesh == GuidanceTargetMesh::Cbr1Board {
                        1.0
                    } else {
                        0.55
                    },
                    inner_color: if m.locked {
                        [0.18, 0.90, 0.45, 1.0]
                    } else {
                        [0.55, 0.60, 0.68, 0.9]
                    },
                    curvature: [0.0; 4],
                })
                .collect();
            renderer.sync_markers(&rs.device, &rs.queue, &marker_items);
            renderer.sync_laser_lines(&rs.device, &rs.queue, &[]);

            let items = [RenderItem {
                id: mesh_id,
                transform: identity_mat4(),
                is_mesh: true,
            }];
            renderer.render(
                &rs.device,
                &rs.queue,
                &self.main_pane.camera,
                &items,
                ShadingMode::Solid,
                self.show_grid,
            );
            ui.painter().image(
                tid,
                rect,
                Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)),
                Color32::WHITE,
            );
        } else {
            ui.painter()
                .rect_filled(rect, 0.0, Color32::from_rgb(11, 14, 20));
        }

        // 2. Project 3D overlays (laser hits, waypoint path, numbered badges, 6-DoF scanner models)
        let painter = ui.painter_at(rect);
        let cam = &self.main_pane.camera;
        let aspect = (rect.width() / rect.height().max(1.0)).max(0.1);
        let proj = |p_cad: [f32; 3]| -> Option<Pos2> {
            project_to_screen(cam, rect, aspect, p_cad)
        };

        if scene.target_mesh == GuidanceTargetMesh::Cbr1Board
            && let [Some(a), Some(b)] = BOARD_UP.map(proj)
        {
            painter.arrow(a, b - a, Stroke::new(2.5, ACCENT_CYAN));
            painter.text(a.lerp(b, 0.5) + Vec2::new(9., 0.), Align2::LEFT_CENTER,
                "UP · +Y", FontId::proportional(13.), ACCENT_CYAN);
        }

        // Live 3D blue laser hits on target
        for &hit in scene.laser_hits_3d {
            if let Some(sp) = proj(hit) {
                painter.circle_filled(sp, 2.0, Color32::from_rgb(60, 185, 255));
            }
        }

        // 3D waypoint path lines
        for pair in scene.waypoints.windows(2) {
            if let (Some(a), Some(b)) = (proj(pair[0].pos_mm), proj(pair[1].pos_mm)) {
                let col = if pair[0].done && pair[1].done {
                    Color32::from_rgba_unmultiplied(60, 220, 120, 170)
                } else {
                    Color32::from_rgba_unmultiplied(110, 210, 255, 120)
                };
                painter.line_segment([a, b], Stroke::new(2.0, col));
            }
        }

        // 3D numbered waypoint badges (draw active last so it stays on top)
        let mut order: Vec<usize> = (0..scene.waypoints.len()).rev().collect();
        if let Some(a) = scene.waypoints.iter().position(|w| w.active) {
            order.retain(|&i| i != a);
            order.push(a);
        }
        for idx in order {
            let wp = &scene.waypoints[idx];
            if let Some(sp) = proj(wp.pos_mm) {
                if wp.active {
                    painter.circle_stroke(sp, 15.0, Stroke::new(2.0, ACCENT_CYAN));
                }
                let fill = if wp.done {
                    STATUS_GREEN
                } else if wp.active {
                    ACCENT_CYAN
                } else {
                    Color32::from_gray(88)
                };
                painter.circle_filled(sp, 9.5, fill);
                painter.text(
                    sp,
                    Align2::CENTER_CENTER,
                    format!("{}", wp.id),
                    FontId::proportional(10.5),
                    Color32::BLACK,
                );
            }
        }

        // 3D Target Scanner Ghost Model (cyan — shows exact target position + rotation!)
        if let Some(ref target_pose) = scene.target_scanner {
            draw_3d_scanner_model(
                &painter,
                cam,
                rect,
                target_pose,
                ACCENT_CYAN,
                Color32::from_rgba_unmultiplied(0, 210, 255, 45),
                if self.german { "ZIEL" } else { "TARGET" },
            );
        }

        // 3D Live Scanner Model (yellow/green — moves & rotates in real time!)
        if let Some(ref live_pose) = scene.live_scanner {
            draw_3d_scanner_model(
                &painter,
                cam,
                rect,
                live_pose,
                STATUS_YELLOW,
                Color32::from_rgba_unmultiplied(255, 210, 60, 55),
                "SCANNER",
            );
            // Guidance vector arrow from live scanner to target scanner
            if let Some(ref target_pose) = scene.target_scanner {
                let p_live = [
                    live_pose.t[0] as f32,
                    live_pose.t[1] as f32,
                    live_pose.t[2] as f32,
                ];
                let p_tgt = [
                    target_pose.t[0] as f32,
                    target_pose.t[1] as f32,
                    target_pose.t[2] as f32,
                ];
                if let (Some(a), Some(b)) = (proj(p_live), proj(p_tgt)) {
                    painter.line_segment([a, b], Stroke::new(2.2, ACCENT_CYAN));
                }
            }
        }

        // Top-left subtle 3D view hint + Reset Camera pill
        let hint_pos = Pos2::new(rect.min.x + 12.0, rect.min.y + 12.0);
        if let Some(text) = scene.banner_text {
            painter.text(
                hint_pos,
                Align2::LEFT_TOP,
                text,
                FontId::proportional(12.0),
                Color32::from_gray(225),
            );
        }
        cube.paint(ui, cam);
        let reset_rect = Rect::from_min_size(
            Pos2::new(rect.max.x - 118.0, rect.min.y + 10.0),
            Vec2::new(106.0, 24.0),
        );
        ui.scope_builder(egui::UiBuilder::new().max_rect(reset_rect), |ui| {
            if ui.small_button(if self.german { "3D zurücksetzen" } else { "Reset 3D View" }).clicked() {
                self.frame_guidance_camera(scene.target_mesh);
            }
        });
        painter.text(
            Pos2::new(rect.min.x + 12.0, rect.max.y - 12.0),
            Align2::LEFT_BOTTOM,
            match (self.german, rect.width() < 400.) {
                (true, true) => "Drehen · Zoom · Cyan: Ziel · Gelb: Live",
                (false, true) => "Orbit · Zoom · Cyan: Target · Yellow: Live",
                (true, false) => "Ziehen: Drehen · Mausrad: Zoom · Cyan: Ziel · Gelb: Scanner",
                (false, false) => "Drag: Orbit · Scroll: Zoom · Cyan = Target Pose · Yellow = Live Scanner",
            },
            FontId::proportional(10.5),
            TEXT_MUTED,
        );
    }
}

/// Draw a stylized 3D Creality Raptor scanner bar + grip + twin stereo lenses + optical FOV cone
/// transformed by a full 6-DoF `Pose3` (`p_world = R * p_cam + t`, camera looks along `+Z_cam`).
fn draw_3d_scanner_model(
    painter: &egui::Painter,
    cam: &scan_compute::OrbitCamera,
    rect: Rect,
    pose: &Pose3,
    edge_color: Color32,
    frustum_color: Color32,
    label: &str,
) {
    let aspect = (rect.width() / rect.height().max(1.0)).max(0.1);
    let xform = |local: [f64; 3]| -> Option<Pos2> {
        let w = pose.transform_point(local);
        project_to_screen(cam, rect, aspect, w.map(|v| v as f32))
    };
    let line = |a: [f64; 3], b: [f64; 3], stroke: Stroke| {
        if let (Some(pa), Some(pb)) = (xform(a), xform(b)) {
            painter.line_segment([pa, pb], stroke);
        }
    };

    // Main horizontal scanner head bar: 120 mm wide (X), 32 mm tall (Y), 36 mm deep (Z behind lens)
    let hx = 60.0;
    let hy = 16.0;
    let z0 = -36.0;
    let z1 = 0.0; // front lens plane
    let c = [
        [-hx, -hy, z0],
        [hx, -hy, z0],
        [hx, hy, z0],
        [-hx, hy, z0],
        [-hx, -hy, z1],
        [hx, -hy, z1],
        [hx, hy, z1],
        [-hx, hy, z1],
    ];
    let body_stroke = Stroke::new(1.8, edge_color);
    for (i, j) in [
        (0, 1), (1, 2), (2, 3), (3, 0),
        (4, 5), (5, 6), (6, 7), (7, 4),
        (0, 4), (1, 5), (2, 6), (3, 7),
    ] {
        line(c[i], c[j], body_stroke);
    }

    // Handle / grip extending down (+Y in standard optical camera frame where +Y is down, +Z forward)
    let gx = 12.0;
    let g_top = hy;
    let g_bot = hy + 52.0;
    let gz0 = -28.0;
    let gz1 = -8.0;
    let g = [
        [-gx, g_top, gz0], [gx, g_top, gz0], [gx, g_top, gz1], [-gx, g_top, gz1],
        [-gx, g_bot, gz0], [gx, g_bot, gz0], [gx, g_bot, gz1], [-gx, g_bot, gz1],
    ];
    let grip_stroke = Stroke::new(1.3, edge_color.gamma_multiply(0.8));
    for (i, j) in [
        (0, 4), (1, 5), (2, 6), (3, 7),
        (4, 5), (5, 6), (6, 7), (7, 4),
    ] {
        line(g[i], g[j], grip_stroke);
    }

    // Twin stereo camera lenses on front face (z = 0)
    for lx in [-36.0, 36.0] {
        let segs = 12;
        let r = 8.0;
        for s in 0..segs {
            let a0 = std::f64::consts::TAU * (s as f64 / segs as f64);
            let a1 = std::f64::consts::TAU * ((s + 1) as f64 / segs as f64);
            line(
                [lx + r * a0.cos(), r * a0.sin(), z1],
                [lx + r * a1.cos(), r * a1.sin(), z1],
                Stroke::new(1.4, edge_color),
            );
        }
    }

    // Optical forward FOV frustum pyramid (pointing +Z toward the target, 95 mm deep)
    let fz = 95.0;
    let fx = 42.0;
    let fy = 26.0;
    let frustum_corners = [[-fx, -fy, fz], [fx, -fy, fz], [fx, fy, fz], [-fx, fy, fz]];
    let f_stroke = Stroke::new(1.1, frustum_color);
    for fc in frustum_corners {
        line([0.0, 0.0, z1], fc, f_stroke);
    }
    for k in 0..4 {
        line(frustum_corners[k], frustum_corners[(k + 1) % 4], f_stroke);
    }

    // Floating label above the scanner body
    if let Some(lp) = xform([0.0, -hy - 14.0, -18.0]) {
        painter.text(lp, Align2::CENTER_BOTTOM, label, FontId::proportional(10.0), edge_color);
    }
}